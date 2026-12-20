#include "proto.h"
#include "proto_args.h"
#include "sys.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <math.h>

#include "board_pins.h"
#include "board_power.h"
#include "battery.h"
#include "imu.h"
#include "leds.h"
#include "motor.h"
#include "pbus.h"
#include "lps28dfw.h"
#include "tmag5273.h"
#include "sense.h"
#include "stream.h"
#include "ctrl.h"
#include "link_wifi.h"

#include "driver/gpio.h"
#include "esp_app_desc.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define MAX_ARGS 40
#define WIFI_SCAN_MAX 24

/* Known parts on the parallel bus */
#define LPS28_ADDR0     0x5C    /* SA0 = 0 */
#define LPS28_ADDR1     0x5D    /* SA0 = 1 */
#define LPS28_WHO_AM_I  0x0F
#define LPS28_ID        0xB4
#define TMAG_ADDR       0x35    /* TMAG5273A1/A2 default */
#define TMAG_DEVICE_ID  0x0D    /* + MANUFACTURER_ID_LSB/MSB = 0x49 0x54 ("TI") */

void proto_printf(proto_io_t *io, const char *fmt, ...)
{
    char buf[400];                  /* longest reply line: ctrl status, cal show */
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) {
        io->write(io, buf, (size_t)n < sizeof(buf) ? (size_t)n : sizeof(buf) - 1);
    }
}

#define OK(...)          proto_printf(io, "OK " __VA_ARGS__)
#define ERR(code, txt)   proto_printf(io, "ERR %s %s\n", code, txt)

static bool parse_int(const char *s, long *v)
{
    char *end;
    *v = strtol(s, &end, 0);
    return end != s && *end == 0;
}

static bool need_rail(proto_io_t *io)
{
    if (!board_rail_is_on()) {
        ERR("rail", "sensor rail is off (use: rail on)");
        return false;
    }
    return true;
}

/* ------------------------------------------------------------------ cmds */

typedef void (*cmd_fn)(proto_io_t *io, int argc, char **argv);
typedef struct {
    const char *name;
    cmd_fn fn;
    const char *help;
} cmd_t;

static void cmd_help(proto_io_t *io, int argc, char **argv);

static void cmd_ver(proto_io_t *io, int argc, char **argv)
{
    const esp_app_desc_t *d = esp_app_get_description();
    char name[LINK_WIFI_NAME_BUF];
    link_wifi_name(name);
    OK("%s %s idf=%s built=%s %s name=%s\n", d->project_name, d->version, d->idf_ver, d->date, d->time, name);
}

static void cmd_name(proto_io_t *io, int argc, char **argv)
{
    if (argc >= 2) {
        esp_err_t e = argc == 2 ? link_wifi_set_name(argv[1]) : ESP_ERR_INVALID_ARG;
        if (e != ESP_OK) {
            ERR("name", e == ESP_ERR_INVALID_ARG ? "1..24 letters, digits or '-'" : esp_err_to_name(e));
            return;
        }
        OK("set\n");
        return;
    }
    char name[LINK_WIFI_NAME_BUF];
    link_wifi_name(name);
    OK("name=%s\n", name);
}

static void cmd_status(proto_io_t *io, int argc, char **argv)
{
    OK("usb=%d accel_wu=%d rail=%d chg_en=%d charging=%d vbat_mv=%d imu=0x%02X pbus_hz=%lu "
       "wake=%s reset=%s uptime_ms=%lld\n",
       board_usb_present(), board_accel_wu(), board_rail_is_on(), board_charge_is_enabled(),
       board_charging(), sys_vbat_mv(), imu_addr(), (unsigned long)pbus_get_freq(), board_wake_cause_str(),
       board_reset_reason_str(), esp_timer_get_time() / 1000);
}

static void cmd_rail(proto_io_t *io, int argc, char **argv)
{
    if (argc < 2) {
        OK("rail=%d\n", board_rail_is_on());
    } else if (!strcasecmp(argv[1], "on")) {
        sys_rail_on();
        OK("rail=1\n");
    } else if (!strcasecmp(argv[1], "off")) {
        sys_rail_off();
        OK("rail=0\n");
    } else {
        ERR("arg", "rail on|off");
    }
}

static void cmd_scan(proto_io_t *io, int argc, char **argv)
{
    if (!need_rail(io)) {
        return;
    }
    pbus_lanes_t lanes = PBUS_ALL;
    if (argc > 1 && !pbus_lanes_parse(argv[1], &lanes)) {
        ERR("arg", "bad lane list");
        return;
    }
    int found = 0;
    char s[48];
    for (uint8_t a = 0x08; a < 0x78; a++) {
        pbus_lanes_t ack = pbus_probe(lanes, a);
        if (ack) {
            pbus_lanes_format(ack, s, sizeof(s));
            proto_printf(io, "pbus 0x%02X %s\n", a, s);
            found++;
        }
    }
    if (imu_addr()) {
        proto_printf(io, "imu  0x%02X\n", imu_addr());
    }
    OK("found=%d\n", found);
}

static void cmd_id(proto_io_t *io, int argc, char **argv)
{
    if (!need_rail(io)) {
        return;
    }
    static pbus_buf_t b;
    char s[48];
    int errors = 0;

    /* LPS28DFW: expected on all 9 lanes, at 0x5C or 0x5D. */
    pbus_lanes_t lps_ok = 0;
    const uint8_t lps_addr[] = {LPS28_ADDR0, LPS28_ADDR1};
    for (int k = 0; k < 2; k++) {
        pbus_lanes_t ack = pbus_read(PBUS_ALL, lps_addr[k], LPS28_WHO_AM_I, &b, 1);
        for (int l = 0; l < PBUS_NUM_LANES; l++) {
            if (ack & (1u << l)) {
                bool ok = b.b[l][0] == LPS28_ID;
                proto_printf(io, "%s lps28dfw@%02X who=%02X %s\n", pbus_lane_name(l),
                             lps_addr[k], b.b[l][0], ok ? "ok" : "BAD");
                if (ok) {
                    lps_ok |= 1u << l;
                } else {
                    errors++;
                }
            }
        }
    }
    pbus_lanes_format(PBUS_ALL & ~lps_ok, s, sizeof(s));
    proto_printf(io, "lps28dfw missing: %s\n", s);
    if (PBUS_ALL & ~lps_ok) {
        errors++;
    }

    /* TMAG5273: expected on lanes x1 (shaft) and x3 (platform). */
    const pbus_lanes_t tmag_exp = SENSE_TMAG_LANES;
    pbus_lanes_t ack = pbus_read(PBUS_ALL, TMAG_ADDR, TMAG_DEVICE_ID, &b, 3);
    for (int l = 0; l < PBUS_NUM_LANES; l++) {
        if (ack & (1u << l)) {
            bool ok = b.b[l][1] == 0x49 && b.b[l][2] == 0x54;
            proto_printf(io, "%s tmag5273@%02X dev_id=%02X (range %s) mfr=%02X%02X %s%s\n",
                         pbus_lane_name(l), TMAG_ADDR, b.b[l][0],
                         (b.b[l][0] & 3) == 2 ? "133/266mT" : (b.b[l][0] & 3) == 1 ? "40/80mT" : "?",
                         b.b[l][2], b.b[l][1], ok ? "ok" : "BAD",
                         (tmag_exp & (1u << l)) ? "" : " (unexpected lane)");
            if (!ok) {
                errors++;
            }
        }
    }
    pbus_lanes_format(tmag_exp & ~ack, s, sizeof(s));
    proto_printf(io, "tmag5273 missing: %s\n", s);
    if (tmag_exp & ~ack) {
        errors++;
    }

    if (imu_addr()) {
        uint8_t who = 0;
        imu_read(IMU_REG_WHO_AM_I, &who, 1);
        proto_printf(io, "imu lsm6dsv@%02X who=%02X %s\n", imu_addr(), who,
                     who == IMU_WHO_AM_I_VAL ? "ok" : "BAD");
        if (who != IMU_WHO_AM_I_VAL) {
            errors++;
        }
    } else {
        proto_printf(io, "imu lsm6dsv missing\n");
        errors++;
    }
    OK("errors=%d\n", errors);
}

/* i2c r <lanes> <addr> <reg> <len>
 * i2c w <lanes> <addr> <reg> <byte>...
 * i2c freq [hz] | i2c recover */
static void cmd_i2c(proto_io_t *io, int argc, char **argv)
{
    if (argc >= 2 && !strcasecmp(argv[1], "freq")) {
        long hz;
        if (argc >= 3 && parse_int(argv[2], &hz)) {
            pbus_set_freq((uint32_t)hz);
        }
        OK("pbus_hz=%lu\n", (unsigned long)pbus_get_freq());
        return;
    }
    if (!need_rail(io)) {
        return;
    }
    if (argc >= 2 && !strcasecmp(argv[1], "recover")) {
        pbus_recover();
        OK("\n");
        return;
    }
    pbus_lanes_t lanes;
    long addr, reg, v;
    if (argc < 5 || !pbus_lanes_parse(argv[2], &lanes) || !parse_int(argv[3], &addr) ||
        !parse_int(argv[4], &reg)) {
        ERR("arg", "i2c r|w <lanes> <addr> <reg> <len|bytes...>");
        return;
    }
    static pbus_buf_t b;
    char s[48];
    if (!strcasecmp(argv[1], "r")) {
        long len = 1;
        if (argc >= 6 && (!parse_int(argv[5], &len) || len < 1 || len > PBUS_MAX_XFER)) {
            ERR("arg", "len 1..32");
            return;
        }
        pbus_lanes_t ack = pbus_read(lanes, (uint8_t)addr, (uint8_t)reg, &b, (size_t)len);
        for (int l = 0; l < PBUS_NUM_LANES; l++) {
            if (!(lanes & (1u << l))) {
                continue;
            }
            proto_printf(io, "%s:", pbus_lane_name(l));
            if (ack & (1u << l)) {
                for (long i = 0; i < len; i++) {
                    proto_printf(io, " %02X", b.b[l][i]);
                }
                proto_printf(io, "\n");
            } else {
                proto_printf(io, " NACK\n");
            }
        }
        pbus_lanes_format(ack, s, sizeof(s));
        OK("ack=%s\n", s);
    } else if (!strcasecmp(argv[1], "w")) {
        uint8_t data[PBUS_MAX_XFER];
        int n = 0;
        for (int i = 5; i < argc && n < PBUS_MAX_XFER; i++) {
            if (!parse_int(argv[i], &v)) {
                ERR("arg", "bad byte");
                return;
            }
            data[n++] = (uint8_t)v;
        }
        pbus_lanes_t ack = pbus_write_same(lanes, (uint8_t)addr, (uint8_t)reg, data, (size_t)n);
        pbus_lanes_format(ack, s, sizeof(s));
        OK("ack=%s\n", s);
    } else {
        ERR("arg", "i2c r|w|freq|recover");
    }
}

static int parse_branch(const char *s)
{
    char c = (char)(s[0] & ~0x20);
    if (s[1] == 0 && c >= 'A' && c < 'A' + NUM_BRANCHES) {
        return c - 'A';
    }
    if (!strcasecmp(s, "all")) {
        return NUM_BRANCHES;
    }
    return -1;
}

/* motor <A|B|C|all> coast | brake | <duty%> [ms] */
static void cmd_motor(proto_io_t *io, int argc, char **argv)
{
    if (argc < 2) {
        for (int i = 0; i < NUM_BRANCHES; i++) {
            float d;
            motor_state_t st = motor_get_state(i, &d);
            proto_printf(io, "%c %s %.0f%%\n", 'A' + i,
                         st == MOTOR_DRIVE ? "drive" : st == MOTOR_BRAKE ? "brake" : "coast", d * 100);
        }
        OK("enabled=%d\n", motor_is_enabled());
        return;
    }
    int br = parse_branch(argv[1]);
    if (br < 0 || argc < 3) {
        ERR("arg", "motor <A|B|C|all> coast|brake|<duty%> [ms]");
        return;
    }
    int first = br == NUM_BRANCHES ? 0 : br;
    int last = br == NUM_BRANCHES ? NUM_BRANCHES - 1 : br;
    if (strcasecmp(argv[2], "coast") && !need_rail(io)) {
        return;
    }
    if (strcasecmp(argv[2], "coast") && strcasecmp(argv[2], "brake") && !sense_running()) {
        for (int m = first; m <= last; m++) {
            if (ctrl_manual_needs_sampling(m)) {
                ERR("guard", "calibrated branch: stroke limits need sampling (stream on) or 'ctrl guard off'");
                return;
            }
        }
    }
    esp_err_t err = ESP_OK;
    long duty, ms = 200;
    for (int m = first; m <= last && err == ESP_OK; m++) {
        ctrl_release_branch(m);
        if (!strcasecmp(argv[2], "coast")) {
            err = motor_coast(m);
        } else if (!strcasecmp(argv[2], "brake")) {
            err = motor_brake(m);
        } else if (parse_int(argv[2], &duty) && duty >= -100 && duty <= 100) {
            if (argc >= 4 && (!parse_int(argv[3], &ms) || ms < 1 || ms > 60000)) {
                ERR("arg", "ms 1..60000");
                return;
            }
            err = motor_jog(m, duty / 100.0f, (uint32_t)ms);
        } else {
            ERR("arg", "duty -100..100");
            return;
        }
    }
    if (err != ESP_OK) {
        ERR("motor", esp_err_to_name(err));
    } else {
        OK("\n");
    }
}

static void cmd_bat(proto_io_t *io, int argc, char **argv)
{
    if (argc >= 2 && !strcasecmp(argv[1], "cal")) {
        long ref = 0;
        int meas = 0;
        if (argc >= 3 && !strcasecmp(argv[2], "reset")) {
            battery_cal_reset();
        } else if (argc < 3 || !parse_int(argv[2], &ref) || ref < 3000 || ref > 4400) {
            ERR("arg", "bat cal <dmm_mv 3000..4400> | bat cal reset");
            return;
        } else if (battery_read_mv(&meas, NULL) != ESP_OK ||
                   battery_calibrate(meas, (int)ref, false) != ESP_OK) {
            ERR("cal", "rejected (error > 10 %)");
            return;
        }
        OK("gain_ppm=%ld\n", (long)battery_gain_ppm());
        return;
    }
    int mv = 0, raw = 0;
    esp_err_t err = battery_read_mv(&mv, &raw);
    if (err != ESP_OK) {
        ERR("adc", esp_err_to_name(err));
        return;
    }
    OK("vbat_mv=%d raw=%d usb=%d chg_en=%d charging=%d gain_ppm=%ld\n", mv, raw,
       board_usb_present(), board_charge_is_enabled(), board_charging(),
       (long)battery_gain_ppm());
}

static void cmd_chg(proto_io_t *io, int argc, char **argv)
{
    if (argc >= 2 && !strcasecmp(argv[1], "on")) {
        board_charge_enable(true);
    } else if (argc >= 2 && !strcasecmp(argv[1], "off")) {
        board_charge_enable(false);
    } else if (argc >= 2) {
        ERR("arg", "chg on|off");
        return;
    }
    OK("chg_en=%d\n", board_charge_is_enabled());
}

/* led auto | led <g|r> <off|on|blink|flash|breath> [brightness%] */
static void cmd_led(proto_io_t *io, int argc, char **argv)
{
    if (argc >= 2 && !strcasecmp(argv[1], "auto")) {
        sys_led_auto(true);
        OK("led=auto\n");
        return;
    }
    int p = argc >= 3 ? leds_pattern_parse(argv[2]) : -1;
    char c = argc >= 2 ? (char)(argv[1][0] | 0x20) : 0;
    long br = 50;
    if ((c != 'g' && c != 'r') || p < 0 || (argc >= 4 && !parse_int(argv[3], &br))) {
        ERR("arg", "led auto | led <g|r> <off|on|blink|flash|breath> [0..100]");
        return;
    }
    sys_led_auto(false);
    leds_set(c == 'g' ? LED_G : LED_R, (led_pattern_t)p, (uint8_t)br);
    OK("led=manual\n");
}

static void cmd_gpio(proto_io_t *io, int argc, char **argv)
{
    long n;
    if (argc >= 3 && !strcasecmp(argv[1], "cfg")) {
        /* Pad configuration (pull-up/down, IE/OE, OD, hold), printed by IDF on
         * stdout, i.e. on the USB console only. */
        uint64_t mask = 0;
        for (int i = 2; i < argc; i++) {
            if (!parse_int(argv[i], &n) || !GPIO_IS_VALID_GPIO(n)) {
                ERR("arg", "gpio cfg <n> [n..]");
                return;
            }
            mask |= 1ULL << n;
        }
        gpio_dump_io_configuration(stdout, mask);
        fflush(stdout);
        OK("\n");
        return;
    }
    if (argc < 2 || !parse_int(argv[1], &n) || !GPIO_IS_VALID_GPIO(n)) {
        ERR("arg", "gpio <n> | gpio cfg <n> [n..]");
        return;
    }
    OK("gpio%ld=%d\n", n, gpio_get_level((gpio_num_t)n));
}

static void cmd_echo(proto_io_t *io, int argc, char **argv)
{
    if (argc >= 2) {
        io->echo = !strcasecmp(argv[1], "on");
    }
    OK("echo=%d\n", io->echo);
}

static void cmd_sleep(proto_io_t *io, int argc, char **argv)
{
    OK("sleeping\n");
    sys_request_sleep();
}

/* power | power timeout <s> */
static void cmd_power(proto_io_t *io, int argc, char **argv)
{
    long s;
    if (argc >= 3 && !strcasecmp(argv[1], "timeout") && parse_int(argv[2], &s) && s >= 0) {
        sys_set_timeout((uint32_t)s);
    } else if (argc >= 2) {
        ERR("arg", "power [timeout <s>]  (0 = never sleep)");
        return;
    }
    OK("usb=%d host=%d streaming=%d vbat_mv=%d timeout_s=%lu sleep_in_s=%d\n", board_usb_present(),
       sys_host_connected(), stream_active(), sys_vbat_mv(), (unsigned long)sys_get_timeout(), sys_seconds_to_sleep());
}

/* wifi | wifi scan | wifi list | wifi set "<ssid>" "<password>" | wifi forget "<ssid>" | wifi clear
 * Names in replies are percent-encoded (proto_pct). */
static void cmd_wifi(proto_io_t *io, int argc, char **argv)
{
    char b[480], name[97];
    const char *sub = argc >= 2 ? argv[1] : "";
    if (!strcasecmp(sub, "scan")) {
        link_wifi_net_t *nets = calloc(WIFI_SCAN_MAX, sizeof(*nets));
        int n = 0;
        esp_err_t e = nets ? link_wifi_scan(nets, WIFI_SCAN_MAX, &n) : ESP_ERR_NO_MEM;
        for (int i = 0; i < n; i++) {
            proto_printf(io, "net ssid=%s rssi=%d ch=%u auth=%s saved=%d\n", proto_pct(name, sizeof(name), nets[i].ssid),
                         nets[i].rssi, nets[i].channel, nets[i].auth, nets[i].saved);
        }
        free(nets);
        if (e != ESP_OK) {
            ERR("wifi", esp_err_to_name(e));
        } else {
            OK("n=%d\n", n);
        }
        return;
    }
    if (!strcasecmp(sub, "list")) {
        char saved[LINK_WIFI_MAX_NETS][33];
        int n = link_wifi_saved(saved);
        for (int i = 0; i < n; i++) {
            proto_printf(io, "saved ssid=%s\n", proto_pct(name, sizeof(name), saved[i]));
        }
        OK("n=%d max=%d\n", n, LINK_WIFI_MAX_NETS);
        return;
    }
    if (!strcasecmp(sub, "set") && (argc == 3 || argc == 4)) {
        esp_err_t e = link_wifi_set(argv[2], argc == 4 ? argv[3] : "");
        if (e != ESP_OK) {
            ERR("wifi", e == ESP_ERR_INVALID_ARG ? "name: 1..32 bytes, password: none or 8..64" :
                        e == ESP_ERR_NO_MEM ? "all slots used, forget a network first" : esp_err_to_name(e));
            return;
        }
    } else if (!strcasecmp(sub, "forget") && argc == 3) {
        esp_err_t e = link_wifi_forget(argv[2]);
        if (e != ESP_OK) {
            ERR("wifi", e == ESP_ERR_NOT_FOUND ? "not a saved network" : esp_err_to_name(e));
            return;
        }
    } else if (!strcasecmp(sub, "clear")) {
        esp_err_t e = link_wifi_forget(NULL);
        if (e != ESP_OK) {
            ERR("wifi", esp_err_to_name(e));
            return;
        }
    } else if (argc >= 2) {
        ERR("arg", "wifi [scan | list | set \"<ssid>\" \"<password>\" | forget \"<ssid>\" | clear]");
        return;
    }
    /* longer than the proto_printf buffer */
    size_t k = strlcpy(b, "OK ", sizeof(b));
    link_wifi_status(b + k, sizeof(b) - k - 1);
    strlcat(b, "\n", sizeof(b));
    io->write(io, b, strlen(b));
}

static void cmd_reboot(proto_io_t *io, int argc, char **argv)
{
    OK("rebooting\n");
    sys_rail_off();
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_restart();
}

/* stream on [divider] | off */
static void cmd_stream(proto_io_t *io, int argc, char **argv)
{
    if (argc >= 2 && !strcasecmp(argv[1], "off")) {
        stream_stop();
        ctrl_stop_all();            /* no sampling = no control loop: nothing may keep driving */
        sense_stop();
        OK("stream=0\n");
        return;
    }
    if (argc >= 2 && !strcasecmp(argv[1], "on")) {
        long div = 1;
        if (argc >= 3 && (!parse_int(argv[2], &div) || div < 1 || div > 200)) {
            ERR("arg", "divider 1..200");
            return;
        }
        if (!board_rail_is_on()) {
            sys_rail_on();
        }
        esp_err_t err = stream_start(io, (int)div);
        if (err != ESP_OK) {
            ERR("stream", esp_err_to_name(err));
            return;
        }
        OK("stream=1 rate_hz=%d div=%ld\n", SENSE_SLOT_HZ, div);
        return;
    }
    OK("stream=%d\n", stream_active());
}

static bool get_sample(proto_io_t *io, sense_sample_t *s)
{
    if (!need_rail(io)) {
        return false;
    }
    esp_err_t err = sense_get(s);
    if (err != ESP_OK) {
        ERR("sense", esp_err_to_name(err));
        return false;
    }
    return true;
}

/* press | press zero [common|show|clear] */
static void cmd_press(proto_io_t *io, int argc, char **argv)
{
    static sense_sample_t s;
    if (argc >= 2 && !strcasecmp(argv[1], "zero")) {
        float z[PBUS_NUM_LANES];
        char rep[64];
        esp_err_t e;
        if (argc >= 3 && !strcasecmp(argv[2], "show")) {
            bool ok = sense_zero_get(z);
            for (int l = 0; l < PBUS_NUM_LANES; l++) {
                proto_printf(io, "%s %9.3f hPa\n", pbus_lane_name(l), z[l]);
            }
            OK("zero=%d\n", ok);
            return;
        }
        if (argc >= 3 && !strcasecmp(argv[2], "clear")) {
            e = sense_zero_clear();
            if (e != ESP_OK) {
                ERR("nvs", esp_err_to_name(e));
            } else {
                OK("zero=0\n");
            }
            return;
        }
        if (argc >= 3 && strcasecmp(argv[2], "common")) {
            ERR("arg", "press zero [common|show|clear]");
            return;
        }
        if (!need_rail(io)) {
            return;
        }
        for (int b = 0; b < NUM_BRANCHES; b++) {
            ctrl_status_t st;
            ctrl_get_status(b, &st);
            if (st.mode != CTRL_IDLE) {
                ERR("zero", "a branch is being controlled (use: ctrl park)");
                return;
            }
        }
        e = sense_zero_capture(1.0f, argc >= 3, rep, sizeof(rep));
        if (e != ESP_OK) {
            ERR("zero", rep[0] ? rep : esp_err_to_name(e));
            return;
        }
        ctrl_zero();                /* nothing touches: also the moment for the control's baseline */
        sense_zero_get(z);
        for (int l = 0; l < PBUS_NUM_LANES; l++) {
            proto_printf(io, "%s %9.3f hPa\n", pbus_lane_name(l), z[l]);
        }
        OK("zero=1 %s\n", rep);
        return;
    }
    if (!get_sample(io, &s)) {
        return;
    }
    float k = lps28_lsb_per_hpa();
    for (int l = 0; l < PBUS_NUM_LANES; l++) {
        if (s.p_nack & (1u << l)) {
            proto_printf(io, "%s NACK\n", pbus_lane_name(l));
        } else {
            proto_printf(io, "%s %9.3f hPa %6.2f C%s\n", pbus_lane_name(l), s.p[l] / k, s.pt[l] / 100.0f,
                         (s.p_stale & (1u << l)) ? " stale" : "");
        }
    }
    float z[PBUS_NUM_LANES];
    OK("nack=0x%03x stale=0x%03x zero=%d\n", s.p_nack, s.p_stale, sense_zero_get(z));
}

static void cmd_mag(proto_io_t *io, int argc, char **argv)
{
    static sense_sample_t s;
    if (!get_sample(io, &s)) {
        return;
    }
    const float k = TMAG_FULL_SCALE_MT / 32768.0f;
    for (int l = 0; l < PBUS_NUM_LANES; l++) {
        if (!(SENSE_TMAG_LANES & (1u << l))) {
            continue;
        }
        const char *role = (SENSE_SHAFT_LANES & (1u << l)) ? "shaft" : "plat ";
        if (s.m_nack & (1u << l)) {
            proto_printf(io, "%s %s NACK\n", pbus_lane_name(l), role);
            continue;
        }
        float x = s.mag[l][0] * k, y = s.mag[l][1] * k, z = s.mag[l][2] * k;
        proto_printf(io, "%s %s x=%7.2f y=%7.2f z=%7.2f |B|=%7.2f mT ang=%6.2f deg\n", pbus_lane_name(l), role,
                     x, y, z, sqrtf(x * x + y * y + z * z), s.ang[l] / (float)TMAG_ANGLE_LSB_DEG);
    }
    OK("nack=0x%03x\n", s.m_nack);
}

static void cmd_imu(proto_io_t *io, int argc, char **argv)
{
    int16_t r[6];
    esp_err_t err = imu_read_raw(r);
    if (err != ESP_OK) {
        ERR("imu", esp_err_to_name(err));
        return;
    }
    float a = IMU_ACC_MG_PER_LSB / 1000.0f, g = IMU_GYR_MDPS_PER_LSB / 1000.0f;
    OK("ax=%.3f ay=%.3f az=%.3f g gx=%.1f gy=%.1f gz=%.1f dps\n", r[0] * a, r[1] * a, r[2] * a,
       r[3] * g, r[4] * g, r[5] * g);
}

/* sense | sense stats [reset] | sense press <1260|4060> <avg> | sense plane <shaft|plat> <off|xy|yz|xz>
 * sense magavg <0..5> | sense apply */
static void cmd_sense(proto_io_t *io, int argc, char **argv)
{
    char b[200];
    long v, w;
    if (argc >= 2 && !strcasecmp(argv[1], "stats")) {
        sense_stats_t st;
        sense_get_stats(&st, argc >= 3 && !strcasecmp(argv[2], "reset"));
        OK("frames=%lu slots=%lu missed_slots=%lu max_slot_us=%lu max_jitter_us=%lu q_drops=%lu slot_us=%d\n",
           (unsigned long)st.frames, (unsigned long)st.slots, (unsigned long)st.missed_slots,
           (unsigned long)st.max_slot_us, (unsigned long)st.max_jitter_us, (unsigned long)st.q_drops,
           SENSE_SLOT_US);
        return;
    }
    if (argc >= 4 && !strcasecmp(argv[1], "press") && parse_int(argv[2], &v) && parse_int(argv[3], &w)) {
        sense_set_press((int)v, (int)w);
    } else if (argc >= 4 && !strcasecmp(argv[1], "plane")) {
        tmag_plane_t p = !strcasecmp(argv[3], "xy") ? TMAG_ANGLE_XY : !strcasecmp(argv[3], "yz") ? TMAG_ANGLE_YZ
                       : !strcasecmp(argv[3], "xz") ? TMAG_ANGLE_XZ : TMAG_ANGLE_OFF;
        sense_set_plane(!strncasecmp(argv[2], "plat", 4), p);
    } else if (argc >= 3 && !strcasecmp(argv[1], "magavg") && parse_int(argv[2], &v)) {
        sense_set_mag_avg((uint8_t)v);
    } else if (argc >= 2 && strcasecmp(argv[1], "apply")) {
        ERR("arg", "sense [stats [reset] | press <fs> <avg> | plane <shaft|plat> <off|xy|yz|xz> | magavg <0..5> | apply]");
        return;
    }
    if (argc >= 2 && board_rail_is_on()) {
        bool was = sense_running();
        ctrl_stop_all();            /* the control loop pauses with the sampling */
        sense_stop();
        esp_err_t err = sense_configure(b, sizeof(b));
        if (was) {
            sense_start();
        }
        if (err != ESP_OK) {
            ERR("cfg", b);
            return;
        }
    }
    sense_describe(b, sizeof(b));
    OK("%s\n", b);
}


static const char *fault_str(uint8_t f, char *buf, size_t n)
{
    static const char *names[] = {"slack", "breakaway", "stall", "overpress", "nocal", "sensor", "range", "wdt"};
    int w = 0;
    buf[0] = 0;
    for (int i = 0; i < 8; i++) {
        if (f & (1u << i)) {
            w += snprintf(buf + w, n - w, "%s%s", w ? "," : "", names[i]);
        }
    }
    if (!w) {
        snprintf(buf, n, "-");
    }
    return buf;
}

static void print_ctrl(proto_io_t *io, int b)
{
    ctrl_status_t st;
    char f[80];
    ctrl_get_status(b, &st);
    proto_printf(io, "%c mode=%s fault=%s cal=%d%d%d xs=%s%.3f xp=%s%.3f target=%.3f travel=%.2f "
                     "p_dc=%.2f p_target=%.1f p0=%.2f force=%s%.2f f_target=%.2f duty=%.0f probe=%s probe_deg=%.1f\n",
                 'A' + b, ctrl_mode_name(st.mode), fault_str(st.fault, f, sizeof(f)), st.cal_shaft, st.cal_plat,
                 st.cal_force, st.have_xs ? "" : "~", st.x_shaft, st.have_xp ? "" : "~", st.x_plat, st.x_target,
                 st.travel_mm, st.p_dc, st.p_target, st.p0_ok ? st.p0 : 0.0f, st.have_f ? "" : "~", st.f_est,
                 st.f_target, st.duty * 100, ctrl_probe_end_name(st.probe_end), st.probe_deg);
}

static const char *ctrl_err(esp_err_t e)
{
    switch (e) {
    case ESP_ERR_INVALID_STATE: return "branch not calibrated (shaft + platform)";
    case ESP_ERR_NOT_ALLOWED:   return "breakaway latched: ctrl <b> clear first";
    case ESP_ERR_NOT_FINISHED:  return "pressure baseline not captured yet (stream running?)";
    case ESP_ERR_NOT_SUPPORTED: return "no force calibration (or force estimate unavailable)";
    case ESP_ERR_NOT_FOUND:     return "cord and arm already agree: nothing to rewind";
    default:                    return esp_err_to_name(e);
    }
}

/* ctrl | ctrl <b|all> idle|pos <mm>|press <hPa>|clear | ctrl zero | ctrl guard on|off
 * ctrl <b> rewind | ctrl park | ctrl wave [<stroke mm> [<period s>]]
 * ctrl wdt <ms> | ctrl set <param> <value> | ctrl params */
static void cmd_ctrl(proto_io_t *io, int argc, char **argv)
{
    char b[400];
    ctrl_ping();
    if (argc < 2) {
        for (int i = 0; i < NUM_BRANCHES; i++) {
            print_ctrl(io, i);
        }
        OK("guard=%d wdt_ms=%lu sensing=%d\n", ctrl_guard_enabled(), (unsigned long)ctrl_get_wdt(), sense_running());
        return;
    }
    if (!strcasecmp(argv[1], "park")) {
        if (!need_rail(io)) {
            return;
        }
        sys_park();
        for (int i = 0; i < NUM_BRANCHES; i++) {
            print_ctrl(io, i);
        }
        OK("\n");
        return;
    }
    if (!strcasecmp(argv[1], "wave")) {
        if (!board_rail_is_on() || !sense_running()) {
            ERR("state", "sampling must be running (stream on)");
            return;
        }
        esp_err_t we = ctrl_wave(argc >= 3 ? strtof(argv[2], NULL) : CTRL_WAVE_STROKE_MM,
                                 argc >= 4 ? strtof(argv[3], NULL) : CTRL_WAVE_PERIOD_S);
        if (we != ESP_OK) {
            ERR("ctrl", we == ESP_ERR_INVALID_ARG ? "wave [<stroke mm 0.2..20> [<period s 2..60>]]" :
                        we == ESP_ERR_INVALID_STATE ? "no branch is calibrated (shaft + platform)" : ctrl_err(we));
            return;
        }
        for (int i = 0; i < NUM_BRANCHES; i++) {
            print_ctrl(io, i);
        }
        OK("\n");
        return;
    }
    if (!strcasecmp(argv[1], "zero")) {
        ctrl_zero();
        OK("baseline capture (0.5 s, needs sampling running)\n");
        return;
    }
    if (!strcasecmp(argv[1], "guard") && argc >= 3) {
        ctrl_guard(!strcasecmp(argv[2], "on"));
        OK("guard=%d\n", ctrl_guard_enabled());
        return;
    }
    if (!strcasecmp(argv[1], "wdt") && argc >= 3) {
        long ms;
        if (!parse_int(argv[2], &ms) || ms < 0) {
            ERR("arg", "wdt <ms> (0 = off)");
            return;
        }
        ctrl_set_wdt((uint32_t)ms);
        OK("wdt_ms=%ld\n", ms);
        return;
    }
    if (!strcasecmp(argv[1], "params")) {
        ctrl_params_format(b, sizeof(b));
        OK("%s\n", b);
        return;
    }
    if (!strcasecmp(argv[1], "set") && argc >= 4) {
        esp_err_t e = ctrl_param_set(argv[2], strtof(argv[3], NULL));
        if (e != ESP_OK) {
            ERR("arg", e == ESP_ERR_NOT_FOUND ? "unknown parameter (ctrl params)" : "value out of range");
            return;
        }
        ctrl_params_format(b, sizeof(b));
        OK("%s\n", b);
        return;
    }
    int br = parse_branch(argv[1]);
    if (br < 0 || argc < 3) {
        ERR("arg", "ctrl <A|B|C|all> idle|pos <mm>|press <hPa>|force <N>|clear|probe ..");
        return;
    }
    /* ctrl <b> probe <duty%> <max_ms> <max_deg> <b_thr_mT> [still|move|none] */
    if (!strcasecmp(argv[2], "probe")) {
        long duty, ms;
        if (br >= NUM_BRANCHES || argc < 7 || !parse_int(argv[3], &duty) || duty < -95 || duty > 95 ||
            !parse_int(argv[4], &ms) || ms < 50 || ms > 60000) {
            ERR("arg", "ctrl <A|B|C> probe <duty% -95..95> <max_ms 50..60000> <max_deg> <b_thr_mT> [still|move|none]");
            return;
        }
        probe_until_t u = PROBE_UNTIL_STILL;
        if (argc >= 8) {
            u = !strcasecmp(argv[7], "move") ? PROBE_UNTIL_MOVE : !strcasecmp(argv[7], "none") ? PROBE_UNTIL_NONE
                                                                                            : PROBE_UNTIL_STILL;
        }
        if (!board_rail_is_on()) {
            ERR("rail", "sensor rail is off (use: rail on)");
            return;
        }
        esp_err_t pe = ctrl_probe(br, duty / 100.0f, (uint32_t)ms, strtof(argv[5], NULL), strtof(argv[6], NULL), u);
        if (pe != ESP_OK) {
            ERR("ctrl", pe == ESP_ERR_INVALID_STATE ? "no shaft calibration"
                        : pe == ESP_ERR_NOT_FINISHED ? "sampling must be running (stream on)" : esp_err_to_name(pe));
            return;
        }
        OK("probe=1\n");
        return;
    }
    int first = br == NUM_BRANCHES ? 0 : br, last = br == NUM_BRANCHES ? NUM_BRANCHES - 1 : br;
    esp_err_t e = ESP_OK;
    for (int i = first; i <= last && e == ESP_OK; i++) {
        if (!strcasecmp(argv[2], "idle")) {
            e = ctrl_idle(i);
        } else if (!strcasecmp(argv[2], "clear")) {
            ctrl_clear(i);
        } else if (!strcasecmp(argv[2], "rewind")) {
            if (!board_rail_is_on() || !sense_running()) {
                ERR("state", "sampling must be running (stream on)");
                return;
            }
            e = ctrl_rewind(i);
        } else if ((!strcasecmp(argv[2], "pos") || !strcasecmp(argv[2], "press") ||
                    !strcasecmp(argv[2], "force")) && argc >= 4) {
            if (!board_rail_is_on() || !sense_running()) {
                ERR("state", "sampling must be running (stream on)");
                return;
            }
            float v = strtof(argv[3], NULL);
            e = !strcasecmp(argv[2], "pos") ? ctrl_pos(i, v) : !strcasecmp(argv[2], "press") ? ctrl_press(i, v)
                                                                                         : ctrl_force(i, v);
        } else {
            ERR("arg", "ctrl <b> idle|pos <mm>|press <hPa>|clear");
            return;
        }
    }
    if (e != ESP_OK) {
        ERR("ctrl", ctrl_err(e));
        return;
    }
    for (int i = first; i <= last; i++) {
        print_ctrl(io, i);
    }
    OK("\n");
}

/* cal <b> show | clear | commit
 * cal <b> shaft <xc> <zc> <a> <b> <rot>
 * cal <b> lut <start> <v0> .. <vN>                (0.01 deg)
 * cal <b> plat <sign> <ax> <ay> <az> <cx> <cy> <cz> <top_deg> <travel_mm> <n> [asign]
 *   (asign: direction of the calibrated shaft angle while winding; default = sign)
 * cal <b> tab <start> <mm0> <sig0> <mm1> <sig1> ..
 * cal <b> force <n>   |   cal <b> force off        (n points of pressure DC -> N)
 * cal <b> fp <start> <hPa0> <N0> ..  */
static void cmd_cal(proto_io_t *io, int argc, char **argv)
{
    char b[300];
    int br = argc >= 3 ? parse_branch(argv[1]) : -1;
    if (br < 0 || br >= NUM_BRANCHES) {
        ERR("arg", "cal <A|B|C> show|clear|commit|shaft|lut|plat|tab ...");
        return;
    }
    const char *op = argv[2];
    esp_err_t e = ESP_ERR_INVALID_ARG;
    if (!strcasecmp(op, "show")) {
        ctrl_cal_format(br, b, sizeof(b));
        OK("%s\n", b);
        return;
    } else if (!strcasecmp(op, "clear")) {
        e = ctrl_cal_clear(br);
    } else if (!strcasecmp(op, "commit")) {
        e = ctrl_cal_commit(br, b, sizeof(b));
        if (e != ESP_OK) {
            ERR("cal", b);
        } else {
            OK("%s\n", b);
        }
        return;
    } else if (!strcasecmp(op, "shaft") && argc == 4 && !strcasecmp(argv[3], "show")) {
        /* the stored shaft calibration, in the upload format: "lut <start> <32 values>" lines */
        static int16_t lut[CTRL_SHAFT_LUT_N];
        float ell[5];
        e = ctrl_cal_shaft_get(br, ell, lut);
        if (e != ESP_OK) {
            ERR("cal", e == ESP_ERR_NOT_FOUND ? "no shaft calibration" : esp_err_to_name(e));
            return;
        }
        for (int i = 0; i < CTRL_SHAFT_LUT_N; i += 32) {
            int w = snprintf(b, sizeof(b), "lut %d", i);
            for (int k = i; k < i + 32 && w < (int)sizeof(b); k++) {
                w += snprintf(b + w, sizeof(b) - w, " %d", lut[k]);
            }
            proto_printf(io, "%s\n", b);
        }
        OK("shaft=1 xc=%.6f zc=%.6f a=%.6f b=%.6f rot=%.7f n=%d\n", ell[0], ell[1], ell[2], ell[3], ell[4],
           CTRL_SHAFT_LUT_N);
        return;
    } else if (!strcasecmp(op, "shaft") && argc >= 8) {
        e = ctrl_cal_shaft(br, strtof(argv[3], NULL), strtof(argv[4], NULL), strtof(argv[5], NULL),
                           strtof(argv[6], NULL), strtof(argv[7], NULL));
    } else if (!strcasecmp(op, "lut") && argc >= 5) {
        int16_t v[MAX_ARGS];
        int n = 0;
        for (int i = 4; i < argc; i++) {
            v[n++] = (int16_t)strtol(argv[i], NULL, 10);
        }
        e = ctrl_cal_lut(br, (int)strtol(argv[3], NULL, 10), v, n);
    } else if (!strcasecmp(op, "plat") && argc >= 13) {
        float ax[3], ce[3];
        for (int i = 0; i < 3; i++) {
            ax[i] = strtof(argv[4 + i], NULL);
            ce[i] = strtof(argv[7 + i], NULL);
        }
        int sign = (int)strtol(argv[3], NULL, 10);
        int asign = argc >= 14 ? (int)strtol(argv[13], NULL, 10) : sign;
        e = ctrl_cal_plat(br, sign, asign, ax, ce, strtof(argv[10], NULL), strtof(argv[11], NULL),
                          (int)strtol(argv[12], NULL, 10));
    } else if (!strcasecmp(op, "tab") && argc >= 6 && (argc - 4) % 2 == 0) {
        float mm[MAX_ARGS / 2], sig[MAX_ARGS / 2];
        int n = 0;
        for (int i = 4; i + 1 < argc; i += 2) {
            mm[n] = strtof(argv[i], NULL);
            sig[n++] = strtof(argv[i + 1], NULL);
        }
        e = ctrl_cal_tab(br, (int)strtol(argv[3], NULL, 10), mm, sig, n);
    } else if (!strcasecmp(op, "force") && argc >= 4 && !strcasecmp(argv[3], "off")) {
        e = ctrl_cal_force_off(br);
    } else if (!strcasecmp(op, "force") && argc == 4) {
        e = ctrl_cal_force(br, (int)strtol(argv[3], NULL, 10));
    } else if (!strcasecmp(op, "fp") && argc >= 6 && (argc - 4) % 2 == 0) {
        float x[MAX_ARGS / 2], f[MAX_ARGS / 2];
        int n = 0;
        for (int i = 4; i + 1 < argc; i += 2) {
            x[n] = strtof(argv[i], NULL);
            f[n++] = strtof(argv[i + 1], NULL);
        }
        e = ctrl_cal_ftab(br, (int)strtol(argv[3], NULL, 10), x, f, n);
    }
    if (e != ESP_OK) {
        ERR("cal", esp_err_to_name(e));
    } else {
        OK("\n");
    }
}

static void cmd_ping(proto_io_t *io, int argc, char **argv)
{
    ctrl_ping();
    OK("pong\n");
}

static const cmd_t s_cmds[] = {
    {"help",   cmd_help,   "list commands"},
    {"ver",    cmd_ver,    "firmware version"},
    {"status", cmd_status, "system status"},
    {"rail",   cmd_rail,   "[on|off] sensor/motor rail (VCC_EN)"},
    {"scan",   cmd_scan,   "[lanes] probe every address on the parallel I2C"},
    {"id",     cmd_id,     "check IDs of all 9 LPS28DFW, 6 TMAG5273, IMU"},
    {"i2c",    cmd_i2c,    "r|w <lanes> <addr> <reg> <len|bytes..> | freq [hz] | recover"},
    {"stream", cmd_stream, "on [div] | off  raw sample stream (rail turns on)"},
    {"press",  cmd_press,  "[zero [common|show|clear]] read 9 pressures (hPa, minus the stored zero)"},
    {"mag",    cmd_mag,    "read 6 magnetic sensors (mT, angle)"},
    {"imu",    cmd_imu,    "read accelerometer / gyro"},
    {"sense",  cmd_sense,  "[stats [reset] | press <fs> <avg> | plane <shaft|plat> <off|xy|yz|xz> | magavg <n> | apply]"},
    {"ctrl",   cmd_ctrl,   "[<A|B|C|all> idle|pos <mm>|press <hPa>|force <N>|clear|rewind] | park | wave [<mm> [<s>]] | zero | guard on|off | wdt <ms> | set <p> <v>"},
    {"cal",    cmd_cal,    "<A|B|C> show|clear|shaft show|shaft ..|lut ..|plat ..|tab ..|force ..|fp ..|fs ..|commit (calibration upload)"},
    {"ping",   cmd_ping,   "host keep-alive (control watchdog)"},
    {"motor",  cmd_motor,  "[<A|B|C|all> coast|brake|<duty%> [ms]] (jog auto-brakes)"},
    {"bat",    cmd_bat,    "[cal <dmm_mv>|cal reset] measure battery / calibrate"},
    {"chg",    cmd_chg,    "[on|off] charger enable (TS pin)"},
    {"led",    cmd_led,    "auto | <g|r> <off|on|blink|flash|breath> [0..100]"},
    {"gpio",   cmd_gpio,   "<n> read pin level | cfg <n..> pad config (pulls)"},
    {"echo",   cmd_echo,   "[on|off] console echo"},
    {"power",  cmd_power,  "[timeout <s>] auto-sleep status / timeout"},
    {"name",   cmd_name,   "[<name>] name on the network (<name>.local)"},
    {"wifi",   cmd_wifi,   "[scan|list|set \"<ssid>\" \"<pass>\"|forget \"<ssid>\"|clear] WiFi (TCP port 3333)"},
    {"sleep",  cmd_sleep,  "enter deep sleep (wake: USB / accel)"},
    {"reboot", cmd_reboot, "restart"},
};

static void cmd_help(proto_io_t *io, int argc, char **argv)
{
    for (size_t i = 0; i < sizeof(s_cmds) / sizeof(s_cmds[0]); i++) {
        proto_printf(io, "%-7s %s\n", s_cmds[i].name, s_cmds[i].help);
    }
    OK("\n");
}

void proto_exec(proto_io_t *io, char *line)
{
    char *argv[MAX_ARGS];
    int argc = proto_split(line, argv, MAX_ARGS);
    if (argc < 0) {
        ERR("arg", "missing closing quote");
        return;
    }
    if (argc == 0) {
        return;
    }
    for (size_t i = 0; i < sizeof(s_cmds) / sizeof(s_cmds[0]); i++) {
        if (!strcasecmp(argv[0], s_cmds[i].name)) {
            s_cmds[i].fn(io, argc, argv);
            return;
        }
    }
    ERR("cmd", "unknown command (try: help)");
}
