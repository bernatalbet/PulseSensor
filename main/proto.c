#include "proto.h"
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

#include "driver/gpio.h"
#include "esp_app_desc.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define MAX_ARGS 40

/* Known parts on the parallel bus */
#define LPS28_ADDR0     0x5C    /* SA0 = 0 */
#define LPS28_ADDR1     0x5D    /* SA0 = 1 */
#define LPS28_WHO_AM_I  0x0F
#define LPS28_ID        0xB4
#define TMAG_ADDR       0x35    /* TMAG5273A1/A2 default */
#define TMAG_DEVICE_ID  0x0D    /* + MANUFACTURER_ID_LSB/MSB = 0x49 0x54 ("TI") */

void proto_printf(proto_io_t *io, const char *fmt, ...)
{
    char buf[256];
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
    OK("%s %s idf=%s built=%s %s\n", d->project_name, d->version, d->idf_ver, d->date, d->time);
}

static void cmd_status(proto_io_t *io, int argc, char **argv)
{
    OK("usb=%d accel_wu=%d rail=%d chg_en=%d vbat_mv=%d imu=0x%02X pbus_hz=%lu "
       "wake=%s reset=%s uptime_ms=%lld\n",
       board_usb_present(), board_accel_wu(), board_rail_is_on(), board_charge_is_enabled(),
       sys_vbat_mv(), imu_addr(), (unsigned long)pbus_get_freq(), board_wake_cause_str(),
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

    /* TMAG5273: expected on lanes x1 (shaft) and x2 (platform). */
    const pbus_lanes_t tmag_exp = PBUS_POS1 | PBUS_POS2;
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
        proto_printf(io, "imu lsm6dso@%02X who=%02X %s\n", imu_addr(), who,
                     who == IMU_WHO_AM_I_VAL ? "ok" : "BAD");
        if (who != IMU_WHO_AM_I_VAL) {
            errors++;
        }
    } else {
        proto_printf(io, "imu lsm6dso missing\n");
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
    esp_err_t err = ESP_OK;
    long duty, ms = 200;
    for (int m = first; m <= last && err == ESP_OK; m++) {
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
    int mv = 0, raw = 0;
    esp_err_t err = battery_read_mv(&mv, &raw);
    if (err != ESP_OK) {
        ERR("adc", esp_err_to_name(err));
        return;
    }
    OK("vbat_mv=%d raw=%d usb=%d chg_en=%d\n", mv, raw, board_usb_present(), board_charge_is_enabled());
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
    if (argc < 2 || !parse_int(argv[1], &n) || !GPIO_IS_VALID_GPIO(n)) {
        ERR("arg", "gpio <n>");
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
    sys_deep_sleep();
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
        OK("stream=1 rate_hz=%d div=%ld\n", sense_get_rate(), div);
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

static void cmd_press(proto_io_t *io, int argc, char **argv)
{
    static sense_sample_t s;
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
    OK("nack=0x%03x stale=0x%03x\n", s.p_nack, s.p_stale);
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

/* sense | sense stats [reset] | sense rate <hz> | sense press <1260|4060> <avg> | sense plane <shaft|plat> <off|xy|yz|xz>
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
    if (argc >= 3 && !strcasecmp(argv[1], "rate") && parse_int(argv[2], &v)) {
        if (sense_set_rate((int)v) != ESP_OK) {
            ERR("arg", "rate 25|50|100|200");
            return;
        }
        sense_describe(b, sizeof(b));
        OK("%s\n", b);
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
        ERR("arg", "sense [stats [reset] | rate <25|50|100|200> | press <fs> <avg> | plane <shaft|plat> <off|xy|yz|xz> | magavg <0..5> | apply]");
        return;
    }
    if (argc >= 2 && board_rail_is_on()) {
        bool was = sense_running();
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

static const cmd_t s_cmds[] = {
    {"help",   cmd_help,   "list commands"},
    {"ver",    cmd_ver,    "firmware version"},
    {"status", cmd_status, "system status"},
    {"rail",   cmd_rail,   "[on|off] sensor/motor rail (VCC_EN)"},
    {"scan",   cmd_scan,   "[lanes] probe every address on the parallel I2C"},
    {"id",     cmd_id,     "check IDs of all 9 LPS28DFW, 6 TMAG5273, IMU"},
    {"i2c",    cmd_i2c,    "r|w <lanes> <addr> <reg> <len|bytes..> | freq [hz] | recover"},
    {"stream", cmd_stream, "on [div] | off  raw sample stream (rail turns on)"},
    {"press",  cmd_press,  "read 9 pressures (hPa)"},
    {"mag",    cmd_mag,    "read 6 magnetic sensors (mT, angle)"},
    {"imu",    cmd_imu,    "read accelerometer / gyro"},
    {"sense",  cmd_sense,  "[stats [reset] | rate <hz> | press <fs> <avg> | plane <shaft|plat> <off|xy|yz|xz> | magavg <n> | apply]"},
    {"motor",  cmd_motor,  "[<A|B|C|all> coast|brake|<duty%> [ms]] (jog auto-brakes)"},
    {"bat",    cmd_bat,    "measure battery now"},
    {"chg",    cmd_chg,    "[on|off] charger enable (TS pin)"},
    {"led",    cmd_led,    "auto | <g|r> <off|on|blink|flash|breath> [0..100]"},
    {"gpio",   cmd_gpio,   "<n> read pin level"},
    {"echo",   cmd_echo,   "[on|off] console echo"},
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
    int argc = 0;
    char *save = NULL;
    for (char *t = strtok_r(line, " \t", &save); t && argc < MAX_ARGS; t = strtok_r(NULL, " \t", &save)) {
        argv[argc++] = t;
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
