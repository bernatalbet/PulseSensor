#include "pbus.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "driver/gpio.h"
#include "soc/gpio_struct.h"
#include "esp_cpu.h"
#include "esp_rom_sys.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#define IN_BANK1(p)  ((p) >= 32 && (p) < 54)
_Static_assert(IN_BANK1(PIN_PBUS_SCL) &&
               IN_BANK1(PIN_SDA_A1) && IN_BANK1(PIN_SDA_A2) && IN_BANK1(PIN_SDA_A3) &&
               IN_BANK1(PIN_SDA_B1) && IN_BANK1(PIN_SDA_B2) && IN_BANK1(PIN_SDA_B3) &&
               IN_BANK1(PIN_SDA_C1) && IN_BANK1(PIN_SDA_C2) && IN_BANK1(PIN_SDA_C3),
               "pbus pins must all be in GPIO bank 1");

#define SCL_BIT     (1u << (PIN_PBUS_SCL - 32))

/* Lane i <-> bank-1 pad bit. The routing permutes the SDA order, so lane masks
 * are translated once per transaction (outside the timed bit loops). */
static const uint8_t s_sda_pin[PBUS_NUM_LANES] = PBUS_SDA_PINS;
static uint32_t s_bit[PBUS_NUM_LANES];
static uint32_t s_all_hw;

static uint32_t hw_mask(pbus_lanes_t l)
{
    uint32_t m = 0;
    for (int i = 0; i < PBUS_NUM_LANES; i++) {
        if (l & (1u << i)) {
            m |= s_bit[i];
        }
    }
    return m;
}

#define SCL_HI()    (GPIO.out1_w1ts.val = SCL_BIT)
#define SCL_LO()    (GPIO.out1_w1tc.val = SCL_BIT)
#define SDA_REL(m)  (GPIO.out1_w1ts.val = (m))   /* open-drain: 1 = released */
#define SDA_LOW(m)  (GPIO.out1_w1tc.val = (m))
#define SDA_IN()    (GPIO.in1.val)

static SemaphoreHandle_t s_lock;
/* Each START/byte/STOP runs with interrupts masked on the calling core, so the
 * SCL waveform inside a byte is perfectly regular (~90 us at 100 kHz). */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
#define CRIT_IN()   portENTER_CRITICAL(&s_mux)
#define CRIT_OUT()  portEXIT_CRITICAL(&s_mux)
static uint32_t s_freq;
static volatile bool s_parked = true; /* true while the sensor rail is off */
static uint32_t s_hp;   /* half period, CPU cycles */
static uint32_t s_q;    /* SDA change point after SCL falls (= quarter bit period) */

static const char *s_names[PBUS_NUM_LANES] = {
    "A1", "A2", "A3", "B1", "B2", "B3", "C1", "C2", "C3"
};

static inline IRAM_ATTR void dly(uint32_t cycles)
{
    uint32_t t0 = esp_cpu_get_cycle_count();
    while ((uint32_t)(esp_cpu_get_cycle_count() - t0) < cycles) {
    }
}

/* Absolute deadlines: every edge is placed at start + n * quarter/half period,
 * so the instruction overhead between edges does not stretch the clock (this
 * matters at 80 MHz, where one half period is only 400 cycles). */
static inline IRAM_ATTR uint32_t cc_now(void) { return esp_cpu_get_cycle_count(); }

static inline IRAM_ATTR void until(uint32_t t)
{
    while ((int32_t)(esp_cpu_get_cycle_count() - t) < 0) {
    }
}

/* ---------------- bit level (SCL low on entry/exit unless noted) ----------- */

/* From idle (SCL high, SDA released). */
static IRAM_ATTR void p_start(uint32_t m)
{
    CRIT_IN();
    uint32_t t = cc_now();
    SDA_REL(m);
    SCL_HI();
    until(t += s_hp);
    SDA_LOW(m);
    until(t += s_hp);
    SCL_LO();
    CRIT_OUT();
}

static IRAM_ATTR void p_rstart(uint32_t m)
{
    CRIT_IN();
    uint32_t t = cc_now();
    until(t += s_q);
    SDA_REL(m);
    until(t += s_hp - s_q);
    SCL_HI();
    until(t += s_hp);
    SDA_LOW(m);
    until(t += s_hp);
    SCL_LO();
    CRIT_OUT();
}

static IRAM_ATTR void p_stop(uint32_t m)
{
    CRIT_IN();
    uint32_t t = cc_now();
    until(t += s_q);
    SDA_LOW(m);
    until(t += s_hp - s_q);
    SCL_HI();
    until(t += s_hp);
    SDA_REL(m);
    until(t += s_hp * 2);   /* bus free time */
    CRIT_OUT();
}

/* ones[k]: hw mask of lanes whose bit (7-k) is 1. Returns hw mask of lanes that ACKed. */
static IRAM_ATTR uint32_t p_tx(uint32_t m, const uint32_t ones[8])
{
    CRIT_IN();
    uint32_t t = cc_now();
    for (int k = 0; k < 8; k++) {
        until(t += s_q);
        SDA_REL(ones[k]);
        SDA_LOW(m & ~ones[k]);
        until(t += s_hp - s_q);
        SCL_HI();
        until(t += s_hp);
        SCL_LO();
    }
    until(t += s_q);
    SDA_REL(m);
    until(t += s_hp - s_q);
    SCL_HI();
    until(t += s_hp);
    uint32_t in = SDA_IN();
    SCL_LO();
    CRIT_OUT();
    return m & ~in;
}

static IRAM_ATTR void p_rx(uint32_t m, bool ack, uint32_t samples[8])
{
    CRIT_IN();
    uint32_t t = cc_now();
    until(t += s_q);
    SDA_REL(m);
    until(t += s_hp - s_q);
    for (int k = 0; k < 8; k++) {
        SCL_HI();
        until(t += s_hp);
        samples[k] = SDA_IN();
        SCL_LO();
        until(t += s_hp);
    }
    if (ack) {
        SDA_LOW(m);
    }
    until(t += s_hp);
    SCL_HI();
    until(t += s_hp);
    SCL_LO();
    CRIT_OUT();
}

/* ---------------- byte helpers -------------------------------------------- */

static void ones_same(uint32_t m, uint8_t byte, uint32_t ones[8])
{
    for (int k = 0; k < 8; k++) {
        ones[k] = (byte & (0x80 >> k)) ? m : 0;
    }
}

static void ones_lanes(pbus_lanes_t lanes, const pbus_buf_t *d, size_t idx, uint32_t ones[8])
{
    memset(ones, 0, 8 * sizeof(uint32_t));
    for (int l = 0; l < PBUS_NUM_LANES; l++) {
        if (!(lanes & (1u << l))) {
            continue;
        }
        uint8_t byte = d->b[l][idx];
        for (int k = 0; k < 8; k++) {
            if (byte & (0x80 >> k)) {
                ones[k] |= s_bit[l];
            }
        }
    }
}

static void decode(pbus_lanes_t lanes, const uint32_t samples[8], pbus_buf_t *out, size_t idx)
{
    for (int l = 0; l < PBUS_NUM_LANES; l++) {
        if (!(lanes & (1u << l))) {
            continue;
        }
        uint32_t bit = s_bit[l];
        uint8_t v = 0;
        for (int k = 0; k < 8; k++) {
            v = (uint8_t)((v << 1) | ((samples[k] & bit) ? 1 : 0));
        }
        out->b[l][idx] = v;
    }
}

static pbus_lanes_t to_lanes(uint32_t hw)
{
    pbus_lanes_t l = 0;
    for (int i = 0; i < PBUS_NUM_LANES; i++) {
        if (hw & s_bit[i]) {
            l |= (pbus_lanes_t)(1u << i);
        }
    }
    return l;
}

/* ---------------- public ---------------------------------------------------- */

void pbus_set_freq(uint32_t freq_hz)
{
    if (freq_hz < 10000) {
        freq_hz = 10000;
    }
    if (freq_hz > 1000000) {
        freq_hz = 1000000;
    }
    uint32_t cpu_hz = esp_rom_get_cpu_ticks_per_us() * 1000000u;
    s_freq = freq_hz;
    s_hp = cpu_hz / (2 * freq_hz);
    s_q = s_hp / 2;     /* SDA changes in the middle of SCL low (4 equal quarter slots per bit) */
}

uint32_t pbus_get_freq(void) { return s_freq; }

bool pbus_is_parked(void) { return s_parked; }

esp_err_t pbus_init(uint32_t freq_hz)
{
    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) {
        return ESP_ERR_NO_MEM;
    }
    pbus_set_freq(freq_hz);

    /* SCL push-pull, start low (rail is off). */
    gpio_set_level(PIN_PBUS_SCL, 0);
    gpio_config_t c = {
        .pin_bit_mask = 1ULL << PIN_PBUS_SCL,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&c));
    gpio_set_level(PIN_PBUS_SCL, 0);
    gpio_hold_dis(PIN_PBUS_SCL);

    /* SDA lanes: hardware open-drain, input enabled, external 4k7 pull-ups. */
    uint64_t sda_mask = 0;
    s_all_hw = 0;
    for (int l = 0; l < PBUS_NUM_LANES; l++) {
        s_bit[l] = 1u << (s_sda_pin[l] - 32);
        s_all_hw |= s_bit[l];
        sda_mask |= 1ULL << s_sda_pin[l];
    }
    c.pin_bit_mask = sda_mask;
    c.mode = GPIO_MODE_INPUT_OUTPUT_OD;
    ESP_ERROR_CHECK(gpio_config(&c));
    SDA_REL(s_all_hw);
    return ESP_OK;
}

void pbus_park(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    SDA_REL(s_all_hw);
    SCL_LO();
    s_parked = true;
    xSemaphoreGive(s_lock);
}

void pbus_idle(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    SDA_REL(s_all_hw);
    dly(s_hp);
    SCL_HI();
    s_parked = false;
    xSemaphoreGive(s_lock);
}

void pbus_recover(void)
{
    uint32_t m = s_all_hw;
    if (s_parked) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    SDA_REL(m);
    for (int i = 0; i < 9; i++) {
        SCL_LO();
        dly(s_hp);
        SCL_HI();
        dly(s_hp);
    }
    SCL_LO();
    p_stop(m);
    xSemaphoreGive(s_lock);
}

pbus_lanes_t pbus_probe(pbus_lanes_t lanes, uint8_t addr7)
{
    uint32_t m = hw_mask(lanes & PBUS_ALL), ones[8];
    if (s_parked) {
        return 0;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    p_start(m);
    ones_same(m, (uint8_t)(addr7 << 1), ones);
    uint32_t ack = p_tx(m, ones);
    p_stop(m);
    xSemaphoreGive(s_lock);
    return to_lanes(ack);
}

static pbus_lanes_t write_common(pbus_lanes_t lanes, uint8_t addr7, uint8_t reg,
                                 const pbus_buf_t *d, const uint8_t *same, size_t len)
{
    if (len > PBUS_MAX_XFER || s_parked) {
        return 0;
    }
    lanes &= PBUS_ALL;
    uint32_t m = hw_mask(lanes), ones[8];
    xSemaphoreTake(s_lock, portMAX_DELAY);
    p_start(m);
    ones_same(m, (uint8_t)(addr7 << 1), ones);
    uint32_t ack = p_tx(m, ones);
    ones_same(m, reg, ones);
    ack &= p_tx(m, ones);
    for (size_t i = 0; i < len; i++) {
        if (d) {
            ones_lanes(lanes, d, i, ones);
        } else {
            ones_same(m, same[i], ones);
        }
        ack &= p_tx(m, ones);
    }
    p_stop(m);
    xSemaphoreGive(s_lock);
    return to_lanes(ack);
}

pbus_lanes_t pbus_write(pbus_lanes_t lanes, uint8_t addr7, uint8_t reg,
                        const pbus_buf_t *data, size_t len)
{
    return write_common(lanes, addr7, reg, data, NULL, len);
}

pbus_lanes_t pbus_write_same(pbus_lanes_t lanes, uint8_t addr7, uint8_t reg,
                             const uint8_t *data, size_t len)
{
    return write_common(lanes, addr7, reg, NULL, data, len);
}

pbus_lanes_t pbus_read(pbus_lanes_t lanes, uint8_t addr7, uint8_t reg,
                       pbus_buf_t *out, size_t len)
{
    if (len == 0 || len > PBUS_MAX_XFER || s_parked) {
        return 0;
    }
    lanes &= PBUS_ALL;
    uint32_t m = hw_mask(lanes), ones[8], samples[PBUS_MAX_XFER][8];
    xSemaphoreTake(s_lock, portMAX_DELAY);
    p_start(m);
    ones_same(m, (uint8_t)(addr7 << 1), ones);
    uint32_t ack = p_tx(m, ones);
    ones_same(m, reg, ones);
    ack &= p_tx(m, ones);
    p_rstart(m);
    ones_same(m, (uint8_t)((addr7 << 1) | 1), ones);
    ack &= p_tx(m, ones);
    for (size_t i = 0; i < len; i++) {
        p_rx(m, i + 1 < len, samples[i]);
    }
    p_stop(m);
    xSemaphoreGive(s_lock);

    for (size_t i = 0; i < len; i++) {
        decode(lanes, samples[i], out, i);
    }
    return to_lanes(ack);
}

/* ---------------- helpers ---------------------------------------------------- */

const char *pbus_lane_name(int lane)
{
    return (lane >= 0 && lane < PBUS_NUM_LANES) ? s_names[lane] : "??";
}

int pbus_lanes_format(pbus_lanes_t l, char *buf, size_t n)
{
    int w = 0;
    buf[0] = 0;
    for (int i = 0; i < PBUS_NUM_LANES && (size_t)w < n; i++) {
        if (l & (1u << i)) {
            w += snprintf(buf + w, n - w, "%s%s", w ? "," : "", s_names[i]);
        }
    }
    if (w == 0) {
        w = snprintf(buf, n, "-");
    }
    return w;
}

bool pbus_lanes_parse(const char *s, pbus_lanes_t *out)
{
    if (!s || !*s) {
        return false;
    }
    if (strcasecmp(s, "all") == 0) {
        *out = PBUS_ALL;
        return true;
    }
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        unsigned long v = strtoul(s, NULL, 16);
        *out = (pbus_lanes_t)(v & PBUS_ALL);
        return *out != 0;
    }
    pbus_lanes_t acc = 0;
    char tmp[48];
    strncpy(tmp, s, sizeof(tmp) - 1);
    tmp[sizeof(tmp) - 1] = 0;
    char *save = NULL;
    for (char *t = strtok_r(tmp, ",", &save); t; t = strtok_r(NULL, ",", &save)) {
        char b = (char)(t[0] & ~0x20); /* upper case */
        if (b < 'A' || b > 'C') {
            return false;
        }
        int br = b - 'A';
        if (t[1] == 0) {
            acc |= PBUS_LANE(br, 0) | PBUS_LANE(br, 1) | PBUS_LANE(br, 2);
        } else if (t[1] >= '1' && t[1] <= '3' && t[2] == 0) {
            acc |= PBUS_LANE(br, t[1] - '1');
        } else {
            return false;
        }
    }
    *out = acc;
    return acc != 0;
}
