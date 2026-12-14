#include "sense.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board_power.h"
#include "imu.h"
#include "lps28dfw.h"
#include "tmag5273.h"

#include "driver/gptimer.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "nvs.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "sense";

typedef struct {
    int64_t  t_us;
    int16_t  mag[PBUS_NUM_LANES][3];
    uint16_t ang[PBUS_NUM_LANES];
    uint16_t m_nack;
} sense_mag_t;

static TaskHandle_t s_task;
static gptimer_handle_t s_tmr;
static SemaphoreHandle_t s_op;          /* serializes all sensor transactions */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool s_running;
static volatile bool s_restart;
static QueueHandle_t s_sub;
static sense_slot_cb_t s_slot_cb;
static sense_sample_t s_last;
static bool s_have_last;
static sense_stats_t s_st;

/* settings */
static lps28_fs_t s_fs = LPS28_FS_4060;
static lps28_avg_t s_avg = LPS28_AVG_8;      /* conversion must end within one slot */
static tmag_plane_t s_plane_shaft = TMAG_ANGLE_XZ;
static tmag_plane_t s_plane_plat = TMAG_ANGLE_OFF;   /* height uses raw XYZ + LUT */
static uint8_t s_mavg = 3;              /* 8x */
static uint8_t s_mavg_cfg = 3;          /* the value the sensors were configured with */

/* Pressure zero (NVS): per-sensor reading with the arms parked and nothing touching
 * (silicone pre-tension + ambient at capture time). Subtracted from every frame, in
 * LSB of the active full scale (recomputed when the scale changes). */
static float s_zero_hpa[PBUS_NUM_LANES];
static int32_t s_zero_lsb[PBUS_NUM_LANES];
static bool s_zero_ok;
#define ZERO_NVS_NS     "press"
#define ZERO_NVS_KEY    "zero"

/* ------------------------------------------------------------------ timer */

static bool IRAM_ATTR on_alarm(gptimer_handle_t t, const gptimer_alarm_event_data_t *e, void *ctx)
{
    BaseType_t hp = pdFALSE;
    vTaskNotifyGiveFromISR(s_task, &hp);
    return hp == pdTRUE;
}

/* Created from the sense task so the ISR lives on core 1 too. */
static void timer_create(void)
{
    gptimer_config_t c = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000,
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&c, &s_tmr));
    gptimer_event_callbacks_t cb = {.on_alarm = on_alarm};
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(s_tmr, &cb, NULL));
    gptimer_alarm_config_t a = {
        .alarm_count = SENSE_SLOT_US,
        .reload_count = 0,
        .flags.auto_reload_on_alarm = true,
    };
    ESP_ERROR_CHECK(gptimer_set_alarm_action(s_tmr, &a));
    ESP_ERROR_CHECK(gptimer_enable(s_tmr));
}

/* ------------------------------------------------------------------ frame work */

static void read_pressure(sense_sample_t *s)
{
    pbus_lanes_t rdy = 0;
    pbus_lanes_t ack = lps28_read(PBUS_ALL, s->p, s->pt, &rdy);
    s->p_nack = PBUS_ALL & ~ack;
    s->p_stale = ack & ~rdy;
    memcpy(s->p_abs, s->p, sizeof(s->p_abs));
    if (s_zero_ok) {
        for (int l = 0; l < PBUS_NUM_LANES; l++) {
            if (ack & (1u << l)) {
                s->p[l] -= s_zero_lsb[l];
            }
        }
    }
}

static void zero_apply(void)
{
    const float k = lps28_lsb_per_hpa();
    for (int l = 0; l < PBUS_NUM_LANES; l++) {
        s_zero_lsb[l] = s_zero_ok ? (int32_t)lroundf(s_zero_hpa[l] * k) : 0;
    }
}

static void zero_load(void)
{
    nvs_handle_t h;
    s_zero_ok = false;
    if (nvs_open(ZERO_NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        size_t len = sizeof(s_zero_hpa);
        s_zero_ok = nvs_get_blob(h, ZERO_NVS_KEY, s_zero_hpa, &len) == ESP_OK && len == sizeof(s_zero_hpa);
        nvs_close(h);
    }
    if (!s_zero_ok) {
        memset(s_zero_hpa, 0, sizeof(s_zero_hpa));
    }
    zero_apply();
    ESP_LOGI(TAG, "pressure zero %s", s_zero_ok ? "loaded" : "not set (raw absolute hPa)");
}

static esp_err_t zero_save(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(ZERO_NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    err = s_zero_ok ? nvs_set_blob(h, ZERO_NVS_KEY, s_zero_hpa, sizeof(s_zero_hpa)) : nvs_erase_key(h, ZERO_NVS_KEY);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        err = ESP_OK;
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

/* t_trig: when tmag_trigger() ran, trig_ack: lanes that ACKed it. Waits for the
 * conversion if it is not done yet (only with long averaging). */
static void read_mag(sense_mag_t *m, int64_t t_trig, pbus_lanes_t trig_ack)
{
    uint32_t conv = tmag_conv_us(s_mavg_cfg);
    int64_t wait = t_trig + conv - esp_timer_get_time();
    if (wait > 0) {
        esp_rom_delay_us((uint32_t)wait);
    }
    m->t_us = t_trig + conv / 2;            /* middle of the conversion */
    pbus_lanes_t ack = tmag_read(SENSE_TMAG_LANES, m->mag, m->ang);
    m->m_nack = SENSE_TMAG_LANES & ~(ack & trig_ack);
}

static void publish(sense_sample_t *s)
{
    portENTER_CRITICAL(&s_mux);
    s_last = *s;
    s_have_last = true;
    s_st.frames++;
    portEXIT_CRITICAL(&s_mux);
    if (s_sub && xQueueSend(s_sub, s, 0) != pdTRUE) {
        portENTER_CRITICAL(&s_mux);
        s_st.q_drops++;
        portEXIT_CRITICAL(&s_mux);
    }
}

static void sense_task(void *arg)
{
    (void)arg;
    timer_create();

    static sense_sample_t cur;
    static sense_mag_t mag;
    uint32_t seq = 0;
    int64_t t_first = 0, t_prev_trig = 0;
    uint64_t k = 0;                         /* slots since start */
    bool was_running = false;

    for (;;) {
        uint32_t n = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (!s_running) {
            was_running = false;
            continue;
        }
        int64_t t0 = esp_timer_get_time();
        if (!was_running || s_restart) {    /* first slot after start */
            was_running = true;
            s_restart = false;
            k = 0;
            t_first = t0;
            t_prev_trig = 0;
        } else if (n > 1) {
            portENTER_CRITICAL(&s_mux);
            s_st.missed_slots += n - 1;
            portEXIT_CRITICAL(&s_mux);
            k += n - 1;                     /* stay locked to the timer */
        }

        xSemaphoreTake(s_op, portMAX_DELAY);
        memset(&cur, 0, sizeof(cur));

        /* 0. start the magnetic conversion; it runs while the bus does 1, 2, 3 */
        int64_t t_mtrig = esp_timer_get_time();
        pbus_lanes_t mtrig_ack = tmag_trigger(SENSE_TMAG_LANES);

        /* 1. pressure converted since the previous trigger (fixed duration) */
        read_pressure(&cur);
        cur.t_us = t_prev_trig;             /* sample instant = its trigger */
        if (t_prev_trig == 0) {
            cur.p_stale = PBUS_ALL;         /* first slot: no trigger of ours yet */
        }

        /* 2. trigger: constant offset from the timer edge */
        int64_t tt = esp_timer_get_time();
        lps28_trigger(PBUS_ALL);
        if (t_prev_trig) {
            uint32_t jit = (uint32_t)llabs((tt - t_first) - (int64_t)(k * SENSE_SLOT_US));
            portENTER_CRITICAL(&s_mux);
            if (jit > s_st.max_jitter_us) {
                s_st.max_jitter_us = jit;
            }
            portEXIT_CRITICAL(&s_mux);
        } else {
            t_first = tt - (int64_t)(k * SENSE_SLOT_US);
        }
        t_prev_trig = tt;

        /* 3. IMU (hardware I2C) */
        cur.imu_err = imu_read_raw(cur.imu) != ESP_OK;

        /* 4. magnetic sensors, triggered in step 0 */
        read_mag(&mag, t_mtrig, mtrig_ack);
        memcpy(cur.mag, mag.mag, sizeof(cur.mag));
        memcpy(cur.ang, mag.ang, sizeof(cur.ang));
        cur.m_nack = mag.m_nack;
        cur.m_t_us = mag.t_us;
        xSemaphoreGive(s_op);

        /* 5. control loop (fills the control telemetry of the frame) */
        if (s_slot_cb) {
            s_slot_cb(&cur);
        }
        if (cur.t_us) {
            cur.seq = seq++;
            publish(&cur);
        }

        uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
        portENTER_CRITICAL(&s_mux);
        s_st.slots++;
        if (dt > s_st.max_slot_us) {
            s_st.max_slot_us = dt;
        }
        portEXIT_CRITICAL(&s_mux);
        k++;
    }
}

/* ------------------------------------------------------------------ API */

esp_err_t sense_init(void)
{
    s_op = xSemaphoreCreateMutex();
    zero_load();
    BaseType_t ok = xTaskCreatePinnedToCore(sense_task, "sense", 6144, NULL,
                                            configMAX_PRIORITIES - 2, &s_task, 1);
    return ok == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}

esp_err_t sense_configure(char *report, size_t n)
{
    if (!board_rail_is_on()) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_op, portMAX_DELAY);
    pbus_lanes_t p = lps28_config(PBUS_ALL, s_fs, s_avg);
    zero_apply();                           /* LSB per hPa follows the full scale */
    pbus_lanes_t ms = tmag_config(SENSE_SHAFT_LANES, s_plane_shaft, s_mavg);
    pbus_lanes_t mp = tmag_config(SENSE_PLAT_LANES, s_plane_plat, s_mavg);
    s_mavg_cfg = s_mavg;
    xSemaphoreGive(s_op);

    char a[48], b[48];
    pbus_lanes_format(PBUS_ALL & ~p, a, sizeof(a));
    pbus_lanes_format(SENSE_TMAG_LANES & ~(ms | mp), b, sizeof(b));
    bool ok = p == PBUS_ALL && (ms | mp) == SENSE_TMAG_LANES;
    if (report) {
        snprintf(report, n, "lps28_fail=%s tmag_fail=%s", a, b);
    }
    if (!ok) {
        ESP_LOGW(TAG, "configure: lps28 fail %s, tmag fail %s", a, b);
    }
    return ok ? ESP_OK : ESP_FAIL;
}

esp_err_t sense_start(void)
{
    if (!board_rail_is_on()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!s_running) {
        s_restart = true;       /* the task sleeps while stopped, it can't notice by itself */
        s_running = true;
        gptimer_set_raw_count(s_tmr, 0);
        gptimer_start(s_tmr);
        xTaskNotifyGive(s_task);            /* slot 0 now, then every SENSE_SLOT_US */
    }
    return ESP_OK;
}

void sense_stop(void)
{
    if (s_running) {
        s_running = false;
        gptimer_stop(s_tmr);
    }
    /* Wait for an in-progress slot to finish. */
    xSemaphoreTake(s_op, portMAX_DELAY);
    xSemaphoreGive(s_op);
    s_have_last = false;
}

bool sense_running(void) { return s_running; }

esp_err_t sense_get(sense_sample_t *out)
{
    if (!board_rail_is_on()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_running) {
        bool have;
        portENTER_CRITICAL(&s_mux);
        have = s_have_last;
        if (have) {
            *out = s_last;
        }
        portEXIT_CRITICAL(&s_mux);
        return have ? ESP_OK : ESP_ERR_NOT_FINISHED;
    }
    static sense_mag_t m;
    xSemaphoreTake(s_op, portMAX_DELAY);
    memset(out, 0, sizeof(*out));
    out->t_us = esp_timer_get_time();
    pbus_lanes_t mtrig_ack = tmag_trigger(SENSE_TMAG_LANES);
    lps28_trigger(PBUS_ALL);
    vTaskDelay(pdMS_TO_TICKS(40));          /* longest supported conversion */
    read_pressure(out);
    read_mag(&m, out->t_us, mtrig_ack);
    memcpy(out->mag, m.mag, sizeof(out->mag));
    memcpy(out->ang, m.ang, sizeof(out->ang));
    out->m_nack = m.m_nack;
    out->imu_err = imu_read_raw(out->imu) != ESP_OK;
    xSemaphoreGive(s_op);
    return ESP_OK;
}

void sense_subscribe(QueueHandle_t q) { s_sub = q; }

void sense_set_slot_cb(sense_slot_cb_t cb) { s_slot_cb = cb; }

void sense_get_stats(sense_stats_t *st, bool reset)
{
    portENTER_CRITICAL(&s_mux);
    *st = s_st;
    if (reset) {
        memset(&s_st, 0, sizeof(s_st));
    }
    portEXIT_CRITICAL(&s_mux);
}

void sense_set_press(int fs_hpa, int avg)
{
    s_fs = fs_hpa == 1260 ? LPS28_FS_1260 : LPS28_FS_4060;
    static const int n[] = {4, 8, 16, 32, 64, 128};
    s_avg = LPS28_AVG_4;
    for (int i = 0; i < 6; i++) {
        if (avg == n[i]) {
            s_avg = (lps28_avg_t)i;
        }
    }
    if (avg == 512) {
        s_avg = LPS28_AVG_512;
    }
}

void sense_set_plane(bool platform, tmag_plane_t p)
{
    if (platform) {
        s_plane_plat = p;
    } else {
        s_plane_shaft = p;
    }
}

void sense_set_mag_avg(uint8_t conv_avg) { s_mavg = conv_avg > 5 ? 5 : conv_avg; }

void sense_describe(char *buf, size_t n)
{
    snprintf(buf, n, "rate_hz=%d press_fs=%d press_avg=%d mag_avg=%dx shaft_plane=%s "
                     "plat_plane=%s running=%d",
             SENSE_SLOT_HZ, s_fs == LPS28_FS_4060 ? 4060 : 1260,
             lps28_avg_samples(s_avg), 1 << s_mavg, tmag_plane_name(s_plane_shaft),
             tmag_plane_name(s_plane_plat), s_running);
}

/* ------------------------------------------------------------------ pressure zero */

esp_err_t sense_zero_capture(float seconds, bool common_only, char *rep, size_t n)
{
    const bool running = s_running;
    const float k = lps28_lsb_per_hpa();
    const int frames = running ? (int)(seconds * SENSE_SLOT_HZ) : (int)(seconds * 20);
    double acc[PBUS_NUM_LANES] = {0};
    int cnt = 0;
    uint32_t last_seq = UINT32_MAX;
    static sense_sample_t s;
    for (int i = 0; cnt < frames && i < frames * 4; i++) {
        if (running) {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        esp_err_t err = sense_get(&s);
        if (err == ESP_ERR_NOT_FINISHED) {
            continue;
        }
        if (err != ESP_OK) {
            return err;
        }
        if (running && s.seq == last_seq) {
            continue;
        }
        last_seq = s.seq;
        if (s.p_nack || s.p_stale) {
            continue;
        }
        for (int l = 0; l < PBUS_NUM_LANES; l++) {
            acc[l] += (double)s.p_abs[l] / k;
        }
        cnt++;
    }
    if (cnt < frames / 2 || cnt < 5) {
        snprintf(rep, n, "only %d good frames (sensor NACK?)", cnt);
        return ESP_ERR_INVALID_RESPONSE;
    }
    float z[PBUS_NUM_LANES];
    for (int l = 0; l < PBUS_NUM_LANES; l++) {
        z[l] = (float)(acc[l] / cnt);
    }
    if (common_only) {
        /* Keep the per-sensor differences, follow the ambient: shift all by the mean change. */
        if (!s_zero_ok) {
            snprintf(rep, n, "no stored zero to shift (use: press zero)");
            return ESP_ERR_INVALID_STATE;
        }
        float d = 0;
        for (int l = 0; l < PBUS_NUM_LANES; l++) {
            d += z[l] - s_zero_hpa[l];
        }
        d /= PBUS_NUM_LANES;
        for (int l = 0; l < PBUS_NUM_LANES; l++) {
            z[l] = s_zero_hpa[l] + d;
        }
    }
    portENTER_CRITICAL(&s_mux);
    memcpy(s_zero_hpa, z, sizeof(z));
    s_zero_ok = true;
    portEXIT_CRITICAL(&s_mux);
    zero_apply();
    esp_err_t err = common_only ? ESP_OK : zero_save();     /* common-mode shift: RAM only */
    snprintf(rep, n, "frames=%d saved=%d", cnt, !common_only && err == ESP_OK);
    return err;
}

esp_err_t sense_zero_clear(void)
{
    s_zero_ok = false;
    memset(s_zero_hpa, 0, sizeof(s_zero_hpa));
    zero_apply();
    return zero_save();
}

bool sense_zero_get(float hpa[PBUS_NUM_LANES])
{
    memcpy(hpa, s_zero_hpa, sizeof(s_zero_hpa));
    return s_zero_ok;
}
