#include "sense.h"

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
#include "esp_timer.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "sense";

static TaskHandle_t s_task;
static gptimer_handle_t s_tmr;
static SemaphoreHandle_t s_op;          /* serializes all sensor transactions */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool s_running;
static QueueHandle_t s_sub;
static sense_mag_cb_t s_mag_cb;
static sense_sample_t s_last;
static bool s_have_last;
static sense_stats_t s_st;

/* settings */
static int s_nslots = 4;                /* 50 Hz */
static lps28_fs_t s_fs = LPS28_FS_4060;
static lps28_avg_t s_avg = LPS28_AVG_16;
static tmag_plane_t s_plane_shaft = TMAG_ANGLE_XZ;
static tmag_plane_t s_plane_plat = TMAG_ANGLE_OFF;   /* height uses raw XYZ + LUT */
static uint8_t s_mavg = 3;              /* 8x */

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
}

static void read_mag(sense_mag_t *m)
{
    m->t_us = esp_timer_get_time();
    pbus_lanes_t ack = tmag_read(SENSE_TMAG_LANES, m->mag, m->ang);
    m->m_nack = SENSE_TMAG_LANES & ~ack;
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

    static sense_sample_t cur, prev_p;      /* prev_p: pipelined pressure for N = 1 */
    static sense_mag_t mag;
    uint32_t seq = 0;
    int slot = 0;
    int64_t t_first = 0;
    uint64_t k = 0;                         /* slots since start */
    bool was_running = false;

    for (;;) {
        uint32_t n = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (!s_running) {
            was_running = false;
            continue;
        }
        int64_t t0 = esp_timer_get_time();
        if (!was_running) {                 /* first slot after start */
            was_running = true;
            slot = 0;
            k = 0;
            t_first = t0;
        } else if (n > 1) {
            portENTER_CRITICAL(&s_mux);
            s_st.missed_slots += n - 1;
            portEXIT_CRITICAL(&s_mux);
            k += n - 1;                     /* keep slot numbering locked to the timer */
            slot = (int)((slot + n - 1) % (uint32_t)s_nslots);
        }

        xSemaphoreTake(s_op, portMAX_DELAY);
        const int N = s_nslots;

        if (slot == 0) {
            if (N == 1) {
                read_pressure(&prev_p);     /* result of the previous trigger */
            }
            /* 1. TRIGGER: first bus action of the frame */
            int64_t tt = esp_timer_get_time();
            lps28_trigger(PBUS_ALL);
            memset(&cur, 0, sizeof(cur));
            cur.t_us = tt;
            uint32_t jit = (uint32_t)llabs((tt - t_first) - (int64_t)(k * SENSE_SLOT_US));
            portENTER_CRITICAL(&s_mux);
            if (jit > s_st.max_jitter_us) {
                s_st.max_jitter_us = jit;
            }
            portEXIT_CRITICAL(&s_mux);
        }

        /* 2. magnetic sensors, every slot */
        read_mag(&mag);
        if (s_mag_cb) {
            s_mag_cb(&mag);
        }

        if (slot == 0) {
            /* 3. IMU once per frame */
            cur.imu_err = imu_read_raw(cur.imu) != ESP_OK;
            memcpy(cur.mag, mag.mag, sizeof(cur.mag));
            memcpy(cur.ang, mag.ang, sizeof(cur.ang));
            cur.m_nack = mag.m_nack;
        }

        if (slot == N - 1) {
            /* 4. pressure of this frame (or previous one when N = 1) */
            if (N == 1) {
                memcpy(cur.p, prev_p.p, sizeof(cur.p));
                memcpy(cur.pt, prev_p.pt, sizeof(cur.pt));
                cur.p_nack = prev_p.p_nack;
                cur.p_stale = prev_p.p_stale;
            } else {
                read_pressure(&cur);
            }
            cur.seq = seq++;
            publish(&cur);
        }
        xSemaphoreGive(s_op);

        uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
        portENTER_CRITICAL(&s_mux);
        s_st.slots++;
        if (dt > s_st.max_slot_us) {
            s_st.max_slot_us = dt;
        }
        portEXIT_CRITICAL(&s_mux);

        slot = (slot + 1) % N;
        k++;
    }
}

/* ------------------------------------------------------------------ API */

esp_err_t sense_init(void)
{
    s_op = xSemaphoreCreateMutex();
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
    pbus_lanes_t ms = tmag_config(SENSE_SHAFT_LANES, s_plane_shaft, s_mavg);
    pbus_lanes_t mp = tmag_config(SENSE_PLAT_LANES, s_plane_plat, s_mavg);
    lps28_trigger(PBUS_ALL);                /* N = 1 pipeline has data on frame 0 */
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
    lps28_trigger(PBUS_ALL);
    vTaskDelay(pdMS_TO_TICKS(40));          /* longest supported conversion */
    read_pressure(out);
    read_mag(&m);
    memcpy(out->mag, m.mag, sizeof(out->mag));
    memcpy(out->ang, m.ang, sizeof(out->ang));
    out->m_nack = m.m_nack;
    out->imu_err = imu_read_raw(out->imu) != ESP_OK;
    xSemaphoreGive(s_op);
    return ESP_OK;
}

void sense_subscribe(QueueHandle_t q) { s_sub = q; }

void sense_set_mag_cb(sense_mag_cb_t cb) { s_mag_cb = cb; }

void sense_get_stats(sense_stats_t *st, bool reset)
{
    portENTER_CRITICAL(&s_mux);
    *st = s_st;
    if (reset) {
        memset(&s_st, 0, sizeof(s_st));
    }
    portEXIT_CRITICAL(&s_mux);
}

esp_err_t sense_set_rate(int hz)
{
    if (hz != 25 && hz != 50 && hz != 100 && hz != 200) {
        return ESP_ERR_INVALID_ARG;
    }
    bool was = s_running;
    sense_stop();
    s_nslots = SENSE_SLOT_HZ / hz;
    if (was) {
        sense_start();
    }
    return ESP_OK;
}

int sense_get_rate(void) { return SENSE_SLOT_HZ / s_nslots; }

int sense_p_delay_frames(void) { return s_nslots == 1 ? 1 : 0; }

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
    snprintf(buf, n, "rate_hz=%d mag_hz=%d press_fs=%d press_avg=%d mag_avg=%dx shaft_plane=%s "
                     "plat_plane=%s running=%d",
             sense_get_rate(), SENSE_SLOT_HZ, s_fs == LPS28_FS_4060 ? 4060 : 1260,
             lps28_avg_samples(s_avg), 1 << s_mavg, tmag_plane_name(s_plane_shaft),
             tmag_plane_name(s_plane_plat), s_running);
}
