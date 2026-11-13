#include "sense.h"

#include <stdio.h>
#include <string.h>

#include "board_power.h"
#include "imu.h"
#include "lps28dfw.h"
#include "tmag5273.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "sense";

static TaskHandle_t s_task;
static SemaphoreHandle_t s_op;          /* serializes all sensor transactions */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool s_running;
static QueueHandle_t s_sub;
static sense_sample_t s_last;
static bool s_have_last;
static sense_stats_t s_st;
static uint32_t s_seq;

/* settings */
static lps28_fs_t s_fs = LPS28_FS_4060;
static lps28_avg_t s_avg = LPS28_AVG_4;
static tmag_plane_t s_plane_shaft = TMAG_ANGLE_XY;
static tmag_plane_t s_plane_plat = TMAG_ANGLE_XY;
static uint8_t s_mavg = 3;              /* 8x */

static void acquire(sense_sample_t *s, bool pipelined)
{
    pbus_lanes_t rdy = 0, ack;

    memset(s, 0, sizeof(*s));
    if (!pipelined) {
        lps28_trigger(PBUS_ALL);
        vTaskDelay(pdMS_TO_TICKS(15));
    }
    s->t_us = esp_timer_get_time();
    ack = lps28_read(PBUS_ALL, s->p, s->pt, &rdy);
    s->p_nack = PBUS_ALL & ~ack;
    s->p_stale = ack & ~rdy;
    if (pipelined) {
        lps28_trigger(PBUS_ALL);
    }

    ack = tmag_read(SENSE_TMAG_LANES, s->mag, s->ang);
    s->m_nack = SENSE_TMAG_LANES & ~ack;

    s->imu_err = imu_read_raw(s->imu) != ESP_OK;
}

static void sense_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    sense_sample_t s;
    for (;;) {
        if (!s_running) {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            last = xTaskGetTickCount();
            continue;
        }
        xSemaphoreTake(s_op, portMAX_DELAY);
        if (s_running) {
            int64_t t0 = esp_timer_get_time();
            acquire(&s, true);
            uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
            s.seq = s_seq++;

            portENTER_CRITICAL(&s_mux);
            s_last = s;
            s_have_last = true;
            s_st.frames++;
            s_st.last_us = dt;
            if (dt > s_st.max_us) {
                s_st.max_us = dt;
            }
            if (dt > SENSE_PERIOD_MS * 1000) {
                s_st.overruns++;
            }
            portEXIT_CRITICAL(&s_mux);

            if (s_sub && xQueueSend(s_sub, &s, 0) != pdTRUE) {
                s_st.q_drops++;
            }
        }
        xSemaphoreGive(s_op);
        vTaskDelayUntil(&last, pdMS_TO_TICKS(SENSE_PERIOD_MS));
    }
}

esp_err_t sense_init(void)
{
    s_op = xSemaphoreCreateMutex();
    BaseType_t ok = xTaskCreatePinnedToCore(sense_task, "sense", 6144, NULL,
                                            configMAX_PRIORITIES - 3, &s_task, 1);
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
    lps28_trigger(PBUS_ALL);        /* first pipelined frame has data */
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
        xTaskNotifyGive(s_task);
    }
    return ESP_OK;
}

void sense_stop(void)
{
    s_running = false;
    /* Wait for an in-progress frame to finish. */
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
    xSemaphoreTake(s_op, portMAX_DELAY);
    acquire(out, false);
    xSemaphoreGive(s_op);
    return ESP_OK;
}

void sense_subscribe(QueueHandle_t q) { s_sub = q; }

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
    snprintf(buf, n, "rate_hz=%d press_fs=%d press_avg=%d mag_avg=%dx shaft_plane=%s plat_plane=%s running=%d",
             SENSE_RATE_HZ, s_fs == LPS28_FS_4060 ? 4060 : 1260, lps28_avg_samples(s_avg),
             1 << s_mavg, tmag_plane_name(s_plane_shaft), tmag_plane_name(s_plane_plat), s_running);
}
