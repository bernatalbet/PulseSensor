#include "stream.h"
#include "sense.h"
#include "sys.h"

#include <stdio.h>
#include <string.h>

#include "imu.h"
#include "lps28dfw.h"
#include "tmag5273.h"

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#define QUEUE_LEN   32

/* Frames are sent in batches of ~STREAM_BATCH_MS: a few large TCP segments
 * instead of 200 small packets per second, so the radio can sleep (modem
 * sleep) between batches. The host sees the same lines, in bursts. */
#define STREAM_BATCH_MS     100
#define FRAME_MAX           900

static char s_batch[10 * 1024];

static QueueHandle_t s_q;
static proto_io_t *volatile s_sink;
static volatile int s_div = 1;

static void send_header(proto_io_t *io)
{
    char b[512];
    int n = snprintf(b, sizeof(b), "#HDR seq,t_us");
    for (int l = 0; l < PBUS_NUM_LANES; l++) {
        n += snprintf(b + n, sizeof(b) - n, ",p%s", pbus_lane_name(l));
    }
    n += snprintf(b + n, sizeof(b) - n, ",ax,ay,az,gx,gy,gz");
    for (int br = 0; br < 3; br++) {
        for (int k = 0; k < 2; k++) {
            char c = (char)('A' + br), t = k ? 'p' : 's';
            n += snprintf(b + n, sizeof(b) - n, ",%c%c_x,%c%c_y,%c%c_z,%c%c_a", c, t, c, t, c, t, c, t);
        }
    }
    for (int br = 0; br < 3; br++) {
        char c = (char)('A' + br);
        n += snprintf(b + n, sizeof(b) - n, ",%c_xs,%c_xp,%c_f,%c_duty,%c_mode,%c_fault", c, c, c, c, c, c);
    }
    n += snprintf(b + n, sizeof(b) - n, ",vbat_mv,flags\n");
    io->write(io, b, (size_t)n);

    proto_printf(io, "#SCALE rate_hz=%d div=%d p_lsb_per_hpa=%.0f x_mm_per_lsb=0.01 f_N_per_lsb=0.01 "
                     "acc_mg_per_lsb=%.3f gyr_mdps_per_lsb=%.1f mag_mT_full_scale=%.0f ang_lsb_per_deg=%d\n",
                 SENSE_SLOT_HZ, s_div, lps28_lsb_per_hpa(), IMU_ACC_MG_PER_LSB, IMU_GYR_MDPS_PER_LSB,
                 TMAG_FULL_SCALE_MT, TMAG_ANGLE_LSB_DEG);

    /* Pressure zero already subtracted from the p columns (hPa per lane; set=0: raw absolute). */
    float z[PBUS_NUM_LANES];
    bool zok = sense_zero_get(z);
    n = snprintf(b, sizeof(b), "#ZERO set=%d", zok);
    for (int l = 0; l < PBUS_NUM_LANES; l++) {
        n += snprintf(b + n, sizeof(b) - n, " %s=%.3f", pbus_lane_name(l), z[l]);
    }
    n += snprintf(b + n, sizeof(b) - n, "\n");
    io->write(io, b, (size_t)n);
}

static void stream_task(void *arg)
{
    (void)arg;
    sense_sample_t s;
    char b[FRAME_MAX];
    uint32_t last_drops = 0;
    proto_io_t *bio = NULL;                 /* sink the batch is for */
    size_t blen = 0;
    int bframes = 0;
    for (;;) {
        if (xQueueReceive(s_q, &s, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        proto_io_t *io = s_sink;
        if (io != bio) {                    /* stream stopped / restarted: drop the batch */
            bio = io;
            blen = 0;
            bframes = 0;
        }
        if (s.t_us == 0) {                  /* first slot: pressure from before the start, no time */
            continue;
        }
        if (!io || (s.seq % (uint32_t)s_div) != 0) {
            continue;
        }
        sense_stats_t st;
        sense_get_stats(&st, false);
        bool dropped = st.q_drops != last_drops;
        last_drops = st.q_drops;

        int n = snprintf(b, sizeof(b), "$D,%lu,%lld", (unsigned long)s.seq, s.t_us);
        for (int l = 0; l < PBUS_NUM_LANES; l++) {
            n += snprintf(b + n, sizeof(b) - n, ",%ld", (long)s.p[l]);
        }
        for (int i = 0; i < 6; i++) {
            n += snprintf(b + n, sizeof(b) - n, ",%d", s.imu[i]);
        }
        for (int br = 0; br < 3; br++) {
            for (int k = 0; k < 2; k++) {
                int l = br * 3 + (k ? SENSE_PLAT_IDX : SENSE_SHAFT_IDX);
                n += snprintf(b + n, sizeof(b) - n, ",%d,%d,%d,%u",
                              s.mag[l][0], s.mag[l][1], s.mag[l][2], s.ang[l]);
            }
        }
        for (int br = 0; br < 3; br++) {
            n += snprintf(b + n, sizeof(b) - n, ",%d,%d,%d,%d,%u,%u", s.x_shaft[br], s.x_plat[br], s.force[br],
                          s.duty[br], s.mode[br], s.fault[br]);
        }
        uint32_t flags = (uint32_t)s.p_nack | (uint32_t)s.p_stale << 9 | (uint32_t)s.m_nack << 18 |
                         (uint32_t)s.imu_err << 27 | (uint32_t)dropped << 28;
        n += snprintf(b + n, sizeof(b) - n, ",%d,%lx\n", sys_vbat_mv(), (unsigned long)flags);
        if (n <= 0 || n >= (int)sizeof(b)) {
            continue;
        }
        if (blen + (size_t)n > sizeof(s_batch)) {
            io->write(io, s_batch, blen);
            blen = 0;
            bframes = 0;
        }
        memcpy(s_batch + blen, b, (size_t)n);
        blen += (size_t)n;
        int per_batch = SENSE_SLOT_HZ * STREAM_BATCH_MS / 1000 / s_div;
        if (++bframes >= per_batch) {       /* per_batch < 1 (big divider): every frame */
            io->write(io, s_batch, blen);
            blen = 0;
            bframes = 0;
        }
    }
}

esp_err_t stream_init(void)
{
    s_q = xQueueCreate(QUEUE_LEN, sizeof(sense_sample_t));
    if (!s_q) {
        return ESP_ERR_NO_MEM;
    }
    sense_subscribe(s_q);
    xTaskCreatePinnedToCore(stream_task, "stream", 4096, NULL, 6, NULL, 0);
    return ESP_OK;
}

esp_err_t stream_start(proto_io_t *sink, int divider)
{
    if (divider < 1) {
        divider = 1;
    }
    s_div = divider;
    esp_err_t err = sense_start();
    if (err != ESP_OK) {
        return err;
    }
    send_header(sink);
    xQueueReset(s_q);
    s_sink = sink;
    return ESP_OK;
}

void stream_stop(void)
{
    s_sink = NULL;
}

bool stream_active(void) { return s_sink != NULL; }

proto_io_t *stream_sink(void) { return s_sink; }
