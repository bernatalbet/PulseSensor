/*
 * Synchronous sampling engine (core 1).
 *
 * Every frame (5 ms, 200 Hz):
 *   1. read the 9 LPS28DFW results  (conversion triggered in the previous frame)
 *   2. trigger the next conversion  (one broadcast write -> all 9 aligned)
 *   3. read the 6 TMAG5273 (shaft + platform of all branches) in one transaction
 *   4. read the LSM6DSO (hardware I2C)
 * Pressure therefore lags the frame timestamp by exactly one frame.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "pbus.h"
#include "tmag5273.h"

#define SENSE_PERIOD_MS     5
#define SENSE_RATE_HZ       (1000 / SENSE_PERIOD_MS)

/* TMAG lanes: position 1 = shaft, position 2 = platform */
#define SENSE_SHAFT_LANES   PBUS_POS1
#define SENSE_PLAT_LANES    PBUS_POS2
#define SENSE_TMAG_LANES    (PBUS_POS1 | PBUS_POS2)

typedef struct {
    uint32_t seq;
    int64_t  t_us;                       /* frame start */
    int32_t  p[PBUS_NUM_LANES];          /* raw, see lps28_lsb_per_hpa() */
    int16_t  pt[PBUS_NUM_LANES];         /* 0.01 degC */
    int16_t  imu[6];                     /* ax ay az gx gy gz raw */
    int16_t  mag[PBUS_NUM_LANES][3];     /* raw, valid on SENSE_TMAG_LANES */
    uint16_t ang[PBUS_NUM_LANES];        /* 1/16 deg */
    uint16_t p_nack;                     /* lanes that did not ACK */
    uint16_t p_stale;                    /* lanes without fresh data (P_DA = 0) */
    uint16_t m_nack;
    uint8_t  imu_err;
} sense_sample_t;

typedef struct {
    uint32_t frames;
    uint32_t overruns;       /* frame work longer than the period */
    uint32_t max_us;         /* longest frame work */
    uint32_t last_us;
    uint32_t q_drops;        /* subscriber queue full */
} sense_stats_t;

esp_err_t sense_init(void);
esp_err_t sense_configure(char *report, size_t n);   /* after rail on */
esp_err_t sense_start(void);
void      sense_stop(void);
bool      sense_running(void);

/* Running: copy of the latest frame. Stopped: one blocking acquisition (~15 ms). */
esp_err_t sense_get(sense_sample_t *out);

void      sense_subscribe(QueueHandle_t q);          /* NULL to unsubscribe */
void      sense_get_stats(sense_stats_t *st, bool reset);

/* Settings (applied on next sense_configure) */
void sense_set_press(int fs_hpa, int avg);           /* fs 1260|4060, avg 4..512 */
void sense_set_plane(bool platform, tmag_plane_t p);
void sense_set_mag_avg(uint8_t conv_avg);            /* 0..5 = 1x..32x */
void sense_describe(char *buf, size_t n);
