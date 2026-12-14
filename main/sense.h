/*
 * Fixed-rate sampling engine (core 1), 200 Hz.
 *
 * A hardware timer (GPTimer) ticks every SENSE_SLOT_US. Every slot does the same
 * work in the same order, so bus activity is constant and reproducible:
 *
 *   0. TMAG TRIGGER     (6 x TMAG5273 in standby mode: one conversion per slot)
 *   1. pressure READ    (9 x LPS28DFW, conversion started in the previous slot)
 *   2. pressure TRIGGER (one broadcast write, all 9 at once; constant offset from
 *                        the timer edge because steps 0-1 have a fixed duration)
 *   3. LSM6DSV          (hardware I2C)
 *   4. TMAG READ        (conversion done by now; waits only with >= 32x averaging)
 *   5. control loop callback, then the frame is published
 *
 * Frame timestamp t_us = trigger instant of the pressure it carries. Magnetic data:
 * m_t_us = middle of its conversion, ~0.5 ms into the slot. Lower rates: decimate on
 * the host (with filtering).
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "pbus.h"
#include "tmag5273.h"

#define SENSE_SLOT_US       5000
#define SENSE_SLOT_HZ       (1000000 / SENSE_SLOT_US)      /* 200 Hz, everything */

/* TMAG lanes (board routing). Lane of branch b = b * 3 + index; lane = physical
 * position of the pressure sensor (see board_pins.h).
 *   shaft TMAG    : lane 1 (net SDA1, with the first pressure sensor, on the arm PCB)
 *   platform TMAG : lane 2 (net SDA3, with the middle pressure sensor; TMAG on the main PCB) */
#define SENSE_SHAFT_IDX     0
#define SENSE_PLAT_IDX      1
#define SENSE_SHAFT_LANES   PBUS_POS1
#define SENSE_PLAT_LANES    PBUS_POS2
#define SENSE_TMAG_LANES    (SENSE_SHAFT_LANES | SENSE_PLAT_LANES)

typedef struct {
    uint32_t seq;
    int64_t  t_us;                       /* pressure trigger instant */
    int64_t  m_t_us;                     /* magnetic read instant */
    int32_t  p[PBUS_NUM_LANES];          /* raw, see lps28_lsb_per_hpa() */
    int32_t  p_abs[PBUS_NUM_LANES]; /* same, before the stored zero is subtracted (for the control) */
    int16_t  pt[PBUS_NUM_LANES];         /* 0.01 degC */
    int16_t  imu[6];                     /* ax ay az gx gy gz raw */
    int16_t  mag[PBUS_NUM_LANES][3];     /* latest TMAG frame, valid on SENSE_TMAG_LANES */
    uint16_t ang[PBUS_NUM_LANES];        /* 1/16 deg */
    uint16_t p_nack;                     /* lanes that did not ACK */
    uint16_t p_stale;                    /* lanes without fresh data (P_DA = 0) */
    uint16_t m_nack;
    uint8_t  imu_err;
    /* control telemetry, filled by the slot callback */
    int16_t  x_shaft[3];                 /* cord position from shaft, 0.01 mm (INT16_MIN = n/a) */
    int16_t  x_plat[3];                  /* platform position, 0.01 mm (INT16_MIN = n/a) */
    int16_t  force[3];                   /* force estimate, 0.01 N (INT16_MIN = n/a) */
    int8_t   duty[3];                    /* motor duty, % */
    uint8_t  mode[3];
    uint8_t  fault[3];
} sense_sample_t;

/* Called in the sense task every slot with the fresh frame (may fill the ctrl fields). */
typedef void (*sense_slot_cb_t)(sense_sample_t *s);

typedef struct {
    uint32_t frames;
    uint32_t slots;
    uint32_t missed_slots;   /* slot work longer than the slot */
    uint32_t max_slot_us;    /* longest slot work */
    uint32_t max_jitter_us;  /* worst |trigger time - ideal time| */
    uint32_t q_drops;        /* subscriber queue full */
} sense_stats_t;

esp_err_t sense_init(void);
esp_err_t sense_configure(char *report, size_t n);   /* after rail on */
esp_err_t sense_start(void);
void      sense_stop(void);
bool      sense_running(void);

/* Running: copy of the latest frame. Stopped: one blocking acquisition. */
esp_err_t sense_get(sense_sample_t *out);

void      sense_subscribe(QueueHandle_t q);          /* frames, NULL to unsubscribe */
void      sense_set_slot_cb(sense_slot_cb_t cb);
void      sense_get_stats(sense_stats_t *st, bool reset);

/* Settings */
void      sense_set_press(int fs_hpa, int avg);      /* fs 1260|4060, avg 4..512 */
void      sense_set_plane(bool platform, tmag_plane_t p);
void      sense_set_mag_avg(uint8_t conv_avg);       /* 0..5 = 1x..32x */
void      sense_describe(char *buf, size_t n);

/* Pressure zero, per sensor, in NVS (subtracted from every frame). Capture with the arms
 * parked at the top and nothing touching. common_only: keep the stored per-sensor
 * offsets and shift them all by the mean change (ambient drift); RAM only. */
esp_err_t sense_zero_capture(float seconds, bool common_only, char *rep, size_t n);
esp_err_t sense_zero_clear(void);
bool      sense_zero_get(float hpa[PBUS_NUM_LANES]);      /* false: no zero set */
