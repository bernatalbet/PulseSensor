/*
 * Slot-scheduled sampling engine (core 1).
 *
 * A hardware timer (GPTimer) ticks every SENSE_SLOT_US. A pressure frame is
 * N slots long (N = 200 Hz / pressure rate). Inside every slot the order is fixed:
 *
 *   slot 0      : 1. pressure one-shot TRIGGER (broadcast, all 9 at once)
 *                 <- first action after the timer edge: frame period = timer period
 *   every slot  : 2. TMAG5273 x6 (motor feedback, 200 Hz)
 *   slot 0      : 3. LSM6DSO
 *   slot N-1    : 4. pressure READ (conversion of this frame) -> frame published
 *
 * With N = 1 (200 Hz) the read is moved to the start of the slot, before the
 * trigger, so the pressure in a frame is from the previous trigger (p_delay = 1).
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
#define SENSE_SLOT_HZ       (1000000 / SENSE_SLOT_US)      /* 200 Hz magnetic / control rate */

/* TMAG lanes: position 1 = shaft, position 2 = platform */
#define SENSE_SHAFT_LANES   PBUS_POS1
#define SENSE_PLAT_LANES    PBUS_POS2
#define SENSE_TMAG_LANES    (PBUS_POS1 | PBUS_POS2)

typedef struct {
    uint32_t seq;
    int64_t  t_us;                       /* pressure trigger instant */
    int32_t  p[PBUS_NUM_LANES];          /* raw, see lps28_lsb_per_hpa() */
    int16_t  pt[PBUS_NUM_LANES];         /* 0.01 degC */
    int16_t  imu[6];                     /* ax ay az gx gy gz raw */
    int16_t  mag[PBUS_NUM_LANES][3];     /* latest TMAG frame, valid on SENSE_TMAG_LANES */
    uint16_t ang[PBUS_NUM_LANES];        /* 1/16 deg */
    uint16_t p_nack;                     /* lanes that did not ACK */
    uint16_t p_stale;                    /* lanes without fresh data (P_DA = 0) */
    uint16_t m_nack;
    uint8_t  imu_err;
} sense_sample_t;

/* Magnetic data of one slot (200 Hz), for the motor control loop. */
typedef struct {
    int64_t  t_us;
    int16_t  mag[PBUS_NUM_LANES][3];
    uint16_t ang[PBUS_NUM_LANES];
    uint16_t m_nack;
} sense_mag_t;
typedef void (*sense_mag_cb_t)(const sense_mag_t *m);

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
void      sense_set_mag_cb(sense_mag_cb_t cb);       /* called in the sense task, every slot */
void      sense_get_stats(sense_stats_t *st, bool reset);

/* Settings */
esp_err_t sense_set_rate(int hz);                    /* 25, 50, 100, 200 (default 50) */
int       sense_get_rate(void);
int       sense_p_delay_frames(void);
void      sense_set_press(int fs_hpa, int avg);      /* fs 1260|4060, avg 4..512 */
void      sense_set_plane(bool platform, tmag_plane_t p);
void      sense_set_mag_avg(uint8_t conv_avg);       /* 0..5 = 1x..32x */
void      sense_describe(char *buf, size_t n);
