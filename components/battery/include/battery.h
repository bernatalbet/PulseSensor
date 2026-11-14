/*
 * Battery voltage: BATT_GATE negative pulse -> P-MOS on -> VBAT/2 on ADC1.
 * The P-MOS gate is AC-coupled (220 nF / 200 k, tau = 44 ms), so the pulse
 * must stay short; one measurement takes ~1.5 ms.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define BATT_SETTLE_US      1000    /* divider RC = 50 us, P-MOS turn-on */
#define BATT_SAMPLES        16
#define BATT_DIVIDER_NUM    2       /* 10k + 10k */
#define BATT_DIVIDER_DEN    1

/* Gain correction (divider tolerance + residual ADC gain error), stored in NVS.
 * Updated automatically at charge termination, when the charger holds the cell
 * at its regulation voltage (BQ24040: 4.20 V, +-1 %). */
#define BATT_VREG_MV        4200
#define BATT_CAL_DEADBAND   10000   /* ppm: |error| below 1 % (= VREG tolerance) -> keep */
#define BATT_CAL_MAX        100000  /* ppm: |error| above 10 % -> reject (not a real termination) */

esp_err_t battery_init(void);           /* after nvs_flash_init() */
esp_err_t battery_read_mv(int *vbat_mv, int *raw_avg);   /* calibrated */

int32_t   battery_gain_ppm(void);       /* 1000000 = no correction */
/* measured_mv was read with the current gain while the true voltage was ref_mv.
 * auto_mode applies the deadband and the limit; manual (e.g. DMM) only the limit.
 * Returns ESP_OK if the gain changed, ESP_ERR_INVALID_STATE if within the
 * deadband, ESP_ERR_INVALID_ARG if rejected. */
esp_err_t battery_calibrate(int measured_mv, int ref_mv, bool auto_mode);
esp_err_t battery_cal_reset(void);
