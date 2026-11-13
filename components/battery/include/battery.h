/*
 * Battery voltage: BATT_GATE negative pulse -> P-MOS on -> VBAT/2 on ADC1.
 * The P-MOS gate is AC-coupled (220 nF / 200 k, tau = 44 ms), so the pulse
 * must stay short; one measurement takes ~1.5 ms.
 */
#pragma once
#include "esp_err.h"

#define BATT_SETTLE_US      1000    /* divider RC = 50 us, P-MOS turn-on */
#define BATT_SAMPLES        16
#define BATT_DIVIDER_NUM    2       /* 10k + 10k */
#define BATT_DIVIDER_DEN    1

esp_err_t battery_init(void);
esp_err_t battery_read_mv(int *vbat_mv, int *raw_avg);
