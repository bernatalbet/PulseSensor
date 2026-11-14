#pragma once
#include "esp_err.h"

typedef enum {
    FLIP_BOOT = 0,          /* continue the normal boot */
    FLIP_SLEEP,             /* back to deep sleep */
    FLIP_SLEEP_ARMED,       /* back to deep sleep with the gesture timer running */
} flip_result_t;

/* Call right after board_early_init() + imu_init(). Decides whether this wake is a
 * completed flip gesture (or USB / power-on), or just an intermediate step. */
flip_result_t flip_on_boot(void);
void          flip_sleep(flip_result_t r) __attribute__((noreturn));

/* Configure the IMU for flip wake before entering deep sleep. */
esp_err_t     flip_prepare_sleep(void);
