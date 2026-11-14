#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/* Put every board pin into a safe, defined state and release any deep-sleep pad
 * holds. Must be the first thing app_main() does. Sensor rail stays OFF. */
void board_early_init(void);

/* Low-level rail switch only (VCC_EN), returns immediately although the rail
 * takes RAIL_RAMP_MS to come up. Use sys_rail_on/off in main for the full
 * sequence that also waits, parks the I2C bus and the motor inputs. */
void board_rail_set(bool on);
bool board_rail_is_on(void);

bool board_usb_present(void);
bool board_accel_wu(void);

/* BQ24040 TS pin: true = charging allowed (Hi-Z), false = inhibit (drive low). */
void board_charge_enable(bool en);
bool board_charge_is_enabled(void);

/* BQ24040 CHG pin low: a charge cycle is in progress (only meaningful with USB). */
bool board_charging(void);

/* Human-readable wake / reset cause of this boot. */
const char *board_wake_cause_str(void);
const char *board_reset_reason_str(void);

/* Hold all outputs in their sleep-safe state and enter deep sleep with EXT1
 * wake on ACCEL_WU | USB_PRESENT (any high). Caller must have turned the rail
 * off and parked motors / LEDs first. Does not return. */
void board_enter_deep_sleep(uint64_t timer_us) __attribute__((noreturn));   /* 0 = no timer */
