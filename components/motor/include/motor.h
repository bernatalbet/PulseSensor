/*
 * TMI8118 motor driver over MCPWM (one timer, 20 kHz, 3 operators).
 *
 * TMI8118 inputs: L L = coast (Hi-Z), H H = brake, H L / L H = drive.
 * Drive = one input held HIGH, the other PWM'd: its LOW time is the drive time.
 *   duty > 0 : PWM on the L pin, R pin high
 *   duty < 0 : PWM on the R pin, L pin high
 * Which sign tensions the cord is mechanical; it is set by calibration later.
 *
 * While the rail is off (motor_enable(false)) both inputs are forced LOW and
 * every command except coast is rejected.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define MOTOR_PWM_HZ        20000
#define MOTOR_MAX_DUTY      0.95f   /* never 100 %: keeps one brake slot per period */

typedef enum { MOTOR_COAST = 0, MOTOR_BRAKE, MOTOR_DRIVE } motor_state_t;

esp_err_t motor_init(void);
void      motor_enable(bool rail_on);       /* false -> all coast, inputs low, locked */
bool      motor_is_enabled(void);

esp_err_t motor_coast(int m);
esp_err_t motor_brake(int m);
esp_err_t motor_set_duty(int m, float duty); /* -1..1, clipped to MOTOR_MAX_DUTY */
void      motor_all_coast(void);

/* Bring-up helper: drive for ms, then brake automatically. */
esp_err_t motor_jog(int m, float duty, uint32_t ms);

motor_state_t motor_get_state(int m, float *duty);
