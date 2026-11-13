#pragma once
#include <stdbool.h>

/* Full, ordered sequences for the switched sensor/motor rail. */
void sys_rail_on(void);
void sys_rail_off(void);

/* System supervisor: battery sampling (1 s) and automatic LED patterns. */
void sys_start(void);
int  sys_vbat_mv(void);             /* last measurement, 0 if none */
void sys_led_auto(bool on);         /* false: LEDs under manual (console) control */
bool sys_led_is_auto(void);

void sys_deep_sleep(void) __attribute__((noreturn));
