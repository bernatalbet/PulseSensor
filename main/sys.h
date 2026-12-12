#pragma once
#include <stdbool.h>
#include <stdint.h>

/* Full, ordered sequences for the switched sensor/motor rail. */
void sys_rail_on(void);
void sys_rail_off(void);            /* parks the arms first */
void sys_park(void);                /* arms to the top on calibrated branches, then brake (blocks <= 8 s) */

/* Supervisor: battery (1 s), LED table, automatic deep sleep. */
void sys_start(void);
int  sys_vbat_mv(void);             /* last measurement, 0 if none */
void sys_led_auto(bool on);         /* false: LEDs under manual (console) control */
bool sys_led_is_auto(void);

bool     sys_host_connected(void);  /* USB console in use or WiFi client connected */
void     sys_set_timeout(uint32_t s);   /* no host + no USB for s seconds -> sleep (0 = never) */
uint32_t sys_get_timeout(void);
int      sys_seconds_to_sleep(void);    /* -1 = not counting (USB present / disabled) */

void sys_request_sleep(void);       /* sleep from the supervisor task (safe from any context) */
void sys_deep_sleep(void) __attribute__((noreturn));
