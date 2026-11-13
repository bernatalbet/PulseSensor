/*
 * Green / red LED pattern engine (LEDC, software-timed at 50 Hz).
 */
#pragma once
#include <stdint.h>
#include "esp_err.h"

typedef enum { LED_G = 0, LED_R = 1, LED_COUNT } led_id_t;

typedef enum {
    LED_OFF = 0,
    LED_ON,       /* steady */
    LED_BLINK,    /* 1 Hz, 50 % */
    LED_FLASH,    /* short 60 ms pulse, 4 Hz */
    LED_BREATH,   /* 3 s sinusoidal breathing */
} led_pattern_t;

esp_err_t leds_init(void);
void leds_set(led_id_t led, led_pattern_t p, uint8_t brightness_pct);
void leds_all_off(void);

const char *leds_pattern_name(led_pattern_t p);
int leds_pattern_parse(const char *s);  /* -1 if unknown */
