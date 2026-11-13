#include "leds.h"
#include "board_pins.h"

#include <math.h>
#include <string.h>
#include <strings.h>
#include "driver/ledc.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define LEDC_RES        LEDC_TIMER_12_BIT
#define LEDC_MAX        ((1u << 12) - 1)
#define TICK_MS         20

typedef struct {
    led_pattern_t pat;
    float level;      /* 0..1 */
} led_t;

static led_t s_led[LED_COUNT];
static const int s_pin[LED_COUNT] = {PIN_LED_G, PIN_LED_R};
static const char *s_names[] = {"off", "on", "blink", "flash", "breath"};

static void set_raw(int i, float x)
{
    if (x < 0) {
        x = 0;
    }
    if (x > 1) {
        x = 1;
    }
    uint32_t d = (uint32_t)(x * x * LEDC_MAX); /* rough gamma 2 */
    ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i, d);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i);
}

static void led_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        uint32_t t = (uint32_t)(esp_timer_get_time() / 1000);
        for (int i = 0; i < LED_COUNT; i++) {
            float x = 0, lv = s_led[i].level;
            switch (s_led[i].pat) {
            case LED_OFF:    x = 0; break;
            case LED_ON:     x = lv; break;
            case LED_BLINK:  x = (t % 1000) < 500 ? lv : 0; break;
            case LED_FLASH:  x = (t % 250) < 60 ? lv : 0; break;
            case LED_BREATH: x = lv * 0.5f * (1.0f - cosf(2.0f * (float)M_PI * (float)(t % 3000) / 3000.0f)); break;
            }
            set_raw(i, x);
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(TICK_MS));
    }
}

esp_err_t leds_init(void)
{
    ledc_timer_config_t tc = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_RES,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = 5000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&tc));
    for (int i = 0; i < LED_COUNT; i++) {
        ledc_channel_config_t cc = {
            .gpio_num = s_pin[i],
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = (ledc_channel_t)i,
            .timer_sel = LEDC_TIMER_0,
            .duty = 0,
            .hpoint = 0,
            .flags.output_invert = LED_ACTIVE_HIGH ? 0 : 1,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&cc));
    }
    xTaskCreate(led_task, "leds", 2560, NULL, 2, NULL);
    return ESP_OK;
}

void leds_set(led_id_t led, led_pattern_t p, uint8_t brightness_pct)
{
    if (led >= LED_COUNT) {
        return;
    }
    if (brightness_pct > 100) {
        brightness_pct = 100;
    }
    s_led[led].level = brightness_pct / 100.0f;
    s_led[led].pat = p;
}

void leds_all_off(void)
{
    for (int i = 0; i < LED_COUNT; i++) {
        s_led[i].pat = LED_OFF;
        set_raw(i, 0);
    }
}

const char *leds_pattern_name(led_pattern_t p)
{
    return (unsigned)p < sizeof(s_names) / sizeof(s_names[0]) ? s_names[p] : "?";
}

int leds_pattern_parse(const char *s)
{
    for (unsigned i = 0; i < sizeof(s_names) / sizeof(s_names[0]); i++) {
        if (strcasecmp(s, s_names[i]) == 0) {
            return (int)i;
        }
    }
    return -1;
}
