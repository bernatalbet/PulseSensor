#include "sys.h"

#include "board_power.h"
#include "battery.h"
#include "leds.h"
#include "motor.h"
#include "pbus.h"
#include "imu.h"

#include "console_usb.h"
#include "ctrl.h"
#include "flip.h"
#include "link_wifi.h"
#include "sense.h"
#include "stream.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "sys";

/* Thresholds from docs/System.md */
#define VBAT_FULL_MV        4100
#define VBAT_LOW_MV         3500
#define VBAT_SHUTDOWN_MV    3300    /* buck near dropout: shut down */
#define SHUTDOWN_SECONDS    10      /* consecutive low readings */

static volatile int s_vbat_mv;
static volatile bool s_led_auto = true;
static volatile uint32_t s_timeout_s = 300;     /* no host, no USB -> deep sleep */
static volatile int64_t s_active_us;            /* last time something kept us awake */
static volatile bool s_sleep_req;

void sys_rail_on(void)
{
    if (board_rail_is_on()) {
        return;
    }
    pbus_park();                    /* SCL low while the rail ramps */
    board_rail_set(true);
    vTaskDelay(pdMS_TO_TICKS(5));
    pbus_idle();                    /* SCL high, SDA released */
    vTaskDelay(pdMS_TO_TICKS(20));  /* LPS28DFW / TMAG5273 boot time */
    pbus_recover();
    motor_enable(true);             /* motors start in coast */
    char rep[96];
    if (sense_configure(rep, sizeof(rep)) != ESP_OK) {
        ESP_LOGW(TAG, "sensor config incomplete: %s", rep);
    }
}

void sys_rail_off(void)
{
    stream_stop();
    ctrl_all_idle();
    sense_stop();                   /* no bus traffic once the rail drops */
    motor_enable(false);            /* inputs low, commands locked */
    pbus_park();                    /* SCL low */
    board_rail_set(false);
}

int sys_vbat_mv(void) { return s_vbat_mv; }

void sys_led_auto(bool on) { s_led_auto = on; }

bool sys_led_is_auto(void) { return s_led_auto; }

bool sys_host_connected(void) { return console_usb_active() || link_wifi_client_connected(); }

void sys_set_timeout(uint32_t s) { s_timeout_s = s; s_active_us = esp_timer_get_time(); }

uint32_t sys_get_timeout(void) { return s_timeout_s; }

int sys_seconds_to_sleep(void)
{
    if (board_usb_present() || !s_timeout_s) {
        return -1;
    }
    int64_t left = (int64_t)s_timeout_s * 1000000 - (esp_timer_get_time() - s_active_us);
    return left > 0 ? (int)(left / 1000000) : 0;
}

/* LED table (docs/System.md):
 *   USB present, charging (VBAT < 4.1 V)        red breathing
 *   USB present, charged, no host               green breathing
 *   otherwise: no host = steady, host = blink, streaming = flash;
 *              green, or red when VBAT < 3.5 V (USB absent) */
static void update_leds(void)
{
    int v = s_vbat_mv;
    bool usb = board_usb_present();
    bool host = sys_host_connected();
    bool streaming = stream_active();
    if (usb && v > 0 && v < VBAT_FULL_MV) {
        leds_set(LED_G, LED_OFF, 0);
        leds_set(LED_R, LED_BREATH, 60);
        return;
    }
    if (usb && !host) {
        leds_set(LED_R, LED_OFF, 0);
        leds_set(LED_G, LED_BREATH, 60);
        return;
    }
    led_pattern_t p = streaming ? LED_FLASH : host ? LED_BLINK : LED_ON;
    bool low = !usb && v > 0 && v < VBAT_LOW_MV;
    leds_set(low ? LED_R : LED_G, p, 40);
    leds_set(low ? LED_G : LED_R, LED_OFF, 0);
}

static void sys_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    int low_count = 0;
    s_active_us = esp_timer_get_time();
    for (;;) {
        int mv = 0;
        if (battery_read_mv(&mv, NULL) == ESP_OK) {
            s_vbat_mv = mv;
        }
        if (s_led_auto) {
            update_leds();
        }

        bool usb = board_usb_present();
        if (usb || sys_host_connected() || stream_active()) {
            s_active_us = esp_timer_get_time();
        }
        low_count = (!usb && mv > 0 && mv < VBAT_SHUTDOWN_MV) ? low_count + 1 : 0;
        if (low_count >= SHUTDOWN_SECONDS) {
            ESP_LOGW(TAG, "battery %d mV: shutting down", mv);
            sys_deep_sleep();
        }
        if (s_sleep_req || sys_seconds_to_sleep() == 0) {
            ESP_LOGI(TAG, "%s: deep sleep", s_sleep_req ? "requested" : "no host / USB");
            sys_deep_sleep();
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(1000));
    }
}

void sys_start(void)
{
    xTaskCreate(sys_task, "sys", 4096, NULL, 3, NULL);
}

void sys_request_sleep(void) { s_sleep_req = true; }

void sys_deep_sleep(void)
{
    sys_rail_off();
    link_wifi_stop();
    if (flip_prepare_sleep() != ESP_OK) {
        ESP_LOGW(TAG, "IMU flip wake not configured: only USB can wake the device");
    }
    leds_all_off();
    vTaskDelay(pdMS_TO_TICKS(100));  /* let the console flush */
    board_enter_deep_sleep(0);
}
