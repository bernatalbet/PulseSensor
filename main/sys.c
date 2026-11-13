#include "sys.h"

#include "board_power.h"
#include "battery.h"
#include "leds.h"
#include "motor.h"
#include "pbus.h"
#include "imu.h"
#include "sense.h"
#include "stream.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "sys";

/* Thresholds from docs/System.md (LED behaviour). */
#define VBAT_FULL_MV    4100
#define VBAT_LOW_MV     3500

static volatile int s_vbat_mv;
static volatile bool s_led_auto = true;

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
    sense_stop();                   /* no bus traffic once the rail drops */
    motor_enable(false);            /* inputs low, commands locked */
    pbus_park();                    /* SCL low */
    board_rail_set(false);
}

int sys_vbat_mv(void) { return s_vbat_mv; }

void sys_led_auto(bool on) { s_led_auto = on; }

bool sys_led_is_auto(void) { return s_led_auto; }

static void update_leds(void)
{
    int v = s_vbat_mv;
    bool usb = board_usb_present();
    if (usb) {
        bool full = v >= VBAT_FULL_MV;
        leds_set(LED_R, full ? LED_OFF : LED_BREATH, 60);
        leds_set(LED_G, full ? LED_BREATH : LED_OFF, 60);
    } else {
        /* No host link yet in phase 1: "ON, not connected" = steady. */
        bool low = v > 0 && v < VBAT_LOW_MV;
        leds_set(LED_G, low ? LED_OFF : LED_ON, 30);
        leds_set(LED_R, low ? LED_ON : LED_OFF, 30);
    }
}

static void sys_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        int mv = 0;
        if (battery_read_mv(&mv, NULL) == ESP_OK) {
            s_vbat_mv = mv;
        }
        if (s_led_auto) {
            update_leds();
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(1000));
    }
}

void sys_start(void)
{
    xTaskCreate(sys_task, "sys", 3072, NULL, 3, NULL);
}

void sys_deep_sleep(void)
{
    ESP_LOGI(TAG, "shutting down for deep sleep");
    sys_rail_off();
    imu_power_down();               /* phase 6: configure flip-wake instead */
    leds_all_off();
    vTaskDelay(pdMS_TO_TICKS(100));  /* let the console flush */
    board_enter_deep_sleep();
}
