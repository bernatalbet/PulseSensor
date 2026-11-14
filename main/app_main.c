/*
 * PulseSensor firmware.
 */
#include "board_power.h"
#include "battery.h"
#include "imu.h"
#include "leds.h"
#include "motor.h"
#include "pbus.h"

#include "console_usb.h"
#include "ctrl.h"
#include "flip.h"
#include "link_wifi.h"
#include "sense.h"
#include "stream.h"
#include "sys.h"

#include "esp_log.h"
#include "nvs_flash.h"

static const char *TAG = "app";

#define PBUS_DEFAULT_HZ 100000   /* regular clock, ~2.7 ms of bus per 5 ms slot */

void app_main(void)
{
    /* Safe pin states first: rail off, nothing back-powers the sensors. */
    board_early_init();

    /* Flip-wake decision: most wakes are intermediate gesture steps and go straight
     * back to sleep after a few ms, before anything else is started. */
    esp_err_t imu_err = imu_init();
    if (imu_err == ESP_OK) {
        flip_result_t fr = flip_on_boot();
        if (fr != FLIP_BOOT) {
            flip_sleep(fr);
        }
    }

    ESP_ERROR_CHECK(pbus_init(PBUS_DEFAULT_HZ));    /* parked: SCL low */
    ESP_ERROR_CHECK(motor_init());                   /* inputs forced low */

    esp_err_t nerr = nvs_flash_init();
    if (nerr == ESP_ERR_NVS_NO_FREE_PAGES || nerr == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nerr = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nerr);

    console_usb_start();
    ESP_LOGI(TAG, "reset=%s wake=%s usb=%d", board_reset_reason_str(), board_wake_cause_str(),
             board_usb_present());

    ESP_ERROR_CHECK(leds_init());
    ESP_ERROR_CHECK(battery_init());
    if (imu_err != ESP_OK || imu_config_stream() != ESP_OK) {
        ESP_LOGW(TAG, "IMU not available");
    }
    ESP_ERROR_CHECK(sense_init());
    ESP_ERROR_CHECK(stream_init());
    ESP_ERROR_CHECK(ctrl_init());
    link_wifi_start();                                 /* no-op without stored credentials */
    sys_start();
    ESP_LOGI(TAG, "console ready, type 'help'");
}
