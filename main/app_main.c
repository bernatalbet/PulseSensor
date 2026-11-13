/*
 * PulseSensor firmware - phase 0/1 (board bring-up).
 */
#include "board_power.h"
#include "battery.h"
#include "imu.h"
#include "leds.h"
#include "motor.h"
#include "pbus.h"

#include "console_usb.h"
#include "sense.h"
#include "stream.h"
#include "sys.h"

#include "esp_log.h"

static const char *TAG = "app";

#define PBUS_DEFAULT_HZ 100000   /* chosen bus speed: regular clock, ~50 % bus load at 200 Hz */

void app_main(void)
{
    /* Safe pin states first: rail off, nothing back-powers the sensors. */
    board_early_init();
    ESP_ERROR_CHECK(pbus_init(PBUS_DEFAULT_HZ));    /* parked: SCL low */
    ESP_ERROR_CHECK(motor_init());                   /* inputs forced low */

    console_usb_start();
    ESP_LOGI(TAG, "reset=%s wake=%s usb=%d", board_reset_reason_str(), board_wake_cause_str(),
             board_usb_present());

    ESP_ERROR_CHECK(leds_init());
    ESP_ERROR_CHECK(battery_init());
    if (imu_init() != ESP_OK || imu_config_stream() != ESP_OK) {
        ESP_LOGW(TAG, "IMU not available");
    }
    ESP_ERROR_CHECK(sense_init());
    ESP_ERROR_CHECK(stream_init());
    sys_start();
    ESP_LOGI(TAG, "console ready, type 'help'");
}
