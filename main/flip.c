/*
 * Flip-to-wake gesture: face up -> face down -> face up within FLIP_WINDOW_US.
 *
 * In deep sleep the LSM6DSO raises INT1 (latched) on every 6D orientation change.
 * Each such wake costs only a few ms: read the orientation, update a tiny state
 * machine kept in RTC memory, and go back to sleep unless the gesture completed.
 * Face down arms a 1.2 s timer wake that cancels a half-done gesture.
 */
#include "flip.h"

#include <sys/time.h>
#include "board_power.h"
#include "imu.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_sleep.h"

#include "board_pins.h"

static const char *TAG = "flip";

#define FLIP_WINDOW_US  1000000LL
/* Orientation bits of the device's "looking up" position (Z up). Change here if
 * the IMU is mounted differently. */
#define FACE_UP         IMU_D6D_ZH
#define FACE_DOWN       IMU_D6D_ZL

static RTC_DATA_ATTR int64_t s_t_down;     /* RTC time of the face-down event, 0 = none */

static int64_t now_us(void)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);                /* keeps counting in deep sleep (RTC timer) */
    return (int64_t)tv.tv_sec * 1000000LL + tv.tv_usec;
}

flip_result_t flip_on_boot(void)
{
    uint32_t causes = esp_sleep_get_wakeup_causes();
    bool ext1 = causes & (1UL << ESP_SLEEP_WAKEUP_EXT1);
    bool timer = causes & (1UL << ESP_SLEEP_WAKEUP_TIMER);
    if (board_usb_present() || (!ext1 && !timer)) {
        s_t_down = 0;
        return FLIP_BOOT;                   /* USB, power-on, reset: always boot */
    }
    if (ext1 && (esp_sleep_get_ext1_wakeup_status() & (1ULL << PIN_USB_PRESENT))) {
        s_t_down = 0;
        return FLIP_BOOT;
    }
    uint8_t src = 0;
    if (imu_read_d6d(&src) != ESP_OK) {     /* also clears the latched INT1 */
        s_t_down = 0;
        return FLIP_BOOT;                   /* IMU problem: don't lock the user out */
    }
    int64_t t = now_us();
    if (!ext1 || !(src & IMU_D6D_IA)) {     /* timer expired (gesture not completed) */
        s_t_down = 0;
        return FLIP_SLEEP;
    }
    if (src & FACE_DOWN) {
        s_t_down = t;
        return FLIP_SLEEP_ARMED;            /* wait up to the window for face up */
    }
    if ((src & FACE_UP) && s_t_down && (t - s_t_down) < FLIP_WINDOW_US) {
        s_t_down = 0;
        ESP_LOGI(TAG, "flip gesture -> wake up");
        return FLIP_BOOT;
    }
    s_t_down = 0;
    return FLIP_SLEEP;
}

void flip_sleep(flip_result_t r)
{
    board_enter_deep_sleep(r == FLIP_SLEEP_ARMED ? (uint64_t)(FLIP_WINDOW_US * 12 / 10) : 0);
}

esp_err_t flip_prepare_sleep(void)
{
    s_t_down = 0;
    return imu_config_flip_wake();
}
