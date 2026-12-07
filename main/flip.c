/*
 * Flip-to-wake gesture: face up -> face down -> face up within FLIP_WINDOW_US.
 *
 * In deep sleep the LSM6DSV raises INT1 (latched) on every 6D orientation change.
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
#include "esp_system.h"

#include "board_pins.h"

static const char *TAG = "flip";

#define FLIP_WINDOW_US  1000000LL
/* Orientation bits of the device's "looking up" position. On rev 1 the IMU's
 * Z axis points down when the device faces up. */
#define FACE_UP         IMU_D6D_ZL
#define FACE_DOWN       IMU_D6D_ZH

static RTC_DATA_ATTR int64_t s_t_down;     /* RTC time of the face-down event, 0 = none */
static bool s_cold;                         /* IMU just powered up: not in flip-wake mode yet */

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
    if (board_usb_present()) {
        s_t_down = 0;
        return FLIP_BOOT;
    }
    if (!ext1 && !timer) {
        s_t_down = 0;
        /* Power-on without USB = battery just connected (the device is otherwise
         * always powered): go straight to flip-wake sleep. A brownout is treated
         * the same way. Panics, watchdogs and esp_restart() still boot. */
        esp_reset_reason_t rr = esp_reset_reason();
        if (rr == ESP_RST_POWERON || rr == ESP_RST_BROWNOUT) {
            ESP_LOGI(TAG, "%s on battery -> flip-wake sleep",
                     rr == ESP_RST_POWERON ? "power-on" : "brownout");
            s_cold = true;
            return FLIP_SLEEP;
        }
        return FLIP_BOOT;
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
    if (s_cold && flip_prepare_sleep() != ESP_OK) {
        ESP_LOGW(TAG, "IMU flip wake not configured: only USB can wake the device");
    }
    board_enter_deep_sleep(r == FLIP_SLEEP_ARMED ? (uint64_t)(FLIP_WINDOW_US * 12 / 10) : 0);
}

esp_err_t flip_prepare_sleep(void)
{
    s_t_down = 0;
    return imu_config_flip_wake();
}
