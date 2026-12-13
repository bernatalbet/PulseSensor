#include "sys.h"

#include "board_power.h"
#include "board_pins.h"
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
#include "freertos/semphr.h"

static const char *TAG = "sys";

/* Thresholds from docs/System.md */
#define VBAT_LOW_MV         3500
#define VBAT_SHUTDOWN_MV    3300    /* buck near dropout: shut down */
#define SHUTDOWN_SECONDS    10      /* consecutive low readings */

/* Battery auto-calibration at charge termination (CHG low -> high). While CHG
 * is low the last readings are kept; at termination the charger was in its CV
 * phase, so they read the regulation voltage (current ~ I_TERM, tiny drop). */
#define CAL_WIN_S           10      /* readings averaged before the edge */
#define CAL_MAX_SPREAD_MV   20      /* CV phase: flat */
#define CAL_MIN_CHARGE_S    120     /* ignore short charge blips */

static volatile int s_vbat_mv;
static volatile bool s_led_auto = true;
static volatile uint32_t s_timeout_s = 30;      /* no host, no USB -> deep sleep (a flip wakes it again) */
static volatile int64_t s_active_us;            /* last time something kept us awake */
static volatile bool s_sleep_req;

/* The rail is switched from console/WiFi commands and from the supervisor
 * (USB plug/unplug), so the on/off sequences must not interleave. */
static SemaphoreHandle_t s_rail_lock;
static portMUX_TYPE s_rail_mux = portMUX_INITIALIZER_UNLOCKED;

static void rail_lock(void)
{
    if (!s_rail_lock) {
        SemaphoreHandle_t m = xSemaphoreCreateMutex();
        taskENTER_CRITICAL(&s_rail_mux);
        if (!s_rail_lock) {
            s_rail_lock = m;
            m = NULL;
        }
        taskEXIT_CRITICAL(&s_rail_mux);
        if (m) {
            vSemaphoreDelete(m);
        }
    }
    xSemaphoreTake(s_rail_lock, portMAX_DELAY);
}

static void rail_unlock(void) { xSemaphoreGive(s_rail_lock); }

void sys_rail_on(void)
{
    rail_lock();
    if (board_rail_is_on()) {
        rail_unlock();
        return;
    }
    pbus_park();                    /* SCL low while the rail ramps */
    board_rail_set(true);
    vTaskDelay(pdMS_TO_TICKS(RAIL_RAMP_MS));  /* slow P-MOS turn-on (gate RC) */
    pbus_idle();                    /* SCL high, SDA released */
    vTaskDelay(pdMS_TO_TICKS(20));  /* LPS28DFW / TMAG5273 boot time */
    pbus_recover();
    motor_enable(true);             /* motors start in coast */
    char rep[96];
    if (sense_configure(rep, sizeof(rep)) != ESP_OK) {
        ESP_LOGW(TAG, "sensor config incomplete: %s", rep);
    }
    rail_unlock();
}

#define PARK_TIMEOUT_MS     8000

/* Arms to the top (lowest cord tension) on every fully calibrated branch, so the
 * device never powers down with an arm pressing. Needs the rail; runs the sampling
 * (and so the control loop) itself if it is not running. Caller holds the rail lock. */
static void park_locked(void)
{
    if (!board_rail_is_on()) {
        return;
    }
    bool started = false;
    if (!sense_running()) {
        if (sense_start() != ESP_OK) {
            return;
        }
        started = true;
    }
    uint8_t mask = ctrl_park_begin();
    if (mask) {
        ESP_LOGI(TAG, "parking arms (branches 0x%x)", mask);
        int64_t t0 = esp_timer_get_time();
        uint8_t left;
        while ((left = ctrl_park_pending(mask)) && esp_timer_get_time() - t0 < PARK_TIMEOUT_MS * 1000LL) {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        if (left) {
            ESP_LOGW(TAG, "park: branches 0x%x did not reach the top", left);
        }
    }
    ctrl_stop_all();
    if (started) {
        sense_stop();
    }
}

void sys_park(void)
{
    rail_lock();
    park_locked();
    rail_unlock();
}

void sys_rail_off(void)
{
    rail_lock();
    park_locked();                  /* never leave an arm down */
    stream_stop();
    ctrl_all_idle();
    sense_stop();                   /* no bus traffic once the rail drops */
    motor_enable(false);            /* inputs low, commands locked */
    pbus_park();                    /* SCL low */
    board_rail_set(false);
    rail_unlock();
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
 *   USB present, charging (BQ24040 CHG low)     red breathing
 *   USB present, charged, no host               green breathing
 *   otherwise: no host = steady, host = blink, streaming = flash;
 *              green, or red when VBAT < 3.5 V (USB absent) */
static void update_leds(void)
{
    int v = s_vbat_mv;
    bool usb = board_usb_present();
    bool host = sys_host_connected();
    bool streaming = stream_active();
    if (usb && board_charging()) {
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

/* Called once per second with a fresh reading. */
static void cal_track(int mv, bool usb)
{
    static int hist[CAL_WIN_S], n, charge_s, pending_avg;
    static bool was_charging, pending;

    bool en = board_charge_is_enabled();
    bool charging = usb && en && board_charging();

    /* Confirm on the next tick that USB and charge-enable are still there:
     * unplugging or our own TS inhibit also releases CHG. */
    if (pending) {
        pending = false;
        if (usb && en && !charging) {
            battery_calibrate(pending_avg, BATT_VREG_MV, true);
        }
    }
    if (charging) {
        if (mv > 0) {
            hist[n % CAL_WIN_S] = mv;
            n++;
        }
        charge_s++;
    } else {
        if (was_charging && usb && en && charge_s >= CAL_MIN_CHARGE_S && n >= CAL_WIN_S) {
            int lo = hist[0], hi = hist[0], sum = 0;
            for (int i = 0; i < CAL_WIN_S; i++) {
                lo = hist[i] < lo ? hist[i] : lo;
                hi = hist[i] > hi ? hist[i] : hi;
                sum += hist[i];
            }
            if (hi - lo <= CAL_MAX_SPREAD_MV) {
                pending_avg = (sum + CAL_WIN_S / 2) / CAL_WIN_S;
                pending = true;
            } else {
                ESP_LOGW(TAG, "charge done but VBAT not flat (%d..%d mV): no cal", lo, hi);
            }
        }
        n = 0;
        charge_s = 0;
    }
    was_charging = charging;
}

static void sys_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    int low_count = 0;
    bool usb_prev = false;          /* USB present at boot counts as a plug-in */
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
        cal_track(mv, usb);
        /* Rail policy: with USB there is no battery to save, so the sensors stay
         * powered (a manual "rail off" holds until the next plug-in). On battery
         * the rail is on only while something uses it, and always off in sleep. */
        if (usb && !usb_prev) {
            ESP_LOGI(TAG, "USB present: sensor rail on");
            sys_rail_on();
        } else if (!usb && usb_prev) {
            console_usb_unplugged();        /* a stream to nobody would keep the device awake */
            if (!link_wifi_client_connected() && !stream_active()) {
                ESP_LOGI(TAG, "USB removed: sensor rail off");
                sys_rail_off();
            }
        }
        usb_prev = usb;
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
