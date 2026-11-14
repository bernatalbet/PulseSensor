#include "board_power.h"
#include "board_pins.h"

#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_log.h"

static const char *TAG = "board";

static bool s_rail_on;
static bool s_charge_en = true;

/* Pins that are held during deep sleep and must be re-configured before
 * releasing the hold on wake-up. */
static const int s_held_outputs_low[] = {
    PIN_PBUS_SCL,
    PIN_M1_L, PIN_M1_R, PIN_M2_L, PIN_M2_R, PIN_M3_L, PIN_M3_R,
#if LED_ACTIVE_HIGH
    PIN_LED_G, PIN_LED_R,
#endif
};
static const int s_held_outputs_high[] = {
    PIN_VCC_EN,
    PIN_BATT_GATE,
#if !LED_ACTIVE_HIGH
    PIN_LED_G, PIN_LED_R,
#endif
};

#define ARRAY_LEN(a) (sizeof(a) / sizeof((a)[0]))

static void cfg_output(int pin, int level)
{
    /* Set the level before switching to output and before releasing a hold,
     * so the pad never glitches. */
    gpio_set_level(pin, level);
    gpio_config_t c = {
        .pin_bit_mask = 1ULL << pin,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&c);
    gpio_set_level(pin, level);
    gpio_hold_dis(pin);
}

static void cfg_input(uint64_t mask)
{
    gpio_config_t c = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&c);
}

void board_early_init(void)
{
    /* 1. Sensor rail OFF first (ext. 200k pull-up and the gate-source 1 uF
     *    already keep it off through power-up and reset). */
    cfg_output(PIN_VCC_EN, 1);
    s_rail_on = false;

    /* 2. Everything that could back-power the unpowered rail -> low. */
    for (size_t i = 0; i < ARRAY_LEN(s_held_outputs_low); i++) {
        cfg_output(s_held_outputs_low[i], 0);
    }
    for (size_t i = 0; i < ARRAY_LEN(s_held_outputs_high); i++) {
        cfg_output(s_held_outputs_high[i], 1);
    }

    /* 3. Wake inputs (no internal pulls: driven externally). */
    if (rtc_gpio_is_valid_gpio(PIN_ACCEL_WU)) {
        rtc_gpio_deinit(PIN_ACCEL_WU);
    }
    if (rtc_gpio_is_valid_gpio(PIN_USB_PRESENT)) {
        rtc_gpio_deinit(PIN_USB_PRESENT);
    }
    cfg_input((1ULL << PIN_ACCEL_WU) | (1ULL << PIN_USB_PRESENT));

    /* 4. Charger TS: Hi-Z, no pulls (a pull would shift the TS voltage). */
    gpio_reset_pin(PIN_BAT_CHG_EN);
    gpio_set_direction(PIN_BAT_CHG_EN, GPIO_MODE_DISABLE);
    gpio_set_pull_mode(PIN_BAT_CHG_EN, GPIO_FLOATING);
    s_charge_en = true;

    /* 5. Charger CHG (open-drain, low = charging). Internal pull-up: it only
     *    draws current while the charger is active, i.e. from VBUS. */
    gpio_config_t chg = {
        .pin_bit_mask = 1ULL << PIN_BAT_CHG,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&chg);

    /* 6. Release the global deep-sleep hold for digital pads. */
    gpio_deep_sleep_hold_dis();
}

void board_rail_set(bool on)
{
    /* The gate RC makes the rail ramp over ~RAIL_RAMP_MS (both directions):
     * callers must wait before driving switched-rail inputs high. */
    gpio_set_level(PIN_VCC_EN, on ? 0 : 1);
    s_rail_on = on;
    ESP_LOGI(TAG, "sensor rail %s", on ? "ON" : "OFF");
}

bool board_rail_is_on(void) { return s_rail_on; }

bool board_usb_present(void) { return gpio_get_level(PIN_USB_PRESENT) != 0; }

bool board_accel_wu(void) { return gpio_get_level(PIN_ACCEL_WU) != 0; }

void board_charge_enable(bool en)
{
    if (en) {
        gpio_set_direction(PIN_BAT_CHG_EN, GPIO_MODE_DISABLE);
    } else {
        gpio_set_level(PIN_BAT_CHG_EN, 0);
        gpio_set_direction(PIN_BAT_CHG_EN, GPIO_MODE_OUTPUT);
        gpio_set_level(PIN_BAT_CHG_EN, 0);
    }
    s_charge_en = en;
}

bool board_charge_is_enabled(void) { return s_charge_en; }

bool board_charging(void) { return gpio_get_level(PIN_BAT_CHG) == 0; }

const char *board_wake_cause_str(void)
{
    uint32_t causes = esp_sleep_get_wakeup_causes();
    if (causes & (1UL << ESP_SLEEP_WAKEUP_EXT1)) {
        uint64_t st = esp_sleep_get_ext1_wakeup_status();
        if (st & (1ULL << PIN_USB_PRESENT)) {
            return (st & (1ULL << PIN_ACCEL_WU)) ? "usb+accel" : "usb";
        }
        if (st & (1ULL << PIN_ACCEL_WU)) {
            return "accel";
        }
        return "ext1";
    }
    if (causes & (1UL << ESP_SLEEP_WAKEUP_TIMER)) {
        return "timer";
    }
    return "none";
}

const char *board_reset_reason_str(void)
{
    switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "poweron";
    case ESP_RST_EXT:       return "ext";
    case ESP_RST_SW:        return "sw";
    case ESP_RST_PANIC:     return "panic";
    case ESP_RST_INT_WDT:   return "int_wdt";
    case ESP_RST_TASK_WDT:  return "task_wdt";
    case ESP_RST_WDT:       return "wdt";
    case ESP_RST_DEEPSLEEP: return "deepsleep";
    case ESP_RST_BROWNOUT:  return "brownout";
    case ESP_RST_USB:       return "usb";
    case ESP_RST_JTAG:      return "jtag";
    default:                return "other";
    }
}

void board_enter_deep_sleep(uint64_t timer_us)
{
    /* Rail off, everything into its safe level, then latch the pads. */
    board_rail_set(false);

    for (size_t i = 0; i < ARRAY_LEN(s_held_outputs_low); i++) {
        /* Detach peripherals (MCPWM, LEDC) and drive plain GPIO low. */
        cfg_output(s_held_outputs_low[i], 0);
        gpio_hold_en(s_held_outputs_low[i]);
    }
    for (size_t i = 0; i < ARRAY_LEN(s_held_outputs_high); i++) {
        cfg_output(s_held_outputs_high[i], 1);
        gpio_hold_en(s_held_outputs_high[i]);
    }
    /* SCL (GPIO33) is a digital pad: needs the global deep-sleep hold. */
    gpio_deep_sleep_hold_en();

    const uint64_t wake_mask = (1ULL << PIN_ACCEL_WU) | (1ULL << PIN_USB_PRESENT);
    rtc_gpio_pullup_dis(PIN_ACCEL_WU);
    rtc_gpio_pulldown_dis(PIN_ACCEL_WU);
    rtc_gpio_pullup_dis(PIN_USB_PRESENT);
    rtc_gpio_pulldown_dis(PIN_USB_PRESENT);
    ESP_ERROR_CHECK(esp_sleep_enable_ext1_wakeup_io(wake_mask, ESP_EXT1_WAKEUP_ANY_HIGH));

    if (timer_us) {
        esp_sleep_enable_timer_wakeup(timer_us);
    }
    if (board_usb_present() || board_accel_wu()) {
        ESP_LOGW(TAG, "a wake source is already high -> will wake immediately");
    }
    ESP_LOGD(TAG, "entering deep sleep");
    esp_deep_sleep_start();
}
