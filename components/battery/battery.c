#include "battery.h"
#include "board_pins.h"

#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_rom_sys.h"
#include "esp_log.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "batt";

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_cali;
static adc_channel_t s_ch;
static SemaphoreHandle_t s_lock;
static int32_t s_gain_ppm = 1000000;

#define NVS_NS      "bat"
#define NVS_KEY     "gain_ppm"

static esp_err_t gain_save(int32_t ppm)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_i32(h, NVS_KEY, ppm);
        if (err == ESP_OK) {
            err = nvs_commit(h);
        }
        nvs_close(h);
    }
    return err;
}

esp_err_t battery_init(void)
{
    s_lock = xSemaphoreCreateMutex();

    adc_unit_t unit;
    ESP_ERROR_CHECK(adc_oneshot_io_to_channel(PIN_BATT_ADC, &unit, &s_ch));

    adc_oneshot_unit_init_cfg_t uc = {.unit_id = unit};
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&uc, &s_adc));

    adc_oneshot_chan_cfg_t cc = {.atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT};
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, s_ch, &cc));

    adc_cali_curve_fitting_config_t kc = {
        .unit_id = unit,
        .chan = s_ch,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&kc, &s_cali) != ESP_OK) {
        ESP_LOGW(TAG, "no ADC calibration in eFuse, using raw scaling");
        s_cali = NULL;
    }

    nvs_handle_t h;
    int32_t g;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_i32(h, NVS_KEY, &g) == ESP_OK &&
            g > 1000000 - BATT_CAL_MAX && g < 1000000 + BATT_CAL_MAX) {
            s_gain_ppm = g;
        }
        nvs_close(h);
    }
    ESP_LOGI(TAG, "gain %ld ppm", (long)s_gain_ppm);
    return ESP_OK;
}

esp_err_t battery_read_mv(int *vbat_mv, int *raw_avg)
{
    int sum = 0, raw = 0;
    xSemaphoreTake(s_lock, portMAX_DELAY);

    gpio_set_level(PIN_BATT_GATE, 0);               /* P-MOS on */
    esp_rom_delay_us(BATT_SETTLE_US);
    esp_err_t err = ESP_OK;
    for (int i = 0; i < BATT_SAMPLES && err == ESP_OK; i++) {
        err = adc_oneshot_read(s_adc, s_ch, &raw);
        sum += raw;
    }
    gpio_set_level(PIN_BATT_GATE, 1);               /* P-MOS off (gate back to VBAT) */

    xSemaphoreGive(s_lock);
    if (err != ESP_OK) {
        return err;
    }

    int avg = sum / BATT_SAMPLES, mv = 0;
    if (s_cali) {
        adc_cali_raw_to_voltage(s_cali, avg, &mv);
    } else {
        mv = avg * 3100 / 4095;
    }
    if (raw_avg) {
        *raw_avg = avg;
    }
    int64_t v = (int64_t)mv * BATT_DIVIDER_NUM * s_gain_ppm;
    *vbat_mv = (int)((v + BATT_DIVIDER_DEN * 500000LL) / (BATT_DIVIDER_DEN * 1000000LL));
    return ESP_OK;
}

int32_t battery_gain_ppm(void) { return s_gain_ppm; }

esp_err_t battery_calibrate(int measured_mv, int ref_mv, bool auto_mode)
{
    if (measured_mv <= 0 || ref_mv <= 0) {
        return ESP_ERR_INVALID_ARG;
    }
    int64_t err_ppm = ((int64_t)measured_mv - ref_mv) * 1000000 / ref_mv;
    int32_t g = (int32_t)((int64_t)s_gain_ppm * ref_mv / measured_mv);
    if (err_ppm <= -BATT_CAL_MAX || err_ppm >= BATT_CAL_MAX ||
        g <= 1000000 - BATT_CAL_MAX || g >= 1000000 + BATT_CAL_MAX) {
        ESP_LOGW(TAG, "cal rejected: read %d mV, ref %d mV", measured_mv, ref_mv);
        return ESP_ERR_INVALID_ARG;
    }
    if (auto_mode && err_ppm > -BATT_CAL_DEADBAND && err_ppm < BATT_CAL_DEADBAND) {
        ESP_LOGI(TAG, "cal check ok: read %d mV, ref %d mV", measured_mv, ref_mv);
        return ESP_ERR_INVALID_STATE;
    }
    ESP_LOGI(TAG, "cal: read %d mV, ref %d mV, gain %ld -> %ld ppm", measured_mv, ref_mv,
             (long)s_gain_ppm, (long)g);
    s_gain_ppm = g;
    esp_err_t e = gain_save(g);
    if (e != ESP_OK) {
        ESP_LOGW(TAG, "gain not saved: %s", esp_err_to_name(e));
    }
    return ESP_OK;
}

esp_err_t battery_cal_reset(void)
{
    s_gain_ppm = 1000000;
    return gain_save(s_gain_ppm);
}
