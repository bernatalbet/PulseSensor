#include "battery.h"
#include "board_pins.h"

#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_rom_sys.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "batt";

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_cali;
static adc_channel_t s_ch;
static SemaphoreHandle_t s_lock;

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
    *vbat_mv = mv * BATT_DIVIDER_NUM / BATT_DIVIDER_DEN;
    return ESP_OK;
}
