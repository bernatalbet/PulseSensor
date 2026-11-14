idf_component_register(SRCS "battery.c"
                       INCLUDE_DIRS "include"
                       PRIV_REQUIRES board esp_adc esp_driver_gpio esp_rom log freertos nvs_flash)
