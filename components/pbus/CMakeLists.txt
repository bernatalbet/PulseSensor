idf_component_register(SRCS "pbus.c"
                       INCLUDE_DIRS "include"
                       REQUIRES board esp_driver_gpio
                       PRIV_REQUIRES esp_hw_support esp_rom freertos soc)
