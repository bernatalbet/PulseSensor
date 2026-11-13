idf_component_register(SRCS "leds.c"
                       INCLUDE_DIRS "include"
                       PRIV_REQUIRES board esp_driver_ledc esp_timer freertos)
