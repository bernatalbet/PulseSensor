idf_component_register(SRCS "board_power.c"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_driver_gpio esp_hw_support esp_system
                       PRIV_REQUIRES log)
