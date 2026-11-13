idf_component_register(SRCS "motor.c"
                       INCLUDE_DIRS "include"
                       REQUIRES board
                       PRIV_REQUIRES esp_driver_mcpwm esp_timer log freertos)
