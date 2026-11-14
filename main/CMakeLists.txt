idf_component_register(SRCS "app_main.c" "sys.c" "proto.c" "console_usb.c" "sense.c" "stream.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES board pbus motor battery leds imu lps28dfw tmag5273
                                     esp_driver_gpio esp_driver_usb_serial_jtag vfs esp_app_format
                                     esp_timer esp_driver_gptimer freertos log)
