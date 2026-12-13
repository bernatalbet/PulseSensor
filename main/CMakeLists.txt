idf_component_register(SRCS "proto_args.c" "app_main.c" "sys.c" "proto.c" "proto_args.c" "console_usb.c" "sense.c" "stream.c" "ctrl.c" "flip.c" "link_wifi.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES board pbus motor battery leds imu lps28dfw tmag5273
                                     esp_driver_gpio esp_driver_usb_serial_jtag vfs esp_app_format
                                     esp_timer esp_driver_gptimer nvs_flash esp_wifi esp_netif esp_event lwip freertos log)
