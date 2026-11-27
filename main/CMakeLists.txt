idf_component_register(SRCS "main.c" "settings.c" "link.c" "port.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES canbus can_proto nvs_flash esp_driver_usb_serial_jtag esp_timer)
