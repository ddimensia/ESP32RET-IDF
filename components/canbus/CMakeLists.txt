idf_component_register(SRCS "canbus.c"
                       INCLUDE_DIRS "include"
                       REQUIRES can_proto esp_driver_twai esp_driver_gpio esp_driver_spi
                       PRIV_REQUIRES esp_timer espressif__esp_twai_mcp2515)
