idf_component_register(SRCS "main.c" "vl53l0x.c" "ina226.c" "remote_debug.c"
                    INCLUDE_DIRS "."
                    REQUIRES esp_driver_gpio esp_driver_ledc esp_driver_i2c esp_driver_uart esp_timer
                              esp_wifi esp_event esp_netif nvs_flash mdns esp_https_ota esp_http_client app_update)
