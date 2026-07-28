idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_http_server esp_wifi nvs_flash esp_event esp_netif
                                esp_timer esp_psram esp_partition log)
