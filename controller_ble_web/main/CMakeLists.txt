idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES bt esp_hid nvs_flash esp_wifi esp_event esp_http_server esp_netif)
