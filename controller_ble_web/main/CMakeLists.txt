idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    EMBED_TXTFILES "web/index.html" "web/style.css" "web/app.js"
                    REQUIRES bt esp_hid nvs_flash esp_wifi esp_coex esp_event esp_http_server esp_netif)
