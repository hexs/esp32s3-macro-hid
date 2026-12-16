idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES usb bt esp_hid nvs_flash driver)
