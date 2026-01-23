idf_component_register(SRCS "main.cpp"
                    INCLUDE_DIRS "."
                    REQUIRES st7735 ui audio sdcard
                    PRIV_REQUIRES log freertos esp_timer esp_driver_gpio)
