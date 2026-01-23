idf_component_register(SRCS "st7735.cpp"
                    INCLUDE_DIRS "include"
                    REQUIRES esp_driver_gpio esp_driver_spi esp_common freertos heap)
