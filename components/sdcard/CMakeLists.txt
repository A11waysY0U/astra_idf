idf_component_register(SRCS "sd_card.cpp"
                    INCLUDE_DIRS "include"
                    REQUIRES esp_driver_gpio esp_driver_sdmmc sdmmc fatfs vfs log)
