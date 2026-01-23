idf_component_register(SRCS "audio_player.cpp"
                    INCLUDE_DIRS "include"
                    REQUIRES minimp3 ui espressif__esp-dsp esp_driver_i2s esp_driver_gpio log freertos heap esp_common)
