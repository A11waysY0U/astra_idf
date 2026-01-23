idf_component_register(SRCS "audio_player.cpp"
                    INCLUDE_DIRS "include"
                    REQUIRES ui espressif__esp-dsp espressif__esp_audio_codec esp_driver_i2s esp_driver_gpio log freertos heap esp_common)
