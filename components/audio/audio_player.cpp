#include "audio_player.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <string>

#define MINIMP3_IMPLEMENTATION
#define MINIMP3_NO_STDIO
#include "minimp3.h"

#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "audio_player";

static UiState *g_ui_state = nullptr;
static i2s_chan_handle_t g_i2s_handle = NULL;
static const char *g_mount_path = nullptr;

static void audio_task(void *arg)
{
    const size_t MP3_BUF_SIZE = 4096;
    uint8_t *mp3_buf = (uint8_t *)heap_caps_malloc(MP3_BUF_SIZE, MALLOC_CAP_SPIRAM);
    if (!mp3_buf) {
        mp3_buf = (uint8_t *)malloc(MP3_BUF_SIZE);
    }
    
    int16_t *pcm_buf = (int16_t *)heap_caps_malloc(MINIMP3_MAX_SAMPLES_PER_FRAME * sizeof(int16_t), MALLOC_CAP_DMA);
    
    mp3dec_t mp3d;
    mp3dec_frame_info_t info;
    
    while (true) {
        if (g_ui_state && g_ui_state->playing && !g_ui_state->current_filename.empty()) {
            std::string filepath = std::string(g_mount_path ? g_mount_path : "") + "/" + g_ui_state->current_filename;
            FILE *f = fopen(filepath.c_str(), "rb");
            if (f) {
                ESP_LOGI(TAG, "Playing %s", filepath.c_str());
                
                fseek(f, 0, SEEK_END);
                long file_size = ftell(f);
                fseek(f, 0, SEEK_SET);
                
                mp3dec_init(&mp3d);
                
                int bytes_in_buf = 0;
                int current_sample_rate = 0;
                bool is_eof = false;
                
                while (g_ui_state && g_ui_state->playing) {
                    if (bytes_in_buf < MP3_BUF_SIZE && !is_eof) {
                        size_t to_read = MP3_BUF_SIZE - bytes_in_buf;
                        size_t read = fread(mp3_buf + bytes_in_buf, 1, to_read, f);
                        if (read > 0) {
                            bytes_in_buf += read;
                        } else {
                            is_eof = true;
                        }
                    }
                    
                    if (bytes_in_buf == 0 && is_eof) {
                        break;
                    }
                    
                    int samples = mp3dec_decode_frame(&mp3d, mp3_buf, bytes_in_buf, pcm_buf, &info);
                    
                    if (samples > 0) {
                        if (info.hz != current_sample_rate && info.hz > 0) {
                            ESP_LOGI(TAG, "Sample rate change: %d Hz, Channels: %d", info.hz, info.channels);
                            i2s_std_clk_config_t clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG((uint32_t)info.hz);
                            esp_err_t err = i2s_channel_disable(g_i2s_handle);
                            if (err == ESP_OK) {
                                err = i2s_channel_reconfig_std_clock(g_i2s_handle, &clk_cfg);
                                if (err == ESP_OK) {
                                    err = i2s_channel_enable(g_i2s_handle);
                                }
                            }
                            if (err != ESP_OK) {
                                ESP_LOGE(TAG, "I2S reconfig failed: 0x%x", err);
                            }
                            current_sample_rate = info.hz;
                        }
                        
                        if (g_ui_state->volume != 100) {
                            int32_t vol = g_ui_state->volume;
                            int num_samples = samples * info.channels;
                            for (int i = 0; i < num_samples; i++) {
                                int32_t val = (int32_t)pcm_buf[i] * vol / 100;
                                if (val > 32767) val = 32767;
                                else if (val < -32768) val = -32768;
                                pcm_buf[i] = (int16_t)val;
                            }
                        }

                        size_t bytes_to_write = samples * info.channels * sizeof(int16_t);
                        
                        size_t bytes_written = 0;
                        if (g_i2s_handle) {
                            i2s_channel_write(g_i2s_handle, pcm_buf, bytes_to_write, &bytes_written, 1000);
                        }
                        
                        if (samples > 8) {
                             for(int i=0; i<8; i++) {
                                 int16_t val = pcm_buf[i * info.channels];
                                 g_ui_state->vu[i] = (uint8_t)(abs(val) / 128);
                             }
                        }
                    }
                    
                    if (info.frame_bytes > 0) {
                        if (info.frame_bytes <= bytes_in_buf) {
                            memmove(mp3_buf, mp3_buf + info.frame_bytes, bytes_in_buf - info.frame_bytes);
                            bytes_in_buf -= info.frame_bytes;
                        } else {
                            bytes_in_buf = 0;
                        }
                    } else if (samples == 0) {
                        if (bytes_in_buf > 0 && !is_eof) {
                             memmove(mp3_buf, mp3_buf + 1, bytes_in_buf - 1);
                             bytes_in_buf--;
                        } else if (is_eof && bytes_in_buf < MP3_BUF_SIZE) {
                             break;
                        }
                    }

                    long pos = ftell(f) - bytes_in_buf;
                    if (pos < 0) pos = 0;
                    if (file_size > 0) {
                        g_ui_state->progress = (float)pos / (float)file_size;
                    } else {
                        g_ui_state->progress = 0.0f;
                    }
                }
                
                fclose(f);
                ESP_LOGI(TAG, "Finished playing %s", filepath.c_str());
                
                if (g_ui_state->playing && !g_ui_state->files.empty()) {
                    g_ui_state->current_file_index++;
                    if (g_ui_state->current_file_index >= (int)g_ui_state->files.size()) {
                        g_ui_state->current_file_index = 0;
                    }
                    g_ui_state->current_filename = g_ui_state->files[g_ui_state->current_file_index];
                    vTaskDelay(pdMS_TO_TICKS(500));
                } else {
                     g_ui_state->playing = false;
                     g_ui_state->progress = 0;
                }
                
            } else {
                ESP_LOGE(TAG, "Failed to open file %s", filepath.c_str());
                g_ui_state->playing = false;
                vTaskDelay(pdMS_TO_TICKS(1000));
            }
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    
    if (mp3_buf) free(mp3_buf);
    if (pcm_buf) free(pcm_buf);
    vTaskDelete(NULL);
}

i2s_chan_handle_t audio_init_i2s(const AudioPins &pins)
{
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    i2s_chan_handle_t tx_handle;
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &tx_handle, NULL));

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(44100),
        .slot_cfg = I2S_STD_MSB_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = (gpio_num_t)pins.bck,
            .ws = (gpio_num_t)pins.lrck,
            .dout = (gpio_num_t)pins.din,
            .din = I2S_GPIO_UNUSED,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };
    
    gpio_config_t io_conf = {};
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pin_bit_mask = (1ULL << pins.mute);
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    gpio_config(&io_conf);
    gpio_set_level((gpio_num_t)pins.mute, 1); 

    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_handle, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(tx_handle));
    
    ESP_LOGI(TAG, "I2S initialized");
    return tx_handle;
}

void audio_start_task(UiState *ui_state, i2s_chan_handle_t i2s_handle, const char *mount_path)
{
    g_ui_state = ui_state;
    g_i2s_handle = i2s_handle;
    g_mount_path = mount_path;
    xTaskCreate(audio_task, "audio_task", 1024 * 32, NULL, 5, NULL);
}
