#include "audio_player.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <string>
#include <algorithm>
#include <cctype>
#include <math.h>

#include "driver/gpio.h"
#include "esp_dsp.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "decoder/esp_audio_dec_default.h"
#include "simple_dec/esp_audio_simple_dec.h"

static const char *TAG = "audio_player";

static UiState *g_ui_state = nullptr;
static i2s_chan_handle_t g_i2s_handle = NULL;
static const char *g_mount_path = nullptr;

static std::string file_ext_lower(const std::string &name)
{
    size_t dot = name.find_last_of('.');
    if (dot == std::string::npos) {
        return "";
    }
    std::string ext = name.substr(dot);
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return (char)std::tolower(c); });
    return ext;
}

static esp_audio_simple_dec_type_t select_dec_type(const std::string &name)
{
    std::string ext = file_ext_lower(name);
    if (ext == ".flac" || ext == ".fla") {
        return ESP_AUDIO_SIMPLE_DEC_TYPE_FLAC;
    }
    return ESP_AUDIO_SIMPLE_DEC_TYPE_MP3;
}

static const char *dec_type_name(esp_audio_simple_dec_type_t type)
{
    switch (type) {
    case ESP_AUDIO_SIMPLE_DEC_TYPE_FLAC:
        return "flac";
    case ESP_AUDIO_SIMPLE_DEC_TYPE_MP3:
        return "mp3";
    default:
        return "unknown";
    }
}

static void apply_requested_track(UiState *st)
{
    if (!st || !st->track_change_requested) {
        return;
    }
    int idx = (int)st->requested_file_index;
    int n = (int)st->files.size();
    if (n <= 0 || idx < 0 || idx >= n) {
        st->requested_file_index = -1;
        st->track_change_requested = false;
        return;
    }
    st->current_file_index = idx;
    st->current_filename = st->files[idx];
    st->progress = 0.0f;
    st->requested_file_index = -1;
    st->track_change_requested = false;
}

static void update_vu_fft(UiState *st, const int16_t *pcm, int samples, int channels, int sample_rate)
{
    if (!st || !pcm || samples <= 0 || channels <= 0) {
        return;
    }

    constexpr int kFftN = 256;
    static bool s_fft_inited = false;
    static __attribute__((aligned(16))) float s_window[kFftN];
    static __attribute__((aligned(16))) float s_fft[kFftN * 2];
    static __attribute__((aligned(16))) float s_ring[kFftN];
    static int s_ring_pos = 0;
    static int s_ring_count = 0;
    static int s_since_fft = 0;

    if (!s_fft_inited) {
        if (dsps_fft2r_init_fc32(nullptr, kFftN) == ESP_OK) {
            dsps_wind_hann_f32(s_window, kFftN);
            s_fft_inited = true;
        } else {
            return;
        }
    }

    for (int i = 0; i < samples; i++) {
        int32_t acc = 0;
        for (int ch = 0; ch < channels; ch++) {
            acc += pcm[i * channels + ch];
        }
        float mono = (float)acc / (float)(channels * 32768.0f);
        s_ring[s_ring_pos] = mono;
        s_ring_pos++;
        if (s_ring_pos >= kFftN) {
            s_ring_pos = 0;
        }
        if (s_ring_count < kFftN) {
            s_ring_count++;
        }
        s_since_fft++;
    }

    if (s_ring_count < kFftN) {
        return;
    }
    if (s_since_fft < (kFftN / 2)) {
        return;
    }
    s_since_fft = 0;

    for (int i = 0; i < kFftN; i++) {
        int idx = s_ring_pos + i;
        if (idx >= kFftN) {
            idx -= kFftN;
        }
        float v = s_ring[idx] * s_window[i];
        s_fft[i * 2 + 0] = v;
        s_fft[i * 2 + 1] = 0.0f;
    }

    dsps_fft2r_fc32(s_fft, kFftN);
    dsps_bit_rev_fc32(s_fft, kFftN);

    constexpr int kBands = 8;
    constexpr float kGain = 20.0f;
    int bins = kFftN / 2;

    static int s_band_sr = 0;
    static int s_band_start[kBands];
    static int s_band_end[kBands];

    int sr = sample_rate > 0 ? sample_rate : 44100;
    if (sr != s_band_sr) {
        float f_nyq = (float)sr * 0.5f;
        float f_min = 60.0f;
        if (f_nyq < 200.0f) {
            f_min = f_nyq * 0.02f;
        }
        if (f_min < 1.0f) {
            f_min = 1.0f;
        }
        float f_max = f_nyq;
        if (f_max <= f_min) {
            f_max = f_min + 1.0f;
        }

        float ratio = powf(f_max / f_min, 1.0f / (float)kBands);
        int prev_end = 0;
        for (int b = 0; b < kBands; b++) {
            float f0 = f_min * powf(ratio, (float)b);
            float f1 = f_min * powf(ratio, (float)(b + 1));
            int start = (int)lrintf(f0 * (float)kFftN / (float)sr);
            int end = (int)lrintf(f1 * (float)kFftN / (float)sr) - 1;

            if (start < 1) {
                start = 1;
            }
            if (end < 1) {
                end = 1;
            }
            if (start > (bins - 1)) {
                start = bins - 1;
            }
            if (end > (bins - 1)) {
                end = bins - 1;
            }

            if (start <= prev_end) {
                start = prev_end + 1;
                if (start > (bins - 1)) {
                    start = bins - 1;
                }
            }
            if (end < start) {
                end = start;
            }

            s_band_start[b] = start;
            s_band_end[b] = end;
            prev_end = end;
        }
        s_band_sr = sr;
    }

    for (int b = 0; b < kBands; b++) {
        int start = s_band_start[b];
        int end = s_band_end[b];

        float max_mag = 0.0f;
        for (int k = start; k <= end; k++) {
            float re = s_fft[k * 2 + 0];
            float im = s_fft[k * 2 + 1];
            float mag = sqrtf(re * re + im * im);
            if (mag > max_mag) {
                max_mag = mag;
            }
        }

        float norm = max_mag / (float)(kFftN / 2);
        norm = sqrtf(norm);
        int level = (int)(norm * 255.0f * kGain);
        if (level > 255) {
            level = 255;
        }
        if (level < 0) {
            level = 0;
        }

        int prev = (int)st->vu[b];
        int decayed = (prev * 220) / 255;
        st->vu[b] = (uint8_t)((level > decayed) ? level : decayed);
    }
}

static void audio_task(void *arg)
{
    const size_t INPUT_BUF_SIZE = 4096;
    uint8_t *input_buf = (uint8_t *)heap_caps_malloc(INPUT_BUF_SIZE, MALLOC_CAP_SPIRAM);
    if (!input_buf) {
        input_buf = (uint8_t *)malloc(INPUT_BUF_SIZE);
    }

    size_t pcm_buf_bytes = 16 * 1024;
    int16_t *pcm_buf = (int16_t *)heap_caps_malloc(pcm_buf_bytes, MALLOC_CAP_DMA);
    if (!pcm_buf) {
        pcm_buf = (int16_t *)malloc(pcm_buf_bytes);
    }
    
    while (true) {
        if (g_ui_state) {
            apply_requested_track(g_ui_state);
        }
        if (g_ui_state && g_ui_state->playing && !g_ui_state->current_filename.empty()) {
            std::string filepath = std::string(g_mount_path ? g_mount_path : "") + "/" + g_ui_state->current_filename;
            FILE *f = fopen(filepath.c_str(), "rb");
            if (f) {
                ESP_LOGI(TAG, "Playing %s", filepath.c_str());
                
                fseek(f, 0, SEEK_END);
                long file_size = ftell(f);
                fseek(f, 0, SEEK_SET);

                esp_audio_simple_dec_type_t dec_type = select_dec_type(g_ui_state->current_filename);
                esp_audio_simple_dec_cfg_t dec_cfg = {};
                dec_cfg.dec_type = dec_type;
                dec_cfg.dec_cfg = nullptr;
                dec_cfg.cfg_size = 0;
                dec_cfg.use_frame_dec = false;

                esp_audio_simple_dec_handle_t dec = nullptr;
                esp_audio_err_t dec_err = esp_audio_simple_dec_open(&dec_cfg, &dec);
                if (dec_err != ESP_AUDIO_ERR_OK) {
                    ESP_LOGE(TAG, "%s decoder open failed: %d", dec_type_name(dec_type), (int)dec_err);
                    fclose(f);
                    g_ui_state->playing = false;
                    vTaskDelay(pdMS_TO_TICKS(500));
                    continue;
                }
                
                int bytes_in_buf = 0;
                int current_sample_rate = 0;
                bool is_eof = false;
                bool ended_by_request = false;
                esp_audio_simple_dec_info_t info = {};
                bool info_ready = false;
                
                while (g_ui_state && g_ui_state->playing) {
                    if (g_ui_state->track_change_requested) {
                        ended_by_request = true;
                        break;
                    }
                    if (bytes_in_buf < INPUT_BUF_SIZE && !is_eof) {
                        size_t to_read = INPUT_BUF_SIZE - bytes_in_buf;
                        size_t read = fread(input_buf + bytes_in_buf, 1, to_read, f);
                        if (read > 0) {
                            bytes_in_buf += read;
                        } else {
                            is_eof = true;
                        }
                    }
                    
                    if (bytes_in_buf == 0 && is_eof) {
                        break;
                    }

                    esp_audio_simple_dec_raw_t raw = {};
                    raw.buffer = input_buf;
                    raw.len = (uint32_t)bytes_in_buf;
                    raw.eos = is_eof;
                    raw.consumed = 0;
                    raw.frame_recover = ESP_AUDIO_SIMPLE_DEC_RECOVERY_NONE;

                    esp_audio_simple_dec_out_t out = {};
                    out.buffer = (uint8_t *)pcm_buf;
                    out.len = (uint32_t)pcm_buf_bytes;
                    out.needed_size = 0;
                    out.decoded_size = 0;

                    dec_err = esp_audio_simple_dec_process(dec, &raw, &out);
                    if (dec_err == ESP_AUDIO_ERR_BUFF_NOT_ENOUGH && out.needed_size > 0) {
                        size_t new_bytes = (size_t)out.needed_size;
                        int16_t *new_buf = (int16_t *)heap_caps_malloc(new_bytes, MALLOC_CAP_DMA);
                        if (!new_buf) {
                            new_buf = (int16_t *)malloc(new_bytes);
                        }
                        if (!new_buf) {
                            ESP_LOGE(TAG, "PCM buffer alloc failed (%u)", (unsigned)out.needed_size);
                            break;
                        }
                        if (pcm_buf) {
                            free(pcm_buf);
                        }
                        pcm_buf = new_buf;
                        pcm_buf_bytes = new_bytes;
                        continue;
                    }

                    if (dec_err != ESP_AUDIO_ERR_OK) {
                        if (bytes_in_buf > 0 && !is_eof) {
                            memmove(input_buf, input_buf + 1, bytes_in_buf - 1);
                            bytes_in_buf--;
                        } else {
                            break;
                        }
                    }

                    if (raw.consumed > 0) {
                        if (raw.consumed <= (uint32_t)bytes_in_buf) {
                            memmove(input_buf, input_buf + raw.consumed, bytes_in_buf - (int)raw.consumed);
                            bytes_in_buf -= (int)raw.consumed;
                        } else {
                            bytes_in_buf = 0;
                        }
                    }

                    if (out.decoded_size > 0) {
                        if (!info_ready || (current_sample_rate == 0)) {
                            if (esp_audio_simple_dec_get_info(dec, &info) == ESP_AUDIO_ERR_OK) {
                                info_ready = true;
                            }
                        } else {
                            esp_audio_simple_dec_info_t tmp = {};
                            if (esp_audio_simple_dec_get_info(dec, &tmp) == ESP_AUDIO_ERR_OK) {
                                info = tmp;
                                info_ready = true;
                            }
                        }

                        if (!info_ready || info.bits_per_sample != 16 || (info.channel == 0) || (info.sample_rate == 0)) {
                            ESP_LOGE(TAG, "decoder info not ready or unsupported (sr=%u ch=%u bits=%u)",
                                     (unsigned)info.sample_rate, (unsigned)info.channel, (unsigned)info.bits_per_sample);
                            break;
                        }

                        uint32_t out_channels = info.channel;
                        uint32_t out_bytes = out.decoded_size;
                        if (out_channels == 1) {
                            if ((size_t)out.decoded_size * 2 > pcm_buf_bytes) {
                                ESP_LOGE(TAG, "PCM buffer too small for mono->stereo upmix");
                                break;
                            }
                            int mono_samples = (int)(out.decoded_size / sizeof(int16_t));
                            for (int i = mono_samples - 1; i >= 0; i--) {
                                int16_t s = pcm_buf[i];
                                pcm_buf[i * 2 + 0] = s;
                                pcm_buf[i * 2 + 1] = s;
                            }
                            out_channels = 2;
                            out_bytes *= 2;
                        }

                        if ((int)info.sample_rate != current_sample_rate) {
                            ESP_LOGI(TAG, "Sample rate change: %u Hz, Channels: %u", (unsigned)info.sample_rate,
                                     (unsigned)out_channels);
                            i2s_std_clk_config_t clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(info.sample_rate);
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
                            current_sample_rate = (int)info.sample_rate;
                        }

                        int decoded_samples = (int)(out_bytes / (sizeof(int16_t) * out_channels));
                        if (decoded_samples > 0) {
                            if (g_ui_state->volume != 100) {
                                int32_t vol = g_ui_state->volume;
                                int num_samples = decoded_samples * (int)out_channels;
                                for (int i = 0; i < num_samples; i++) {
                                    int32_t val = (int32_t)pcm_buf[i] * vol / 100;
                                    if (val > 32767) val = 32767;
                                    else if (val < -32768) val = -32768;
                                    pcm_buf[i] = (int16_t)val;
                                }
                            }

                            size_t bytes_written = 0;
                            if (g_i2s_handle) {
                                i2s_channel_write(g_i2s_handle, pcm_buf, out_bytes, &bytes_written, 1000);
                            }

                            update_vu_fft(g_ui_state, pcm_buf, decoded_samples, (int)out_channels, current_sample_rate);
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

                esp_audio_simple_dec_close(dec);
                fclose(f);
                ESP_LOGI(TAG, "Finished playing %s", filepath.c_str());
                
                if (g_ui_state->playing && !g_ui_state->files.empty()) {
                    if (ended_by_request) {
                        apply_requested_track(g_ui_state);
                        vTaskDelay(pdMS_TO_TICKS(20));
                    } else {
                        g_ui_state->current_file_index++;
                        if (g_ui_state->current_file_index >= (int)g_ui_state->files.size()) {
                            g_ui_state->current_file_index = 0;
                        }
                        g_ui_state->current_filename = g_ui_state->files[g_ui_state->current_file_index];
                        vTaskDelay(pdMS_TO_TICKS(500));
                    }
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

        if (g_ui_state && !g_ui_state->playing) {
            for (int i = 0; i < 8; i++) {
                g_ui_state->vu[i] = (uint8_t)(((int)g_ui_state->vu[i] * 220) / 255);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    
    if (input_buf) free(input_buf);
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
    static bool s_decoders_registered = false;
    if (!s_decoders_registered) {
        esp_audio_err_t ret = esp_audio_dec_register_default();
        if (ret != ESP_AUDIO_ERR_OK) {
            ESP_LOGE(TAG, "esp_audio_dec_register_default failed: %d", (int)ret);
        } else {
            s_decoders_registered = true;
        }
    }
    g_ui_state = ui_state;
    g_i2s_handle = i2s_handle;
    g_mount_path = mount_path;
    xTaskCreate(audio_task, "audio_task", 1024 * 32, NULL, 5, NULL);
}
