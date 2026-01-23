#include <stdint.h>
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "audio_player.h"
#include "sd_card.h"
#include "st7735.h"
#include "ui.h"

extern "C" {
    void app_main(void);
}

static const char *TAG = "mp3_player";

// Pin Definitions
enum {
    // LCD
    TFT_MOSI = 12,
    TFT_SCLK = 11,
    TFT_CS = 10,
    TFT_DC = 13,
    TFT_RST = 14,

    // SDMMC
    SD_CMD = 6,
    SD_CLK = 7,
    SD_D0 = 15,
    SD_D1 = 9,
    SD_D2 = 4,
    SD_D3 = 5,

    // PCM5102A
    I2S_MUTE = 16,
    I2S_BCK = 17,
    I2S_DIN = 18,
    I2S_LRCK = 8
};

static UiState g_ui_state;

void app_main(void)
{
    St7735 lcd(TFT_MOSI, TFT_SCLK, TFT_CS, TFT_DC, TFT_RST);
    ESP_ERROR_CHECK(lcd.begin(1)); // Rotation 1

    Canvas cv;
    if (!cv.init(lcd.width(), lcd.height())) {
        ESP_LOGE(TAG, "canvas alloc failed");
        return;
    }

    SdPins sd_pins = {
        .cmd = SD_CMD,
        .clk = SD_CLK,
        .d0 = SD_D0,
        .d1 = SD_D1,
        .d2 = SD_D2,
        .d3 = SD_D3
    };
    sdcard_mount(sd_pins, "/sdcard");

    g_ui_state.files = sdcard_scan_mp3("/sdcard");
    if (!g_ui_state.files.empty()) {
        g_ui_state.current_file_index = 0;
        g_ui_state.current_filename = g_ui_state.files[0];
        g_ui_state.playing = true; // Auto play first file
    } else {
        ESP_LOGW(TAG, "No MP3 files found");
    }

    AudioPins audio_pins = {
        .mute = I2S_MUTE,
        .bck = I2S_BCK,
        .din = I2S_DIN,
        .lrck = I2S_LRCK
    };
    i2s_chan_handle_t i2s_handle = audio_init_i2s(audio_pins);
    audio_start_task(&g_ui_state, i2s_handle, "/sdcard");

    while (true) {
        renderUi(cv, g_ui_state);
        ESP_ERROR_CHECK(lcd.drawBitmapRGB565(0, 0, cv.w, cv.h, cv.pix));
        vTaskDelay(pdMS_TO_TICKS(33));
    }
}
