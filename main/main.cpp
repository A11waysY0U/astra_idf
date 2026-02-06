#include <stdint.h>
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "driver/gpio.h"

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

static QueueHandle_t s_button_queue = nullptr;

static void IRAM_ATTR gpio_button_isr(void *arg)
{
    int gpio_num = (int)(intptr_t)arg;
    BaseType_t hp_task_woken = pdFALSE;
    if (s_button_queue) {
        xQueueSendFromISR(s_button_queue, &gpio_num, &hp_task_woken);
    }
    if (hp_task_woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

static void buttons_task(void *arg)
{
    const int gpios[] = {38, 39, 40, 41};
    int64_t last_us[4] = {0, 0, 0, 0};

    while (true) {
        int gpio_num = -1;
        if (xQueueReceive(s_button_queue, &gpio_num, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        int idx_in_list = -1;
        for (int i = 0; i < 4; i++) {
            if (gpios[i] == gpio_num) {
                idx_in_list = i;
                break;
            }
        }
        if (idx_in_list < 0) {
            continue;
        }

        int64_t now = esp_timer_get_time();
        if (now - last_us[idx_in_list] < 150000) {
            continue;
        }
        last_us[idx_in_list] = now;

        if (gpio_get_level((gpio_num_t)gpio_num) != 0) {
            continue;
        }

        if (g_ui_state.files.empty()) {
            continue;
        }

        int n = (int)g_ui_state.files.size();
        int cur = g_ui_state.current_file_index;
        if (cur < 0 || cur >= n) {
            cur = 0;
        }

        int target = cur;
        switch (gpio_num) {
        case 38:
            target = (cur - 1 + n) % n;
            break;
        case 39:
            target = (cur + 1) % n;
            break;
        case 40:
            target = 0;
            break;
        case 41:
            target = n - 1;
            break;
        default:
            break;
        }

        g_ui_state.requested_file_index = target;
        g_ui_state.track_change_requested = true;
        g_ui_state.playing = true;
    }
}

static void buttons_init()
{
    const uint64_t mask =
        (1ULL << 38) |
        (1ULL << 39) |
        (1ULL << 40) |
        (1ULL << 41);

    s_button_queue = xQueueCreate(8, sizeof(int));

    gpio_config_t io_conf = {};
    io_conf.intr_type = GPIO_INTR_NEGEDGE;
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pin_bit_mask = mask;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(err);
    }

    ESP_ERROR_CHECK(gpio_isr_handler_add((gpio_num_t)38, gpio_button_isr, (void *)(intptr_t)38));
    ESP_ERROR_CHECK(gpio_isr_handler_add((gpio_num_t)39, gpio_button_isr, (void *)(intptr_t)39));
    ESP_ERROR_CHECK(gpio_isr_handler_add((gpio_num_t)40, gpio_button_isr, (void *)(intptr_t)40));
    ESP_ERROR_CHECK(gpio_isr_handler_add((gpio_num_t)41, gpio_button_isr, (void *)(intptr_t)41));

    xTaskCreate(buttons_task, "buttons_task", 4096, nullptr, 6, nullptr);
}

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
        ESP_LOGI(TAG, "Found %d audio files:", (int)g_ui_state.files.size());
        for (size_t i = 0; i < g_ui_state.files.size(); i++) {
            ESP_LOGI(TAG, "[%d] %s", (int)i, g_ui_state.files[i].c_str());
        }
    }
    if (!g_ui_state.files.empty()) {
        g_ui_state.current_file_index = 0;
        g_ui_state.current_filename = g_ui_state.files[0];
        g_ui_state.playing = true; // Auto play first file
    } else {
        ESP_LOGW(TAG, "No audio files found");
    }

    AudioPins audio_pins = {
        .mute = I2S_MUTE,
        .bck = I2S_BCK,
        .din = I2S_DIN,
        .lrck = I2S_LRCK
    };
    i2s_chan_handle_t i2s_handle = audio_init_i2s(audio_pins);
    audio_start_task(&g_ui_state, i2s_handle, "/sdcard");
    buttons_init();

    while (true) {
        renderUi(cv, g_ui_state);
        ESP_ERROR_CHECK(lcd.drawBitmapRGB565(0, 0, cv.w, cv.h, cv.pix));
        vTaskDelay(pdMS_TO_TICKS(33));
    }
}
