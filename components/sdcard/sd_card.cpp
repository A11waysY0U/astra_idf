#include "sd_card.h"

#include <algorithm>
#include <ctype.h>
#include <dirent.h>
#include <string>
#include <stdio.h>
#include <sys/stat.h>

#include "driver/gpio.h"
#include "driver/sdmmc_host.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"

static const char *TAG = "sd_card";

void sdcard_mount(const SdPins &pins, const char *mount_path)
{
    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = false,
        .max_files = 5,
        .allocation_unit_size = 16 * 1024,
        .disk_status_check_enable = false,
        .use_one_fat = false
    };

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.max_freq_khz = 10000;

    sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();
    
    slot_config.width = 1;
    slot_config.clk = (gpio_num_t)pins.clk;
    slot_config.cmd = (gpio_num_t)pins.cmd;
    slot_config.d0 = (gpio_num_t)pins.d0;
    
    slot_config.d1 = GPIO_NUM_NC; 
    slot_config.d2 = GPIO_NUM_NC;
    slot_config.d3 = GPIO_NUM_NC;

    slot_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    sdmmc_card_t *card;
    esp_err_t ret = esp_vfs_fat_sdmmc_mount(mount_path, &host, &slot_config, &mount_config, &card);

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize the card (0x%x).", ret);
        return;
    }
    ESP_LOGI(TAG, "SD Card mounted successfully in 1-bit mode");
    sdmmc_card_print_info(stdout, card);
}

std::vector<std::string> sdcard_scan_mp3(const char *path)
{
    std::vector<std::string> files;
    DIR *dir = opendir(path);
    if (!dir) {
        ESP_LOGE(TAG, "Failed to open directory %s", path);
        return files;
    }

    struct dirent *entry;
    while ((entry = readdir(dir)) != NULL) {
        if (entry->d_name[0] == '\0') {
            continue;
        }
        std::string fname = entry->d_name;
        if (fname == "." || fname == "..") {
            continue;
        }
        bool is_file = false;
        if (entry->d_type == DT_REG) {
            is_file = true;
        } else if (entry->d_type == DT_UNKNOWN) {
            std::string fullpath = std::string(path) + "/" + fname;
            struct stat st = {};
            if (stat(fullpath.c_str(), &st) == 0 && S_ISREG(st.st_mode)) {
                is_file = true;
            }
        }
        if (!is_file) {
            continue;
        }
        std::string ext = "";
        size_t dot = fname.find_last_of(".");
        if (dot != std::string::npos) {
            ext = fname.substr(dot);
            std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
            if (ext == ".mp3" || ext == ".flac" || ext == ".fla") {
                files.push_back(fname);
            }
        }
    }
    closedir(dir);
    std::sort(files.begin(), files.end());
    return files;
}
