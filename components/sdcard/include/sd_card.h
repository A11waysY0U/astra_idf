#pragma once

#include <string>
#include <vector>

#include "esp_err.h"

struct SdPins {
    int cmd;
    int clk;
    int d0;
    int d1;
    int d2;
    int d3;
};

void sdcard_mount(const SdPins &pins, const char *mount_path);
std::vector<std::string> sdcard_scan_mp3(const char *path);
