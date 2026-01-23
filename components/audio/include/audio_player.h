#pragma once

#include "driver/i2s_std.h"
#include "ui.h"

struct AudioPins {
    int mute;
    int bck;
    int din;
    int lrck;
};

i2s_chan_handle_t audio_init_i2s(const AudioPins &pins);
void audio_start_task(UiState *ui_state, i2s_chan_handle_t i2s_handle, const char *mount_path);
