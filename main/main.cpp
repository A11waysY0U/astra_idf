#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <vector>
#include <string>
#include <algorithm>
#include <dirent.h>
#include <sys/stat.h>

#define MINIMP3_IMPLEMENTATION
#define MINIMP3_NO_STDIO
#include "minimp3.h"

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_vfs_fat.h"
#include "driver/sdmmc_host.h"
#include "driver/i2s_std.h"
#include "driver/gpio.h"
#include "sdmmc_cmd.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "st7735.h"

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


static const uint8_t FONT5X7[96][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, {0x00, 0x00, 0x5F, 0x00, 0x00}, {0x00, 0x07, 0x00, 0x07, 0x00},
    {0x14, 0x7F, 0x14, 0x7F, 0x14}, {0x24, 0x2A, 0x7F, 0x2A, 0x12}, {0x23, 0x13, 0x08, 0x64, 0x62},
    {0x36, 0x49, 0x55, 0x22, 0x50}, {0x00, 0x05, 0x03, 0x00, 0x00}, {0x00, 0x1C, 0x22, 0x41, 0x00},
    {0x00, 0x41, 0x22, 0x1C, 0x00}, {0x14, 0x08, 0x3E, 0x08, 0x14}, {0x08, 0x08, 0x3E, 0x08, 0x08},
    {0x00, 0x50, 0x30, 0x00, 0x00}, {0x08, 0x08, 0x08, 0x08, 0x08}, {0x00, 0x60, 0x60, 0x00, 0x00},
    {0x20, 0x10, 0x08, 0x04, 0x02}, {0x3E, 0x51, 0x49, 0x45, 0x3E}, {0x00, 0x42, 0x7F, 0x40, 0x00},
    {0x42, 0x61, 0x51, 0x49, 0x46}, {0x21, 0x41, 0x45, 0x4B, 0x31}, {0x18, 0x14, 0x12, 0x7F, 0x10},
    {0x27, 0x45, 0x45, 0x45, 0x39}, {0x3C, 0x4A, 0x49, 0x49, 0x30}, {0x01, 0x71, 0x09, 0x05, 0x03},
    {0x36, 0x49, 0x49, 0x49, 0x36}, {0x06, 0x49, 0x49, 0x29, 0x1E}, {0x00, 0x36, 0x36, 0x00, 0x00},
    {0x00, 0x56, 0x36, 0x00, 0x00}, {0x08, 0x14, 0x22, 0x41, 0x00}, {0x14, 0x14, 0x14, 0x14, 0x14},
    {0x00, 0x41, 0x22, 0x14, 0x08}, {0x02, 0x01, 0x51, 0x09, 0x06}, {0x32, 0x49, 0x79, 0x41, 0x3E},
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, {0x7F, 0x49, 0x49, 0x49, 0x36}, {0x3E, 0x41, 0x41, 0x41, 0x22},
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, {0x7F, 0x49, 0x49, 0x49, 0x41}, {0x7F, 0x09, 0x09, 0x09, 0x01},
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, {0x7F, 0x08, 0x08, 0x08, 0x7F}, {0x00, 0x41, 0x7F, 0x41, 0x00},
    {0x20, 0x40, 0x41, 0x3F, 0x01}, {0x7F, 0x08, 0x14, 0x22, 0x41}, {0x7F, 0x40, 0x40, 0x40, 0x40},
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, {0x7F, 0x04, 0x08, 0x10, 0x7F}, {0x3E, 0x41, 0x41, 0x41, 0x3E},
    {0x7F, 0x09, 0x09, 0x09, 0x06}, {0x3E, 0x41, 0x51, 0x21, 0x5E}, {0x7F, 0x09, 0x19, 0x29, 0x46},
    {0x46, 0x49, 0x49, 0x49, 0x31}, {0x01, 0x01, 0x7F, 0x01, 0x01}, {0x3F, 0x40, 0x40, 0x40, 0x3F},
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, {0x3F, 0x40, 0x38, 0x40, 0x3F}, {0x63, 0x14, 0x08, 0x14, 0x63},
    {0x07, 0x08, 0x70, 0x08, 0x07}, {0x61, 0x51, 0x49, 0x45, 0x43}, {0x00, 0x7F, 0x41, 0x41, 0x00},
    {0x02, 0x04, 0x08, 0x10, 0x20}, {0x00, 0x41, 0x41, 0x7F, 0x00}, {0x04, 0x02, 0x01, 0x02, 0x04},
    {0x40, 0x40, 0x40, 0x40, 0x40}, {0x00, 0x01, 0x02, 0x04, 0x00}, {0x20, 0x54, 0x54, 0x54, 0x78},
    {0x7F, 0x48, 0x44, 0x44, 0x38}, {0x38, 0x44, 0x44, 0x44, 0x20}, {0x38, 0x44, 0x44, 0x48, 0x7F},
    {0x38, 0x54, 0x54, 0x54, 0x18}, {0x08, 0x7E, 0x09, 0x01, 0x02}, {0x0C, 0x52, 0x52, 0x52, 0x3E},
    {0x7F, 0x08, 0x04, 0x04, 0x78}, {0x00, 0x44, 0x7D, 0x40, 0x00}, {0x20, 0x40, 0x44, 0x3D, 0x00},
    {0x7F, 0x10, 0x28, 0x44, 0x00}, {0x00, 0x41, 0x7F, 0x40, 0x00}, {0x7C, 0x04, 0x18, 0x04, 0x78},
    {0x7C, 0x08, 0x04, 0x04, 0x78}, {0x38, 0x44, 0x44, 0x44, 0x38}, {0x7C, 0x14, 0x14, 0x14, 0x08},
    {0x08, 0x14, 0x14, 0x18, 0x7C}, {0x7C, 0x08, 0x04, 0x04, 0x08}, {0x48, 0x54, 0x54, 0x54, 0x20},
    {0x04, 0x3F, 0x44, 0x40, 0x20}, {0x3C, 0x40, 0x40, 0x20, 0x7C}, {0x1C, 0x20, 0x40, 0x20, 0x1C},
    {0x3C, 0x40, 0x30, 0x40, 0x3C}, {0x44, 0x28, 0x10, 0x28, 0x44}, {0x0C, 0x50, 0x50, 0x50, 0x3C},
    {0x44, 0x64, 0x54, 0x4C, 0x44}, {0x00, 0x08, 0x36, 0x41, 0x00}, {0x00, 0x00, 0x7F, 0x00, 0x00},
    {0x00, 0x41, 0x36, 0x08, 0x00}, {0x08, 0x08, 0x2A, 0x1C, 0x08}, {0x08, 0x1C, 0x2A, 0x08, 0x08},
};

static inline uint16_t rgb565_u8(uint8_t r, uint8_t g, uint8_t b)
{
    return St7735::rgb565(r, g, b);
}

static uint16_t lerp565(uint16_t a, uint16_t b, uint8_t t)
{
    uint8_t ar = (uint8_t)((a >> 11) & 0x1F);
    uint8_t ag = (uint8_t)((a >> 5) & 0x3F);
    uint8_t ab = (uint8_t)(a & 0x1F);

    uint8_t br = (uint8_t)((b >> 11) & 0x1F);
    uint8_t bg = (uint8_t)((b >> 5) & 0x3F);
    uint8_t bb = (uint8_t)(b & 0x1F);

    uint8_t rr = (uint8_t)(ar + (((int)br - ar) * t) / 255);
    uint8_t rg = (uint8_t)(ag + (((int)bg - ag) * t) / 255);
    uint8_t rb = (uint8_t)(ab + (((int)bb - ab) * t) / 255);

    return (uint16_t)((rr << 11) | (rg << 5) | rb);
}

static uint16_t isqrt_u32(uint32_t x)
{
    uint32_t op = x;
    uint32_t res = 0;
    uint32_t one = 1uL << 30;
    while (one > op) {
        one >>= 2;
    }
    while (one != 0) {
        if (op >= res + one) {
            op -= res + one;
            res = (res >> 1) + one;
        } else {
            res >>= 1;
        }
        one >>= 2;
    }
    return (uint16_t)res;
}

struct Canvas {
    uint16_t w{};
    uint16_t h{};
    uint16_t *pix{};

    bool init(uint16_t width, uint16_t height)
    {
        w = width;
        h = height;
        pix = static_cast<uint16_t *>(heap_caps_malloc((size_t)w * h * sizeof(uint16_t), MALLOC_CAP_8BIT));
        return pix != nullptr;
    }

    void clear(uint16_t c)
    {
        if (!pix) {
            return;
        }
        for (uint32_t i = 0; i < (uint32_t)w * h; i++) {
            pix[i] = c;
        }
    }

    inline void pset(int x, int y, uint16_t c)
    {
        if ((unsigned)x >= w || (unsigned)y >= h) {
            return;
        }
        pix[(uint32_t)y * w + (uint32_t)x] = c;
    }

    void fillRect(int x, int y, int rw, int rh, uint16_t c)
    {
        if (rw <= 0 || rh <= 0) {
            return;
        }
        int x0 = x;
        int y0 = y;
        int x1 = x + rw - 1;
        int y1 = y + rh - 1;
        if (x0 < 0) {
            x0 = 0;
        }
        if (y0 < 0) {
            y0 = 0;
        }
        if (x1 >= (int)w) {
            x1 = (int)w - 1;
        }
        if (y1 >= (int)h) {
            y1 = (int)h - 1;
        }
        if (x0 > x1 || y0 > y1) {
            return;
        }
        for (int yy = y0; yy <= y1; yy++) {
            uint32_t idx = (uint32_t)yy * w + (uint32_t)x0;
            for (int xx = x0; xx <= x1; xx++) {
                pix[idx++] = c;
            }
        }
    }

    void drawFastHLine(int x, int y, int len, uint16_t c)
    {
        fillRect(x, y, len, 1, c);
    }

    void drawFastVLine(int x, int y, int len, uint16_t c)
    {
        fillRect(x, y, 1, len, c);
    }

    void fillCircle(int cx, int cy, int r, uint16_t c)
    {
        if (r <= 0) {
            return;
        }
        uint32_t rr = (uint32_t)r * r;
        for (int dy = -r; dy <= r; dy++) {
            uint32_t yy = (uint32_t)(dy * dy);
            uint16_t dx = isqrt_u32(rr - yy);
            drawFastHLine(cx - (int)dx, cy + dy, (int)dx * 2 + 1, c);
        }
    }

    void fillRoundRect(int x, int y, int rw, int rh, int r, uint16_t c)
    {
        if (rw <= 0 || rh <= 0) {
            return;
        }
        if (r < 0) {
            r = 0;
        }
        int maxr = rw / 2;
        if (rh / 2 < maxr) {
            maxr = rh / 2;
        }
        if (r > maxr) {
            r = maxr;
        }
        if (r == 0) {
            fillRect(x, y, rw, rh, c);
            return;
        }

        fillRect(x + r, y, rw - 2 * r, rh, c);
        fillRect(x, y + r, r, rh - 2 * r, c);
        fillRect(x + rw - r, y + r, r, rh - 2 * r, c);

        fillCircle(x + r, y + r, r, c);
        fillCircle(x + rw - r - 1, y + r, r, c);
        fillCircle(x + r, y + rh - r - 1, r, c);
        fillCircle(x + rw - r - 1, y + rh - r - 1, r, c);
    }

    void fillTriangle(int x0, int y0, int x1, int y1, int x2, int y2, uint16_t c)
    {
        if (y0 > y1) {
            int tx = x0;
            x0 = x1;
            x1 = tx;
            int ty = y0;
            y0 = y1;
            y1 = ty;
        }
        if (y1 > y2) {
            int tx = x1;
            x1 = x2;
            x2 = tx;
            int ty = y1;
            y1 = y2;
            y2 = ty;
        }
        if (y0 > y1) {
            int tx = x0;
            x0 = x1;
            x1 = tx;
            int ty = y0;
            y0 = y1;
            y1 = ty;
        }

        int total_h = y2 - y0;
        if (total_h == 0) {
            return;
        }

        for (int i = 0; i <= total_h; i++) {
            bool second_half = i > (y1 - y0) || y1 == y0;
            int seg_h = second_half ? (y2 - y1) : (y1 - y0);
            if (seg_h == 0) {
                continue;
            }

            float alpha = (float)i / (float)total_h;
            float beta = (float)(i - (second_half ? (y1 - y0) : 0)) / (float)seg_h;

            int ax = x0 + (int)((x2 - x0) * alpha);
            int bx = second_half ? (x1 + (int)((x2 - x1) * beta)) : (x0 + (int)((x1 - x0) * beta));
            int yy = y0 + i;
            if (ax > bx) {
                int t = ax;
                ax = bx;
                bx = t;
            }
            drawFastHLine(ax, yy, bx - ax + 1, c);
        }
    }

    void drawChar(int x, int y, char ch, uint16_t fg, uint16_t bg, int scale, bool opaque)
    {
        if (scale <= 0) {
            return;
        }
        if ((unsigned char)ch < 32 || (unsigned char)ch > 127) {
            ch = '?';
        }
        const uint8_t *glyph = FONT5X7[(unsigned char)ch - 32];

        for (int col = 0; col < 5; col++) {
            uint8_t bits = glyph[col];
            for (int row = 0; row < 8; row++) {
                bool on = (bits >> row) & 1;
                uint16_t cc = on ? fg : bg;
                if (!on && !opaque) {
                    continue;
                }
                fillRect(x + col * scale, y + row * scale, scale, scale, cc);
            }
        }
        if (opaque) {
            fillRect(x + 5 * scale, y, scale, 8 * scale, bg);
        }
    }

    int drawText(int x, int y, const char *s, uint16_t fg, int scale)
    {
        int cx = x;
        while (s && *s) {
            drawChar(cx, y, *s, fg, 0, scale, false);
            cx += 6 * scale;
            s++;
        }
        return cx - x;
    }

    int textWidth(const char *s, int scale)
    {
        if (!s) {
            return 0;
        }
        int n = (int)strlen(s);
        if (n <= 0) {
            return 0;
        }
        return n * 6 * scale;
    }
};

struct UiState {
    bool playing{false};
    float progress{0.0f};
    uint8_t vu[8]{};
    std::vector<std::string> files;
    int current_file_index{-1};
    std::string current_filename;
    int volume{10}; // 0-100
};

static void drawBattery(Canvas &cv, int x, int y, int level, uint16_t fg, uint16_t bg)
{
    int w = 18;
    int h = 8;
    cv.fillRoundRect(x, y, w, h, 2, bg);
    cv.fillRect(x + w, y + 2, 2, h - 4, bg);

    cv.fillRoundRect(x + 1, y + 1, w - 2, h - 2, 2, rgb565_u8(0, 0, 0));
    int inner_w = (w - 6) * level / 100;
    uint16_t fill = fg;
    if (level <= 20) {
        fill = rgb565_u8(255, 80, 80);
    } else if (level <= 50) {
        fill = rgb565_u8(255, 200, 60);
    }
    cv.fillRect(x + 3, y + 2, inner_w, h - 4, fill);
}

static void drawPlayButton(Canvas &cv, int cx, int cy, int r, bool playing)
{
    uint16_t ring = rgb565_u8(120, 180, 255);
    uint16_t face = rgb565_u8(14, 22, 42);
    uint16_t glow = rgb565_u8(40, 90, 160);
    cv.fillCircle(cx + 2, cy + 2, r, glow);
    cv.fillCircle(cx, cy, r, face);
    cv.fillCircle(cx, cy, r - 2, rgb565_u8(10, 16, 32));

    if (playing) {
        cv.fillRoundRect(cx - 6, cy - 7, 5, 14, 2, ring);
        cv.fillRoundRect(cx + 1, cy - 7, 5, 14, 2, ring);
    } else {
        cv.fillTriangle(cx - 4, cy - 8, cx - 4, cy + 8, cx + 9, cy, ring);
    }
}

static void drawSkipButton(Canvas &cv, int cx, int cy, int r, bool next)
{
    uint16_t face = rgb565_u8(12, 18, 34);
    uint16_t edge = rgb565_u8(60, 90, 130);
    cv.fillCircle(cx, cy, r, face);
    cv.fillCircle(cx, cy, r - 1, rgb565_u8(8, 12, 24));
    int dir = next ? 1 : -1;
    int x0 = cx + dir * 3;
    int x1 = cx - dir * 4;
    cv.fillTriangle(x0, cy, x1, cy - 6, x1, cy + 6, edge);
    cv.fillRect(cx + dir * 5, cy - 6, 2, 12, edge);
}

static void renderUi(Canvas &cv, const UiState &st)
{
    uint16_t bg = rgb565_u8(6, 10, 22);
    cv.clear(bg);

    uint16_t h0 = rgb565_u8(20, 110, 240);
    uint16_t h1 = rgb565_u8(150, 70, 220);
    for (int y = 0; y < 20; y++) {
        uint8_t t = (uint8_t)(y * 255 / 19);
        cv.fillRect(0, y, cv.w, 1, lerp565(h0, h1, t));
    }

    const char *title = "MP3 IPS";
    int tw = cv.textWidth(title, 2);
    cv.drawText((cv.w - tw) / 2, 3, title, rgb565_u8(240, 248, 255), 2);

    drawBattery(cv, cv.w - 28, 6, 76, rgb565_u8(120, 255, 170), rgb565_u8(10, 16, 30));

    int card_x = 8;
    int card_y = 26;
    int card_w = 44;
    int card_h = 44;
    cv.fillRoundRect(card_x + 2, card_y + 3, card_w, card_h, 8, rgb565_u8(0, 0, 0));
    cv.fillRoundRect(card_x, card_y, card_w, card_h, 8, rgb565_u8(12, 18, 34));
    for (int y = 0; y < card_h - 10; y++) {
        uint8_t t = (uint8_t)(y * 255 / (card_h - 11));
        uint16_t c = lerp565(rgb565_u8(255, 90, 140), rgb565_u8(90, 220, 255), t);
        cv.fillRect(card_x + 6, card_y + 6 + y, card_w - 12, 1, c);
    }
    cv.fillCircle(card_x + 22, card_y + 26, 8, rgb565_u8(230, 240, 255));
    cv.fillCircle(card_x + 22, card_y + 26, 5, rgb565_u8(12, 18, 34));
    cv.fillRect(card_x + 21, card_y + 14, 2, 8, rgb565_u8(230, 240, 255));

    // Draw file list
    int list_x = 60;
    int list_y = 26;
    int max_lines = 4;
    int line_h = 10;
    
    if (st.files.empty()) {
        cv.drawText(list_x, list_y, "No Files", rgb565_u8(255, 100, 100), 1);
    } else {
        for (int i = 0; i < (int)st.files.size() && i < max_lines; i++) {
            uint16_t color = rgb565_u8(160, 190, 220);
            if (i == st.current_file_index) {
                color = rgb565_u8(255, 255, 255);
                cv.drawText(list_x - 6, list_y + i * line_h, ">", rgb565_u8(255, 200, 50), 1);
            }
            
            std::string name = st.files[i];
            if (name.length() > 14) {
                name = name.substr(0, 12) + "..";
            }
            cv.drawText(list_x, list_y + i * line_h, name.c_str(), color, 1);
        }
        if (st.files.size() > (size_t)max_lines) {
             cv.drawText(list_x, list_y + max_lines * line_h, "...", rgb565_u8(100, 100, 100), 1);
        }
    }

    int vu_x = 132;
    int vu_y = 28;
    for (int i = 0; i < 8; i++) {
        int bh = 20 * st.vu[i] / 255;
        uint16_t bc0 = rgb565_u8(60, 230, 160);
        uint16_t bc1 = rgb565_u8(255, 90, 90);
        uint8_t tt = (uint8_t)(i * 255 / 7);
        uint16_t bcol = lerp565(bc0, bc1, tt);
        cv.fillRect(vu_x + i * 3, vu_y + (20 - bh), 2, bh, bcol);
        cv.fillRect(vu_x + i * 3, vu_y, 2, 20 - bh, rgb565_u8(12, 18, 34));
    }

    int pb_x = 60;
    int pb_y = 54;
    int pb_w = 92;
    int pb_h = 6;
    cv.fillRoundRect(pb_x, pb_y, pb_w, pb_h, 3, rgb565_u8(12, 18, 34));
    int fill_w = (int)((pb_w - 2) * st.progress);
    if (fill_w < 0) {
        fill_w = 0;
    }
    if (fill_w > pb_w - 2) {
        fill_w = pb_w - 2;
    }
    cv.fillRoundRect(pb_x + 1, pb_y + 1, fill_w, pb_h - 2, 2, rgb565_u8(120, 200, 255));

    uint32_t total_s = 225;
    uint32_t cur_s = (uint32_t)(st.progress * (float)total_s);
    char time_l[16];
    char time_r[16];
    snprintf(time_l, sizeof(time_l), "%02u:%02u", (unsigned)(cur_s / 60), (unsigned)(cur_s % 60));
    snprintf(time_r, sizeof(time_r), "%02u:%02u", (unsigned)(total_s / 60), (unsigned)(total_s % 60));
    cv.drawText(60, 63, time_l, rgb565_u8(140, 170, 200), 1);
    int trw = cv.textWidth(time_r, 1);
    cv.drawText(152 - trw, 63, time_r, rgb565_u8(140, 170, 200), 1);

    // Draw Volume
    char vol_str[8];
    snprintf(vol_str, sizeof(vol_str), "Vol:%d", st.volume);
    cv.drawText(6, 6, vol_str, rgb565_u8(200, 200, 200), 1);

    drawSkipButton(cv, 78, 67, 9, false);
    drawPlayButton(cv, 104, 67, 12, st.playing);
    drawSkipButton(cv, 132, 67, 9, true);
}

static void init_sd_card()
{
    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = false,
        .max_files = 5,
        .allocation_unit_size = 16 * 1024,
        .disk_status_check_enable = false
    };

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    // 建议同时降低频率以确保稳定性
    host.max_freq_khz = 10000; 

    sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();
    
    // --- 关键修改部分 ---
    slot_config.width = 1;             // 将宽度从 4 改为 1
    slot_config.clk = (gpio_num_t)SD_CLK;
    slot_config.cmd = (gpio_num_t)SD_CMD;
    slot_config.d0 = (gpio_num_t)SD_D0;
    
    // 在 1 线模式下，D1, D2, D3 不被使用，可以设为 -1 或保持不变（驱动会根据 width 忽略它们）
    slot_config.d1 = GPIO_NUM_NC; 
    slot_config.d2 = GPIO_NUM_NC;
    slot_config.d3 = GPIO_NUM_NC;
    // ------------------

    slot_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    sdmmc_card_t *card;
    esp_err_t ret = esp_vfs_fat_sdmmc_mount("/sdcard", &host, &slot_config, &mount_config, &card);

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize the card (0x%x).", ret);
        return;
    }
    ESP_LOGI(TAG, "SD Card mounted successfully in 1-bit mode");
    sdmmc_card_print_info(stdout, card);
}

static std::vector<std::string> scan_files(const char *path)
{
    std::vector<std::string> files;
    DIR *dir = opendir(path);
    if (!dir) {
        ESP_LOGE(TAG, "Failed to open directory %s", path);
        return files;
    }

    struct dirent *entry;
    while ((entry = readdir(dir)) != NULL) {
        if (entry->d_type == DT_REG) {
            std::string fname = entry->d_name;
            // Check for .mp3 extension (case insensitive)
            std::string ext = "";
            size_t dot = fname.find_last_of(".");
            if (dot != std::string::npos) {
                ext = fname.substr(dot);
                std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
                if (ext == ".mp3") {
                    files.push_back(fname);
                }
            }
        }
    }
    closedir(dir);
    // Sort files
    std::sort(files.begin(), files.end());
    return files;
}

static i2s_chan_handle_t init_i2s()
{
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    i2s_chan_handle_t tx_handle;
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &tx_handle, NULL));

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(44100),
        .slot_cfg = I2S_STD_MSB_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = (gpio_num_t)I2S_BCK,
            .ws = (gpio_num_t)I2S_LRCK,
            .dout = (gpio_num_t)I2S_DIN,
            .din = I2S_GPIO_UNUSED,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };
    
    // Mute pin init
    gpio_config_t io_conf = {};
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pin_bit_mask = (1ULL << I2S_MUTE);
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    gpio_config(&io_conf);
    gpio_set_level((gpio_num_t)I2S_MUTE, 1); 

    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_handle, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(tx_handle));
    
    ESP_LOGI(TAG, "I2S initialized");
    return tx_handle;
}

// Global state for sharing between tasks
static UiState g_ui_state;
static i2s_chan_handle_t g_i2s_handle = NULL;

static void audio_task(void *arg)
{
    // Buffers for MP3 decoding
    const size_t MP3_BUF_SIZE = 4096; // Enough for a few frames
    uint8_t *mp3_buf = (uint8_t *)heap_caps_malloc(MP3_BUF_SIZE, MALLOC_CAP_SPIRAM);
    if (!mp3_buf) {
        mp3_buf = (uint8_t *)malloc(MP3_BUF_SIZE); // Fallback to internal RAM
    }
    
    // Output PCM buffer
    int16_t *pcm_buf = (int16_t *)heap_caps_malloc(MINIMP3_MAX_SAMPLES_PER_FRAME * sizeof(int16_t), MALLOC_CAP_DMA);
    
    mp3dec_t mp3d;
    mp3dec_frame_info_t info;
    
    while (true) {
        if (g_ui_state.playing && !g_ui_state.current_filename.empty()) {
            std::string filepath = "/sdcard/" + g_ui_state.current_filename;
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
                
                while (g_ui_state.playing) {
                    // Fill buffer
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
                        break; // Finished
                    }
                    
                    // Decode frame
                    int samples = mp3dec_decode_frame(&mp3d, mp3_buf, bytes_in_buf, pcm_buf, &info);
                    
                    // Consume bytes even if samples == 0 (e.g. metadata or partial frame)
                    // If samples == 0 and info.frame_bytes == 0, we might need more data or sync failed.
                    // But mp3dec_decode_frame usually returns frame_bytes > 0 if it found something to skip.
                    
                    if (samples > 0) {
                        // Check sample rate change
                        if (info.hz != current_sample_rate && info.hz > 0) {
                            ESP_LOGI(TAG, "Sample rate change: %d Hz, Channels: %d", info.hz, info.channels);
                            i2s_std_clk_config_t clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG((uint32_t)info.hz);
                            i2s_channel_reconfig_std_clock(g_i2s_handle, &clk_cfg);
                            current_sample_rate = info.hz;
                        }
                        
                        
                        // Apply volume
                        if (g_ui_state.volume != 100) {
                            int32_t vol = g_ui_state.volume;
                            int num_samples = samples * info.channels;
                            for (int i = 0; i < num_samples; i++) {
                                int32_t val = (int32_t)pcm_buf[i] * vol / 100;
                                // Clipping (optional if volume <= 100, but good practice)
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
                        
                        // Update VU meter (simple approximation from first few samples)
                        if (samples > 8) {
                             // Just take some random samples
                             for(int i=0; i<8; i++) {
                                 int16_t val = pcm_buf[i * info.channels]; // Take left channel
                                 g_ui_state.vu[i] = (uint8_t)(abs(val) / 128);
                             }
                        }
                    }
                    
                    // Handle consumed bytes
                    if (info.frame_bytes > 0) {
                        if (info.frame_bytes <= bytes_in_buf) {
                            memmove(mp3_buf, mp3_buf + info.frame_bytes, bytes_in_buf - info.frame_bytes);
                            bytes_in_buf -= info.frame_bytes;
                        } else {
                            // Should not happen if logic is correct
                            bytes_in_buf = 0;
                        }
                    } else if (samples == 0) {
                        // Not enough data or error, consume 1 byte to move forward if buffer full
                        if (bytes_in_buf > 0 && !is_eof) {
                             // If we can't decode and buffer is not empty, maybe sync issue?
                             // Just skip 1 byte to try to find sync
                             memmove(mp3_buf, mp3_buf + 1, bytes_in_buf - 1);
                             bytes_in_buf--;
                        } else if (is_eof && bytes_in_buf < MP3_BUF_SIZE) {
                             // EOF and remaining bytes not enough for a frame
                             break;
                        }
                    }

                    // Update progress
                    long pos = ftell(f) - bytes_in_buf; // Approximate
                    if (pos < 0) pos = 0;
                    g_ui_state.progress = (float)pos / (float)file_size;
                }
                
                fclose(f);
                ESP_LOGI(TAG, "Finished playing %s", filepath.c_str());
                
                // Play next file automatically
                if (g_ui_state.playing && !g_ui_state.files.empty()) {
                    g_ui_state.current_file_index++;
                    if (g_ui_state.current_file_index >= (int)g_ui_state.files.size()) {
                        g_ui_state.current_file_index = 0; // Loop back to start? Or stop? Let's loop.
                    }
                    g_ui_state.current_filename = g_ui_state.files[g_ui_state.current_file_index];
                    // Small delay
                    vTaskDelay(pdMS_TO_TICKS(500));
                } else {
                     g_ui_state.playing = false;
                     g_ui_state.progress = 0;
                }
                
            } else {
                ESP_LOGE(TAG, "Failed to open file %s", filepath.c_str());
                g_ui_state.playing = false;
                vTaskDelay(pdMS_TO_TICKS(1000));
            }
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    
    if (mp3_buf) free(mp3_buf);
    if (pcm_buf) free(pcm_buf);
    vTaskDelete(NULL);
}

void app_main(void)
{
    // 1. Initialize LCD
    St7735 lcd(TFT_MOSI, TFT_SCLK, TFT_CS, TFT_DC, TFT_RST);
    ESP_ERROR_CHECK(lcd.begin(1)); // Rotation 1

    Canvas cv;
    if (!cv.init(lcd.width(), lcd.height())) {
        ESP_LOGE(TAG, "canvas alloc failed");
        return;
    }

    // 2. Initialize SD Card
    init_sd_card();

    // 3. Scan Files
    g_ui_state.files = scan_files("/sdcard");
    if (!g_ui_state.files.empty()) {
        g_ui_state.current_file_index = 0;
        g_ui_state.current_filename = g_ui_state.files[0];
        g_ui_state.playing = true; // Auto play first file
    } else {
        ESP_LOGW(TAG, "No MP3 files found");
    }

    // 4. Initialize I2S
    g_i2s_handle = init_i2s();

    // 5. Start Audio Task
    xTaskCreate(audio_task, "audio_task", 1024 * 32, NULL, 5, NULL);

    // 6. UI Loop
    // uint32_t start_ms = (uint32_t)(esp_timer_get_time() / 1000);

    while (true) {
        // UI updates are read-only from g_ui_state mostly, except we might toggle play/pause here if we had buttons.
        // For now, just render what the audio task updates.
        
        renderUi(cv, g_ui_state);
        ESP_ERROR_CHECK(lcd.drawBitmapRGB565(0, 0, cv.w, cv.h, cv.pix));
        vTaskDelay(pdMS_TO_TICKS(33));
    }
}
