#pragma once

#include <stdint.h>
#include <string.h>
#include <string>
#include <vector>

#include "esp_heap_caps.h"
#include "st7735.h"

extern const uint8_t FONT5X7[96][5];

static inline uint16_t isqrt_u32(uint32_t x)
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
    int volume{10};
    volatile bool track_change_requested{false};
    volatile int requested_file_index{-1};
};

void renderUi(Canvas &cv, const UiState &st);
