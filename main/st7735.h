#pragma once

#include <stddef.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"

class St7735 {
public:
    St7735(int mosi_io, int sclk_io, int cs_io, int dc_io, int rst_io,
           spi_host_device_t host = SPI2_HOST, int clock_speed_hz = 20 * 1000 * 1000,
           size_t dma_buf_bytes = 4096, bool init_bus = true);
    ~St7735();

    esp_err_t begin(uint8_t rotation = 1);
    esp_err_t beginWithSpi(spi_device_handle_t spi, uint8_t rotation = 1);
    esp_err_t attachSpi(spi_device_handle_t spi);

    esp_err_t fillScreen(uint16_t color565);
    esp_err_t drawPixel(uint16_t x, uint16_t y, uint16_t color565);
    esp_err_t fillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color565);
    esp_err_t drawFastHLine(uint16_t x, uint16_t y, uint16_t w, uint16_t color565);
    esp_err_t drawFastVLine(uint16_t x, uint16_t y, uint16_t h, uint16_t color565);

    esp_err_t drawBitmapRGB565(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint16_t *pixels565);

    esp_err_t startWrite(uint16_t x, uint16_t y, uint16_t w, uint16_t h);
    esp_err_t writePixels(const uint16_t *pixels565, size_t count);
    esp_err_t pushPixelsDMA(const uint16_t *pixels565, size_t count);
    esp_err_t pushPixelsDMA(const uint8_t *pixels_be, size_t len_bytes);
    esp_err_t endWrite();

    esp_err_t setRotation(uint8_t rotation);
    esp_err_t invertDisplay(bool invert);
    esp_err_t sleep(bool enable);

    uint16_t width() const { return width_; }
    uint16_t height() const { return height_; }
    uint8_t rotation() const { return rotation_; }

    static uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b);

private:
    esp_err_t gpioInit();
    esp_err_t busInit();
    esp_err_t ensureDmaBuf(size_t min_bytes);

    esp_err_t writeCmd(uint8_t cmd);
    esp_err_t writeData(const void *data, size_t len);
    esp_err_t reset();
    esp_err_t initDisplay(uint8_t rotation);
    esp_err_t setAddrWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1);
    esp_err_t writePixels565(const uint16_t *pixels565, size_t count);
    esp_err_t writePixelsBE(const uint8_t *pixels_be, size_t len_bytes);

    static void delayMs(uint32_t ms);

    spi_host_device_t host_;
    int clock_speed_hz_;
    size_t dma_buf_bytes_;
    bool init_bus_;

    int mosi_io_;
    int sclk_io_;
    int cs_io_;
    gpio_num_t dc_gpio_;
    gpio_num_t rst_gpio_;

    spi_device_handle_t spi_{};
    bool bus_initialized_{false};
    uint8_t *dma_buf_{};
    uint8_t *dma_buf2_{};

    uint16_t width_{};
    uint16_t height_{};
    uint16_t x_offset_{};
    uint16_t y_offset_{};
    uint8_t rotation_{};
};
