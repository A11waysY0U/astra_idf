#include "st7735.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_check.h"
#include "esp_heap_caps.h"

static const char *TAG = "st7735";

St7735::St7735(int mosi_io,
               int sclk_io,
               int cs_io,
               int dc_io,
               int rst_io,
               spi_host_device_t host,
               int clock_speed_hz,
               size_t dma_buf_bytes,
               bool init_bus)
    : host_(host),
      clock_speed_hz_(clock_speed_hz),
      dma_buf_bytes_(dma_buf_bytes),
      init_bus_(init_bus),
      mosi_io_(mosi_io),
      sclk_io_(sclk_io),
      cs_io_(cs_io),
      dc_gpio_(static_cast<gpio_num_t>(dc_io)),
      rst_gpio_(static_cast<gpio_num_t>(rst_io))
{
}

St7735::~St7735()
{
    if (dma_buf_) {
        heap_caps_free(dma_buf_);
        dma_buf_ = nullptr;
    }
    if (dma_buf2_) {
        heap_caps_free(dma_buf2_);
        dma_buf2_ = nullptr;
    }
}

esp_err_t St7735::begin(uint8_t rotation)
{
    ESP_RETURN_ON_ERROR(gpioInit(), TAG, "gpio init failed");
    if (init_bus_) {
        ESP_RETURN_ON_ERROR(busInit(), TAG, "bus init failed");
    } else if (!spi_) {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_RETURN_ON_ERROR(ensureDmaBuf(2), TAG, "dma buf alloc failed");
    return initDisplay(rotation);
}

esp_err_t St7735::attachSpi(spi_device_handle_t spi)
{
    spi_ = spi;
    return ESP_OK;
}

esp_err_t St7735::beginWithSpi(spi_device_handle_t spi, uint8_t rotation)
{
    spi_ = spi;
    init_bus_ = false;
    return begin(rotation);
}

esp_err_t St7735::fillScreen(uint16_t color565)
{
    return fillRect(0, 0, width_, height_, color565);
}

esp_err_t St7735::fillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color565)
{
    if (w == 0 || h == 0) {
        return ESP_OK;
    }

    if (x >= width_ || y >= height_) {
        return ESP_OK;
    }

    if (x + w > width_) {
        w = width_ - x;
    }
    if (y + h > height_) {
        h = height_ - y;
    }

    ESP_RETURN_ON_ERROR(setAddrWindow(x, y, x + w - 1, y + h - 1), TAG, "set window failed");
    ESP_RETURN_ON_ERROR(writeCmd(0x2C), TAG, "RAMWR failed");

    const size_t line_bytes = w * 2;
    uint8_t *line = nullptr;
    bool line_temp = false;
    if (dma_buf_ && dma_buf_bytes_ >= line_bytes) {
        line = dma_buf_;
    } else {
        line = static_cast<uint8_t *>(heap_caps_malloc(line_bytes, MALLOC_CAP_DMA));
        if (!line) {
            return ESP_ERR_NO_MEM;
        }
        line_temp = true;
    }

    uint8_t hi = (uint8_t)(color565 >> 8);
    uint8_t lo = (uint8_t)(color565 & 0xFF);
    for (size_t i = 0; i < line_bytes; i += 2) {
        line[i] = hi;
        line[i + 1] = lo;
    }

    esp_err_t err = ESP_OK;
    for (uint16_t row = 0; row < h; row++) {
        err = writeData(line, line_bytes);
        if (err != ESP_OK) {
            break;
        }
    }

    if (line_temp) {
        heap_caps_free(line);
    }
    return err;
}

esp_err_t St7735::drawFastHLine(uint16_t x, uint16_t y, uint16_t w, uint16_t color565)
{
    return fillRect(x, y, w, 1, color565);
}

esp_err_t St7735::drawFastVLine(uint16_t x, uint16_t y, uint16_t h, uint16_t color565)
{
    return fillRect(x, y, 1, h, color565);
}

esp_err_t St7735::drawPixel(uint16_t x, uint16_t y, uint16_t color565)
{
    if (x >= width_ || y >= height_) {
        return ESP_OK;
    }

    ESP_RETURN_ON_ERROR(setAddrWindow(x, y, x, y), TAG, "set window failed");
    ESP_RETURN_ON_ERROR(writeCmd(0x2C), TAG, "RAMWR failed");

    uint8_t data[2] = {(uint8_t)(color565 >> 8), (uint8_t)(color565 & 0xFF)};
    return writeData(data, sizeof(data));
}

esp_err_t St7735::drawBitmapRGB565(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint16_t *pixels565)
{
    if (!pixels565 || w == 0 || h == 0) {
        return ESP_OK;
    }

    if (x >= width_ || y >= height_) {
        return ESP_OK;
    }

    if (x + w > width_) {
        w = width_ - x;
    }
    if (y + h > height_) {
        h = height_ - y;
    }

    ESP_RETURN_ON_ERROR(setAddrWindow(x, y, x + w - 1, y + h - 1), TAG, "set window failed");
    ESP_RETURN_ON_ERROR(writeCmd(0x2C), TAG, "RAMWR failed");
    return writePixels565(pixels565, (size_t)w * h);
}

esp_err_t St7735::startWrite(uint16_t x, uint16_t y, uint16_t w, uint16_t h)
{
    if (w == 0 || h == 0) {
        return ESP_OK;
    }

    if (x >= width_ || y >= height_) {
        return ESP_OK;
    }

    if (x + w > width_) {
        w = width_ - x;
    }
    if (y + h > height_) {
        h = height_ - y;
    }

    ESP_RETURN_ON_ERROR(setAddrWindow(x, y, x + w - 1, y + h - 1), TAG, "set window failed");
    return writeCmd(0x2C);
}

esp_err_t St7735::writePixels(const uint16_t *pixels565, size_t count)
{
    return pushPixelsDMA(pixels565, count);
}

esp_err_t St7735::endWrite()
{
    return ESP_OK;
}

esp_err_t St7735::pushPixelsDMA(const uint16_t *pixels565, size_t count)
{
    return writePixels565(pixels565, count);
}

esp_err_t St7735::pushPixelsDMA(const uint8_t *pixels_be, size_t len_bytes)
{
    return writePixelsBE(pixels_be, len_bytes);
}

esp_err_t St7735::setRotation(uint8_t rotation)
{
    rotation &= 3;
    rotation_ = rotation;

    uint8_t madctl = 0x08;
    switch (rotation) {
        case 0:
            madctl |= 0x00;
            width_ = 80;
            height_ = 160;
            x_offset_ = 26;
            y_offset_ = 1;
            break;
        case 1:
            madctl |= 0x60;
            width_ = 160;
            height_ = 80;
            x_offset_ = 1;
            y_offset_ = 26;
            break;
        case 2:
            madctl |= 0xC0;
            width_ = 80;
            height_ = 160;
            x_offset_ = 26;
            y_offset_ = 1;
            break;
        case 3:
            madctl |= 0xA0;
            width_ = 160;
            height_ = 80;
            x_offset_ = 1;
            y_offset_ = 26;
            break;
    }

    ESP_RETURN_ON_ERROR(writeCmd(0x36), TAG, "MADCTL failed");
    ESP_RETURN_ON_ERROR(writeData(&madctl, 1), TAG, "MADCTL data failed");
    return ESP_OK;
}

esp_err_t St7735::invertDisplay(bool invert)
{
    return writeCmd(invert ? 0x21 : 0x20);
}

esp_err_t St7735::sleep(bool enable)
{
    esp_err_t err = writeCmd(enable ? 0x10 : 0x11);
    if (err != ESP_OK) {
        return err;
    }
    delayMs(120);
    return ESP_OK;
}

uint16_t St7735::rgb565(uint8_t r, uint8_t g, uint8_t b)
{
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

esp_err_t St7735::gpioInit()
{
    gpio_config_t io_conf{};
    io_conf.pin_bit_mask = (1ULL << dc_gpio_) | (1ULL << rst_gpio_);
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    return gpio_config(&io_conf);
}

esp_err_t St7735::busInit()
{
    spi_bus_config_t buscfg{};
    buscfg.mosi_io_num = mosi_io_;
    buscfg.miso_io_num = -1;
    buscfg.sclk_io_num = sclk_io_;
    buscfg.quadwp_io_num = -1;
    buscfg.quadhd_io_num = -1;
    buscfg.data4_io_num = -1;
    buscfg.data5_io_num = -1;
    buscfg.data6_io_num = -1;
    buscfg.data7_io_num = -1;
    buscfg.data_io_default_level = false;
    buscfg.max_transfer_sz = 32000;
    buscfg.flags = 0;
    buscfg.isr_cpu_id = ESP_INTR_CPU_AFFINITY_AUTO;
    buscfg.intr_flags = 0;

    esp_err_t err = spi_bus_initialize(host_, &buscfg, SPI_DMA_CH_AUTO);
    if (err == ESP_OK) {
        bus_initialized_ = true;
    } else if (err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    spi_device_interface_config_t devcfg{};
    devcfg.command_bits = 0;
    devcfg.address_bits = 0;
    devcfg.dummy_bits = 0;
    devcfg.mode = 0;
    devcfg.clock_source = SPI_CLK_SRC_DEFAULT;
    devcfg.duty_cycle_pos = 0;
    devcfg.cs_ena_pretrans = 0;
    devcfg.cs_ena_posttrans = 0;
    devcfg.clock_speed_hz = clock_speed_hz_;
    devcfg.input_delay_ns = 0;
    devcfg.sample_point = SPI_SAMPLING_POINT_PHASE_0;
    devcfg.spics_io_num = cs_io_;
    devcfg.flags = SPI_DEVICE_NO_DUMMY | SPI_DEVICE_HALFDUPLEX;
    devcfg.queue_size = 7;
    devcfg.pre_cb = NULL;
    devcfg.post_cb = NULL;

    return spi_bus_add_device(host_, &devcfg, &spi_);
}

esp_err_t St7735::ensureDmaBuf(size_t min_bytes)
{
    if (dma_buf_ && dma_buf_bytes_ >= min_bytes) {
        return ESP_OK;
    }

    if (dma_buf_) {
        heap_caps_free(dma_buf_);
        dma_buf_ = nullptr;
    }

    if (dma_buf_bytes_ < min_bytes) {
        dma_buf_bytes_ = min_bytes;
    }

    dma_buf_ = static_cast<uint8_t *>(heap_caps_malloc(dma_buf_bytes_, MALLOC_CAP_DMA));
    if (!dma_buf_) {
        return ESP_ERR_NO_MEM;
    }
    dma_buf2_ = static_cast<uint8_t *>(heap_caps_malloc(dma_buf_bytes_, MALLOC_CAP_DMA));
    if (!dma_buf2_) {
        heap_caps_free(dma_buf_);
        dma_buf_ = nullptr;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

esp_err_t St7735::writePixels565(const uint16_t *pixels565, size_t count)
{
    if (count == 0) {
        return ESP_OK;
    }

    if (!dma_buf_) {
        esp_err_t err = ensureDmaBuf(4096);
        if (err != ESP_OK) {
            return err;
        }
    }

    esp_err_t err = ESP_OK;
    size_t chunk_pixels = dma_buf_bytes_ / 2;
    if (chunk_pixels == 0) {
        return ESP_ERR_INVALID_SIZE;
    }

    gpio_set_level(dc_gpio_, 1);

    spi_transaction_t trans[2];
    memset(trans, 0, sizeof(trans));

    size_t remaining = count;
    const uint16_t *p = pixels565;
    int in_flight = 0;
    int next_buf = 0;

    while (remaining > 0 || in_flight > 0) {
        if (remaining > 0 && in_flight < 2) {
            size_t n = remaining;
            if (n > chunk_pixels) {
                n = chunk_pixels;
            }

            uint8_t *buf = (next_buf == 0) ? dma_buf_ : dma_buf2_;
            for (size_t i = 0; i < n; i++) {
                uint16_t c = p[i];
                buf[i * 2] = (uint8_t)(c >> 8);
                buf[i * 2 + 1] = (uint8_t)(c & 0xFF);
            }

            spi_transaction_t *t = &trans[next_buf];
            t->length = n * 16;
            t->tx_buffer = buf;

            err = spi_device_queue_trans(spi_, t, portMAX_DELAY);
            if (err != ESP_OK) {
                break;
            }

            p += n;
            remaining -= n;
            in_flight++;
            next_buf ^= 1;
            continue;
        }

        spi_transaction_t *out = nullptr;
        esp_err_t get_err = spi_device_get_trans_result(spi_, &out, portMAX_DELAY);
        if (get_err != ESP_OK) {
            err = get_err;
            break;
        }
        in_flight--;
    }

    return err;
}

esp_err_t St7735::writePixelsBE(const uint8_t *pixels_be, size_t len_bytes)
{
    if (len_bytes == 0) {
        return ESP_OK;
    }
    if (!pixels_be) {
        return ESP_ERR_INVALID_ARG;
    }

    gpio_set_level(dc_gpio_, 1);

    size_t remaining = len_bytes;
    const uint8_t *p = pixels_be;

    while (remaining > 0) {
        size_t n = remaining;
        if (n > 32000) {
            n = 32000;
        }

        spi_transaction_t t;
        memset(&t, 0, sizeof(t));
        t.length = n * 8;
        t.tx_buffer = p;
        esp_err_t err = spi_device_transmit(spi_, &t);
        if (err != ESP_OK) {
            return err;
        }

        p += n;
        remaining -= n;
    }

    return ESP_OK;
}

esp_err_t St7735::writeCmd(uint8_t cmd)
{
    gpio_set_level(dc_gpio_, 0);

    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length = 8;
    t.tx_buffer = &cmd;
    return spi_device_transmit(spi_, &t);
}

esp_err_t St7735::writeData(const void *data, size_t len)
{
    if (len == 0) {
        return ESP_OK;
    }

    gpio_set_level(dc_gpio_, 1);

    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length = len * 8;
    t.tx_buffer = data;
    return spi_device_transmit(spi_, &t);
}

esp_err_t St7735::reset()
{
    gpio_set_level(rst_gpio_, 0);
    delayMs(20);
    gpio_set_level(rst_gpio_, 1);
    delayMs(150);
    return ESP_OK;
}

esp_err_t St7735::setAddrWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    x0 += x_offset_;
    x1 += x_offset_;
    y0 += y_offset_;
    y1 += y_offset_;

    uint8_t buf[4];

    ESP_RETURN_ON_ERROR(writeCmd(0x2A), TAG, "CASET failed");
    buf[0] = (uint8_t)(x0 >> 8);
    buf[1] = (uint8_t)(x0 & 0xFF);
    buf[2] = (uint8_t)(x1 >> 8);
    buf[3] = (uint8_t)(x1 & 0xFF);
    ESP_RETURN_ON_ERROR(writeData(buf, sizeof(buf)), TAG, "CASET data failed");

    ESP_RETURN_ON_ERROR(writeCmd(0x2B), TAG, "RASET failed");
    buf[0] = (uint8_t)(y0 >> 8);
    buf[1] = (uint8_t)(y0 & 0xFF);
    buf[2] = (uint8_t)(y1 >> 8);
    buf[3] = (uint8_t)(y1 & 0xFF);
    ESP_RETURN_ON_ERROR(writeData(buf, sizeof(buf)), TAG, "RASET data failed");

    return ESP_OK;
}

esp_err_t St7735::initDisplay(uint8_t rotation)
{
    ESP_RETURN_ON_ERROR(reset(), TAG, "reset failed");

    ESP_RETURN_ON_ERROR(writeCmd(0x01), TAG, "SWRESET failed");
    delayMs(150);

    ESP_RETURN_ON_ERROR(writeCmd(0x11), TAG, "SLPOUT failed");
    delayMs(120);

    {
        uint8_t data[] = {0x01, 0x2C, 0x2D};
        ESP_RETURN_ON_ERROR(writeCmd(0xB1), TAG, "FRMCTR1 failed");
        ESP_RETURN_ON_ERROR(writeData(data, sizeof(data)), TAG, "FRMCTR1 data failed");
    }
    {
        uint8_t data[] = {0x01, 0x2C, 0x2D};
        ESP_RETURN_ON_ERROR(writeCmd(0xB2), TAG, "FRMCTR2 failed");
        ESP_RETURN_ON_ERROR(writeData(data, sizeof(data)), TAG, "FRMCTR2 data failed");
    }
    {
        uint8_t data[] = {0x01, 0x2C, 0x2D, 0x01, 0x2C, 0x2D};
        ESP_RETURN_ON_ERROR(writeCmd(0xB3), TAG, "FRMCTR3 failed");
        ESP_RETURN_ON_ERROR(writeData(data, sizeof(data)), TAG, "FRMCTR3 data failed");
    }
    {
        uint8_t data[] = {0x07};
        ESP_RETURN_ON_ERROR(writeCmd(0xB4), TAG, "INVCTR failed");
        ESP_RETURN_ON_ERROR(writeData(data, sizeof(data)), TAG, "INVCTR data failed");
    }
    {
        uint8_t data[] = {0xA2, 0x02, 0x84};
        ESP_RETURN_ON_ERROR(writeCmd(0xC0), TAG, "PWCTR1 failed");
        ESP_RETURN_ON_ERROR(writeData(data, sizeof(data)), TAG, "PWCTR1 data failed");
    }
    {
        uint8_t data[] = {0xC5};
        ESP_RETURN_ON_ERROR(writeCmd(0xC1), TAG, "PWCTR2 failed");
        ESP_RETURN_ON_ERROR(writeData(data, sizeof(data)), TAG, "PWCTR2 data failed");
    }
    {
        uint8_t data[] = {0x0A, 0x00};
        ESP_RETURN_ON_ERROR(writeCmd(0xC2), TAG, "PWCTR3 failed");
        ESP_RETURN_ON_ERROR(writeData(data, sizeof(data)), TAG, "PWCTR3 data failed");
    }
    {
        uint8_t data[] = {0x8A, 0x2A};
        ESP_RETURN_ON_ERROR(writeCmd(0xC3), TAG, "PWCTR4 failed");
        ESP_RETURN_ON_ERROR(writeData(data, sizeof(data)), TAG, "PWCTR4 data failed");
    }
    {
        uint8_t data[] = {0x8A, 0xEE};
        ESP_RETURN_ON_ERROR(writeCmd(0xC4), TAG, "PWCTR5 failed");
        ESP_RETURN_ON_ERROR(writeData(data, sizeof(data)), TAG, "PWCTR5 data failed");
    }
    {
        uint8_t data[] = {0x0E};
        ESP_RETURN_ON_ERROR(writeCmd(0xC5), TAG, "VMCTR1 failed");
        ESP_RETURN_ON_ERROR(writeData(data, sizeof(data)), TAG, "VMCTR1 data failed");
    }

    ESP_RETURN_ON_ERROR(writeCmd(0x21), TAG, "INVON failed");

    {
        uint8_t data[] = {0x05};
        ESP_RETURN_ON_ERROR(writeCmd(0x3A), TAG, "COLMOD failed");
        ESP_RETURN_ON_ERROR(writeData(data, sizeof(data)), TAG, "COLMOD data failed");
    }

    ESP_RETURN_ON_ERROR(setRotation(rotation), TAG, "set rotation failed");

    {
        uint8_t data[] = {0x02, 0x1C, 0x07, 0x12, 0x37, 0x32, 0x29, 0x2D, 0x29, 0x25, 0x2B, 0x39, 0x00, 0x01, 0x03, 0x10};
        ESP_RETURN_ON_ERROR(writeCmd(0xE0), TAG, "GMCTRP1 failed");
        ESP_RETURN_ON_ERROR(writeData(data, sizeof(data)), TAG, "GMCTRP1 data failed");
    }
    {
        uint8_t data[] = {0x03, 0x1D, 0x07, 0x06, 0x2E, 0x2C, 0x29, 0x2D, 0x2E, 0x2E, 0x37, 0x3F, 0x00, 0x00, 0x02, 0x10};
        ESP_RETURN_ON_ERROR(writeCmd(0xE1), TAG, "GMCTRN1 failed");
        ESP_RETURN_ON_ERROR(writeData(data, sizeof(data)), TAG, "GMCTRN1 data failed");
    }

    ESP_RETURN_ON_ERROR(writeCmd(0x13), TAG, "NORON failed");
    delayMs(10);
    ESP_RETURN_ON_ERROR(writeCmd(0x29), TAG, "DISPON failed");
    delayMs(100);

    return ESP_OK;
}

void St7735::delayMs(uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}
