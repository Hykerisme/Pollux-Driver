#include "marble_lcd.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_sh8601.h"
#include "esp_log.h"

#include "fluid_upscale.hpp"
#include "marble_physics.hpp"

namespace
{
constexpr char kTag[] = "marble_lcd";
constexpr int kCenter = 57;
constexpr int kBowlRadius = 52;
constexpr int kBallRadius = 4;
constexpr int kBallTravel = 43;
constexpr int kDirtyPadding = 2;
constexpr uint16_t kBlack = 0x0000;
constexpr uint16_t kBowlColor = 0x10A3;
constexpr uint16_t kRimColor = 0x07FF;
constexpr uint16_t kAxisColor = 0x2945;
constexpr uint16_t kGravityColor = 0x07E0;
constexpr uint16_t kBallColor = 0xFD20;
constexpr uint16_t kBallHighlight = 0xFFFF;
constexpr int kStripBytes = fluid_upscale::kPanelSize * 40 * sizeof(uint16_t);

static const sh8601_lcd_init_cmd_t kInitCommands[] = {
    {0xFE, (uint8_t[]){0x00}, 1, 0},
    {0xC4, (uint8_t[]){0x80}, 1, 0},
    {0x3A, (uint8_t[]){0x55}, 1, 0},
    {0x35, (uint8_t[]){0x00}, 1, 0},
    {0x53, (uint8_t[]){0x20}, 1, 0},
    {0x51, (uint8_t[]){0xFF}, 1, 0},
    {0x36, (uint8_t[]){0xC0}, 1, 0},
    {0x63, (uint8_t[]){0xFF}, 1, 0},
    {0x2A, (uint8_t[]){0x00, 0x06, 0x01, 0xD7}, 4, 0},
    {0x2B, (uint8_t[]){0x00, 0x00, 0x01, 0xD1}, 4, 0},
    {0x11, nullptr, 0, 100},
    {0x29, nullptr, 0, 0},
};

bool IRAM_ATTR color_transfer_done(esp_lcd_panel_io_handle_t, esp_lcd_panel_io_event_data_t *, void *context)
{
    auto *sem = static_cast<SemaphoreHandle_t *>(context);
    BaseType_t higher_priority_task_woken = pdFALSE;
    xSemaphoreGiveFromISR(*sem, &higher_priority_task_woken);
    return higher_priority_task_woken == pdTRUE;
}

void set_pixel(uint16_t *pixels, int x, int y, uint16_t color)
{
    if (x >= 0 && x < fluid_upscale::kSourceSize && y >= 0 && y < fluid_upscale::kSourceSize)
        pixels[y * fluid_upscale::kSourceSize + x] = color;
}

void draw_disc(uint16_t *pixels, int cx, int cy, int radius, uint16_t color)
{
    for (int y = -radius; y <= radius; ++y)
        for (int x = -radius; x <= radius; ++x)
            if (x * x + y * y <= radius * radius)
                set_pixel(pixels, cx + x, cy + y, color);
}

void draw_line(uint16_t *pixels, int x0, int y0, int x1, int y1, uint16_t color)
{
    const int dx = std::abs(x1 - x0);
    const int sx = x0 < x1 ? 1 : -1;
    const int dy = -std::abs(y1 - y0);
    const int sy = y0 < y1 ? 1 : -1;
    int error = dx + dy;
    while (true)
    {
        set_pixel(pixels, x0, y0, color);
        if (x0 == x1 && y0 == y1)
            break;
        const int twice = 2 * error;
        if (twice >= dy)
        {
            error += dy;
            x0 += sx;
        }
        if (twice <= dx)
        {
            error += dx;
            y0 += sy;
        }
    }
}

struct Bounds
{
    int left = fluid_upscale::kSourceSize;
    int top = fluid_upscale::kSourceSize;
    int right = -1;
    int bottom = -1;

    void include(int x0, int y0, int x1, int y1)
    {
        left = std::min(left, x0);
        top = std::min(top, y0);
        right = std::max(right, x1);
        bottom = std::max(bottom, y1);
    }
};
}

esp_err_t MarbleLcd::init()
{
    dma_sem_ = xSemaphoreCreateCounting(2, 2);
    if (dma_sem_ == nullptr)
        return ESP_ERR_NO_MEM;

    spi_bus_config_t bus_config = {};
    bus_config.sclk_io_num = GPIO_NUM_14;
    bus_config.data0_io_num = GPIO_NUM_9;
    bus_config.data1_io_num = GPIO_NUM_10;
    bus_config.data2_io_num = GPIO_NUM_11;
    bus_config.data3_io_num = GPIO_NUM_12;
    bus_config.max_transfer_sz = kStripBytes;
    esp_err_t err = spi_bus_initialize(SPI2_HOST, &bus_config, SPI_DMA_CH_AUTO);
    if (err != ESP_OK)
        return err;

    esp_lcd_panel_io_spi_config_t io_config = {};
    io_config.cs_gpio_num = GPIO_NUM_15;
    io_config.dc_gpio_num = GPIO_NUM_NC;
    io_config.spi_mode = 0;
    io_config.pclk_hz = 80 * 1000 * 1000;
    io_config.trans_queue_depth = 2;
    io_config.on_color_trans_done = color_transfer_done;
    io_config.user_ctx = &dma_sem_;
    io_config.lcd_cmd_bits = 32;
    io_config.lcd_param_bits = 8;
    io_config.flags.quad_mode = 1;
    if ((err = esp_lcd_new_panel_io_spi(SPI2_HOST, &io_config, &io_)) != ESP_OK)
        return err;

    sh8601_vendor_config_t vendor_config = {};
    vendor_config.init_cmds = kInitCommands;
    vendor_config.init_cmds_size = sizeof(kInitCommands) / sizeof(kInitCommands[0]);
    vendor_config.flags.use_qspi_interface = 1;

    esp_lcd_panel_dev_config_t panel_config = {};
    panel_config.reset_gpio_num = GPIO_NUM_13;
    panel_config.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
    panel_config.data_endian = LCD_RGB_DATA_ENDIAN_BIG;
    panel_config.bits_per_pixel = 16;
    panel_config.vendor_config = &vendor_config;
    if ((err = esp_lcd_new_panel_sh8601(io_, &panel_config, &panel_)) != ESP_OK ||
        (err = esp_lcd_panel_reset(panel_)) != ESP_OK ||
        (err = esp_lcd_panel_init(panel_)) != ESP_OK ||
        (err = esp_lcd_panel_set_gap(panel_, 8, 0)) != ESP_OK ||
        (err = esp_lcd_panel_disp_on_off(panel_, true)) != ESP_OK)
        return err;

    constexpr size_t kCanvasBytes = fluid_upscale::kSourceSize * fluid_upscale::kSourceSize * sizeof(uint16_t);
    background_ = static_cast<uint16_t *>(heap_caps_malloc(kCanvasBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    canvas_ = static_cast<uint16_t *>(heap_caps_malloc(kCanvasBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (background_ == nullptr || canvas_ == nullptr)
        return ESP_ERR_NO_MEM;
    for (auto &band : bands_)
    {
        band = static_cast<uint16_t *>(heap_caps_malloc(kStripBytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
        if (band == nullptr)
            return ESP_ERR_NO_MEM;
        std::memset(band, 0, kStripBytes);
    }

    draw_background();
    std::memcpy(canvas_, background_, kCanvasBytes);
    ESP_LOGI(kTag, "SH8601 initialized for Marble 116x116 partial rendering");
    return ESP_OK;
}

void MarbleLcd::draw_background()
{
    constexpr int kFullSize = fluid_upscale::kSourceSize;
    const float center = (kFullSize - 1) * 0.5f;
    for (int y = 0; y < kFullSize; ++y)
    {
        for (int x = 0; x < kFullSize; ++x)
        {
            const float dx = x - center;
            const float dy = y - center;
            const float distance = std::hypot(dx, dy);
            uint16_t color = kBlack;
            if (distance <= kBowlRadius - 2)
                color = kBowlColor;
            else if (distance <= kBowlRadius)
                color = kRimColor;
            background_[y * kFullSize + x] = color;
        }
    }

    for (int offset = -kBowlRadius + 3; offset <= kBowlRadius - 3; ++offset)
    {
        set_pixel(background_, kCenter + offset, kCenter, kAxisColor);
        set_pixel(background_, kCenter, kCenter + offset, kAxisColor);
    }
    draw_disc(background_, kCenter, kCenter, 2, kRimColor);
}

esp_err_t MarbleLcd::submit_rows(int y, int rows)
{
    constexpr int kRowBytes = fluid_upscale::kRowBytes;
    int current_y = y;
    const int end_y = y + rows;
    while (current_y < end_y)
    {
        int band_rows = std::min(kBandRows, end_y - current_y);
        if (current_y + band_rows < fluid_upscale::kPanelSize)
            band_rows &= ~3;
        if (band_rows <= 0)
            return ESP_ERR_INVALID_ARG;

        if (xSemaphoreTake(dma_sem_, pdMS_TO_TICKS(2000)) != pdTRUE)
            return ESP_ERR_TIMEOUT;
        uint16_t *band = bands_[next_band_];
        fluid_upscale::detail::VectorStats stats{};
        if (!fluid_upscale::upscale_stripe(canvas_, band, current_y, band_rows, kRowBytes, &stats))
        {
            xSemaphoreGive(dma_sem_);
            return ESP_ERR_INVALID_ARG;
        }
        const esp_err_t err = esp_lcd_panel_draw_bitmap(panel_, 0, current_y,
                                                       fluid_upscale::kPanelSize, current_y + band_rows, band);
        if (err != ESP_OK)
        {
            xSemaphoreGive(dma_sem_);
            return err;
        }
        next_band_ ^= 1U;
        current_y += band_rows;
    }
    return ESP_OK;
}

esp_err_t MarbleLcd::render(const MarbleTelemetry &telemetry)
{
    if (panel_ == nullptr || canvas_ == nullptr || background_ == nullptr)
        return ESP_ERR_INVALID_STATE;

    constexpr float kWorldTravel = MarblePhysics::kRadius - 0.12f;
    const float scale = static_cast<float>(kBallTravel) / kWorldTravel;
    const int ball_x = static_cast<int>(std::lround(kCenter + telemetry.x * scale));
    const int ball_y = static_cast<int>(std::lround(kCenter - telemetry.y * scale));

    const float ax = telemetry.acceleration[0] / 9.80665f;
    const float ay = telemetry.acceleration[1] / 9.80665f;
    const float horizontal = std::hypot(ax, ay);
    const float arrow_length = std::min(22.0f, horizontal * 22.0f);
    int arrow_x = kCenter;
    int arrow_y = kCenter;
    if (horizontal > 1e-3f)
    {
        arrow_x += static_cast<int>(std::lround(ax * arrow_length / horizontal));
        arrow_y -= static_cast<int>(std::lround(ay * arrow_length / horizontal));
    }

    Bounds dirty{};
    if (!rendered_)
    {
        std::memcpy(canvas_, background_, fluid_upscale::kSourceSize * fluid_upscale::kSourceSize * sizeof(uint16_t));
        dirty.include(0, 0, fluid_upscale::kSourceSize - 1, fluid_upscale::kSourceSize - 1);
    }
    else
    {
        dirty.include(last_ball_x_ - kBallRadius - kDirtyPadding, last_ball_y_ - kBallRadius - kDirtyPadding,
                      last_ball_x_ + kBallRadius + kDirtyPadding, last_ball_y_ + kBallRadius + kDirtyPadding);
        dirty.include(ball_x - kBallRadius - kDirtyPadding, ball_y - kBallRadius - kDirtyPadding,
                      ball_x + kBallRadius + kDirtyPadding, ball_y + kBallRadius + kDirtyPadding);
        dirty.include(std::min(kCenter, last_arrow_x_) - kDirtyPadding,
                      std::min(kCenter, last_arrow_y_) - kDirtyPadding,
                      std::max(kCenter, last_arrow_x_) + kDirtyPadding,
                      std::max(kCenter, last_arrow_y_) + kDirtyPadding);
        dirty.include(std::min(kCenter, arrow_x) - kDirtyPadding,
                      std::min(kCenter, arrow_y) - kDirtyPadding,
                      std::max(kCenter, arrow_x) + kDirtyPadding,
                      std::max(kCenter, arrow_y) + kDirtyPadding);
        dirty.left = std::clamp(dirty.left, 0, fluid_upscale::kSourceSize - 1);
        dirty.top = std::clamp(dirty.top, 0, fluid_upscale::kSourceSize - 1);
        dirty.right = std::clamp(dirty.right, 0, fluid_upscale::kSourceSize - 1);
        dirty.bottom = std::clamp(dirty.bottom, 0, fluid_upscale::kSourceSize - 1);
        for (int row = dirty.top; row <= dirty.bottom; ++row)
        {
            std::memcpy(canvas_ + row * fluid_upscale::kSourceSize + dirty.left,
                        background_ + row * fluid_upscale::kSourceSize + dirty.left,
                        static_cast<size_t>(dirty.right - dirty.left + 1) * sizeof(uint16_t));
        }
    }

    draw_line(canvas_, kCenter, kCenter, arrow_x, arrow_y, kGravityColor);
    draw_disc(canvas_, ball_x, ball_y, kBallRadius, kBallColor);
    draw_disc(canvas_, ball_x - 1, ball_y - 1, 1, kBallHighlight);
    last_ball_x_ = ball_x;
    last_ball_y_ = ball_y;
    last_arrow_x_ = arrow_x;
    last_arrow_y_ = arrow_y;
    rendered_ = true;

    int panel_y = std::max(0, dirty.top * 4 - 4);
    panel_y &= ~3;
    int panel_end = std::min(fluid_upscale::kPanelSize, (dirty.bottom + 1) * 4 + 4);
    if (panel_end < fluid_upscale::kPanelSize)
        panel_end = (panel_end + 3) & ~3;
    else
        panel_end = fluid_upscale::kPanelSize;
    return submit_rows(panel_y, panel_end - panel_y);
}
