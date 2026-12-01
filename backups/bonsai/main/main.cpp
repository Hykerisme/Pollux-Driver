// Pollux 电子盆景 - ESP32-S3-Touch-AMOLED-1.43C firmware demo.
//
// Renders scenes/current_bonsai_v2.yaml on the 466x466 round AMOLED.
// Scene expressions are compiled to C++ at build time (tools/gen_scene.py);
// ${pitch}/${roll}/${yaw}/${ax..gz}/${shake} come from the onboard
// LSM6DS3TR-C IMU, ${time} from esp_timer and ${encoder} from a slow virtual
// knob (the board has no physical encoder).
//
// Framebuffer strategy (internal SRAM is 512 KB):
//   * Two 466 x 40 RGB565 DMA strip buffers in internal DMA-capable RAM
//     (~37 KB each). No full-screen double buffering.
//   * The renderer rasterizes each band straight into a strip buffer at
//     1/RENDER_DIV resolution, then the band is expanded 2x in place.
//   * The panel IO is asynchronous (on_color_trans_done -> counting
//     semaphore): band N is transferred by DMA while band N+1 is rendered
//     into the other strip.

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_sh8601.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "bonsai_imu.hpp"
#include "bonsai_renderer.hpp"
#include "bonsai_scene_data.h"

static const char *TAG = "pollux_bonsai";

#define LCD_WIDTH 466
#define LCD_HEIGHT 466
#define LCD_SCLK GPIO_NUM_14
#define LCD_CS GPIO_NUM_15
#define LCD_RST GPIO_NUM_13
#define LCD_SIO0 GPIO_NUM_9
#define LCD_SIO1 GPIO_NUM_10
#define LCD_SIO2 GPIO_NUM_11
#define LCD_SIO3 GPIO_NUM_12
#define BOOT_BUTTON GPIO_NUM_0

// Render resolution divisor: 1 = native 466 px, 2(and more) = 233 px (2x upscale).
#define BONSAI_RENDER_DIV 2
// Rows pushed to the panel per DMA transaction (one strip buffer).
#define BAND_ROWS 40
// Panel QSPI clock: 40 MHz in the reference demo; 80 MHz halves flush time.
#define LCD_PCLK_HZ (80 * 1000 * 1000)
// Logical x shift applied to every flush (the driver adds set_gap(8)).
#define LCD_X_SHIFT 0
// Asynchronous strip flush via on_color_trans_done: while one strip is being
// transferred by DMA the CPU renders the next band into the other strip.
#define LCD_ASYNC_FLUSH 1
// Target frame period.
#define FRAME_PERIOD_MS 25
// Temporary scene-design compensation: the YAML scene was authored with the
// opposite pitch convention, so the expressions are fed -pitch while the IMU
// sample keeps the physical orientation. Set to +1.0f once the scene is fixed.
#define BONSAI_SCENE_PITCH_SIGN (-1.0f)
// Additional scene-side pitch offset (degrees), applied after the sign flip.
#define BONSAI_SCENE_PITCH_OFFSET (45.0f)

static esp_lcd_panel_handle_t s_panel;
static uint16_t *s_band_buf[2];
static SemaphoreHandle_t s_band_sem;
static BsRenderer s_renderer;
static BonsaiImu s_imu;

static const sh8601_lcd_init_cmd_t s_init_commands[] = {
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
    {0x11, NULL, 0, 100},
    {0x29, NULL, 0, 0},
};

// Called from ISR when a strip buffer finished transferring: return the DMA
// token so the render loop may refill that strip.
static bool IRAM_ATTR on_color_trans_done(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_io_event_data_t *edata,
                                          void *user_ctx)
{
    (void)panel_io;
    (void)edata;
    (void)user_ctx;
    BaseType_t woken = pdFALSE;
    if (s_band_sem != nullptr)
    {
        xSemaphoreGiveFromISR(s_band_sem, &woken);
    }
    return woken == pdTRUE;
}

// Bring the SH8601 up exactly like the reference demo. Keep the optional bus
// pins zero-initialised (do not set mosi/miso/quadwp/quadhd to -1) and do not
// configure GPIO0 before this point: those variants produced a fully blank
// panel on this board even though the init commands returned ESP_OK.
static void panel_init()
{
    spi_bus_config_t bus_cfg = {};
    bus_cfg.sclk_io_num = LCD_SCLK;
    bus_cfg.data0_io_num = LCD_SIO0;
    bus_cfg.data1_io_num = LCD_SIO1;
    bus_cfg.data2_io_num = LCD_SIO2;
    bus_cfg.data3_io_num = LCD_SIO3;
    bus_cfg.max_transfer_sz = LCD_WIDTH * BAND_ROWS * 2;
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus_cfg, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_handle_t io = nullptr;
    esp_lcd_panel_io_spi_config_t io_cfg = {};
    io_cfg.cs_gpio_num = LCD_CS;
    io_cfg.dc_gpio_num = GPIO_NUM_NC;
    io_cfg.spi_mode = 0;
    io_cfg.pclk_hz = LCD_PCLK_HZ;
    io_cfg.trans_queue_depth = 2;
    io_cfg.on_color_trans_done = LCD_ASYNC_FLUSH ? on_color_trans_done : nullptr;
    io_cfg.lcd_cmd_bits = 32;
    io_cfg.lcd_param_bits = 8;
    io_cfg.flags.quad_mode = 1;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI2_HOST, &io_cfg, &io));

    sh8601_vendor_config_t vendor_cfg = {};
    vendor_cfg.init_cmds = s_init_commands;
    vendor_cfg.init_cmds_size = sizeof(s_init_commands) / sizeof(s_init_commands[0]);
    vendor_cfg.flags.use_qspi_interface = 1;

    esp_lcd_panel_dev_config_t panel_cfg = {};
    panel_cfg.reset_gpio_num = LCD_RST;
    panel_cfg.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
    panel_cfg.data_endian = LCD_RGB_DATA_ENDIAN_BIG;
    panel_cfg.bits_per_pixel = 16;
    panel_cfg.vendor_config = &vendor_cfg;
    ESP_ERROR_CHECK(esp_lcd_new_panel_sh8601(io, &panel_cfg, &s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_set_gap(s_panel, 8, 0));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(s_panel, true));
}

// The SH8601 latches each RGB565 pixel big-endian while the ESP32 stores
// uint16_t little-endian, so pixel bytes are swapped on the way out.
static inline uint16_t bswap16(uint16_t v)
{
    return static_cast<uint16_t>((v >> 8) | (v << 8));
}

// Nearest-neighbour 2x expansion in place, also byte-swapping for the panel.
// Iterate from the end so source pixels are read before their cells are
// overwritten; destinations always have a higher offset than the source.
static void upscale2x_in_place(uint16_t *buf, int src_rows, int src_w)
{
    const int dst_w = src_w * 2;
    for (int r = src_rows - 1; r >= 0; --r)
    {
        for (int x = src_w - 1; x >= 0; --x)
        {
            const uint16_t v = bswap16(buf[r * src_w + x]);
            uint16_t *d0 = buf + static_cast<size_t>(2 * r) * dst_w + 2 * x;
            uint16_t *d1 = d0 + dst_w;
            d0[0] = v;
            d0[1] = v;
            d1[0] = v;
            d1[1] = v;
        }
    }
}

static void swap565_in_place(uint16_t *buf, size_t count)
{
    for (size_t i = 0; i < count; ++i)
    {
        buf[i] = bswap16(buf[i]);
    }
}

static inline uint8_t color_to_u8(float v)
{
    if (!(v > 0.0f))
        return 0;
    if (v >= 255.0f)
        return 255;
    return static_cast<uint8_t>(v + 0.5f);
}

static inline float finite_or(float v, float fallback)
{
    return isfinite(v) ? v : fallback;
}

static esp_err_t flush_strip(int y, int rows, const uint16_t *strip)
{
    return esp_lcd_panel_draw_bitmap(s_panel, LCD_X_SHIFT, y, LCD_X_SHIFT + LCD_WIDTH, y + rows, strip);
}

static void imu_task(void *)
{
    s_imu.init();
    while (true)
    {
        s_imu.update();
        vTaskDelay(pdMS_TO_TICKS(16)); // reference project's IMU sample period
    }
}

static void render_task(void *)
{
    static BsDrawShape shapes[BONSAI_SHAPE_COUNT];
    static float vals[BS_PROP_COUNT];

    const int64_t boot_us = esp_timer_get_time();
    int64_t prev_us = boot_us;
    uint64_t frame = 0;
    int64_t fps_window_us = boot_us;
    int64_t draw_us_sum = 0;
    int64_t upscale_us_sum = 0;
    int64_t wait_us_sum = 0;
    int64_t submit_us_sum = 0;
    float encoder = 0.0f;
    bool boot_prev = true;
    const int div = s_renderer.div();
    const int src_size = s_renderer.size();

    while (true)
    {
        const int64_t t0 = esp_timer_get_time();
        float dt_ms = static_cast<float>(t0 - prev_us) * 1e-3f;
        prev_us = t0;
        if (dt_ms > 100.0f)
            dt_ms = 100.0f;

        // Virtual magnetic encoder: slow turntable rotation (12 deg/s).
        encoder += dt_ms * 0.012f;
        while (encoder >= 360.0f)
            encoder -= 360.0f;

        // BOOT button taps inject shake energy, like knocking the puck.
        const bool boot_down = gpio_get_level(BOOT_BUTTON) == 0;
        if (boot_down && !boot_prev)
        {
            s_imu.nudge_shake(1.0f);
        }
        boot_prev = boot_down;

        const BonsaiImuSample imu = s_imu.snapshot();
        BsVars vars;
        vars.time = static_cast<float>(t0 - boot_us) * 0.001f;
        vars.time_s = static_cast<float>(t0 - boot_us) * 1e-6f;
        vars.pitch = BONSAI_SCENE_PITCH_SIGN * imu.pitch + BONSAI_SCENE_PITCH_OFFSET;
        vars.roll = imu.roll;
        vars.yaw = imu.yaw;
        vars.ax = imu.ax;
        vars.ay = imu.ay;
        vars.az = imu.az;
        vars.gx = imu.gx;
        vars.gy = imu.gy;
        vars.gz = imu.gz;
        vars.shake = imu.shake;
        vars.encoder = encoder;

        int count = 0;
        for (int i = 0; i < BONSAI_SHAPE_COUNT; ++i)
        {
            const bs_shape_desc_t &desc = k_bonsai_shapes[i];
            if (!desc.visible)
                continue;
            k_bonsai_eval[i](vars, vals);
            BsDrawShape &out = shapes[count];
            out.type = desc.type;
            out.filled = desc.filled;
            out.cx = finite_or(vals[BS_PROP_X], desc.init[BS_PROP_X]);
            out.cy = finite_or(vals[BS_PROP_Y], desc.init[BS_PROP_Y]);
            out.w = finite_or(vals[BS_PROP_W], desc.init[BS_PROP_W]);
            out.h = finite_or(vals[BS_PROP_H], desc.init[BS_PROP_H]);
            out.rot = finite_or(vals[BS_PROP_ROT], desc.init[BS_PROP_ROT]);
            out.extra = finite_or(vals[BS_PROP_EXTRA], desc.init[BS_PROP_EXTRA]);
            out.r = color_to_u8(finite_or(vals[BS_PROP_R], desc.init[BS_PROP_R]));
            out.g = color_to_u8(finite_or(vals[BS_PROP_G], desc.init[BS_PROP_G]));
            out.b = color_to_u8(finite_or(vals[BS_PROP_B], desc.init[BS_PROP_B]));
            out.a = color_to_u8(finite_or(vals[BS_PROP_A], desc.init[BS_PROP_A]));
            ++count;
        }

        const int64_t r0 = esp_timer_get_time();
        s_renderer.begin_frame(shapes, count, BONSAI_BG_R, BONSAI_BG_G, BONSAI_BG_B);

        int band = 0;
        for (int y = 0; y < LCD_HEIGHT; y += BAND_ROWS, ++band)
        {
            int rows_out = LCD_HEIGHT - y;
            if (rows_out > BAND_ROWS)
                rows_out = BAND_ROWS;
            const int rows_src = rows_out / div;
            const int row0 = y / div;
            const int row1 = row0 + rows_src;

            uint16_t *strip = s_band_buf[band & 1];
            // Wait until this strip's previous DMA transfer has completed.
            // The timeout is only a safety net (a 37 KB QSPI transfer takes
            // ~2 ms); it keeps the demo alive if the callback never fires.
            const int64_t w0 = esp_timer_get_time();
#if LCD_ASYNC_FLUSH
            if (xSemaphoreTake(s_band_sem, pdMS_TO_TICKS(2000)) != pdTRUE)
            {
                static uint32_t timeouts = 0;
                if ((timeouts++ % 30) == 0)
                {
                    ESP_LOGW(TAG, "DMA strip completion timeout");
                }
            }
#endif
            const int64_t w1 = esp_timer_get_time();
            s_renderer.draw_rows(strip, row0, row1);
            const int64_t w2 = esp_timer_get_time();
            if (div == 2)
            {
                upscale2x_in_place(strip, rows_src, src_size); // includes swap
            }
            else
            {
                swap565_in_place(strip, static_cast<size_t>(rows_out) * LCD_WIDTH);
            }
            const int64_t w3 = esp_timer_get_time();
            const esp_err_t flush_err = flush_strip(y, rows_out, strip);
            if (flush_err != ESP_OK)
            {
                static uint32_t flush_errors = 0;
                if ((flush_errors++ % 30) == 0)
                {
                    ESP_LOGE(TAG, "flush failed: %s", esp_err_to_name(flush_err));
                }
            }
            const int64_t w4 = esp_timer_get_time();

            wait_us_sum += w1 - w0;
            draw_us_sum += w2 - w1;
            upscale_us_sum += w3 - w2;
            submit_us_sum += w4 - w3;
        }
        const int64_t r1 = esp_timer_get_time();
        (void)r0;

        ++frame;
        if ((frame % 30) == 0)
        {
            const int64_t window_us = r1 - fps_window_us;
            fps_window_us = r1;
            const float fps = window_us > 0 ? 30.0f * 1e6f / static_cast<float>(window_us) : 0.0f;
            const float frame_ms = window_us / 30.0f / 1000.0f;
            ESP_LOGI(TAG,
                     "fps=%.1f frame=%.1fms draw=%.1f up=%.1f wait=%.1f submit=%.1f "
                     "shapes=%d px=%d enc=%.0f shake=%.2f",
                     fps, frame_ms, draw_us_sum / 30.0f / 1000.0f, upscale_us_sum / 30.0f / 1000.0f,
                     wait_us_sum / 30.0f / 1000.0f, submit_us_sum / 30.0f / 1000.0f, count,
                     s_renderer.last_drawn_pixels(), encoder, imu.shake);
            draw_us_sum = 0;
            upscale_us_sum = 0;
            wait_us_sum = 0;
            submit_us_sum = 0;
        }

        const int elapsed_ms = static_cast<int>((r1 - t0) / 1000);
        const int remain_ms = FRAME_PERIOD_MS - elapsed_ms;
        if (remain_ms > 0)
        {
            vTaskDelay(pdMS_TO_TICKS(remain_ms));
        }
    }
}

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "Pollux Bonsai: %d shapes, canvas %dx%d, render div=%d", BONSAI_SHAPE_COUNT, BONSAI_CANVAS_WIDTH,
             BONSAI_CANVAS_HEIGHT, BONSAI_RENDER_DIV);

    s_band_sem = xSemaphoreCreateCounting(2, 2);
    assert(s_band_sem != nullptr);

    panel_init();

    const size_t strip_bytes = static_cast<size_t>(LCD_WIDTH) * BAND_ROWS * sizeof(uint16_t);
    for (int i = 0; i < 2; ++i)
    {
        s_band_buf[i] = static_cast<uint16_t *>(heap_caps_malloc(strip_bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
        assert(s_band_buf[i] != nullptr);
    }
    memset(s_band_buf[0], 0, strip_bytes);
    memset(s_band_buf[1], 0, strip_bytes);

    assert(s_renderer.init(BONSAI_RENDER_DIV));

    ESP_LOGI(TAG, "internal free=%u PSRAM free=%u strip=%uB x2 div=%d async=%d",
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)), static_cast<unsigned>(strip_bytes),
             s_renderer.div(), LCD_ASYNC_FLUSH);

    // Configure the BOOT button only after the panel is up (see panel_init).
    gpio_config_t boot_cfg = {};
    boot_cfg.pin_bit_mask = 1ULL << BOOT_BUTTON;
    boot_cfg.mode = GPIO_MODE_INPUT;
    boot_cfg.pull_up_en = GPIO_PULLUP_ENABLE;
    boot_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    boot_cfg.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&boot_cfg);

    xTaskCreatePinnedToCore(imu_task, "bonsai_imu", 4096, nullptr, 5, nullptr, 0);
    xTaskCreatePinnedToCore(render_task, "bonsai_render", 8192, nullptr, 5, nullptr, 1);
}
