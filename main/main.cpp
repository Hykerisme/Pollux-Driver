#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_sh8601.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "bonsai_imu.hpp"
#include "fluid_demo.hpp"
#include "fluid_upscale.hpp"
#include "wall_haptic.hpp"

static const char *TAG = "pollux_fluid";

constexpr int kLcdSize = 466;
constexpr int kBandRows = 40;
constexpr int kFramePeriodUs = 1000000 / 240;
constexpr int kFramePeriodMs = (kFramePeriodUs + 999) / 1000;
constexpr gpio_num_t kBootButton = GPIO_NUM_0;
constexpr int kStripBytes = kLcdSize * kBandRows * sizeof(uint16_t);
static_assert(kLcdSize == 466 && FluidDemo::kSize == 116);

static esp_lcd_panel_handle_t s_panel;
static uint16_t *s_band_buf[2];
static SemaphoreHandle_t s_band_sem;
static QueueHandle_t s_splashes;
static QueueHandle_t s_hit_gains;
static QueueHandle_t s_push_gains;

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
    {0x11, nullptr, 0, 100},
    {0x29, nullptr, 0, 0},
};

static bool IRAM_ATTR on_color_trans_done(esp_lcd_panel_io_handle_t, esp_lcd_panel_io_event_data_t *, void *)
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s_band_sem, &woken);
    return woken == pdTRUE;
}

static void panel_init()
{
    spi_bus_config_t bus_cfg = {};
    bus_cfg.sclk_io_num = GPIO_NUM_14;
    bus_cfg.data0_io_num = GPIO_NUM_9;
    bus_cfg.data1_io_num = GPIO_NUM_10;
    bus_cfg.data2_io_num = GPIO_NUM_11;
    bus_cfg.data3_io_num = GPIO_NUM_12;
    bus_cfg.max_transfer_sz = kStripBytes;
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus_cfg, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_handle_t io = nullptr;
    esp_lcd_panel_io_spi_config_t io_cfg = {};
    io_cfg.cs_gpio_num = GPIO_NUM_15;
    io_cfg.dc_gpio_num = GPIO_NUM_NC;
    io_cfg.spi_mode = 0;
    io_cfg.pclk_hz = 80 * 1000 * 1000;
    io_cfg.trans_queue_depth = 2;
    io_cfg.on_color_trans_done = on_color_trans_done;
    io_cfg.lcd_cmd_bits = 32;
    io_cfg.lcd_param_bits = 8;
    io_cfg.flags.quad_mode = 1;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI2_HOST, &io_cfg, &io));

    sh8601_vendor_config_t vendor_cfg = {};
    vendor_cfg.init_cmds = s_init_commands;
    vendor_cfg.init_cmds_size = sizeof(s_init_commands) / sizeof(s_init_commands[0]);
    vendor_cfg.flags.use_qspi_interface = 1;

    esp_lcd_panel_dev_config_t panel_cfg = {};
    panel_cfg.reset_gpio_num = GPIO_NUM_13;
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

static constexpr gpio_num_t kAmpEnable = GPIO_NUM_46;
static constexpr int kHapticDmaFrames = 80;
static constexpr int kHapticDmaMs = 1000 * kHapticDmaFrames / wall_haptic::kSampleRate;
static constexpr int kHitStaleMs = 2 * kFramePeriodMs;
static constexpr int kHitStaleBlocks = kHitStaleMs / kHapticDmaMs;
static constexpr int kHitStepFrames = wall_haptic::kSampleRate * FluidDemo::kStepUs / 1000000;
static constexpr int kHitBatchSteps = kHitStaleMs * 1000 / FluidDemo::kStepUs;

struct HitBatch
{
    wall_haptic::HitGains gains[kHitBatchSteps];
    int count;
};

static constexpr uint8_t kDacVolumeReg = 0x32;
static constexpr uint8_t kDacVolume = 160;
static constexpr uint8_t kTestDacVolume = 156;
static constexpr int kTestGainQ8 = [] {
    // The ES8311 volume step is 0.5 dB; compensate digitally without changing other voices.
    unsigned gain = 1U << 16;
    for (int reg = kTestDacVolume; reg < kDacVolume; ++reg)
        gain = (gain * 61870U + 32768U) >> 16;
    return (gain + 128U) >> 8;
}();
static_assert(kHapticDmaFrames * 1000 % wall_haptic::kSampleRate == 0);

static esp_err_t haptic_init(i2c_master_bus_handle_t bus, i2s_chan_handle_t &tx, i2c_master_dev_handle_t &codec)
{
    gpio_config_t amp_cfg = {};
    amp_cfg.pin_bit_mask = 1ULL << kAmpEnable;
    amp_cfg.mode = GPIO_MODE_INPUT_OUTPUT;
    ESP_RETURN_ON_ERROR(gpio_set_level(kAmpEnable, 0), TAG, "disable PA");
    ESP_RETURN_ON_ERROR(gpio_config(&amp_cfg), TAG, "configure PA");

    i2s_chan_config_t chan = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan.dma_desc_num = 2;
    chan.dma_frame_num = kHapticDmaFrames;
    chan.auto_clear_after_cb = true;
    ESP_RETURN_ON_ERROR(i2s_new_channel(&chan, &tx, nullptr), TAG, "allocate haptic TX");
    i2s_std_config_t format = {};
    format.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(wall_haptic::kSampleRate);
    format.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
    format.gpio_cfg.mclk = GPIO_NUM_38;
    format.gpio_cfg.bclk = GPIO_NUM_39;
    format.gpio_cfg.ws = GPIO_NUM_40;
    format.gpio_cfg.dout = GPIO_NUM_41;
    format.gpio_cfg.din = I2S_GPIO_UNUSED;
    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(tx, &format), TAG, "configure haptic TX");
    ESP_RETURN_ON_ERROR(i2s_channel_enable(tx), TAG, "start haptic clocks");

    i2c_device_config_t dev = {};
    dev.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev.device_address = 0x18;
    dev.scl_speed_hz = 100000;
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus, &dev, &codec), TAG, "add ES8311");

    // ES8311 DAC path from the board's audio demo: 4.096 MHz MCLK, 16 kHz/16-bit Philips, PA held off.
    constexpr uint8_t setup[][2] = {
        {0x44, 0x08}, {0x44, 0x08}, {0x01, 0x30},
        {0x02, 0x00}, {0x03, 0x10}, {0x16, 0x24},
        {0x04, 0x10}, {0x05, 0x00}, {0x0B, 0x00},
        {0x0C, 0x00}, {0x10, 0x1F}, {0x11, 0x7F},
        {0x00, 0x80}, {0x01, 0x3F}, {0x13, 0x10},
        {0x1B, 0x0A}, {0x1C, 0x6A}, {0x44, 0x58},
        {0x09, 0x0C}, {0x0A, 0x0C}, {0x04, 0x20},
        {0x07, 0x00}, {0x08, 0xFF}, {0x06, 0x03},
        {0x17, 0xBF}, {0x0E, 0x02}, {0x12, 0x00},
        {0x14, 0x1A}, {0x0D, 0x01}, {0x15, 0x40},
        {0x37, 0x08}, {0x45, 0x00}, {kDacVolumeReg, kDacVolume},
        {0x31, 0x00},
    };
    for (const auto &reg : setup)
        ESP_RETURN_ON_ERROR(i2c_master_transmit(codec, reg, sizeof(reg), 40), TAG, "initialize ES8311");
    uint8_t volume = 0;
    ESP_RETURN_ON_ERROR(i2c_master_transmit_receive(codec, &kDacVolumeReg, 1, &volume, 1, 40), TAG, "read ES8311 volume");
    ESP_RETURN_ON_FALSE(volume == kDacVolume, ESP_ERR_INVALID_RESPONSE, TAG, "unexpected DAC readback %u", volume);
    return ESP_OK;
}

static bool parse_haptic_test(const char *line, wall_haptic::TestConfig &config)
{
    const char *cursor = line;
    while (*cursor == ' ' || *cursor == '\t')
        ++cursor;
    if (std::strncmp(cursor, "haptic-test", sizeof("haptic-test") - 1) != 0 ||
        (cursor[sizeof("haptic-test") - 1] != '\0' && cursor[sizeof("haptic-test") - 1] != ' ' &&
         cursor[sizeof("haptic-test") - 1] != '\t'))
        return false;
    cursor += sizeof("haptic-test") - 1;

    int values[6];
    int count = 0;
    for (;;)
    {
        while (*cursor == ' ' || *cursor == '\t')
            ++cursor;
        if (*cursor == '\0')
            break;
        if (count == 6)
            return false;
        char *end = nullptr;
        const long parsed = std::strtol(cursor, &end, 10);
        if (end == cursor || parsed < INT32_MIN || parsed > INT32_MAX)
            return false;
        values[count++] = static_cast<int>(parsed);
        cursor = end;
    }
    if (count == 0)
        return true;
    if (count != 6)
        return false;

    config = {values[0], values[1], values[2], values[3], values[4], values[5]};
    return wall_haptic::valid_test_config(config);
}

static void haptic_task(void *arg)
{
    i2s_chan_handle_t tx = nullptr;
    i2c_master_dev_handle_t codec = nullptr;
    esp_err_t err = haptic_init(static_cast<i2c_master_bus_handle_t>(arg), tx, codec);
    if (err == ESP_OK)
    {
        usb_serial_jtag_driver_config_t usb_cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
        const auto usb_err = usb_serial_jtag_driver_install(&usb_cfg);
        const bool serial_test = usb_err == ESP_OK;
        if (serial_test)
            usb_serial_jtag_vfs_use_driver();
        else
            ESP_LOGW(TAG, "USB haptic test unavailable: %s", esp_err_to_name(usb_err));
        err = gpio_set_level(kAmpEnable, 1);
        vTaskDelay(pdMS_TO_TICKS(20));
        if (err == ESP_OK)
            ESP_LOGI(TAG, "Haptic mixer ready: %d ms DMA blocks, DAC=%u; USB: "
                          "haptic-test [amp%% primaryHz secondaryHz pulses decayCycles brakePulses]",
                     kHapticDmaMs, kDacVolume);

        wall_haptic::Mixer mixer(kTestGainQ8);
        HitBatch hits{};
        int hit_index = 0;
        int hit_frames_left = 0;
        int hit_stale_blocks = 0;
        char command_line[112];
        unsigned command_length = 0;
        bool command_overflow = false;
        bool tests_pending = false;
        int16_t pcm[kHapticDmaFrames * 2];
        const auto reply = [](const char *message) { usb_serial_jtag_write_bytes(message, std::strlen(message), 0); };

        while (err == ESP_OK)
        {
            if (xQueueReceive(s_hit_gains, &hits, 0) == pdPASS)
            {
                hit_index = 0;
                hit_frames_left = 0;
                hit_stale_blocks = kHitStaleBlocks;
            }
            else if (hit_stale_blocks != 0 && --hit_stale_blocks == 0)
            {
                hits.count = 0;
                mixer.set_hit({});
            }

            int push_gain;
            while (xQueueReceive(s_push_gains, &push_gain, 0) == pdPASS)
                mixer.add_push(push_gain);

            if (serial_test)
            {
                char input[32];
                const int count = usb_serial_jtag_read_bytes(input, sizeof(input), 0);
                for (int i = 0; i < count; ++i)
                {
                    const char c = input[i];
                    if (c == '\r' || c == '\n')
                    {
                        if (command_overflow || command_length != 0)
                        {
                            command_line[command_length] = '\0';
                            wall_haptic::TestConfig config;
                            if (command_overflow || !parse_haptic_test(command_line, config))
                                reply("haptic-test: invalid command or parameters\r\n");
                            else if (!mixer.start_test(config))
                                reply("haptic-test: both test voices are busy\r\n");
                            else
                            {
                                char message[144];
                                std::snprintf(message, sizeof(message), "haptic-test: mixing amp=%d%% primary=%dHz "
                                              "secondary=%dHz pulses=%d decay=%d brake=%d frames=%d\r\n",
                                              config.amplitude_percent, config.primary_hz, config.secondary_hz,
                                              config.pulse_count, config.decay_cycles, config.brake_pulses,
                                              wall_haptic::test_frames(config));
                                reply(message);
                                tests_pending = true;
                            }
                        }
                        command_length = 0;
                        command_overflow = false;
                    }
                    else if (c != '\0' && !command_overflow && command_length + 1 < sizeof(command_line))
                        command_line[command_length++] = c;
                    else
                        command_overflow = true;
                }
            }

            for (int i = 0; i < kHapticDmaFrames; ++i)
            {
                if (hit_frames_left == 0 && hit_index < hits.count)
                {
                    mixer.set_hit(hits.gains[hit_index++]);
                    hit_frames_left = kHitStepFrames;
                }
                if (hit_frames_left != 0)
                    --hit_frames_left;
                pcm[i * 2] = pcm[i * 2 + 1] = mixer.next();
            }
            size_t written = 0;
            err = i2s_channel_write(tx, pcm, sizeof(pcm), &written, 30);
            if (err == ESP_OK && written != sizeof(pcm))
                err = ESP_FAIL;
            if (err == ESP_OK && tests_pending && !mixer.test_active())
            {
                reply("haptic-test: I2S write OK\r\n");
                tests_pending = false;
            }
        }
    }
    gpio_set_level(kAmpEnable, 0);
    ESP_LOGW(TAG, "Haptic disabled: %s", esp_err_to_name(err));
    if (codec != nullptr)
        i2c_master_bus_rm_device(codec);
    if (tx != nullptr)
    {
        i2s_chan_info_t info = {};
        if (i2s_channel_get_info(tx, &info) == ESP_OK && info.is_enabled)
            i2s_channel_disable(tx);
        i2s_del_channel(tx);
    }
    vTaskDelete(nullptr);
}

static void imu_task(void *arg)
{
    auto &imu = *static_cast<BonsaiImu *>(arg);
    FluidMotion motion;
    TickType_t last_wake = xTaskGetTickCount();
    while (true)
    {
        int16_t accel[3];
        if (imu.read_accel(accel))
        {
            const FluidSplash pulse = motion.sample(accel);
            if (pulse.strength != 0)
                xQueueOverwrite(s_splashes, &pulse);
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(20));
    }
}

static void render_task(void *)
{
    static FluidDemo fluid;
    static uint16_t canvas[FluidDemo::kSize * FluidDemo::kSize];
    static uint16_t upscale_canvas[FluidDemo::kSize * FluidDemo::kSize];
    constexpr unsigned kStatsFrames = 8;
    std::fill_n(upscale_canvas, std::size(upscale_canvas), 0x8410);
    TickType_t last_yield = xTaskGetTickCount();
    const int64_t start = esp_timer_get_time();
    int64_t next_step = start + FluidDemo::kStepUs;
    int64_t stats_since = start;
    int64_t upscale_us = 0;
    int64_t submit_us = 0;
    int64_t draw_us = 0;
    int64_t frame_work_us = 0;
    unsigned frames = 0;
    unsigned slot = 0;
    uint32_t vector_writes = 0;
    uint32_t vector_pixels = 0;
    fluid_upscale::detail::VectorStats vector_frame_stats{};
    bool splash_right = true;
    bool boot_was_down = gpio_get_level(kBootButton) == 0;

    while (true)
    {
        const int64_t t0 = esp_timer_get_time();
        next_step = std::max<int64_t>(next_step, t0 - 7 * FluidDemo::kStepUs);
        HitBatch hits{};
        for (; next_step <= t0; next_step += FluidDemo::kStepUs)
        {
            const auto impact = fluid.step();
            if (t0 - next_step < kHitBatchSteps * FluidDemo::kStepUs)
                hits.gains[hits.count++] = wall_haptic::hit(impact.x, impact.y);
        }
        if (hits.count != 0 && s_hit_gains != nullptr)
            xQueueOverwrite(s_hit_gains, &hits);
        fluid.advance_rim(t0);
        vector_frame_stats = {};

        const auto start_wave = [](FluidSplash pulse) {
            fluid.splash(pulse);
            if (s_push_gains != nullptr)
            {
                const int gain = wall_haptic::push(-fluid_detail::kArcAxes[pulse.arc].x, pulse.strength);
                xQueueSend(s_push_gains, &gain, 0);
            }
        };
        FluidSplash pulse;
        if (xQueueReceive(s_splashes, &pulse, 0) == pdPASS)
            start_wave(pulse);
        const bool boot_down = gpio_get_level(kBootButton) == 0;
        if (boot_down && !boot_was_down)
        {
            start_wave(FluidSplash::manual(splash_right));
            splash_right = !splash_right;
        }
        boot_was_down = boot_down;

        const auto draw_start = esp_timer_get_time();
        fluid.draw_rows(canvas, 0, FluidDemo::kSize);
        draw_us += esp_timer_get_time() - draw_start;
        for (int y = 0; y < kLcdSize; y += kBandRows)
        {
            const int rows = std::min(kBandRows, kLcdSize - y);
            ESP_ERROR_CHECK(xSemaphoreTake(s_band_sem, pdMS_TO_TICKS(2000)) == pdTRUE ? ESP_OK : ESP_ERR_TIMEOUT);
            uint16_t *strip = s_band_buf[slot];
            fluid_upscale::detail::VectorStats stats{};
            const auto upscale_start = esp_timer_get_time();
            ESP_ERROR_CHECK(fluid_upscale::upscale_stripe(canvas, strip, y, rows, fluid_upscale::kRowBytes, &stats) ? ESP_OK : ESP_FAIL);
            upscale_us += esp_timer_get_time() - upscale_start;
            const auto submit_start = esp_timer_get_time();
            ESP_ERROR_CHECK(esp_lcd_panel_draw_bitmap(s_panel, 0, y, kLcdSize, y + rows, strip));
            submit_us += esp_timer_get_time() - submit_start;
            vector_writes += stats.writes;
            vector_pixels += stats.covered_pixels;
            slot ^= 1;
        }

        const auto end = esp_timer_get_time();
        const auto frame_elapsed_us = static_cast<uint32_t>(end - t0);
        frame_work_us += frame_elapsed_us;
        if (++frames == kStatsFrames)
        {
            const auto frame_us = static_cast<uint32_t>(end - stats_since) / kStatsFrames;
            ESP_LOGI(TAG, "avg frame: %lu us (%lu fps), work: %lu us, draw: %lu us, upscale: %lu us, lcd submit/wait: %lu us, SIMD: %lu writes / %lu px",
                     static_cast<unsigned long>(frame_us),
                     static_cast<unsigned long>(1000000 / frame_us),
                     static_cast<unsigned long>(frame_work_us / kStatsFrames),
                     static_cast<unsigned long>(draw_us / kStatsFrames),
                     static_cast<unsigned long>(upscale_us / kStatsFrames),
                     static_cast<unsigned long>(submit_us / kStatsFrames),
                     static_cast<unsigned long>(vector_writes / kStatsFrames),
                     static_cast<unsigned long>(vector_pixels / kStatsFrames));
            stats_since = end;
            frame_work_us = 0;
            draw_us = 0;
            upscale_us = 0;
            submit_us = 0;
            vector_writes = 0;
            vector_pixels = 0;
            frames = 0;
        }
        const TickType_t now = xTaskGetTickCount();
        if (now != last_yield)
        {
            last_yield = now;
            taskYIELD();
        }
        const int remaining_us = kFramePeriodUs - static_cast<int>(frame_elapsed_us);
        if (remaining_us > 0)
            vTaskDelay(pdMS_TO_TICKS((remaining_us + 999) / 1000));
    }
}

extern "C" void app_main(void)
{
    s_band_sem = xSemaphoreCreateCounting(2, 2);
    ESP_ERROR_CHECK(s_band_sem ? ESP_OK : ESP_ERR_NO_MEM);
    panel_init();

    for (auto &strip : s_band_buf)
    {
        strip = static_cast<uint16_t *>(heap_caps_malloc(kStripBytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
        ESP_ERROR_CHECK(strip ? ESP_OK : ESP_ERR_NO_MEM);
    }

    gpio_config_t boot_cfg = {};
    boot_cfg.pin_bit_mask = 1ULL << kBootButton;
    boot_cfg.mode = GPIO_MODE_INPUT;
    boot_cfg.pull_up_en = GPIO_PULLUP_ENABLE;
    ESP_ERROR_CHECK(gpio_config(&boot_cfg));

    ESP_LOGI(TAG, "Fluid: %dx%d, internal DMA strips=%dB x2", FluidDemo::kGrid, FluidDemo::kGrid, kStripBytes);
    s_splashes = xQueueCreate(1, sizeof(FluidSplash));
    ESP_ERROR_CHECK(s_splashes ? ESP_OK : ESP_ERR_NO_MEM);
    static BonsaiImu imu;
    const bool imu_ready = imu.init();
    i2c_master_bus_handle_t bus = nullptr;
    if (i2c_master_get_bus_handle(I2C_NUM_0, &bus) == ESP_OK)
    {
        s_hit_gains = xQueueCreate(1, sizeof(HitBatch));
        s_push_gains = xQueueCreate(3, sizeof(int));
        if (s_hit_gains == nullptr || s_push_gains == nullptr ||
            xTaskCreatePinnedToCore(haptic_task, "wall_haptic", 4096, bus, 6, nullptr, 0) != pdPASS)
        {
            if (s_hit_gains != nullptr)
                vQueueDelete(s_hit_gains);
            if (s_push_gains != nullptr)
                vQueueDelete(s_push_gains);
            s_hit_gains = nullptr;
            s_push_gains = nullptr;
            ESP_LOGW(TAG, "No memory for haptic task");
        }
    }
    if (imu_ready)
        ESP_ERROR_CHECK(xTaskCreatePinnedToCore(imu_task, "fluid_imu", 4096, &imu, 5, nullptr, 0) == pdPASS
                            ? ESP_OK
                            : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(render_task, "fluid_render", 8192, nullptr, 5, nullptr, 1) == pdPASS
                        ? ESP_OK
                        : ESP_ERR_NO_MEM);
}
