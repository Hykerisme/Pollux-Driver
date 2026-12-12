#include <algorithm>
#include <cmath>
#include <cstdint>

#include "driver/gpio.h"
#include "driver/spi_master.h"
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
#include "hybrid_quaternion_camera.hpp"
#include "fluid_upscale.hpp"
#include "pollux_scene_garden.h"
#include "hybrid_scene_renderer.hpp"

#if defined(CONFIG_POLLUX_HYBRID_PERF_TEST) && CONFIG_POLLUX_HYBRID_PERF_TEST
extern "C" bool hybrid_renderer_fill_self_test();
#endif

namespace
{
constexpr char kTag[] = "hybrid_scene";
constexpr int kPanelSize = fluid_upscale::kPanelSize;
constexpr int kBandRows = 40;
constexpr int kStripBytes = kPanelSize * kBandRows * sizeof(uint16_t);
#if defined(CONFIG_POLLUX_HYBRID_RENDER_UPSCALE) && CONFIG_POLLUX_HYBRID_RENDER_UPSCALE
constexpr int kRenderSize = fluid_upscale::kSourceSize;
#else
constexpr int kRenderSize = HybridSceneRenderer::kNativeSize;
#endif
constexpr float kSceneZoom = CONFIG_POLLUX_HYBRID_ZOOM_PERCENT / 100.0f;
constexpr int64_t kFramePeriodUs = 50000;
constexpr float kStationaryShakeLimit = 0.20f;

#if defined(CONFIG_POLLUX_HYBRID_PERF_TEST) && CONFIG_POLLUX_HYBRID_PERF_TEST
constexpr size_t kPerfPoseCount = 4;
constexpr size_t kPerfWarmupFrames = 8;
constexpr size_t kPerfSampleFrames = 64;
constexpr size_t kPerfFramesPerPose = kPerfWarmupFrames + kPerfSampleFrames;
struct PerfPose
{
    float pitch;
    float roll;
    float yaw;
    double time;
};
struct PerfSample
{
    uint32_t interval_us;
    uint32_t begin_us;
    uint32_t render_us;
    uint32_t fill_us;
    uint32_t upscale_us;
    uint32_t fill_upscale_us;
    uint32_t wait_us;
    uint32_t submit_us;
    uint32_t total_us;
};
constexpr PerfPose kPerfPoses[kPerfPoseCount] = {
    {28.0f, 0.0f, 45.0f, 0.0},
    {46.0f, -12.0f, 62.0f, 1.0},
    {65.0f, 0.0f, 180.0f, 2.0},
    {86.0f, 0.0f, 47.0f, 3.0},
};
PerfSample s_perf_samples[kPerfPoseCount][kPerfSampleFrames] = {};
int64_t s_previous_frame_start_us = 0;

void report_perf_metric(const char *name, uint32_t PerfSample::*field, size_t pose)
{
    uint32_t values[kPerfSampleFrames];
    uint64_t sum = 0;
    for (size_t i = 0; i < kPerfSampleFrames; ++i)
    {
        values[i] = s_perf_samples[pose][i].*field;
        sum += values[i];
    }
    std::sort(values, values + kPerfSampleFrames);
    const size_t p50 = kPerfSampleFrames / 2;
    const size_t p95 = (kPerfSampleFrames * 95 + 99) / 100 - 1;
    if (field == &PerfSample::interval_us)
    {
        const float fps = values[p50] == 0 ? 0.0f : 1000000.0f / values[p50];
        ESP_LOGI(kTag, "bench pose=%u %s avg=%llu us p50=%lu us p95=%lu us max=%lu us median_fps=%.2f",
                 static_cast<unsigned>(pose), name,
                 static_cast<unsigned long long>(sum / kPerfSampleFrames),
                 static_cast<unsigned long>(values[p50]),
                 static_cast<unsigned long>(values[p95]),
                 static_cast<unsigned long>(values[kPerfSampleFrames - 1]), fps);
    }
    else
    {
        ESP_LOGI(kTag, "bench pose=%u %s avg=%llu us p50=%lu us p95=%lu us max=%lu us",
                 static_cast<unsigned>(pose), name,
                 static_cast<unsigned long long>(sum / kPerfSampleFrames),
                 static_cast<unsigned long>(values[p50]),
                 static_cast<unsigned long>(values[p95]),
                 static_cast<unsigned long>(values[kPerfSampleFrames - 1]));
    }
}
#endif

static esp_lcd_panel_handle_t s_panel = nullptr;
static SemaphoreHandle_t s_band_sem = nullptr;
static uint16_t *s_band_buf[2] = {};
static uint16_t *s_source_canvas = nullptr;
static BonsaiImu s_imu;
static bool s_imu_ready = false;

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

using packed_rgb565_word = uint32_t __attribute__((__may_alias__));

bool IRAM_ATTR color_transfer_done(esp_lcd_panel_io_handle_t, esp_lcd_panel_io_event_data_t *, void *context)
{
    auto *sem = static_cast<SemaphoreHandle_t *>(context);
    BaseType_t higher_priority_task_woken = pdFALSE;
    xSemaphoreGiveFromISR(*sem, &higher_priority_task_woken);
    return higher_priority_task_woken == pdTRUE;
}

void panel_init()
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
    io_cfg.on_color_trans_done = color_transfer_done;
    io_cfg.user_ctx = &s_band_sem;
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

void swap_rgb565_wire_order(uint16_t *pixels, size_t count)
{
    auto *words = reinterpret_cast<packed_rgb565_word *>(pixels);
    for (size_t i = 0; i < count / 2; ++i)
    {
        const uint32_t pair = words[i];
        words[i] = ((pair & 0x00FF00FFu) << 8) | ((pair & 0xFF00FF00u) >> 8);
    }
    if ((count & 1U) != 0)
        pixels[count - 1] = __builtin_bswap16(pixels[count - 1]);
}

void imu_update_task(void *context)
{
    auto *imu = static_cast<BonsaiImu *>(context);
    TickType_t last_wake = xTaskGetTickCount();
    while (true)
    {
        imu->update();
        BonsaiImuQuaternion quaternion{};
        (void)imu->read_quaternion(quaternion);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
    }
}

#if defined(CONFIG_POLLUX_HYBRID_PERF_TEST) && CONFIG_POLLUX_HYBRID_PERF_TEST && \
    defined(CONFIG_IDF_TARGET_ESP32S3) && defined(__XTENSA__) && !defined(FLUID_UPSCALE_DISABLE_S3_SIMD)
bool validate_s3_simd_writer()
{
    constexpr uint16_t cases[][2] = {{0x1234, 0x1234}, {0x1234, 0xABCD}};
    for (const auto &pair : cases)
    {
        alignas(16) uint8_t output[16]{};
        fluid_upscale::detail::VectorStats stats{};
        fluid_upscale::detail::S3Simd<fluid_upscale::detail::VectorStats>{&stats}(
            output, pair[0], pair[1]);
        for (int lane = 0; lane < 8; ++lane)
        {
            const uint16_t expected = lane < 4 ? pair[0] : pair[1];
            if (output[lane * 2] != static_cast<uint8_t>(expected >> 8) ||
                output[lane * 2 + 1] != static_cast<uint8_t>(expected))
                return false;
        }
        if (stats.writes != 1 || stats.covered_pixels != 8)
            return false;
    }
    return true;
}
#endif

void render_scene_task()
{
    constexpr HybridSceneRenderer::SceneAssets kAssets = {
        &k_pollux_garden_scene,
        POLLUX_GARDEN_VERTEX_COUNT,
        POLLUX_GARDEN_TEXTURE_PIXEL_COUNT,
        POLLUX_GARDEN_BITPLANE_BYTES,
    };
    static HybridSceneRenderer renderer;
#if defined(CONFIG_POLLUX_HYBRID_PERF_TEST) && CONFIG_POLLUX_HYBRID_PERF_TEST
    ESP_ERROR_CHECK(hybrid_renderer_fill_self_test() ? ESP_OK : ESP_FAIL);
    ESP_LOGI(kTag, "RGB565 fill byte self-test passed");
#endif
#if defined(CONFIG_POLLUX_HYBRID_PERF_TEST) && CONFIG_POLLUX_HYBRID_PERF_TEST && \
    defined(CONFIG_IDF_TARGET_ESP32S3) && defined(__XTENSA__) && !defined(FLUID_UPSCALE_DISABLE_S3_SIMD)
    ESP_ERROR_CHECK(validate_s3_simd_writer() ? ESP_OK : ESP_FAIL);
    ESP_LOGI(kTag, "S3 SIMD writer byte self-test passed");
#endif
#if !defined(CONFIG_POLLUX_HYBRID_PERF_TEST) || !CONFIG_POLLUX_HYBRID_PERF_TEST
    static HybridQuaternionCamera quaternion_camera;
    const float default_pitch = kAssets.scene->default_pitch_q8 / 256.0f;
    const float default_yaw = kAssets.scene->default_yaw_q8 / 256.0f;
#endif
    if (kAssets.scene->has_view_table != 0)
        ESP_LOGI(kTag, "Ignoring offline view_table; using runtime culling and depth sorting");
    unsigned frame = 0;

    while (true)
    {
        const int64_t frame_start = esp_timer_get_time();
#if defined(CONFIG_POLLUX_HYBRID_PERF_TEST) && CONFIG_POLLUX_HYBRID_PERF_TEST
        const unsigned pose_frame = frame % kPerfFramesPerPose;
        const size_t pose_index = (frame / kPerfFramesPerPose) % kPerfPoseCount;
        const PerfPose &pose = kPerfPoses[pose_index];
        const double time_seconds = pose.time;
        const float pitch = pose.pitch;
        const float roll = pose.roll;
        const float yaw = pose.yaw;
        const uint32_t interval_us = s_previous_frame_start_us == 0
                                         ? 0
                                         : static_cast<uint32_t>(frame_start - s_previous_frame_start_us);
        s_previous_frame_start_us = frame_start;
#else
        const double time_seconds = static_cast<double>(frame_start) / 1000000.0;
        const BonsaiImuSample imu = s_imu_ready ? s_imu.snapshot() : BonsaiImuSample{};
        const HybridCameraAngles fallback{default_pitch + imu.pitch + 55.0f,
                                           imu.roll,
                                           default_yaw + imu.yaw};
        const HybridQuaternion quaternion{imu.quaternion.x, imu.quaternion.y,
                                          imu.quaternion.z, imu.quaternion.w};
        const bool stationary = std::abs(imu.gx) < 5.0f && std::abs(imu.gy) < 5.0f &&
                                std::abs(imu.gz) < 5.0f && imu.shake < kStationaryShakeLimit;
        const HybridCameraAngles camera_angles = quaternion_camera.update(
            quaternion, s_imu_ready && imu.quaternion.valid, imu.quaternion.timestamp_us,
            frame_start, stationary, fallback, default_pitch + 55.0f);
        const float pitch = camera_angles.pitch;
        const float roll = camera_angles.roll;
        const float yaw = camera_angles.yaw;
#endif
#if defined(CONFIG_POLLUX_HYBRID_PERF_TEST) && CONFIG_POLLUX_HYBRID_PERF_TEST
        const int64_t begin_frame_start = esp_timer_get_time();
#endif
        if (!renderer.begin_frame(kAssets, pitch, roll, yaw, time_seconds, kRenderSize, kSceneZoom))
        {
            ESP_LOGE(kTag, "Scene data rejected by renderer");
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
#if defined(CONFIG_POLLUX_HYBRID_PERF_TEST) && CONFIG_POLLUX_HYBRID_PERF_TEST
        const uint32_t begin_frame_us = static_cast<uint32_t>(esp_timer_get_time() - begin_frame_start);
#endif

        int64_t render_us = 0;
#if defined(CONFIG_POLLUX_HYBRID_PERF_TEST) && CONFIG_POLLUX_HYBRID_PERF_TEST
        int64_t fill_us = 0;
        int64_t wait_us = 0;
        int64_t submit_us = 0;
#endif
        int64_t upscale_us = 0;
        if constexpr (kRenderSize == fluid_upscale::kSourceSize)
        {
            const int64_t render_start = esp_timer_get_time();
            ESP_ERROR_CHECK(renderer.draw_rows(s_source_canvas, 0, kRenderSize) ? ESP_OK : ESP_FAIL);
            render_us += esp_timer_get_time() - render_start;
        }

        for (int y = 0, slot = 0; y < kPanelSize; y += kBandRows, slot ^= 1)
        {
            const int rows = std::min(kBandRows, kPanelSize - y);
#if defined(CONFIG_POLLUX_HYBRID_PERF_TEST) && CONFIG_POLLUX_HYBRID_PERF_TEST
            const int64_t wait_start = esp_timer_get_time();
#endif
            ESP_ERROR_CHECK(xSemaphoreTake(s_band_sem, pdMS_TO_TICKS(2000)) == pdTRUE ? ESP_OK : ESP_ERR_TIMEOUT);
#if defined(CONFIG_POLLUX_HYBRID_PERF_TEST) && CONFIG_POLLUX_HYBRID_PERF_TEST
            wait_us += esp_timer_get_time() - wait_start;
#endif
            uint16_t *strip = s_band_buf[slot];
            if constexpr (kRenderSize == fluid_upscale::kSourceSize)
            {
#if defined(CONFIG_POLLUX_HYBRID_BACKGROUND_FILL) && CONFIG_POLLUX_HYBRID_BACKGROUND_FILL && \
    !defined(FLUID_UPSCALE_VECTOR_ONLY)
                fluid_upscale::detail::VectorStats stats{};
                const int64_t upscale_start = esp_timer_get_time();
                ESP_ERROR_CHECK(fluid_upscale::upscale_stripe_with_background(
                                    s_source_canvas, strip, y, rows, kAssets.scene->bg565,
                                    fluid_upscale::kRowBytes, &stats)
                                    ? ESP_OK
                                    : ESP_FAIL);
                upscale_us += esp_timer_get_time() - upscale_start;
#else
#if defined(CONFIG_POLLUX_HYBRID_PERF_TEST) && CONFIG_POLLUX_HYBRID_PERF_TEST
                const int64_t fill_start = esp_timer_get_time();
#endif
                std::fill_n(strip, static_cast<size_t>(rows) * kPanelSize,
                            __builtin_bswap16(kAssets.scene->bg565));
#if defined(CONFIG_POLLUX_HYBRID_PERF_TEST) && CONFIG_POLLUX_HYBRID_PERF_TEST
                fill_us += esp_timer_get_time() - fill_start;
#endif
                fluid_upscale::detail::VectorStats stats{};
                const int64_t upscale_start = esp_timer_get_time();
                ESP_ERROR_CHECK(fluid_upscale::upscale_stripe(
                                    s_source_canvas, strip, y, rows, fluid_upscale::kRowBytes, &stats)
                                    ? ESP_OK
                                    : ESP_FAIL);
                upscale_us += esp_timer_get_time() - upscale_start;
#endif
            }
            else
            {
                const int64_t render_start = esp_timer_get_time();
                ESP_ERROR_CHECK(renderer.draw_rows(strip, y, y + rows) ? ESP_OK : ESP_FAIL);
                swap_rgb565_wire_order(strip, static_cast<size_t>(rows) * kPanelSize);
                render_us += esp_timer_get_time() - render_start;
            }
#if defined(CONFIG_POLLUX_HYBRID_PERF_TEST) && CONFIG_POLLUX_HYBRID_PERF_TEST
            const int64_t submit_start = esp_timer_get_time();
#endif
            ESP_ERROR_CHECK(esp_lcd_panel_draw_bitmap(s_panel, 0, y, kPanelSize, y + rows, strip));
#if defined(CONFIG_POLLUX_HYBRID_PERF_TEST) && CONFIG_POLLUX_HYBRID_PERF_TEST
            submit_us += esp_timer_get_time() - submit_start;
#endif
        }

#if defined(CONFIG_POLLUX_HYBRID_PERF_TEST) && CONFIG_POLLUX_HYBRID_PERF_TEST
        int64_t wait_start = esp_timer_get_time();
#endif
        ESP_ERROR_CHECK(xSemaphoreTake(s_band_sem, pdMS_TO_TICKS(2000)) == pdTRUE ? ESP_OK : ESP_ERR_TIMEOUT);
#if defined(CONFIG_POLLUX_HYBRID_PERF_TEST) && CONFIG_POLLUX_HYBRID_PERF_TEST
        wait_us += esp_timer_get_time() - wait_start;
        wait_start = esp_timer_get_time();
#endif
        ESP_ERROR_CHECK(xSemaphoreTake(s_band_sem, pdMS_TO_TICKS(2000)) == pdTRUE ? ESP_OK : ESP_ERR_TIMEOUT);
#if defined(CONFIG_POLLUX_HYBRID_PERF_TEST) && CONFIG_POLLUX_HYBRID_PERF_TEST
        wait_us += esp_timer_get_time() - wait_start;
#endif
        xSemaphoreGive(s_band_sem);
        xSemaphoreGive(s_band_sem);
#if defined(CONFIG_POLLUX_HYBRID_PERF_TEST) && CONFIG_POLLUX_HYBRID_PERF_TEST
        const uint32_t frame_total_us = static_cast<uint32_t>(esp_timer_get_time() - frame_start);
        if (pose_frame >= kPerfWarmupFrames)
        {
            const size_t sample = pose_frame - kPerfWarmupFrames;
            s_perf_samples[pose_index][sample] = {
                interval_us,
                begin_frame_us,
                static_cast<uint32_t>(render_us),
                static_cast<uint32_t>(fill_us),
                static_cast<uint32_t>(upscale_us),
                static_cast<uint32_t>(fill_us + upscale_us),
                static_cast<uint32_t>(wait_us),
                static_cast<uint32_t>(submit_us),
                frame_total_us,
            };
        }
        if (pose_frame + 1 == kPerfFramesPerPose)
        {
            const PerfPose &reported_pose = kPerfPoses[pose_index];
            ESP_LOGI(kTag, "bench pose=%u angles=%.1f,%.1f,%.1f scene_time=%.1f frame_ms=%.1f",
                     static_cast<unsigned>(pose_index), reported_pose.pitch, reported_pose.roll,
                     reported_pose.yaw, reported_pose.time, kFramePeriodUs / 1000.0f);
            report_perf_metric("interval", &PerfSample::interval_us, pose_index);
            report_perf_metric("begin", &PerfSample::begin_us, pose_index);
            report_perf_metric("render", &PerfSample::render_us, pose_index);
            report_perf_metric("fill+upscale", &PerfSample::fill_upscale_us, pose_index);
#if !defined(CONFIG_POLLUX_HYBRID_BACKGROUND_FILL) || !CONFIG_POLLUX_HYBRID_BACKGROUND_FILL || \
    defined(FLUID_UPSCALE_VECTOR_ONLY)
            report_perf_metric("fill", &PerfSample::fill_us, pose_index);
            report_perf_metric("upscale", &PerfSample::upscale_us, pose_index);
#endif
            report_perf_metric("wait", &PerfSample::wait_us, pose_index);
            report_perf_metric("submit", &PerfSample::submit_us, pose_index);
            report_perf_metric("total", &PerfSample::total_us, pose_index);
        }
        ++frame;
#else
        if ((++frame & 7U) == 0)
        {
            const int64_t q_age_ms = imu.quaternion.valid
                                          ? (frame_start - imu.quaternion.timestamp_us) / 1000
                                          : -1;
            const float q_norm = std::sqrt(imu.quaternion.x * imu.quaternion.x +
                                            imu.quaternion.y * imu.quaternion.y +
                                            imu.quaternion.z * imu.quaternion.z +
                                            imu.quaternion.w * imu.quaternion.w);
            ESP_LOGI(kTag, "frame=%u mode=%d zoom=%.2f sflp=%d cal=%d qvalid=%d qage=%lldms still=%d gyro=%.2f,%.2f,%.2f shake=%.3f qnorm=%.3f pitch=%.1f roll=%.1f yaw=%.1f render=%lld us upscale=%lld us total=%lld us",
                     frame, kRenderSize, kSceneZoom, quaternion_camera.active(),
                     quaternion_camera.calibration_progress(), imu.quaternion.valid,
                     static_cast<long long>(q_age_ms), stationary, imu.gx, imu.gy, imu.gz,
                     imu.shake, q_norm, pitch, roll, yaw,
                     static_cast<long long>(render_us), static_cast<long long>(upscale_us),
                     static_cast<long long>(esp_timer_get_time() - frame_start));
        }
        if ((frame & 31U) == 0)
        {
            ESP_LOGI(kTag, "imu_axes frame=%u accel=%.3f,%.3f,%.3f q=%.4f,%.4f,%.4f,%.4f fallback=%.1f,%.1f,%.1f output=%.1f,%.1f,%.1f",
                     frame, imu.ax, imu.ay, imu.az,
                     imu.quaternion.x, imu.quaternion.y, imu.quaternion.z, imu.quaternion.w,
                     fallback.pitch, fallback.roll, fallback.yaw, pitch, roll, yaw);
        }
#endif

        const int64_t remaining = kFramePeriodUs - (esp_timer_get_time() - frame_start);
        if (remaining > 0)
            vTaskDelay(pdMS_TO_TICKS((remaining + 999) / 1000));
    }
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
    if constexpr (kRenderSize == fluid_upscale::kSourceSize)
    {
        const size_t canvas_bytes = static_cast<size_t>(kRenderSize) * kRenderSize * sizeof(uint16_t);
        s_source_canvas = static_cast<uint16_t *>(heap_caps_malloc(canvas_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        ESP_ERROR_CHECK(s_source_canvas ? ESP_OK : ESP_ERR_NO_MEM);
    }

    s_imu_ready = s_imu.init();
    if (s_imu_ready &&
        xTaskCreatePinnedToCore(imu_update_task, "hybrid_imu", 4096, &s_imu, 5, nullptr, 0) != pdPASS)
    {
        s_imu_ready = false;
        ESP_LOGW(kTag, "IMU update task unavailable; using scene default camera");
    }
    else if (!s_imu_ready)
        ESP_LOGW(kTag, "IMU unavailable; using scene default camera");

    ESP_LOGI(kTag, "Starting %u primitives: render=%dx%d panel=%dx%d zoom=%.2f stripes=%dB",
             static_cast<unsigned>(POLLUX_GARDEN_PRIMITIVE_COUNT), kRenderSize, kRenderSize,
             kPanelSize, kPanelSize, kSceneZoom, kStripBytes);
    render_scene_task();
}
