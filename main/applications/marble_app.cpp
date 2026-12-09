#include "bonsai_imu.hpp"
#include "marble_physics.hpp"
#include "marble_lcd.hpp"
#include "marble_state.hpp"
#include "aw86927.hpp"
#include "es8311_audio.hpp"
#include "pi4ioe5v6408.hpp"
#include "vibr_command.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "driver/i2c_master.h"
#include "driver/usb_serial_jtag.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace
{
constexpr char kTag[] = "marble";
constexpr int kTickMs = 10;
constexpr int kAudioSampleRate = 16000;
constexpr int kHapticSampleRate = 12000;
constexpr float MAX_ROLLING_AMP = 0.045f;
constexpr float MAX_WALL_ROLLING_AMP = 0.025f;
constexpr float IMPACT_VEL_MAP_MAX = 2.5f;
constexpr size_t kAutoHapticBlockSamples = kHapticSampleRate * kTickMs / 1000;
constexpr float kGravity = 9.80665f;
constexpr float kPi = 3.14159265358979323846f;

struct Impact
{
    float strength;
};

struct ImpactTimbre
{
    float frequency_hz;
    float partial_ratio;
    float decay;
};

constexpr ImpactTimbre kImpactTimbres[] = {
    {300.0f, 1.85f, 2.6f},
    {390.0f, 1.62f, 2.2f},
    {260.0f, 2.05f, 2.8f},
    {350.0f, 1.74f, 2.4f},
};
constexpr size_t kVibrLineCapacity = 5 + 2 * Aw86927::kRtpFifoCapacity + 1;

MarbleStateStore s_marble_state;
MarbleLcd s_lcd;
BonsaiImu s_imu;
Es8311Audio s_audio;
Pi4ioe5v6408 s_io_expander;
Aw86927 s_motor;
char s_vibr_line[kVibrLineCapacity];
uint8_t s_vibr_samples[Aw86927::kRtpFifoCapacity];
QueueHandle_t s_audio_events = nullptr;
QueueHandle_t s_haptic_events = nullptr;
SemaphoreHandle_t s_motor_mutex = nullptr;
std::atomic_bool s_marble_haptics_enabled{true};
std::atomic<int64_t> s_manual_haptic_until_us{0};
bool s_imu_ready = false;
bool s_audio_ready = false;

void write_console_reply(const char *message)
{
    usb_serial_jtag_write_bytes(message, std::strlen(message), 20);
}

void handle_vibr_line(size_t length)
{
    constexpr char kHapticsOff[] = "marble-haptics:off";
    constexpr char kHapticsOn[] = "marble-haptics:on";
    if (length == sizeof(kHapticsOff) - 1 && std::memcmp(s_vibr_line, kHapticsOff, length) == 0)
    {
        s_marble_haptics_enabled.store(false);
        write_console_reply("marble haptics: off\r\n");
        return;
    }
    if (length == sizeof(kHapticsOn) - 1 && std::memcmp(s_vibr_line, kHapticsOn, length) == 0)
    {
        s_marble_haptics_enabled.store(true);
        write_console_reply("marble haptics: on\r\n");
        return;
    }

    size_t sample_count = 0;
    const VibrParseResult result = parse_vibr_command(s_vibr_line, length, s_vibr_samples,
                                                       Aw86927::kRtpFifoCapacity, sample_count);
    if (result == VibrParseResult::not_command)
    {
        write_console_reply("usage: vibr:<hex bytes> | marble-haptics:on|off\r\n");
        return;
    }
    if (result != VibrParseResult::ok)
    {
        const char *message = result == VibrParseResult::empty ? "vibr: waveform is empty\r\n"
                              : result == VibrParseResult::odd_length ? "vibr: hex payload must contain byte pairs\r\n"
                              : "vibr: waveform exceeds RTP FIFO capacity\r\n";
        write_console_reply(message);
        return;
    }

    const unsigned duration_ms = static_cast<unsigned>((sample_count * 1000U + kHapticSampleRate - 1) /
                                                       kHapticSampleRate);
    s_manual_haptic_until_us.store(INT64_MAX);
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    const esp_err_t stop_err = s_motor.stop();
    if (stop_err != ESP_OK)
    {
        xSemaphoreGive(s_motor_mutex);
        s_manual_haptic_until_us.store(0);
        ESP_LOGW(kTag, "Manual haptic stop failed: %s", esp_err_to_name(stop_err));
        write_console_reply("vibr: stop failed\r\n");
        return;
    }
    const esp_err_t err = s_motor.play_rtp(s_vibr_samples, sample_count);
    xSemaphoreGive(s_motor_mutex);
    if (err != ESP_OK)
    {
        s_manual_haptic_until_us.store(0);
        ESP_LOGW(kTag, "Manual haptic playback failed: %s", esp_err_to_name(err));
        write_console_reply("vibr: playback failed\r\n");
        return;
    }
    s_manual_haptic_until_us.store(esp_timer_get_time() + static_cast<int64_t>(duration_ms) * 1000);

    char reply[80];
    std::snprintf(reply, sizeof(reply), "vibr: queued %u samples (~%u ms)\r\n",
                  static_cast<unsigned>(sample_count), duration_ms);
    write_console_reply(reply);
}

void haptic_console_task(void *)
{
    char input[128];
    size_t line_length = 0;
    bool line_overflow = false;
    while (true)
    {
        const int count = usb_serial_jtag_read_bytes(input, sizeof(input), 2);
        for (int i = 0; i < count; ++i)
        {
            const char c = input[i];
            if (c == '\r' || c == '\n')
            {
                if (line_overflow)
                    write_console_reply("vibr: command exceeds input limit\r\n");
                else if (line_length != 0)
                    handle_vibr_line(line_length);
                line_length = 0;
                line_overflow = false;
            }
            else if (!line_overflow)
            {
                if (line_length < sizeof(s_vibr_line) - 1)
                    s_vibr_line[line_length++] = c;
                else
                    line_overflow = true;
            }
        }
    }
}

void marble_haptics_task(void *)
{
    uint8_t samples[kAutoHapticBlockSamples * 2];
    float phase = 0.0f;
    float impact_amplitude = 0.0f;
    int impact_samples_left = 0;
    constexpr size_t kImpactFirstCycleFrequencyHz = 100;
    constexpr size_t kImpactFirstCycleSamples = kHapticSampleRate / kImpactFirstCycleFrequencyHz;
    constexpr size_t kImpactSineCycles = 3;
    static_assert(kHapticSampleRate % kImpactFirstCycleFrequencyHz == 0);
    size_t impact_sine_samples = 0;
    size_t impact_sample_index = 0;
    float impact_display_level = 0.0f;
    int impact_display_hold_ticks = 0;
    int64_t last_rtp_write_us = 0;
    constexpr int kRtpIdleHoldMs = 30;
    bool motor_active = false;
    TickType_t last_wake = xTaskGetTickCount();

    while (true)
    {
        const int64_t now = esp_timer_get_time();
        const bool manual_active = now < s_manual_haptic_until_us.load();
        if (manual_active)
            motor_active = false;
        const MarbleTelemetry state = s_marble_state.snapshot();
        MarbleState motion{};
        motion.radial_position = state.radial_position;
        motion.speed = state.rolling_speed;
        const MarbleFeedback feedback = marble_feedback(motion);
        Impact impact{};
        while (xQueueReceive(s_haptic_events, &impact, 0) == pdPASS)
        {
            if (s_marble_haptics_enabled.load() && !manual_active)
            {
                impact_amplitude = std::max(impact_amplitude, 0.2f + 0.8f * impact.strength);
                impact_sine_samples = static_cast<size_t>(std::lround(
                    kImpactSineCycles * kHapticSampleRate / feedback.haptic_frequency_hz));
                impact_samples_left = static_cast<int>(kImpactFirstCycleSamples + impact_sine_samples);
                impact_sample_index = 0;
                // impact_samples_left = 0; //test
            }
        }
        if (!s_marble_haptics_enabled.load() || manual_active)
        {
            impact_amplitude = 0.0f;
            impact_samples_left = 0;
            impact_display_level = 0.0f;
            impact_display_hold_ticks = 0;
        }
        const bool rolling_active = feedback.haptic_amplitude > 0.05f;
        const float wall_amplitude = MAX_WALL_ROLLING_AMP *
                                     std::clamp(feedback.wall_haptic_amplitude, 0.0f, 1.0f);
        const bool wall_active = wall_amplitude > 0.001f;
        const bool rolling_layer_active = rolling_active || wall_active;
        const bool active = s_marble_haptics_enabled.load() && !manual_active &&
                            (rolling_layer_active || impact_samples_left > 0);

        float rolling_output_level = 0.0f;
        float wall_output_level = 0.0f;
        bool output_ok = true;
        if (active)
        {
            size_t sample_count = motor_active ? kAutoHapticBlockSamples : 2 * kAutoHapticBlockSamples;
            if (impact_samples_left > 0 && !rolling_layer_active)
                sample_count = std::min(sample_count, static_cast<size_t>(impact_samples_left));
            const float rolling_amplitude = MAX_ROLLING_AMP * std::clamp(feedback.haptic_amplitude / 17.0f, 0.0f, 1.0f);
            const float phase_step = 2.0f * kPi * feedback.haptic_frequency_hz / kHapticSampleRate;
            float block_impact_peak = 0.0f;
            for (size_t i = 0; i < sample_count; ++i)
            {
                const float rolling_sample = ((rolling_active ? rolling_amplitude : 0.0f) +
                                              (wall_active ? wall_amplitude : 0.0f)) * std::sin(phase);
                float impact_sample = 0.0f;
                if (impact_samples_left > 0)
                {
                    if (impact_sample_index < kImpactFirstCycleSamples)
                    {
                        const float sine_phase = 2.0f * kPi * static_cast<float>(impact_sample_index) /
                                                 static_cast<float>(kImpactFirstCycleSamples - 1);
                        impact_sample = impact_amplitude * std::sin(sine_phase);
                    }
                    else
                    {
                        const size_t sine_index = impact_sample_index - kImpactFirstCycleSamples;
                        const float progress = static_cast<float>(sine_index) /
                                               static_cast<float>(impact_sine_samples - 1);
                        const float envelope = std::exp(-2.0f * progress);
                        const float sine_phase = 2.0f * kPi * static_cast<float>(kImpactSineCycles) *
                                                 static_cast<float>(sine_index) /
                                                 static_cast<float>(impact_sine_samples);
                        impact_sample = impact_amplitude * envelope * std::sin(sine_phase);
                    }
                    block_impact_peak = std::max(block_impact_peak, std::abs(impact_sample));
                    ++impact_sample_index;
                    if (--impact_samples_left == 0)
                        impact_amplitude = 0.0f;
                }

                const float mixed = std::clamp(rolling_sample + impact_sample, -1.0f, 1.0f);
                const int sample = static_cast<int>(127.0f * mixed);
                samples[i] = static_cast<uint8_t>(static_cast<int8_t>(sample));
                phase += phase_step;
                if (phase >= 2.0f * kPi)
                    phase -= 2.0f * kPi;
            }

            const bool still_active = s_marble_haptics_enabled.load() &&
                                      esp_timer_get_time() >= s_manual_haptic_until_us.load();
            xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
            esp_err_t err = ESP_OK;
            if (still_active && !motor_active)
                err = s_motor.stop();
            if (still_active && err == ESP_OK)
                err = s_motor.write_rtp(samples, sample_count);
            xSemaphoreGive(s_motor_mutex);
            if (err == ESP_OK && still_active)
            {
                motor_active = true;
                last_rtp_write_us = esp_timer_get_time();
                rolling_output_level = rolling_active ? rolling_amplitude : 0.0f;
                wall_output_level = wall_active ? wall_amplitude : 0.0f;
                if (block_impact_peak > 0.0f)
                {
                    impact_display_level = std::max(impact_display_level, block_impact_peak);
                    impact_display_hold_ticks = 20;
                }
            }
            else if (err != ESP_OK)
            {
                ESP_LOGW(kTag, "Automatic haptic write failed: %s", esp_err_to_name(err));
                motor_active = false;
                output_ok = false;
            }
        }
        else if (motor_active &&
                 (!s_marble_haptics_enabled.load() ||
                  esp_timer_get_time() - last_rtp_write_us >= static_cast<int64_t>(kRtpIdleHoldMs) * 1000))
        {
            xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
            const esp_err_t err = s_motor.stop();
            xSemaphoreGive(s_motor_mutex);
            if (err != ESP_OK)
            {
                ESP_LOGW(kTag, "Automatic haptic stop failed: %s", esp_err_to_name(err));
                output_ok = false;
            }
            motor_active = false;
        }

        if (!s_marble_haptics_enabled.load() || manual_active || !output_ok)
        {
            impact_display_level = 0.0f;
            impact_display_hold_ticks = 0;
            s_marble_state.update_haptic_levels(0.0f, 0.0f, 0.0f);
        }
        else
        {
            if (impact_display_hold_ticks > 0 && --impact_display_hold_ticks == 0)
                impact_display_level = 0.0f;
            s_marble_state.update_haptic_levels(rolling_output_level, wall_output_level, impact_display_level);
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(kTickMs));
    }
}

void setup_audio_and_haptics(i2c_master_bus_handle_t bus)
{
    if (bus == nullptr)
        return;

    const esp_err_t audio_err = s_audio.init(bus);
    if (audio_err == ESP_OK)
    {
        s_audio_ready = true;
        s_audio_events = xQueueCreate(4, sizeof(Impact));
        if (s_audio_events == nullptr ||
            xTaskCreatePinnedToCore([](void *) {
                Impact impact{};
                float roll_phase = 0.0f;
                uint32_t random_state = static_cast<uint32_t>(esp_timer_get_time()) | 1U;
                float impact_phase = 0.0f;
                float impact_frequency_hz = 0.0f;
                float impact_partial = 1.0f;
                float impact_decay = 1.0f;
                float impact_gain = 0.0f;
                int impact_left = 0;
                constexpr int kImpactFrames = kAudioSampleRate * 100 / 1000;
                int16_t pcm[Es8311Audio::kBlockFrames];
                TickType_t last_wake = xTaskGetTickCount();

                while (true)
                {
                    while (xQueueReceive(s_audio_events, &impact, 0) == pdPASS)
                    {
                        random_state ^= random_state << 13;
                        random_state ^= random_state >> 17;
                        random_state ^= random_state << 5;
                        const auto &timbre = kImpactTimbres[random_state % (sizeof(kImpactTimbres) / sizeof(kImpactTimbres[0]))];
                        impact_frequency_hz = timbre.frequency_hz;
                        impact_partial = timbre.partial_ratio;
                        impact_decay = timbre.decay;
                        impact_gain = std::clamp(0.35f + 0.9f * std::clamp(impact.strength, 0.0f, 1.0f),
                                                 0.0f, 1.0f);
                        impact_phase = 0.0f;
                        impact_left = kImpactFrames;
                    }

                    const MarbleTelemetry state = s_marble_state.snapshot();
                    MarbleState motion{};
                    motion.radial_position = state.radial_position;
                    motion.speed = state.rolling_speed;
                    const MarbleFeedback feedback = marble_feedback(motion);
                    const bool active = feedback.sound_gain > 0.001f || impact_left > 0;
                    if (active)
                    {
                        for (size_t i = 0; i < Es8311Audio::kBlockFrames; ++i)
                        {
                            float sample = feedback.sound_gain * std::sin(roll_phase);
                            roll_phase += 2.0f * kPi * feedback.sound_frequency_hz / kAudioSampleRate;
                            if (roll_phase >= 2.0f * kPi)
                                roll_phase -= 2.0f * kPi;

                            if (impact_left > 0)
                            {
                                const float progress = 1.0f - static_cast<float>(impact_left) / kImpactFrames;
                                impact_phase += 2.0f * kPi * impact_frequency_hz / kAudioSampleRate;
                                const float envelope = std::exp(-impact_decay * progress);
                                const float tone = 0.92f * std::sin(impact_phase) +
                                                   0.08f * std::sin(impact_phase * impact_partial);
                                sample += impact_gain * envelope * tone;
                                --impact_left;
                            }
                            pcm[i] = static_cast<int16_t>(std::clamp(sample, -0.95f, 0.95f) * 32767.0f);
                        }
                        const esp_err_t err = s_audio.write_mono(pcm, Es8311Audio::kBlockFrames);
                        if (err != ESP_OK)
                            ESP_LOGW(kTag, "Audio block failed: %s", esp_err_to_name(err));
                    }
                    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(kTickMs));
                }
            }, "marble_audio", 4096, nullptr, 4, nullptr, 0) != pdPASS)
        {
            if (s_audio_events != nullptr)
                vQueueDelete(s_audio_events);
            s_audio_events = nullptr;
            s_audio.deinit();
            s_audio_ready = false;
            ESP_LOGW(kTag, "Audio task unavailable");
        }
    }
    else
    {
        ESP_LOGW(kTag, "ES8311 audio unavailable: %s", esp_err_to_name(audio_err));
    }

    esp_err_t err = s_io_expander.init(bus);
    if (err == ESP_OK)
        err = s_io_expander.set_pin_output(4, true);
    if (err != ESP_OK)
    {
        ESP_LOGW(kTag, "AW86927 reset release unavailable: %s", esp_err_to_name(err));
        return;
    }

    bool reset_output_enabled = false;
    bool reset_level = false;
    err = s_io_expander.read_pin_output(4, reset_output_enabled, reset_level);
    ESP_LOGI(kTag, "AW86927 reset P4 readback err=%s output=%d level=%d",
             esp_err_to_name(err), reset_output_enabled, reset_level);
    if (err != ESP_OK || !reset_output_enabled || !reset_level)
    {
        ESP_LOGW(kTag, "AW86927 reset pin is not confirmed high");
        return;
    }

    vTaskDelay(pdMS_TO_TICKS(10));
    err = s_motor.init(bus, Aw86927::kAddressAdLow);
    if (err != ESP_OK)
        err = s_motor.init(bus, Aw86927::kAddressAdHigh);
    if (err != ESP_OK)
    {
        ESP_LOGW(kTag, "AW86927 haptic unavailable: %s", esp_err_to_name(err));
        (void)s_io_expander.set_pin_output(4, false);
        s_io_expander.deinit();
        return;
    }

    s_motor_mutex = xSemaphoreCreateMutex();
    if (s_motor_mutex == nullptr)
    {
        ESP_LOGW(kTag, "Haptic motor mutex unavailable");
        s_motor.deinit();
        (void)s_io_expander.set_pin_output(4, false);
        s_io_expander.deinit();
        return;
    }

    usb_serial_jtag_driver_config_t usb_config = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    err = usb_serial_jtag_driver_install(&usb_config);
    if (err != ESP_OK)
    {
        ESP_LOGW(kTag, "Vibration console unavailable: %s", esp_err_to_name(err));
        vSemaphoreDelete(s_motor_mutex);
        s_motor_mutex = nullptr;
        s_motor.deinit();
        (void)s_io_expander.set_pin_output(4, false);
        s_io_expander.deinit();
        return;
    }
    if (xTaskCreatePinnedToCore(haptic_console_task, "marble_vibr", 4096, nullptr, 4, nullptr, 0) != pdPASS)
    {
        ESP_LOGW(kTag, "Vibration console task unavailable");
        vSemaphoreDelete(s_motor_mutex);
        s_motor_mutex = nullptr;
        s_motor.deinit();
        (void)s_io_expander.set_pin_output(4, false);
        s_io_expander.deinit();
        return;
    }
    ESP_LOGI(kTag, "Manual haptic ready; send vibr:<hex byte pairs> over USB Serial/JTAG");
    s_haptic_events = xQueueCreate(4, sizeof(Impact));
    if (s_haptic_events == nullptr)
    {
        ESP_LOGW(kTag, "Automatic marble haptic queue unavailable");
    }
    else if (xTaskCreatePinnedToCore(marble_haptics_task, "marble_haptic", 4096, nullptr, 4, nullptr, 0) != pdPASS)
    {
        vQueueDelete(s_haptic_events);
        s_haptic_events = nullptr;
        ESP_LOGW(kTag, "Automatic marble haptics unavailable");
    }
}

void simulation_task(void *)
{
    MarblePhysics physics;
    BonsaiImuMotion motion{};
    BonsaiImuQuaternion quaternion{};
    MarbleTelemetry web_state{};
    float gravity_x = 0.0f;
    float gravity_y = 0.0f;
    float gyro_z = 0.0f;
    float impact_sound_level = 0.0f;
    TickType_t last_wake = xTaskGetTickCount();

    while (true)
    {
        bool motion_fresh = false;
        if (s_imu_ready && s_imu.read_motion(motion))
        {
            motion_fresh = true;
            gravity_x = motion.accel_g[0] * kGravity;
            gravity_y = motion.accel_g[1] * kGravity;
            gyro_z = motion.gyro_dps[2] * (kPi / 180.0f);
        }
        if (!motion_fresh)
        {
            gravity_x = 0.0f;
            gravity_y = 0.0f;
            gyro_z = 0.0f;
        }

        if (s_imu_ready)
            (void)s_imu.read_quaternion(quaternion);
        const float gravity_scale = MarbleStateStore::kDefaultGravityScale;
        const MarbleState marble = physics.step(gravity_x, gravity_y, gyro_z, gravity_scale);
        const MarbleFeedback feedback = marble_feedback(marble);
        if (marble.collision)
        {
            const float impact_strength = std::clamp(std::sqrt(2.0f * marble.impact_energy) / IMPACT_VEL_MAP_MAX, 0.0f, 1.0f);
            impact_sound_level = std::max(impact_sound_level, impact_strength);
            const Impact impact{impact_strength};
            if (s_audio_events != nullptr)
                (void)xQueueSend(s_audio_events, &impact, 0);
            if (s_haptic_events != nullptr && s_marble_haptics_enabled.load())
                (void)xQueueSend(s_haptic_events, &impact, 0);
        }
        else
        {
            impact_sound_level *= 0.9f;
        }

        web_state.x = marble.x;
        web_state.y = marble.y;
        web_state.velocity[0] = marble.vx;
        web_state.velocity[1] = marble.vy;
        web_state.velocity[2] = 0.0f;
        web_state.radial_position = marble.radial_position;
        web_state.rolling_speed = marble.speed;
        web_state.gravity_scale = gravity_scale;
        web_state.acceleration[0] = motion.accel_g[0] * kGravity;
        web_state.acceleration[1] = motion.accel_g[1] * kGravity;
        web_state.acceleration[2] = motion.accel_g[2] * kGravity;
        web_state.angular_rate[0] = motion.gyro_dps[0];
        web_state.angular_rate[1] = motion.gyro_dps[1];
        web_state.angular_rate[2] = motion.gyro_dps[2];
        web_state.quaternion[0] = quaternion.w;
        web_state.quaternion[1] = quaternion.x;
        web_state.quaternion[2] = quaternion.y;
        web_state.quaternion[3] = quaternion.z;
        const int64_t quaternion_age = esp_timer_get_time() - quaternion.timestamp_us;
        web_state.quaternion_valid = quaternion.valid && quaternion_age >= 0 && quaternion_age < 250000;
        web_state.sound_level = s_audio_ready ? std::max(feedback.sound_gain, impact_sound_level) : 0.0f;
        s_marble_state.update(web_state);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(kTickMs));
    }
}

} // namespace

static void marble_lcd_task(void *)
{
    TickType_t last_wake = xTaskGetTickCount();
    bool display_ok = true;
    while (true)
    {
        if (display_ok)
        {
            const MarbleTelemetry telemetry = s_marble_state.snapshot();
            const esp_err_t err = s_lcd.render(telemetry);
            if (err != ESP_OK)
            {
                ESP_LOGE(kTag, "LCD render stopped: %s", esp_err_to_name(err));
                display_ok = false;
            }
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(33));
    }
}

extern "C" void app_main(void)
{
    s_marble_state.update(MarbleTelemetry{});
    const esp_err_t lcd_err = s_lcd.init();
    if (lcd_err != ESP_OK)
        ESP_LOGW(kTag, "Marble LCD unavailable: %s", esp_err_to_name(lcd_err));

    s_imu_ready = s_imu.init();
    if (!s_imu_ready)
        ESP_LOGW(kTag, "IMU unavailable; marble will rest until sensor samples arrive");

    i2c_master_bus_handle_t bus = nullptr;
    if (i2c_master_get_bus_handle(I2C_NUM_0, &bus) != ESP_OK)
        ESP_LOGW(kTag, "I2C bus unavailable; audio and haptics disabled");
    else
        setup_audio_and_haptics(bus);

    if (lcd_err == ESP_OK &&
        xTaskCreatePinnedToCore(marble_lcd_task, "marble_lcd", 4096, nullptr, 4, nullptr, 1) != pdPASS)
        ESP_LOGE(kTag, "Marble LCD task creation failed");
    if (xTaskCreatePinnedToCore(simulation_task, "marble_sim", 6144, nullptr, 5, nullptr, 1) != pdPASS)
        ESP_LOGE(kTag, "Marble simulation task creation failed");
}
