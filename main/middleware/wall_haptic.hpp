#pragma once

#include <algorithm>
#include <cstdint>
#include <cstdlib>

namespace wall_haptic
{
constexpr int kSampleRate = 12000;
constexpr int kFullGain = 256;
constexpr int kBalancedGainLimit = 72;
constexpr int kMaxTestFrequencyHz = kSampleRate / 4;
constexpr int kMaxTestPulseCount = 256;
constexpr int kMaxTestBrakePulses = 64;
constexpr int kMaxTestDurationMs = 4000;
constexpr unsigned kPhaseCycle = 1U << 24;

struct HitGains
{
    int x, y;
};

inline HitGains hit(int x, int y)
{
    const int lateral = std::abs(y);
    const int strength = std::abs(x) + lateral;
    if (strength <= kFullGain)
        return {x, lateral};
    return {x * kFullGain / strength, lateral * kFullGain / strength};
}

inline int push(int x_q8, int strength)
{
    const int gain = std::clamp((strength + 24) * 256 / 120, 0, 256);
    const int axial = gain * std::min(std::abs(x_q8), 256) / 256;
    const int balanced = std::min(kBalancedGainLimit, (gain - axial) / 2);
    return x_q8 < 0 ? -(axial + balanced) : axial + balanced;
}

constexpr int sine_q15(unsigned phase)
{
    constexpr int16_t quarter[] = {
        0, 3212, 6393, 9512, 12539, 15446, 18204, 20787, 23170,
        25329, 27245, 28898, 30273, 31356, 32137, 32609, 32767,
    };
    phase &= 63;
    const auto offset = phase & 15;
    const int value = quarter[(phase & 16) ? 16 - offset : offset];
    return (phase & 32) ? -value : value;
}

struct TestConfig
{
    int amplitude_percent = 65;
    int primary_hz = 180;
    int secondary_hz = 0;
    int pulse_count = 8;
    int decay_cycles = 2;
    int brake_pulses = 0;
};

constexpr int kHitPrimaryHz = 180;
constexpr int kHitXSecondaryHz = 280;
constexpr int kHitYSecondaryHz = 190;
constexpr int kHitXPeakPcm = 32767 * 56 / 100;
constexpr int kHitYPeakPcm = 32767 * 70 / 100;
constexpr TestConfig kPushConfig{16, 180, 30, 32, 15, 1};

constexpr unsigned phase_step(int frequency)
{
    return (static_cast<uint64_t>(kPhaseCycle) * frequency + kSampleRate / 2) / kSampleRate;
}

constexpr int test_base_frequency(const TestConfig &config)
{
    return config.primary_hz != 0 ? config.primary_hz : config.secondary_hz;
}

constexpr int test_total_cycles(const TestConfig &config)
{
    return config.pulse_count + config.brake_pulses + config.decay_cycles;
}

constexpr int test_frames(const TestConfig &config)
{
    const int frequency = test_base_frequency(config);
    const int cycles = test_total_cycles(config);
    return frequency > 0 && cycles > 0
               ? (kSampleRate * cycles + frequency - 1) / frequency
               : 0;
}

constexpr bool valid_test_config(const TestConfig &config)
{
    if (config.amplitude_percent < 0 || config.amplitude_percent > 100 ||
        config.primary_hz < 0 || config.primary_hz > kMaxTestFrequencyHz ||
        config.secondary_hz < 0 || config.secondary_hz > kMaxTestFrequencyHz ||
        (config.primary_hz == 0 && config.secondary_hz == 0) ||
        config.pulse_count < 1 || config.pulse_count > kMaxTestPulseCount ||
        config.decay_cycles < 0 || config.decay_cycles > kMaxTestPulseCount ||
        config.brake_pulses < 0 || config.brake_pulses > kMaxTestBrakePulses ||
        config.brake_pulses > config.pulse_count)
        return false;

    const int frequency = test_base_frequency(config);
    const int cycles = test_total_cycles(config);
    const int frames = frequency > 0 && cycles > 0 ? (kSampleRate * cycles + frequency - 1) / frequency : 0;
    return frames <= kSampleRate * kMaxTestDurationMs / 1000;
}

struct TestPulse
{
    TestPulse() = default;

    explicit TestPulse(TestConfig config)
        : config_(config), frames_(test_frames(config)), base_step_(phase_step(test_base_frequency(config))),
          primary_step_(phase_step(config.primary_hz)), secondary_step_(phase_step(config.secondary_hz)),
          peak_(32767 * config.amplitude_percent / 100)
    {
    }

    bool active() const { return index_ < frames_ - 1; }

    int16_t next()
    {
        if (!active())
            return 0;

        const int first = config_.primary_hz == 0 ? 0 : sine_q15(primary_phase_ >> 18);
        const int second = config_.secondary_hz == 0 ? 0 : sine_q15(secondary_phase_ >> 18);
        int mixed = config_.primary_hz != 0 && config_.secondary_hz != 0
                        ? (first + second) / 2
                        : (config_.primary_hz != 0 ? first : second);

        int brake_gain = 32767;
        if (config_.brake_pulses > 0 && cycle_index_ >= config_.pulse_count &&
            cycle_index_ < config_.pulse_count + config_.brake_pulses)
        {
            mixed = -mixed;
            const uint64_t brake_elapsed = static_cast<uint64_t>(cycle_index_ - config_.pulse_count) *
                                               kPhaseCycle + base_phase_;
            const uint64_t brake_duration = static_cast<uint64_t>(config_.brake_pulses) * kPhaseCycle;
            brake_gain = static_cast<int>((brake_duration - brake_elapsed) * 32767 / brake_duration);
        }

        int envelope = 32767;
        if (cycle_index_ == 0)
            envelope = static_cast<int>(static_cast<uint64_t>(base_phase_) * 32767 / kPhaseCycle);
        const int decay_start = config_.pulse_count + config_.brake_pulses;
        if (config_.decay_cycles > 0 && cycle_index_ >= decay_start)
        {
            const uint64_t elapsed = static_cast<uint64_t>(cycle_index_ - decay_start) * kPhaseCycle + base_phase_;
            const uint64_t duration = static_cast<uint64_t>(config_.decay_cycles) * kPhaseCycle;
            envelope = elapsed >= duration ? 0 : static_cast<int>((duration - elapsed) * 32767 / duration);
        }

        int value = mixed * brake_gain / 32767;
        value = value * envelope / 32767;
        value = value * peak_ / 32768;
        primary_phase_ = (primary_phase_ + primary_step_) & (kPhaseCycle - 1);
        secondary_phase_ = (secondary_phase_ + secondary_step_) & (kPhaseCycle - 1);
        base_phase_ += base_step_;
        if (base_phase_ >= kPhaseCycle)
        {
            base_phase_ -= kPhaseCycle;
            ++cycle_index_;
        }
        ++index_;
        return static_cast<int16_t>(value);
    }

private:
    TestConfig config_{};
    int frames_ = 0;
    unsigned base_step_ = 0;
    unsigned primary_step_ = 0;
    unsigned secondary_step_ = 0;
    int peak_ = 0;
    int index_ = 0;
    int cycle_index_ = 0;
    unsigned base_phase_ = 0;
    unsigned primary_phase_ = 0;
    unsigned secondary_phase_ = 0;
};

class Mixer
{
public:
    static constexpr int kHitRampFrames = kSampleRate * 4 / 1000;

    explicit Mixer(int test_gain)
        : test_gain_(test_gain), limit_(std::max({kHitXPeakPcm, kHitYPeakPcm, 32767 * test_gain / kFullGain}))
    {
    }

    void set_hit(HitGains gains)
    {
        const HitGains target{gains.x * kHitXPeakPcm / 2, gains.y * kHitYPeakPcm / 2};
        if (target.x == hit_target_.x && target.y == hit_target_.y)
            return;
        hit_target_ = target;
        hit_delta_ = {(target.x - hit_level_.x) / kHitRampFrames, (target.y - hit_level_.y) / kHitRampFrames};
        ramp_left_ = kHitRampFrames;
    }

    bool add_push(int gain)
    {
        for (auto &voice : push_voices_)
        {
            if (!voice.pulse.active())
            {
                voice = {TestPulse(kPushConfig), gain};
                return true;
            }
        }
        return false;
    }

    bool start_test(TestConfig config)
    {
        for (auto &pulse : tests_)
        {
            if (!pulse.active())
            {
                pulse = TestPulse(config);
                return true;
            }
        }
        return false;
    }

    bool test_active() const { return tests_[0].active() || tests_[1].active(); }

    int16_t next()
    {
        if (ramp_left_ != 0)
        {
            hit_level_.x += hit_delta_.x;
            hit_level_.y += hit_delta_.y;
            if (--ramp_left_ == 0)
                hit_level_ = hit_target_;
        }

        int sample = 0;
        if (hit_level_.x != 0 || hit_level_.y != 0)
        {
            const int primary = sine_q15(hit_primary_phase_ >> 18);
            const int x = (primary + sine_q15(hit_x_phase_ >> 18)) * (hit_level_.x / kFullGain);
            const int y = (primary + sine_q15(hit_y_phase_ >> 18)) * (hit_level_.y / kFullGain);
            sample = (x + y) / 65536;
        }
        hit_primary_phase_ += phase_step(kHitPrimaryHz);
        hit_x_phase_ += phase_step(kHitXSecondaryHz);
        hit_y_phase_ += phase_step(kHitYSecondaryHz);

        int pushes = 0;
        for (auto &voice : push_voices_)
            pushes += voice.pulse.next() * voice.gain;
        sample = std::clamp(sample + pushes / kFullGain, -kHitYPeakPcm, kHitYPeakPcm);
        int tests = 0;
        for (auto &pulse : tests_)
            tests += pulse.next();
        sample += tests * test_gain_ / kFullGain;
        return static_cast<int16_t>(std::clamp(sample, -limit_, limit_));
    }

private:
    struct PushVoice
    {
        TestPulse pulse;
        int gain = 0;
    };

    PushVoice push_voices_[3]{};
    TestPulse tests_[2]{};
    int test_gain_;
    int limit_;
    HitGains hit_level_{};
    HitGains hit_target_{};
    HitGains hit_delta_{};
    int ramp_left_ = 0;
    unsigned hit_primary_phase_ = 0;
    unsigned hit_x_phase_ = 0;
    unsigned hit_y_phase_ = 0;
};
}
