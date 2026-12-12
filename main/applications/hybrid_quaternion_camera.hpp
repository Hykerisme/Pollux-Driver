#pragma once

#include <cstdint>

struct HybridQuaternion
{
    float x, y, z, w;
};

struct HybridCameraAngles
{
    float pitch, roll, yaw;
};

class HybridQuaternionCamera
{
public:
    HybridCameraAngles update(const HybridQuaternion &quaternion, bool valid, int64_t timestamp_us,
                              int64_t now_us, bool stationary, HybridCameraAngles fallback,
                              float pitch_offset);
    bool active() const { return active_; }
    int calibration_progress() const { return calibration_count_; }

private:
    static bool normalize(HybridQuaternion &q);
    static HybridQuaternion slerp(HybridQuaternion from, HybridQuaternion to, float amount);

    static constexpr int kCalibrationSamples = 16;
    static constexpr int64_t kFreshnessLimitUs = 250000;
    static constexpr int64_t kFallbackBlendUs = 200000;

    HybridQuaternion calibration_sum_{};
    HybridQuaternion filtered_{};
    HybridCameraAngles last_output_{};
    HybridCameraAngles transition_from_{};
    int calibration_count_ = 0;
    int64_t last_input_timestamp_us_ = 0;
    int64_t last_filter_timestamp_us_ = 0;
    int64_t transition_start_us_ = 0;
    bool active_ = false;
    bool transitioning_ = false;
    bool transition_to_fused_ = false;
};
