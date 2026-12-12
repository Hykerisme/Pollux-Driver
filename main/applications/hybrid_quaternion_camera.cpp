#include "hybrid_quaternion_camera.hpp"

#include <algorithm>
#include <cmath>

namespace
{
constexpr float kRadToDeg = 57.29577951308232f;
constexpr float kFilterTimeConstantSeconds = 0.12f;

float dot(HybridQuaternion a, HybridQuaternion b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
}

HybridCameraAngles mix(HybridCameraAngles a, HybridCameraAngles b, float t)
{
    return {a.pitch + (b.pitch - a.pitch) * t,
            a.roll + (b.roll - a.roll) * t,
            a.yaw + std::remainder(b.yaw - a.yaw, 360.0f) * t};
}
}

bool HybridQuaternionCamera::normalize(HybridQuaternion &q)
{
    const float length2 = dot(q, q);
    if (!std::isfinite(length2) || length2 < 0.25f || length2 > 4.0f)
        return false;
    const float inverse_length = 1.0f / std::sqrt(length2);
    q.x *= inverse_length;
    q.y *= inverse_length;
    q.z *= inverse_length;
    q.w *= inverse_length;
    return true;
}

HybridQuaternion HybridQuaternionCamera::slerp(HybridQuaternion from, HybridQuaternion to, float amount)
{
    float cosine = dot(from, to);
    if (cosine < 0.0f)
    {
        to = {-to.x, -to.y, -to.z, -to.w};
        cosine = -cosine;
    }
    cosine = std::clamp(cosine, -1.0f, 1.0f);
    float a = 1.0f - amount, b = amount;
    if (cosine <= 0.9995f)
    {
        const float angle = std::acos(cosine);
        const float sine = std::sin(angle);
        a = std::sin((1.0f - amount) * angle) / sine;
        b = std::sin(amount * angle) / sine;
    }
    HybridQuaternion result{from.x * a + to.x * b, from.y * a + to.y * b,
                            from.z * a + to.z * b, from.w * a + to.w * b};
    (void)normalize(result);
    return result;
}

HybridCameraAngles HybridQuaternionCamera::update(const HybridQuaternion &input, bool valid,
                                                   int64_t timestamp_us, int64_t now_us,
                                                   bool stationary, HybridCameraAngles fallback,
                                                   float pitch_offset)
{
    HybridQuaternion sample = input;
    const bool fresh = valid && timestamp_us > 0 && now_us >= timestamp_us &&
                       now_us - timestamp_us <= kFreshnessLimitUs && normalize(sample);
    if (active_ && (!fresh || timestamp_us < last_input_timestamp_us_))
    {
        active_ = false;
        calibration_count_ = 0;
        calibration_sum_ = {};
        last_input_timestamp_us_ = 0;
        transitioning_ = true;
        transition_to_fused_ = false;
        transition_from_ = last_output_;
        transition_start_us_ = now_us;
    }

    HybridCameraAngles output = fallback;
    if (transitioning_ && !transition_to_fused_)
    {
        const float blend = std::clamp(static_cast<float>(now_us - transition_start_us_) /
                                           static_cast<float>(kFallbackBlendUs), 0.0f, 1.0f);
        output = mix(transition_from_, fallback, blend);
        if (blend >= 1.0f)
            transitioning_ = false;
    }
    if (!fresh)
    {
        last_output_ = output;
        return output;
    }
    if (timestamp_us == last_input_timestamp_us_)
        return active_ ? last_output_ : output;
    if (timestamp_us < last_input_timestamp_us_)
    {
        calibration_count_ = 0;
        calibration_sum_ = {};
    }
    last_input_timestamp_us_ = timestamp_us;

    if (!active_)
    {
        if (!stationary)
        {
            calibration_count_ = 0;
            calibration_sum_ = {};
            last_output_ = output;
            return output;
        }
        if (calibration_count_ != 0 && dot(calibration_sum_, sample) < 0.0f)
            sample = {-sample.x, -sample.y, -sample.z, -sample.w};
        calibration_sum_.x += sample.x;
        calibration_sum_.y += sample.y;
        calibration_sum_.z += sample.z;
        calibration_sum_.w += sample.w;
        ++calibration_count_;
        if (calibration_count_ >= kCalibrationSamples)
        {
            const float inverse_count = 1.0f / calibration_count_;
            filtered_ = {calibration_sum_.x * inverse_count,
                         calibration_sum_.y * inverse_count,
                         calibration_sum_.z * inverse_count,
                         calibration_sum_.w * inverse_count};
            if (!normalize(filtered_))
            {
                calibration_count_ = 0;
                calibration_sum_ = {};
                last_output_ = output;
                return output;
            }
            last_filter_timestamp_us_ = timestamp_us;
            active_ = true;
            transitioning_ = true;
            transition_to_fused_ = true;
            transition_from_ = output;
            transition_start_us_ = now_us;
        }
        last_output_ = output;
        return output;
    }

    float elapsed = static_cast<float>(timestamp_us - last_filter_timestamp_us_) * 1e-6f;
    elapsed = std::clamp(elapsed, 0.001f, 0.25f);
    filtered_ = slerp(filtered_, sample, 1.0f - std::exp(-elapsed / kFilterTimeConstantSeconds));
    last_filter_timestamp_us_ = timestamp_us;
    const float up_x = 2.0f * (filtered_.x * filtered_.z - filtered_.w * filtered_.y);
    const float up_y = 2.0f * (filtered_.y * filtered_.z + filtered_.w * filtered_.x);
    const HybridCameraAngles fused{pitch_offset + std::asin(std::clamp(up_y, -1.0f, 1.0f)) * kRadToDeg,
                                   std::asin(std::clamp(up_x, -1.0f, 1.0f)) * kRadToDeg,
                                   fallback.yaw};
    output = fused;
    if (transitioning_ && transition_to_fused_)
    {
        const float blend = std::clamp(static_cast<float>(now_us - transition_start_us_) /
                                           static_cast<float>(kFallbackBlendUs), 0.0f, 1.0f);
        output = mix(transition_from_, fused, blend);
        if (blend >= 1.0f)
            transitioning_ = false;
    }
    last_output_ = output;
    return output;
}
