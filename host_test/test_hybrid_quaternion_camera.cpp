#include "hybrid_quaternion_camera.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>

namespace
{
constexpr float kPi = 3.14159265358979323846f;
constexpr float kRadToDeg = 180.0f / kPi;

HybridQuaternion multiply(HybridQuaternion a, HybridQuaternion b)
{
    return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
            a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}

HybridQuaternion axis_angle(float x, float y, float z, float angle)
{
    const float length = std::sqrt(x * x + y * y + z * z);
    const float scale = std::sin(angle * 0.5f) / length;
    return {x * scale, y * scale, z * scale, std::cos(angle * 0.5f)};
}

HybridCameraAngles gravity_angles(HybridQuaternion q, float pitch_offset, float yaw)
{
    const float up_x = 2.0f * (q.x * q.z - q.w * q.y);
    const float up_y = 2.0f * (q.y * q.z + q.w * q.x);
    return {pitch_offset + std::asin(std::clamp(up_y, -1.0f, 1.0f)) * kRadToDeg,
            std::asin(std::clamp(up_x, -1.0f, 1.0f)) * kRadToDeg,
            yaw};
}

void assert_angles_close(HybridCameraAngles actual, HybridCameraAngles expected, float tolerance = 0.1f)
{
    assert(std::fabs(actual.pitch - expected.pitch) < tolerance);
    assert(std::fabs(actual.roll - expected.roll) < tolerance);
    assert(std::fabs(std::remainder(actual.yaw - expected.yaw, 360.0f)) < tolerance);
}
}

int main()
{
    constexpr float pitch_offset = 32.0f;
    constexpr float initial_yaw = 45.0f;
    const HybridQuaternion reference = axis_angle(0.3f, -0.5f, 0.2f, 0.7f);
    const HybridCameraAngles initial_fallback = gravity_angles(reference, pitch_offset, initial_yaw);
    HybridQuaternionCamera camera;
    HybridCameraAngles output = initial_fallback;
    int64_t timestamp = 1000000;
    for (int i = 0; i < 16; ++i)
    {
        output = camera.update(reference, true, timestamp, timestamp, true,
                               initial_fallback, pitch_offset);
        timestamp += 10000;
    }
    assert(camera.active());
    assert_angles_close(output, initial_fallback);

    const HybridQuaternion deltas[] = {
        axis_angle(1.0f, 0.0f, 0.0f, 0.25f),
        axis_angle(0.0f, 1.0f, 0.0f, -0.3f),
        axis_angle(0.0f, 0.0f, 1.0f, 0.4f),
        axis_angle(0.2f, 0.8f, -0.3f, 0.55f),
        axis_angle(1.0f, 0.0f, 0.0f, 0.1f),
    };
    HybridQuaternion sample{};
    HybridCameraAngles fallback = initial_fallback;
    for (size_t pose = 0; pose < sizeof(deltas) / sizeof(deltas[0]); ++pose)
    {
        sample = multiply(deltas[pose], reference);
        fallback.yaw = initial_yaw + static_cast<float>(pose) * 7.0f;
        for (int i = 0; i < 120; ++i)
        {
            output = camera.update(sample, true, timestamp, timestamp, true,
                                   fallback, pitch_offset);
            timestamp += 10000;
        }
        assert(camera.active());
        assert_angles_close(output, gravity_angles(sample, pitch_offset, fallback.yaw));
    }

    const HybridCameraAngles repeated = camera.update(sample, true, timestamp - 10000,
                                                        timestamp, true, fallback, pitch_offset);
    assert_angles_close(repeated, output, 0.001f);
    const HybridQuaternion opposite{-sample.x, -sample.y, -sample.z, -sample.w};
    const auto sign_equivalent = camera.update(opposite, true, timestamp, timestamp, true,
                                               fallback, pitch_offset);
    assert_angles_close(sign_equivalent, output);
    timestamp += 10000;

    const auto stale = camera.update(sample, true, timestamp - 300000, timestamp, true,
                                     fallback, pitch_offset);
    assert(!camera.active());
    assert_angles_close(stale, output, 0.001f);
    const auto returned_to_fallback = camera.update({}, false, timestamp, timestamp + 250000,
                                                     false, fallback, pitch_offset);
    assert_angles_close(returned_to_fallback, fallback);
}
