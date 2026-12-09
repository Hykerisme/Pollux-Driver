#include "marble_physics.hpp"

#include <algorithm>
#include <cmath>

namespace
{
constexpr float kRestitution = 0.45f;
constexpr float kWallTangentRetention = 0.8f;
constexpr float kRollingDragPerSecond = 0.8f;
constexpr float kGravityFilterSeconds = 0.25f;
constexpr float kTiltGain = 0.65f;
constexpr float kTranslationGain = 4.0f;
constexpr float kRotationGain = 0.05f;
constexpr float kBowlAcceleration = 1.2f;
constexpr float kImpactSpeedEpsilon = 0.025f;
constexpr float kStaticFrictionAcceleration = 0.12f;
constexpr float kStaticFrictionSpeed = 0.002f;
constexpr float kContactReleaseDistance = 0.001f;
constexpr float kMaxRollingSpeed = 1.2f;
constexpr float kWallRollStartRadius = 0.75f;
constexpr float kWallRollStartSpeed = 0.05f;
constexpr float kWallRollMaxSpeed = 2.0f;
}

MarblePhysics::MarblePhysics()
{
    reset();
}

void MarblePhysics::reset(float x, float y)
{
    const float distance = std::hypot(x, y);
    if (distance > kRadius)
    {
        const float scale = kRadius / distance;
        x *= scale;
        y *= scale;
    }
    x_ = x;
    y_ = y;
    vx_ = 0.0f;
    vy_ = 0.0f;
    gravity_x_ = 0.0f;
    gravity_y_ = 0.0f;
    gravity_initialized_ = false;
    touching_wall_ = std::hypot(x_, y_) >= kRadius;
    impact_energy_ = 0.0f;
    collision_ = false;
}

MarbleState MarblePhysics::step(float specific_force_x, float specific_force_y, float gyro_z,
                                float gravity_scale)
{
    collision_ = false;
    impact_energy_ = 0.0f;
    gravity_scale = std::clamp(gravity_scale, 0.5f, 3.0f);

    if (!gravity_initialized_)
    {
        gravity_x_ = specific_force_x;
        gravity_y_ = specific_force_y;
        gravity_initialized_ = true;
    }
    else
    {
        const float alpha = 1.0f - std::exp(-kStepSeconds / kGravityFilterSeconds);
        gravity_x_ += alpha * (specific_force_x - gravity_x_);
        gravity_y_ += alpha * (specific_force_y - gravity_y_);
    }

    float acceleration_x = gravity_x_ * (gravity_scale * kTiltGain) +
                           (specific_force_x - gravity_x_) * kTranslationGain;
    float acceleration_y = gravity_y_ * (gravity_scale * kTiltGain) +
                           (specific_force_y - gravity_y_) * kTranslationGain;

    const float angle = -gyro_z * kRotationGain * kStepSeconds;
    const float cosine = std::cos(angle);
    const float sine = std::sin(angle);
    const float rotated_x = cosine * x_ - sine * y_;
    const float rotated_y = sine * x_ + cosine * y_;
    x_ = rotated_x;
    y_ = rotated_y;
    const float rotated_vx = cosine * vx_ - sine * vy_;
    const float rotated_vy = sine * vx_ + cosine * vy_;
    vx_ = rotated_vx;
    vy_ = rotated_vy;
    acceleration_x -= kBowlAcceleration * (x_ / kRadius);
    acceleration_y -= kBowlAcceleration * (y_ / kRadius);

    if (std::hypot(vx_, vy_) < kStaticFrictionSpeed &&
        std::hypot(acceleration_x, acceleration_y) < kStaticFrictionAcceleration)
    {
        vx_ = 0.0f;
        vy_ = 0.0f;
        acceleration_x = 0.0f;
        acceleration_y = 0.0f;
    }

    const float drag = std::exp(-kRollingDragPerSecond * kStepSeconds);
    vx_ = (vx_ + acceleration_x * kStepSeconds) * drag;
    vy_ = (vy_ + acceleration_y * kStepSeconds) * drag;
    x_ += vx_ * kStepSeconds;
    y_ += vy_ * kStepSeconds;

    const float distance = std::hypot(x_, y_);
    if (distance > kRadius)
    {
        const float normal_x = x_ / distance;
        const float normal_y = y_ / distance;
        x_ = normal_x * kRadius;
        y_ = normal_y * kRadius;
        const float outward_speed = vx_ * normal_x + vy_ * normal_y;
        const float tangent_x = vx_ - outward_speed * normal_x;
        const float tangent_y = vy_ - outward_speed * normal_y;
        if (outward_speed > 0.0f)
        {
            const bool impact = !touching_wall_ && outward_speed > kImpactSpeedEpsilon;
            if (impact)
            {
                impact_energy_ = 0.5f * outward_speed * outward_speed;
                collision_ = true;
                vx_ = -kRestitution * outward_speed * normal_x + kWallTangentRetention * tangent_x;
                vy_ = -kRestitution * outward_speed * normal_y + kWallTangentRetention * tangent_y;
            }
            else
            {
                vx_ = tangent_x;
                vy_ = tangent_y;
            }
        }
        touching_wall_ = true;
    }
    else if (distance < kRadius - kContactReleaseDistance)
    {
        touching_wall_ = false;
    }

    return state();
}

MarbleState MarblePhysics::state() const
{
    const float distance = std::hypot(x_, y_);
    return {
        x_,
        y_,
        vx_,
        vy_,
        std::clamp(distance / kRadius, 0.0f, 1.0f),
        std::hypot(vx_, vy_),
        impact_energy_,
        collision_,
    };
}

MarbleFeedback marble_feedback(const MarbleState &state)
{
    const float rolling = std::clamp((state.speed - 0.02f) / kMaxRollingSpeed, 0.0f, 0.85f);
    const float radial = std::clamp(state.radial_position, 0.0f, 1.0f);

    float tangent_speed = state.speed;
    const float distance = std::hypot(state.x, state.y);
    if (distance > 1e-4f)
    {
        const float nx = state.x / distance;
        const float ny = state.y / distance;
        const float normal_speed = state.vx * nx + state.vy * ny;
        tangent_speed = std::sqrt(std::max(0.0f, state.speed * state.speed - normal_speed * normal_speed));
    }
    const float rim_gate = std::clamp((radial - kWallRollStartRadius) / (1.0f - kWallRollStartRadius), 0.0f, 1.0f);
    const float wall_speed = std::clamp((tangent_speed - kWallRollStartSpeed) /
                                        (kWallRollMaxSpeed - kWallRollStartSpeed), 0.0f, 1.0f);

    return {
        180.0f + 340.0f * radial,
        rolling * (0.24f - 0.19f * radial),
        350.0f + 150.0f * radial,
        rolling * (8.0f + 12.0f * radial),
        rim_gate * wall_speed,
    };
}
