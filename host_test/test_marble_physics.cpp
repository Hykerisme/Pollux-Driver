#include "../main/applications/marble_physics.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>

static void check_gravity_scale()
{
    MarblePhysics normal;
    MarblePhysics stronger;
    const auto normal_state = normal.step(2.0f, 0.0f, 0.0f, 1.0f);
    const auto strong_state = stronger.step(2.0f, 0.0f, 0.0f, 2.0f);
    assert(normal_state.x > 0.0f && normal_state.vx > 0.0f);
    assert(strong_state.x > normal_state.x && strong_state.vx > normal_state.vx);
    assert(normal_state.y == 0.0f && normal_state.vy == 0.0f);
}

static void check_circular_wall_and_glancing_bounce()
{
    MarblePhysics marble;
    marble.reset(0.62f, 0.62f);
    constexpr float force_x = 1000.0f;
    const auto hit = marble.step(force_x, 0.0f, 0.0f, 1.0f);
    const float distance = std::hypot(hit.x, hit.y);
    assert(hit.collision && hit.impact_energy > 0.0f);
    assert(std::abs(distance - MarblePhysics::kRadius) < 1e-5f);

    const float nx = hit.x / distance;
    const float ny = hit.y / distance;
    constexpr float drag = std::exp(-0.8f * MarblePhysics::kStepSeconds);
    constexpr float bowl_ax = -1.2f * (0.62f / MarblePhysics::kRadius);
    constexpr float pre_x = (force_x * 0.65f + bowl_ax) * MarblePhysics::kStepSeconds * drag;
    constexpr float pre_y = bowl_ax * MarblePhysics::kStepSeconds * drag;
    const float pre_normal = pre_x * nx + pre_y * ny;
    const float pre_tangent = -pre_x * ny + pre_y * nx;
    const float post_normal = hit.vx * nx + hit.vy * ny;
    const float post_tangent = -hit.vx * ny + hit.vy * nx;
    assert(post_normal < 0.0f);
    assert(std::abs(post_normal + 0.45f * pre_normal) < 1e-3f);
    assert(std::abs(post_tangent - 0.8f * pre_tangent) < 1e-3f);

    MarblePhysics reset;
    reset.reset(2.0f, 2.0f);
    const auto projected = reset.state();
    assert(std::abs(std::hypot(projected.x, projected.y) - MarblePhysics::kRadius) < 1e-5f);

    MarblePhysics grazing;
    constexpr float support_force = 1.2f / 0.65f;
    grazing.reset(MarblePhysics::kRadius - 0.00001f, 0.0f);
    bool collision = false;
    for (int i = 0; i < 20; ++i)
        collision |= grazing.step(support_force, 1.0f, 0.0f, 1.0f).collision;
    assert(!collision);
    assert(grazing.state().radial_position > 0.99f);
}

static void check_wall_slide_preserves_tangent_inertia()
{
    MarblePhysics marble;
    constexpr float support_force = 1.2f / 0.65f;
    marble.reset(MarblePhysics::kRadius, 0.0f);
    bool collision = false;
    for (int i = 0; i < 40; ++i)
        collision |= marble.step(support_force, 1.0f, 0.0f, 1.0f).collision;
    assert(!collision);
    assert(marble.state().speed > 0.1f);
}

static void check_spatial_inertia()
{
    MarblePhysics marble;
    marble.reset(0.4f, 0.0f);
    const auto turned = marble.step(0.0f, 0.0f, 1.0f, 1.0f);
    assert(turned.y < 0.0f);
    assert(std::abs(std::atan2(turned.y, turned.x) + 0.0005f) < 1e-5f);
    assert(std::hypot(turned.x, turned.y) < 0.4f);

    MarblePhysics translation;
    translation.step(0.0f, 0.0f, 0.0f, 1.0f);
    const auto accelerated = translation.step(2.0f, 0.0f, 0.0f, 1.0f);
    const float alpha = 1.0f - std::exp(-MarblePhysics::kStepSeconds / 0.25f);
    const float expected_acceleration = 2.0f * (alpha * 0.65f + (1.0f - alpha) * 8.0f);
    const float expected_vx = expected_acceleration * MarblePhysics::kStepSeconds *
                              std::exp(-0.8f * MarblePhysics::kStepSeconds);
    assert(std::abs(accelerated.vx - expected_vx) < 1e-6f);

    marble.reset();
    for (int i = 0; i < 20; ++i)
        marble.step(2.0f, 0.0f, 0.0f, 1.0f);
    const float prior_x = marble.state().x;
    const auto coasting = marble.step(0.0f, 0.0f, 0.0f, 1.0f);
    assert(coasting.x > prior_x && coasting.vx > 0.0f);
}

static void check_resting_wall_and_feedback()
{
    MarblePhysics marble;
    marble.reset(MarblePhysics::kRadius, 0.0f);
    for (int i = 0; i < 100; ++i)
    {
        const auto resting = marble.step(0.0f, 0.0f, 0.0f, 1.5f);
        assert(!resting.collision);
        assert(resting.impact_energy == 0.0f);
    }
    assert(marble.state().x < MarblePhysics::kRadius - 0.01f);

    MarblePhysics bias_test;
    for (int i = 0; i < 100; ++i)
        bias_test.step(0.05f, 0.0f, 0.0f, 1.5f);
    assert(bias_test.state().x == 0.0f && bias_test.state().vx == 0.0f);

    const MarbleState center{0.0f, 0.0f, 0.5f, 0.0f, 0.0f, 0.5f, 0.0f, false};
    const MarbleState rim{MarblePhysics::kRadius, 0.0f, 0.5f, 0.0f, 1.0f, 0.5f, 0.0f, false};
    const MarbleState max_rim{MarblePhysics::kRadius, 0.0f, 10.0f, 0.0f, 1.0f, 10.0f, 0.0f, false};
    const MarbleFeedback center_feedback = marble_feedback(center);
    const MarbleFeedback rim_feedback = marble_feedback(rim);
    const MarbleFeedback max_rim_feedback = marble_feedback(max_rim);
    const MarbleFeedback wall_tangent_feedback = marble_feedback(
        {0.0f, MarblePhysics::kRadius, 1.0f, 0.0f, 1.0f, 1.0f, 0.0f, false});
    const MarbleFeedback wall_normal_feedback = marble_feedback(
        {MarblePhysics::kRadius, 0.0f, 1.0f, 0.0f, 1.0f, 1.0f, 0.0f, false});
    assert(center_feedback.sound_gain > rim_feedback.sound_gain);
    assert(center_feedback.sound_frequency_hz < rim_feedback.sound_frequency_hz);
    assert(center_feedback.haptic_amplitude < rim_feedback.haptic_amplitude);
    assert(center_feedback.haptic_frequency_hz < rim_feedback.haptic_frequency_hz);
    assert(max_rim_feedback.haptic_amplitude == 17.0f);
    assert(wall_tangent_feedback.wall_haptic_amplitude > 0.45f);
    assert(wall_tangent_feedback.wall_haptic_amplitude < 0.50f);
    assert(wall_normal_feedback.wall_haptic_amplitude == 0.0f);
    assert(marble_feedback(MarbleState{}).sound_gain == 0.0f);
    assert(marble_feedback(MarbleState{}).haptic_amplitude == 0.0f);
}

int main()
{
    check_gravity_scale();
    check_circular_wall_and_glancing_bounce();
    check_wall_slide_preserves_tangent_inertia();
    check_spatial_inertia();
    check_resting_wall_and_feedback();
    std::puts("Marble physics tests passed");
}
