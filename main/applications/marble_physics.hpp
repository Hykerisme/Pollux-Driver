#pragma once

struct MarbleState
{
    float x;
    float y;
    float vx;
    float vy;
    float radial_position;
    float speed;
    float impact_energy;
    bool collision;
};

struct MarbleFeedback
{
    float sound_frequency_hz;
    float sound_gain;
    float haptic_frequency_hz;
    float haptic_amplitude;
    float wall_haptic_amplitude;
};

class MarblePhysics
{
public:
    static constexpr float kStepSeconds = 0.01f;
    static constexpr float kRadius = 0.9f;
    static constexpr float kDefaultGravityScale = 1.5f;

    MarblePhysics();
    void reset(float x = 0.0f, float y = 0.0f);
    MarbleState step(float specific_force_x, float specific_force_y, float gyro_z,
                     float gravity_scale = kDefaultGravityScale);
    MarbleState state() const;

private:
    float x_ = 0.0f;
    float y_ = 0.0f;
    float vx_ = 0.0f;
    float vy_ = 0.0f;
    float gravity_x_ = 0.0f;
    float gravity_y_ = 0.0f;
    bool gravity_initialized_ = false;
    bool touching_wall_ = false;
    float impact_energy_ = 0.0f;
    bool collision_ = false;
};

MarbleFeedback marble_feedback(const MarbleState &state);
