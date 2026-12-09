#pragma once

#include <algorithm>
#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

struct MarbleTelemetry
{
    float x = 0.0f;
    float y = 0.0f;
    float velocity[3] = {};
    float radial_position = 0.0f;
    float rolling_speed = 0.0f;
    float gravity_scale = 1.5f;
    float acceleration[3] = {};
    float angular_rate[3] = {};
    float quaternion[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    float sound_level = 0.0f;
    float rolling_haptic_level = 0.0f;
    float wall_haptic_level = 0.0f;
    float impact_haptic_level = 0.0f;
    bool quaternion_valid = false;
};

class MarbleStateStore
{
public:
    static constexpr float kDefaultGravityScale = 1.5f;

    void update(const MarbleTelemetry &telemetry)
    {
        portENTER_CRITICAL(&mux_);
        const float rolling = state_.rolling_haptic_level;
        const float wall = state_.wall_haptic_level;
        const float impact = state_.impact_haptic_level;
        state_ = telemetry;
        state_.rolling_haptic_level = rolling;
        state_.wall_haptic_level = wall;
        state_.impact_haptic_level = impact;
        portEXIT_CRITICAL(&mux_);
    }

    void update_haptic_levels(float rolling, float wall, float impact)
    {
        portENTER_CRITICAL(&mux_);
        state_.rolling_haptic_level = std::clamp(rolling, 0.0f, 1.0f);
        state_.wall_haptic_level = std::clamp(wall, 0.0f, 1.0f);
        state_.impact_haptic_level = std::clamp(impact, 0.0f, 1.0f);
        portEXIT_CRITICAL(&mux_);
    }

    MarbleTelemetry snapshot()
    {
        MarbleTelemetry result;
        portENTER_CRITICAL(&mux_);
        result = state_;
        portEXIT_CRITICAL(&mux_);
        return result;
    }

private:
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
    MarbleTelemetry state_{};
};
