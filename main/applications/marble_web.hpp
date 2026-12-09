#pragma once

#include <cstdint>

#include "esp_err.h"
#include "esp_http_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

struct MarbleWebState
{
    float x = 0.0f;
    float y = 0.0f;
    float radial_position = 0.0f;
    float rolling_speed = 0.0f;
    float gravity_scale = 1.5f;
    float acceleration[3] = {};
    float angular_rate[3] = {};
    float quaternion[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    float velocity[3] = {};
    float sound_level = 0.0f;
    float rolling_haptic_level = 0.0f;
    float wall_haptic_level = 0.0f;
    float impact_haptic_level = 0.0f;
    bool quaternion_valid = false;
    bool wifi_connected = false;
};

class MarbleWebServer
{
public:
    static constexpr float kMinGravityScale = 0.5f;
    static constexpr float kMaxGravityScale = 3.0f;
    static constexpr float kDefaultGravityScale = 1.5f;

    MarbleWebServer() = default;
    MarbleWebServer(const MarbleWebServer &) = delete;
    MarbleWebServer &operator=(const MarbleWebServer &) = delete;

    void update(const MarbleWebState &state);
    void update_haptic_levels(float rolling, float wall, float impact);
    MarbleWebState snapshot();
    float gravity_scale();
    esp_err_t set_gravity_scale(float scale);
    esp_err_t start();
    esp_err_t stop();

private:
    portMUX_TYPE state_mux_ = portMUX_INITIALIZER_UNLOCKED;
    MarbleWebState state_{};
    float gravity_scale_ = kDefaultGravityScale;
    void *server_ = nullptr;
};
