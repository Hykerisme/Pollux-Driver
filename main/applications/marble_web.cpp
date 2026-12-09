#include "marble_web.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "esp_http_server.h"

extern const uint8_t _binary_marble_html_start[] asm("_binary_marble_html_start");
extern const uint8_t _binary_marble_html_end[] asm("_binary_marble_html_end");

namespace
{

esp_err_t root_handler(httpd_req_t *request)
{
    const auto length = static_cast<size_t>(_binary_marble_html_end - _binary_marble_html_start);
    httpd_resp_set_type(request, "text/html; charset=utf-8");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    return httpd_resp_send(request, reinterpret_cast<const char *>(_binary_marble_html_start), length);
}

esp_err_t state_handler(httpd_req_t *request)
{
    auto *server = static_cast<MarbleWebServer *>(request->user_ctx);
    const MarbleWebState state = server->snapshot();

    const auto number = [](float value) { return std::isfinite(value) ? static_cast<double>(value) : 0.0; };
    char json[512];
    const int length = std::snprintf(json, sizeof(json),
        "{\"x\":%.6g,\"y\":%.6g,\"velocity\":[%.6g,%.6g,%.6g],\"radial\":%.6g,\"rolling_speed\":%.6g,\"gravity_scale\":%.6g,\"accel\":[%.6g,%.6g,%.6g],\"gyro\":[%.6g,%.6g,%.6g],\"quaternion\":[%.6g,%.6g,%.6g,%.6g],\"quaternion_valid\":%s,\"sound\":%.6g,\"rolling_haptic\":%.6g,\"wall_haptic\":%.6g,\"impact_haptic\":%.6g,\"wifi_connected\":%s}",
        number(state.x), number(state.y), number(state.velocity[0]), number(state.velocity[1]), number(state.velocity[2]),
        number(state.radial_position), number(state.rolling_speed), number(state.gravity_scale),
        number(state.acceleration[0]), number(state.acceleration[1]), number(state.acceleration[2]),
        number(state.angular_rate[0]), number(state.angular_rate[1]), number(state.angular_rate[2]),
        number(state.quaternion[0]), number(state.quaternion[1]), number(state.quaternion[2]), number(state.quaternion[3]),
        state.quaternion_valid ? "true" : "false", number(state.sound_level),
        number(state.rolling_haptic_level), number(state.wall_haptic_level), number(state.impact_haptic_level),
        state.wifi_connected ? "true" : "false");
    if (length < 0 || static_cast<size_t>(length) >= sizeof(json))
        return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR, "response encoding failed");
    httpd_resp_set_type(request, "application/json");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    return httpd_resp_send(request, json, length);
}

esp_err_t gravity_handler(httpd_req_t *request)
{
    auto *server = static_cast<MarbleWebServer *>(request->user_ctx);
    if (request->content_len == 0 || request->content_len >= 16)
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST, "invalid gravity scale");

    char body[16];
    size_t received = 0;
    while (received < request->content_len)
    {
        const int count = httpd_req_recv(request, body + received, request->content_len - received);
        if (count <= 0)
            return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST, "invalid request body");
        received += static_cast<size_t>(count);
    }
    body[received] = '\0';

    char *end = nullptr;
    const float scale = std::strtof(body, &end);
    if (end == body || *end != '\0' || server->set_gravity_scale(scale) != ESP_OK)
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST, "gravity scale must be 0.5..3.0");
    return httpd_resp_sendstr(request, "ok");
}

} // namespace

void MarbleWebServer::update(const MarbleWebState &state)
{
    portENTER_CRITICAL(&state_mux_);
    const float rolling = state_.rolling_haptic_level;
    const float wall = state_.wall_haptic_level;
    const float impact = state_.impact_haptic_level;
    state_ = state;
    state_.rolling_haptic_level = rolling;
    state_.wall_haptic_level = wall;
    state_.impact_haptic_level = impact;
    portEXIT_CRITICAL(&state_mux_);
}

void MarbleWebServer::update_haptic_levels(float rolling, float wall, float impact)
{
    portENTER_CRITICAL(&state_mux_);
    state_.rolling_haptic_level = std::clamp(rolling, 0.0f, 1.0f);
    state_.wall_haptic_level = std::clamp(wall, 0.0f, 1.0f);
    state_.impact_haptic_level = std::clamp(impact, 0.0f, 1.0f);
    portEXIT_CRITICAL(&state_mux_);
}

MarbleWebState MarbleWebServer::snapshot()
{
    MarbleWebState result;
    portENTER_CRITICAL(&state_mux_);
    result = state_;
    result.gravity_scale = gravity_scale_;
    portEXIT_CRITICAL(&state_mux_);
    return result;
}

float MarbleWebServer::gravity_scale()
{
    portENTER_CRITICAL(&state_mux_);
    const float result = gravity_scale_;
    portEXIT_CRITICAL(&state_mux_);
    return result;
}

esp_err_t MarbleWebServer::set_gravity_scale(float scale)
{
    if (!std::isfinite(scale) || scale < kMinGravityScale || scale > kMaxGravityScale)
        return ESP_ERR_INVALID_ARG;
    portENTER_CRITICAL(&state_mux_);
    gravity_scale_ = scale;
    portEXIT_CRITICAL(&state_mux_);
    return ESP_OK;
}

esp_err_t MarbleWebServer::start()
{
    if (server_ != nullptr)
        return ESP_ERR_INVALID_STATE;

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    httpd_handle_t handle = nullptr;
    esp_err_t err = httpd_start(&handle, &config);
    if (err != ESP_OK)
        return err;

    const httpd_uri_t root = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = root_handler,
        .user_ctx = nullptr,
    };
    const httpd_uri_t state = {
        .uri = "/api/state",
        .method = HTTP_GET,
        .handler = state_handler,
        .user_ctx = this,
    };
    const httpd_uri_t gravity = {
        .uri = "/api/gravity",
        .method = HTTP_POST,
        .handler = gravity_handler,
        .user_ctx = this,
    };
    err = httpd_register_uri_handler(handle, &root);
    if (err == ESP_OK)
        err = httpd_register_uri_handler(handle, &state);
    if (err == ESP_OK)
        err = httpd_register_uri_handler(handle, &gravity);
    if (err != ESP_OK)
    {
        httpd_stop(handle);
        return err;
    }
    server_ = handle;
    return ESP_OK;
}

esp_err_t MarbleWebServer::stop()
{
    if (server_ == nullptr)
        return ESP_ERR_INVALID_STATE;
    const esp_err_t err = httpd_stop(static_cast<httpd_handle_t>(server_));
    if (err == ESP_OK)
        server_ = nullptr;
    return err;
}
