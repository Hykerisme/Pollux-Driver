// Real sensor variables for the Pollux Bonsai scene.
//
// The studio preview uses simulated values; hardware selects the onboard
// LSM6DSV16XTR or LSM6DS3TR-C through menuconfig.
//
//   ${pitch}  accelerometer + gyro complementary filter (deg)
//   ${roll}   accelerometer + gyro complementary filter (deg)
//   ${yaw}    integrated gyro Z (deg, drifts slowly - leak toward 0)
//   ${ax..az} gravity in g (low-pass filtered accelerometer)
//   ${gx..gz} angular velocity in deg/s (low-pass filtered gyro)
//   ${shake}  motion energy 0..2, decays like the studio simulator
//
// ${time}/${time_s}/${encoder} are maintained by the render loop.

#pragma once

#include <stdint.h>

#include "freertos/FreeRTOS.h"

struct BonsaiImuMotion
{
    int16_t accel_raw[3]{};
    int16_t gyro_raw[3]{};
    float accel_g[3]{};
    float gyro_dps[3]{};
    int64_t timestamp_us = 0;
};

struct BonsaiImuQuaternion
{
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 1.0f;
    int64_t timestamp_us = 0;
    bool valid = false;
};

struct BonsaiImuSample {
    float pitch = 0.0f;
    float roll = 0.0f;
    float yaw = 0.0f;
    float ax = 0.0f;
    float ay = 0.0f;
    float az = 1.0f;
    float gx = 0.0f;
    float gy = 0.0f;
    float gz = 0.0f;
    float shake = 0.0f;
    BonsaiImuQuaternion quaternion{};
};

class BonsaiImu {
public:
    // Configure I2C and the IMU. Safe to call when the chip is absent: the
    // demo then runs with a static "screen up" gravity vector.
    bool init();
    bool read_motion(BonsaiImuMotion &motion);
    bool read_accel(int16_t (&xyz)[3]);
    bool read_quaternion(BonsaiImuQuaternion &quaternion);

    // Read the sensor and advance the filters. Call at ~100 Hz.
    void update();

    // Thread-safe snapshot for the render loop.
    BonsaiImuSample snapshot();

    // Thread-safe impulse used by the BOOT button to shake the scene.
    void nudge_shake(float amount);

private:
    bool configure_sflp();
    bool ready_ = false;
    bool sflp_ready_ = false;
    int64_t last_us_ = 0;
    BonsaiImuSample state_{};

    // Gravity filter: 3-sample moving average of the normalised accelerometer,
    // mirroring the reference project's imu_task (rolling window sums).
    float win_x_[3] = {0.0f, 0.0f, 0.0f};
    float win_y_[3] = {0.0f, 0.0f, 0.0f};
    float win_z_[3] = {0.0f, 0.0f, 0.0f};
    float sum_x_ = 0.0f, sum_y_ = 0.0f, sum_z_ = 0.0f;
    int win_i_ = 0;

    // Gyro low-pass + integrated yaw (guarded by mux_).
    float gx_f_ = 0.0f, gy_f_ = 0.0f, gz_f_ = 0.0f;
    float yaw_f_ = 0.0f;
    float prev_ux_ = 0.0f, prev_uy_ = 0.0f, prev_uz_ = 1.0f;
    bool have_prev_ = false;
    float tilt_speed_f_ = 0.0f;
    float shake_f_ = 0.0f;

    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
};
