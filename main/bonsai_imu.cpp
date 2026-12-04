#include "bonsai_imu.hpp"

#include "bonsai_math.h"

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/task.h"

namespace
{

const char *TAG = "bonsai_imu";

constexpr gpio_num_t kImuScl = GPIO_NUM_48;
constexpr gpio_num_t kImuSda = GPIO_NUM_47;
constexpr uint8_t kImuAddr = 0x6A;

// LSM6DSV16XTR
constexpr uint8_t REG_WHO_AM_I = 0x0F;
constexpr uint8_t VAL_WHO_AM_I = 0x70;
constexpr uint8_t REG_CTRL1_XL = 0x10; // accelerometer ODR / full scale
constexpr uint8_t REG_CTRL2_G = 0x11;  // gyroscope ODR / full scale
constexpr uint8_t REG_CTRL3_C = 0x12;  // BDU + address auto-increment
constexpr uint8_t REG_CTRL6_C = 0x15;  // Gyroscope full scale
constexpr uint8_t REG_CTRL8_XL = 0x17; // Accelerometer full scale
constexpr uint8_t VAL_CTRL1_XL = 0x06;
constexpr uint8_t VAL_CTRL2_G = 0x06;
constexpr uint8_t VAL_CTRL3_C = 0x44;
constexpr uint8_t VAL_CTRL6_C = 0x02;
constexpr uint8_t VAL_CTRL8_XL = 0x01;
constexpr uint8_t REG_ACCEL_DATA = 0x28;
constexpr uint8_t REG_GYRO_DATA = 0x22;
// LSM6DSV16XTR: +/-4 g -> 0.122 mg/LSB
//               +/-500 dps -> 17.50 mdps/LSB
constexpr float kAccelScale = 0.000122f;
constexpr float kGyroScale = 0.0175f;

// LSM6DS3TR-C
//  constexpr uint8_t kImuAddr = 0x6A;

// constexpr uint8_t REG_WHO_AM_I = 0x0F;
// constexpr uint8_t VAL_WHO_AM_I = 0x6A;
// constexpr uint8_t VAL_WHO_AM_I = 0x69;
// constexpr uint8_t REG_CTRL1_XL = 0x10;  // accelerometer ODR / full scale
// constexpr uint8_t REG_CTRL2_G = 0x11;   // gyroscope ODR / full scale
// constexpr uint8_t REG_CTRL3_C = 0x12;   // BDU + address auto-increment
// constexpr uint8_t VAL_CTRL1_XL = 0x40;
// constexpr uint8_t VAL_CTRL2_G = 0x40;
// constexpr uint8_t VAL_CTRL3_C = 0x44;
// constexpr uint8_t REG_ACCEL_DATA = 0x28;
// constexpr uint8_t REG_GYRO_DATA = 0x22;

// LSM6DS3TR-C: +/-2 g -> 0.061 mg/LSB, +/-250 dps -> 8.75 mdps/LSB.
// constexpr float kAccelScale = 1.0f / 16384.0f;
// constexpr float kGyroScale = 0.00875f;

i2c_master_bus_handle_t s_bus = nullptr;
i2c_master_dev_handle_t s_dev = nullptr;

esp_err_t imu_read(uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, data, len, 100);
}

esp_err_t imu_write(uint8_t reg, uint8_t value)
{
    const uint8_t buf[2] = {reg, value};
    return i2c_master_transmit(s_dev, buf, sizeof(buf), 100);
}

int16_t le16(const uint8_t *p)
{
    return static_cast<int16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

} // namespace

bool BonsaiImu::init()
{
    i2c_master_bus_config_t bus_cfg = {};
    bus_cfg.i2c_port = I2C_NUM_0;
    bus_cfg.sda_io_num = kImuSda;
    bus_cfg.scl_io_num = kImuScl;
    bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_cfg.glitch_ignore_cnt = 7;
    bus_cfg.flags.enable_internal_pullup = true;

    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "I2C bus init failed: %s", esp_err_to_name(err));
        return false;
    }

    i2c_device_config_t dev_cfg = {};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = kImuAddr;
    dev_cfg.scl_speed_hz = 400000;
    err = i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "I2C device init failed: %s", esp_err_to_name(err));
        return false;
    }

    uint8_t who = 0;
    err = imu_read(REG_WHO_AM_I, &who, 1);
    ESP_LOGI(TAG, "WHO_AM_I=0x%02X err=%s", who, esp_err_to_name(err));
    if (err != ESP_OK || (who != VAL_WHO_AM_I))
    {
        ESP_LOGE(TAG, "IMU not detected; running without IMU");
        return false;
    }

    // 104 Hz output data rate, +/-2 g and +/-250 dps, BDU + auto-increment.
    if (imu_write(REG_CTRL3_C, VAL_CTRL3_C) != ESP_OK || imu_write(REG_CTRL6_C, VAL_CTRL6_C) != ESP_OK ||
        imu_write(REG_CTRL8_XL, VAL_CTRL8_XL) != ESP_OK || imu_write(REG_CTRL1_XL, VAL_CTRL1_XL) != ESP_OK ||
        imu_write(REG_CTRL2_G, VAL_CTRL2_G) != ESP_OK)
    {
        ESP_LOGE(TAG, "IMU configuration failed");
        return false;
    }

    last_us_ = esp_timer_get_time();
    ready_ = true;
    ESP_LOGI(TAG, "IMU ready");
    return true;
}

bool BonsaiImu::read_accel(int16_t (&xyz)[3])
{
    uint8_t raw[6];
    if (!ready_ || imu_read(REG_ACCEL_DATA, raw, sizeof(raw)) != ESP_OK)
    {
        return false;
    }
    for (int axis = 0; axis < 3; ++axis)
    {
        xyz[axis] = le16(&raw[2 * axis]);
    }
    return true;
}

void BonsaiImu::update()
{
    int16_t accel[3];
    uint8_t gyro[6];
    if (!read_accel(accel) || imu_read(REG_GYRO_DATA, gyro, sizeof(gyro)) != ESP_OK)
    {
        return;
    }

    const int64_t now = esp_timer_get_time();
    float dt = static_cast<float>(now - last_us_) * 1e-6f;
    last_us_ = now;
    if (dt < 0.002f)
        dt = 0.002f;
    if (dt > 0.1f)
        dt = 0.1f;

    const float ax = accel[0] * kAccelScale;
    const float ay = accel[1] * kAccelScale;
    const float az = accel[2] * kAccelScale;
    const float rx = le16(&gyro[0]) * kGyroScale;
    const float ry = le16(&gyro[2]) * kGyroScale;
    const float rz = le16(&gyro[4]) * kGyroScale;

    // Normalize with a reciprocal (no FP division).
    const float norm = sqrtf(ax * ax + ay * ay + az * az);
    if (norm < 0.01f)
    {
        return;
    }
    const float inv_norm = bs::rcp(norm);
    const float nx = ax * inv_norm;
    const float ny = ay * inv_norm;
    const float nz = az * inv_norm;

    portENTER_CRITICAL(&mux_);

    // Reference project's gravity filter: rolling 3-sample average of the
    // normalised accelerometer.
    sum_x_ += nx - win_x_[win_i_];
    sum_y_ += ny - win_y_[win_i_];
    sum_z_ += nz - win_z_[win_i_];
    win_x_[win_i_] = nx;
    win_y_[win_i_] = ny;
    win_z_[win_i_] = nz;
    win_i_ = (win_i_ + 1) % 3;

    constexpr float kThird = 1.0f / 3.0f;
    const float mx = sum_x_ * kThird;
    const float my = sum_y_ * kThird;
    const float mz = sum_z_ * kThird;
    const float mn = sqrtf(mx * mx + my * my + mz * mz);
    if (mn >= 0.5f)
    { // reference rejects near-free-fall samples
        const float inv_mn = bs::rcp(mn);
        const float ux = mx * inv_mn;
        const float uy = my * inv_mn;
        const float uz = mz * inv_mn;

        // Tilt angles straight from the filtered gravity vector. Roll uses
        // asin(ax) exactly like the studio model (ax = sin(roll) * cos(pitch));
        // atan2(ax, az) would wrap through +/-180 deg and make the whole scene
        // suddenly rotate when tilted past 90 degrees.
        const float pitch = asinf(bs::clampf(uy, -1.0f, 1.0f)) * bs::kRad2Deg;
        const float roll = asinf(bs::clampf(ux, -1.0f, 1.0f)) * bs::kRad2Deg;

        constexpr float kGyroAlpha = 0.5f;
        gx_f_ += (rx - gx_f_) * kGyroAlpha;
        gy_f_ += (ry - gy_f_) * kGyroAlpha;
        gz_f_ += (rz - gz_f_) * kGyroAlpha;

        // Yaw is unobservable from gravity; integrate gyro Z and leak slowly.
        yaw_f_ += gz_f_ * dt;
        if (yaw_f_ > 180.0f)
            yaw_f_ -= 360.0f;
        if (yaw_f_ < -180.0f)
            yaw_f_ += 360.0f;
        yaw_f_ -= yaw_f_ * 0.02f * dt;

        // Shake energy: tilt speed + rotation speed + accelerometer deviation.
        // The first sample only seeds the previous gravity vector, and the
        // tilt rate is smoothed so normal tilting does not spike the scene.
        float tilt_speed = 0.0f;
        if (have_prev_)
        {
            const float dot = bs::clampf(ux * prev_ux_ + uy * prev_uy_ + uz * prev_uz_, -1.0f, 1.0f);
            tilt_speed = acosf(dot) * bs::kRad2Deg * bs::rcp(dt);
        }
        have_prev_ = true;
        prev_ux_ = ux;
        prev_uy_ = uy;
        prev_uz_ = uz;
        tilt_speed = bs::clampf(tilt_speed, 0.0f, 720.0f);
        tilt_speed_f_ += (tilt_speed - tilt_speed_f_) * 0.15f;

        const float rot_speed = sqrtf(gx_f_ * gx_f_ + gy_f_ * gy_f_ + gz_f_ * gz_f_);
        const float acc_dev = fabsf(norm - 1.0f);
        float target = (tilt_speed_f_ + rot_speed) * (1.0f / 240.0f) + acc_dev * 4.0f;
        target = bs::clampf(target, 0.0f, 2.0f);
        shake_f_ *= expf(-2.8f * dt);
        if (target > shake_f_)
            shake_f_ = target;
        if (shake_f_ < 0.001f)
            shake_f_ = 0.0f;

        state_.pitch = pitch;
        state_.roll = roll;
        state_.yaw = yaw_f_;
        state_.ax = ux;
        state_.ay = uy;
        state_.az = uz;
        state_.gx = gx_f_;
        state_.gy = gy_f_;
        state_.gz = gz_f_;
        state_.shake = shake_f_;
    }

    portEXIT_CRITICAL(&mux_);
}

BonsaiImuSample BonsaiImu::snapshot()
{
    BonsaiImuSample out{};
    portENTER_CRITICAL(&mux_);
    out = state_;
    portEXIT_CRITICAL(&mux_);
    return out;
}

void BonsaiImu::nudge_shake(float amount)
{
    portENTER_CRITICAL(&mux_);
    shake_f_ += amount;
    if (shake_f_ > 2.0f)
        shake_f_ = 2.0f;
    state_.shake = shake_f_;
    portEXIT_CRITICAL(&mux_);
}
