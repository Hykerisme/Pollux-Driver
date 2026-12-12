#include "bonsai_imu.hpp"

#include "bonsai_math.h"
#include "sdkconfig.h"

#if CONFIG_POLLUX_IMU_LSM6DSV16XTR
#include "lsm6dsv16xtr.hpp"
#elif CONFIG_POLLUX_IMU_LSM6DS3TR_C
#include "lsm6ds3tr_c.hpp"
#else
#error "Select an IMU in menuconfig"
#endif

#if CONFIG_POLLUX_IMU_LSM6DSV16XTR
#include "lsm6dsv16x_sflp.hpp"
#endif

static_assert(imu_config::kAccelDataRegister == imu_config::kGyroDataRegister + 6);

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

#if CONFIG_POLLUX_IMU_LSM6DSV16XTR
esp_err_t update_bits(uint8_t reg, uint8_t mask, uint8_t bits)
{
    uint8_t value = 0;
    esp_err_t err = imu_read(reg, &value, 1);
    if (err != ESP_OK)
        return err;
    value = static_cast<uint8_t>((value & ~mask) | (bits & mask));
    return imu_write(reg, value);
}

constexpr uint8_t kRegFuncCfgAccess = 0x01;
constexpr uint8_t kRegFifoCtrl3 = 0x09;
constexpr uint8_t kRegFifoCtrl4 = 0x0A;
constexpr uint8_t kRegFifoStatus1 = 0x1B;
constexpr uint8_t kRegFifoDataTag = 0x78;
constexpr uint8_t kRegEmbFuncEnableA = 0x04;
constexpr uint8_t kRegEmbFuncFifoEnableA = 0x44;
constexpr uint8_t kRegSflpOdr = 0x5E;
constexpr uint8_t kFifoOverrun = 0x40;
#endif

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
    err = imu_read(imu_config::kWhoAmIRegister, &who, 1);
    ESP_LOGI(TAG, "%s WHO_AM_I=0x%02X err=%s", imu_config::kName, who, esp_err_to_name(err));
    if (err != ESP_OK || who != imu_config::kWhoAmI)
    {
        ESP_LOGE(TAG, "%s not detected; running without IMU", imu_config::kName);
        return false;
    }

    for (const auto &reg : imu_config::kInitRegisters)
    {
        if (imu_write(reg.reg, reg.value) != ESP_OK)
        {
            ESP_LOGE(TAG, "%s configuration failed", imu_config::kName);
            return false;
        }
    }

    last_us_ = esp_timer_get_time();
    ready_ = true;
    ESP_LOGI(TAG, "%s ready", imu_config::kName);
    return true;
}

bool BonsaiImu::read_motion(BonsaiImuMotion &motion)
{
    uint8_t raw[12];
    if (!ready_ || imu_read(imu_config::kGyroDataRegister, raw, sizeof(raw)) != ESP_OK)
        return false;

    for (int axis = 0; axis < 3; ++axis)
    {
        motion.gyro_raw[axis] = le16(&raw[axis * 2]);
        motion.accel_raw[axis] = le16(&raw[6 + axis * 2]);
        motion.gyro_dps[axis] = motion.gyro_raw[axis] * imu_config::kGyroScale;
        motion.accel_g[axis] = motion.accel_raw[axis] * imu_config::kAccelScale;
    }
    motion.timestamp_us = esp_timer_get_time();
    return true;
}

bool BonsaiImu::read_accel(int16_t (&xyz)[3])
{
    BonsaiImuMotion motion;
    if (!read_motion(motion))
        return false;
    for (int axis = 0; axis < 3; ++axis)
        xyz[axis] = motion.accel_raw[axis];
    return true;
}

bool BonsaiImu::configure_sflp()
{
#if CONFIG_POLLUX_IMU_LSM6DSV16XTR
    if (!ready_)
        return false;
    if (sflp_ready_)
        return true;

    esp_err_t err = update_bits(kRegFifoCtrl3, 0xFF, 0x00);
    if (err == ESP_OK)
        err = update_bits(kRegFifoCtrl4, 0x07, 0x06);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "SFLP FIFO setup failed: %s", esp_err_to_name(err));
        return false;
    }

    uint8_t original_bank = 0;
    err = imu_read(kRegFuncCfgAccess, &original_bank, 1);
    if (err != ESP_OK)
        return false;
    const uint8_t embedded_bank = static_cast<uint8_t>((original_bank & ~0xC0U) | 0x80U);
    err = imu_write(kRegFuncCfgAccess, embedded_bank);
    if (err == ESP_OK)
        err = update_bits(kRegEmbFuncFifoEnableA, 0x32, 0x02);
    if (err == ESP_OK)
        err = update_bits(kRegSflpOdr, 0xFF, 0x4B);
    if (err == ESP_OK)
        err = update_bits(kRegEmbFuncEnableA, 0x02, 0x02);

    const esp_err_t restore_err = imu_write(kRegFuncCfgAccess, original_bank);
    if (err != ESP_OK || restore_err != ESP_OK)
    {
        ESP_LOGE(TAG, "SFLP configuration failed: %s, restore: %s",
                 esp_err_to_name(err), esp_err_to_name(restore_err));
        return false;
    }

    sflp_ready_ = true;
    return true;
#else
    return false;
#endif
}

bool BonsaiImu::read_quaternion(BonsaiImuQuaternion &quaternion)
{
    portENTER_CRITICAL(&mux_);
    quaternion = state_.quaternion;
    portEXIT_CRITICAL(&mux_);
#if CONFIG_POLLUX_IMU_LSM6DSV16XTR
    if (!configure_sflp())
        return false;

    uint8_t status[2];
    if (imu_read(kRegFifoStatus1, status, sizeof(status)) != ESP_OK)
        return false;
    const uint16_t count = static_cast<uint16_t>(status[0]) |
                           (static_cast<uint16_t>(status[1] & 0x01U) << 8);
    if ((status[1] & kFifoOverrun) != 0)
        ESP_LOGW(TAG, "SFLP FIFO overrun");

    BonsaiImuQuaternion latest{};
    bool fresh = false;
    uint8_t first_tag = 0;
    uint16_t decoded_count = 0;
    uint8_t record[7];
    for (uint16_t i = 0; i < count; ++i)
    {
        if (imu_read(kRegFifoDataTag, record, sizeof(record)) != ESP_OK)
            return false;
        if (i == 0)
            first_tag = record[0];
        lsm6dsv16x_sflp::Quaternion decoded{};
        if (lsm6dsv16x_sflp::decode_game_rotation(record, decoded))
        {
            ++decoded_count;
            latest.x = decoded.x;
            latest.y = decoded.y;
            latest.z = decoded.z;
            latest.w = decoded.w;
            latest.timestamp_us = esp_timer_get_time();
            latest.valid = true;
            fresh = true;
        }
    }

    static int64_t last_fifo_log_us = 0;
    const int64_t now_us = esp_timer_get_time();
    if (now_us - last_fifo_log_us >= 2000000)
    {
        ESP_LOGI(TAG, "SFLP FIFO samples=%u overrun=%u first_tag=0x%02X decoded=%u",
                 count, (status[1] & kFifoOverrun) != 0, first_tag, decoded_count);
        last_fifo_log_us = now_us;
    }

    portENTER_CRITICAL(&mux_);
    if (fresh)
        state_.quaternion = latest;
    quaternion = state_.quaternion;
    portEXIT_CRITICAL(&mux_);
    return fresh;
#else
    (void)quaternion;
    return false;
#endif
}

void BonsaiImu::update()
{
    BonsaiImuMotion motion;
    if (!read_motion(motion))
        return;

    const int64_t now = motion.timestamp_us;
    float dt = static_cast<float>(now - last_us_) * 1e-6f;
    last_us_ = now;
    if (dt < 0.002f)
        dt = 0.002f;
    if (dt > 0.1f)
        dt = 0.1f;

    const float ax = motion.accel_g[0];
    const float ay = motion.accel_g[1];
    const float az = motion.accel_g[2];
    const float rx = motion.gyro_dps[0];
    const float ry = motion.gyro_dps[1];
    const float rz = motion.gyro_dps[2];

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
