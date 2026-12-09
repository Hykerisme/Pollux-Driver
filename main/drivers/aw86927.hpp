#pragma once

#include <stddef.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"

enum class Aw86927Status : uint8_t
{
    standby = 0,
    continuous = 6,
    ram = 7,
    rtp = 8,
    trigger = 9,
    brake = 11,
};

class Aw86927
{
public:
    static constexpr uint8_t kAddressAdLow = 0x5A;
    static constexpr uint8_t kAddressAdHigh = 0x5B;
    static constexpr size_t kRtpFifoCapacity = 4096;

    Aw86927() = default;
    ~Aw86927();
    Aw86927(const Aw86927 &) = delete;
    Aw86927 &operator=(const Aw86927 &) = delete;

    esp_err_t init(i2c_master_bus_handle_t bus, uint8_t address = kAddressAdLow);
    void deinit();
    esp_err_t read_status(Aw86927Status &status);
    esp_err_t write_rtp(const uint8_t *samples, size_t length, uint8_t gain = 0x80);
    esp_err_t play_rtp(const uint8_t *samples, size_t length, uint8_t gain = 0x80);
    esp_err_t stop();

private:
    esp_err_t start_rtp(uint8_t gain);
    esp_err_t read_reg(uint8_t reg, uint8_t &value);
    esp_err_t write_reg(uint8_t reg, uint8_t value);

    i2c_master_dev_handle_t device_ = nullptr;
};
