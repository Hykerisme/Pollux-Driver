#pragma once

#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"

class Pi4ioe5v6408
{
public:
    static constexpr uint8_t kAddressAddrLow = 0x43;
    static constexpr uint8_t kAddressAddrHigh = 0x44;

    Pi4ioe5v6408() = default;
    ~Pi4ioe5v6408();
    Pi4ioe5v6408(const Pi4ioe5v6408 &) = delete;
    Pi4ioe5v6408 &operator=(const Pi4ioe5v6408 &) = delete;

    esp_err_t init(i2c_master_bus_handle_t bus, uint8_t address = kAddressAddrHigh);
    void deinit();
    esp_err_t set_pin_output(uint8_t pin, bool level);
    esp_err_t read_pin_output(uint8_t pin, bool &output_enabled, bool &level);

private:
    esp_err_t read_reg(uint8_t reg, uint8_t &value);
    esp_err_t write_reg(uint8_t reg, uint8_t value);

    i2c_master_dev_handle_t device_ = nullptr;
};
