#include "pi4ioe5v6408.hpp"

namespace
{
constexpr uint8_t kRegDeviceIdControl = 0x01;
constexpr uint8_t kRegDirection = 0x03;
constexpr uint8_t kRegOutput = 0x05;
constexpr uint8_t kRegHighImpedance = 0x07;
constexpr uint8_t kManufacturerIdMask = 0xF0;
constexpr uint8_t kManufacturerId = 0xA0;
}

Pi4ioe5v6408::~Pi4ioe5v6408()
{
    deinit();
}

esp_err_t Pi4ioe5v6408::init(i2c_master_bus_handle_t bus, uint8_t address)
{
    if (bus == nullptr || (address != kAddressAddrLow && address != kAddressAddrHigh))
        return ESP_ERR_INVALID_ARG;
    if (device_ != nullptr)
        return ESP_ERR_INVALID_STATE;

    i2c_device_config_t config = {};
    config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    config.device_address = address;
    config.scl_speed_hz = 400000;
    esp_err_t err = i2c_master_bus_add_device(bus, &config, &device_);
    if (err != ESP_OK)
        return err;

    uint8_t id = 0;
    err = read_reg(kRegDeviceIdControl, id);
    if (err != ESP_OK || (id & kManufacturerIdMask) != kManufacturerId)
    {
        deinit();
        return err == ESP_OK ? ESP_ERR_INVALID_RESPONSE : err;
    }
    return ESP_OK;
}

void Pi4ioe5v6408::deinit()
{
    if (device_ != nullptr)
    {
        i2c_master_bus_rm_device(device_);
        device_ = nullptr;
    }
}

esp_err_t Pi4ioe5v6408::set_pin_output(uint8_t pin, bool level)
{
    if (device_ == nullptr)
        return ESP_ERR_INVALID_STATE;
    if (pin > 7)
        return ESP_ERR_INVALID_ARG;

    const uint8_t mask = static_cast<uint8_t>(1U << pin);
    uint8_t value = 0;
    esp_err_t err = read_reg(kRegOutput, value);
    if (err != ESP_OK)
        return err;
    value = level ? static_cast<uint8_t>(value | mask) : static_cast<uint8_t>(value & ~mask);
    if ((err = write_reg(kRegOutput, value)) != ESP_OK)
        return err;

    err = read_reg(kRegHighImpedance, value);
    if (err != ESP_OK)
        return err;
    if ((err = write_reg(kRegHighImpedance, static_cast<uint8_t>(value & ~mask))) != ESP_OK)
        return err;

    err = read_reg(kRegDirection, value);
    if (err != ESP_OK)
        return err;
    return write_reg(kRegDirection, static_cast<uint8_t>(value | mask));
}

esp_err_t Pi4ioe5v6408::read_pin_output(uint8_t pin, bool &output_enabled, bool &level)
{
    if (device_ == nullptr)
        return ESP_ERR_INVALID_STATE;
    if (pin > 7)
        return ESP_ERR_INVALID_ARG;

    const uint8_t mask = static_cast<uint8_t>(1U << pin);
    uint8_t direction = 0;
    uint8_t high_impedance = 0;
    uint8_t output = 0;
    esp_err_t err = read_reg(kRegDirection, direction);
    if (err != ESP_OK)
        return err;
    if ((err = read_reg(kRegHighImpedance, high_impedance)) != ESP_OK ||
        (err = read_reg(kRegOutput, output)) != ESP_OK)
        return err;

    output_enabled = (direction & mask) != 0 && (high_impedance & mask) == 0;
    level = (output & mask) != 0;
    return ESP_OK;
}

esp_err_t Pi4ioe5v6408::read_reg(uint8_t reg, uint8_t &value)
{
    return i2c_master_transmit_receive(device_, &reg, 1, &value, 1, 100);
}

esp_err_t Pi4ioe5v6408::write_reg(uint8_t reg, uint8_t value)
{
    const uint8_t data[] = {reg, value};
    return i2c_master_transmit(device_, data, sizeof(data), 100);
}
