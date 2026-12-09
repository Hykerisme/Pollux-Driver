#include "aw86927.hpp"

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace
{
const char *TAG = "aw86927";
constexpr uint8_t kRegStatus = 0x01;
constexpr uint8_t kRegPlayConfig2 = 0x07;
constexpr uint8_t kRegPlayConfig3 = 0x08;
constexpr uint8_t kRegPlayConfig4 = 0x09;
constexpr uint8_t kRegRtpConfig3 = 0x2F;
constexpr uint8_t kRegRtpConfig5 = 0x31;
constexpr uint8_t kRegRtpData = 0x32;
constexpr uint8_t kRegGlobalState = 0x3F;
constexpr uint8_t kRegSystemControl4 = 0x46;
constexpr uint8_t kRegChipIdHigh = 0x57;
constexpr uint8_t kRegChipIdLow = 0x58;
constexpr uint8_t kExpectedChipIdHigh = 0x92;
constexpr uint8_t kExpectedChipIdLow = 0x70;
constexpr uint8_t kStatusAlmostFull = 1U << 3;
constexpr uint8_t kGlobalStateMask = 0x0F;
constexpr int kRtpSampleRate = 12000;
constexpr int64_t kStartTimeoutUs = 1000000;
constexpr int64_t kBrakeTimeoutUs = 100000;
}

Aw86927::~Aw86927()
{
    deinit();
}

esp_err_t Aw86927::init(i2c_master_bus_handle_t bus, uint8_t address)
{
    if (bus == nullptr || (address != kAddressAdLow && address != kAddressAdHigh))
        return ESP_ERR_INVALID_ARG;
    if (device_ != nullptr)
        return ESP_ERR_INVALID_STATE;

    i2c_device_config_t config = {};
    config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    config.device_address = address;
    config.scl_speed_hz = 1000000;
    esp_err_t err = i2c_master_bus_add_device(bus, &config, &device_);
    if (err != ESP_OK)
        return err;

    uint8_t id_high = 0;
    uint8_t id_low = 0;
    err = read_reg(kRegChipIdHigh, id_high);
    if (err == ESP_OK)
        err = read_reg(kRegChipIdLow, id_low);
    ESP_LOGI(TAG, "ID probe addr=0x%02X err=%s IDH=0x%02X IDL=0x%02X",
             address, esp_err_to_name(err), id_high, id_low);
    if (err != ESP_OK || id_high != kExpectedChipIdHigh || id_low != kExpectedChipIdLow)
    {
        deinit();
        return err == ESP_OK ? ESP_ERR_INVALID_RESPONSE : err;
    }
    return ESP_OK;
}

void Aw86927::deinit()
{
    if (device_ != nullptr)
    {
        i2c_master_bus_rm_device(device_);
        device_ = nullptr;
    }
}

esp_err_t Aw86927::read_status(Aw86927Status &status)
{
    if (device_ == nullptr)
        return ESP_ERR_INVALID_STATE;
    uint8_t value = 0;
    const esp_err_t err = read_reg(kRegGlobalState, value);
    if (err == ESP_OK)
        status = static_cast<Aw86927Status>(value & kGlobalStateMask);
    return err;
}

esp_err_t Aw86927::start_rtp(uint8_t gain)
{
    uint8_t value = 0;
    esp_err_t err = read_reg(kRegSystemControl4, value);
    if (err != ESP_OK)
        return err;
    value = static_cast<uint8_t>((value & ~0x60U) | 0x40U | 0x01U);
    if ((err = write_reg(kRegSystemControl4, value)) != ESP_OK ||
        (err = write_reg(kRegPlayConfig2, gain)) != ESP_OK)
        return err;

    err = read_reg(kRegRtpConfig3, value);
    if (err != ESP_OK)
        return err;
    value = static_cast<uint8_t>((value & 0xF0U) | 0x0FU);
    if ((err = write_reg(kRegRtpConfig3, value)) != ESP_OK ||
        (err = write_reg(kRegRtpConfig5, 0x00)) != ESP_OK)
        return err;

    err = read_reg(kRegPlayConfig3, value);
    if (err != ESP_OK)
        return err;
    value = static_cast<uint8_t>((value & ~0x03U) | 0x01U);
    if ((err = write_reg(kRegPlayConfig3, value)) != ESP_OK ||
        (err = write_reg(kRegPlayConfig4, 0x01)) != ESP_OK)
        return err;

    esp_rom_delay_us(1000);
    Aw86927Status status;
    err = read_status(status);
    if (err != ESP_OK)
    {
        (void)stop();
        return err;
    }
    if (status != Aw86927Status::rtp)
    {
        ESP_LOGW(TAG, "GO did not enter RTP; GLB_STATE=%u", static_cast<unsigned>(status));
        (void)stop();
        return ESP_ERR_INVALID_STATE;
    }
    return ESP_OK;
}

esp_err_t Aw86927::write_rtp(const uint8_t *samples, size_t length, uint8_t gain)
{
    constexpr size_t kMaxWrite = 256;
    if (device_ == nullptr)
        return ESP_ERR_INVALID_STATE;
    if (samples == nullptr || length == 0 || length > kMaxWrite)
        return ESP_ERR_INVALID_ARG;

    Aw86927Status status;
    esp_err_t err = read_status(status);
    if (err != ESP_OK)
        return err;

    const int64_t state_deadline = esp_timer_get_time() + kBrakeTimeoutUs;
    if (status != Aw86927Status::standby && status != Aw86927Status::rtp &&
        status != Aw86927Status::brake)
    {
        err = stop();
        if (err != ESP_OK)
            return err;
        do
        {
            esp_rom_delay_us(100);
            err = read_status(status);
            if (err != ESP_OK)
                return err;
        } while (status != Aw86927Status::standby && status != Aw86927Status::rtp &&
                 status != Aw86927Status::brake && esp_timer_get_time() < state_deadline);
    }

    if (status == Aw86927Status::brake)
    {
        do
        {
            esp_rom_delay_us(100);
            err = read_status(status);
            if (err != ESP_OK)
                return err;
        } while (status == Aw86927Status::brake && esp_timer_get_time() < state_deadline);
        if (status == Aw86927Status::brake)
        {
            ESP_LOGW(TAG, "Timed out waiting for brake; GLB_STATE=%u", static_cast<unsigned>(status));
            return ESP_ERR_TIMEOUT;
        }
    }

    if (status == Aw86927Status::standby)
        err = start_rtp(gain);
    else if (status != Aw86927Status::rtp)
    {
        ESP_LOGW(TAG, "RTP append rejected; GLB_STATE=%u", static_cast<unsigned>(status));
        return ESP_ERR_INVALID_STATE;
    }
    if (err != ESP_OK)
        return err;

    const int64_t deadline = esp_timer_get_time() + kStartTimeoutUs +
                             static_cast<int64_t>(length) * 1000000 / kRtpSampleRate;
    uint8_t value = 0;
    do
    {
        err = read_reg(kRegStatus, value);
        if (err != ESP_OK)
        {
            (void)stop();
            return err;
        }
        if ((value & kStatusAlmostFull) == 0)
            break;
        if (esp_timer_get_time() >= deadline)
        {
            (void)stop();
            return ESP_ERR_TIMEOUT;
        }
        esp_rom_delay_us(100);
    } while (true);

    for (size_t i = 0; i < length; ++i)
    {
        err = write_reg(kRegRtpData, samples[i]);
        if (err != ESP_OK)
        {
            (void)stop();
            return err;
        }
    }
    return ESP_OK;
}

esp_err_t Aw86927::play_rtp(const uint8_t *samples, size_t length, uint8_t gain)
{
    if (samples == nullptr || length == 0 || length > kRtpFifoCapacity)
        return ESP_ERR_INVALID_ARG;
    for (size_t offset = 0; offset < length;)
    {
        const size_t count = (length - offset < 256) ? length - offset : 256;
        const esp_err_t err = write_rtp(samples + offset, count, gain);
        if (err != ESP_OK)
            return err;
        offset += count;
    }
    return ESP_OK;
}

esp_err_t Aw86927::stop()
{
    if (device_ == nullptr)
        return ESP_ERR_INVALID_STATE;
    return write_reg(kRegPlayConfig4, 0x02);
}

esp_err_t Aw86927::read_reg(uint8_t reg, uint8_t &value)
{
    return i2c_master_transmit_receive(device_, &reg, 1, &value, 1, 100);
}

esp_err_t Aw86927::write_reg(uint8_t reg, uint8_t value)
{
    const uint8_t data[] = {reg, value};
    return i2c_master_transmit(device_, data, sizeof(data), 100);
}
