#include "es8311_audio.hpp"

#include <algorithm>
#include <cstdint>

#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "esp_log.h"

namespace
{
constexpr char kTag[] = "es8311_audio";
constexpr gpio_num_t kAmpEnable = GPIO_NUM_46;
constexpr int kSampleRate = 16000;
constexpr uint8_t kDacVolumeReg = 0x32;
constexpr uint8_t kDacVolume = 160;

constexpr uint8_t kSetup[][2] = {
    {0x44, 0x08}, {0x44, 0x08}, {0x01, 0x30},
    {0x02, 0x00}, {0x03, 0x10}, {0x16, 0x24},
    {0x04, 0x10}, {0x05, 0x00}, {0x0B, 0x00},
    {0x0C, 0x00}, {0x10, 0x1F}, {0x11, 0x7F},
    {0x00, 0x80}, {0x01, 0x3F}, {0x13, 0x10},
    {0x1B, 0x0A}, {0x1C, 0x6A}, {0x44, 0x58},
    {0x09, 0x0C}, {0x0A, 0x0C}, {0x04, 0x20},
    {0x07, 0x00}, {0x08, 0xFF}, {0x06, 0x03},
    {0x17, 0xBF}, {0x0E, 0x02}, {0x12, 0x00},
    {0x14, 0x1A}, {0x0D, 0x01}, {0x15, 0x40},
    {0x37, 0x08}, {0x45, 0x00}, {kDacVolumeReg, kDacVolume},
    {0x31, 0x00},
};
}

Es8311Audio::~Es8311Audio()
{
    deinit();
}

esp_err_t Es8311Audio::init(i2c_master_bus_handle_t bus)
{
    if (bus == nullptr)
        return ESP_ERR_INVALID_ARG;
    if (codec_ != nullptr || tx_ != nullptr)
        return ESP_ERR_INVALID_STATE;

    gpio_config_t amp_config = {};
    amp_config.pin_bit_mask = 1ULL << kAmpEnable;
    amp_config.mode = GPIO_MODE_INPUT_OUTPUT;
    esp_err_t err = gpio_config(&amp_config);
    if (err != ESP_OK)
        return err;
    amp_configured_ = true;
    if ((err = gpio_set_level(kAmpEnable, 0)) != ESP_OK)
        goto fail;

    {
        i2s_chan_config_t channel_config = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
        channel_config.dma_desc_num = 2;
        channel_config.dma_frame_num = 80;
        channel_config.auto_clear_after_cb = true;
        i2s_chan_handle_t channel = nullptr;
        err = i2s_new_channel(&channel_config, &channel, nullptr);
        if (err != ESP_OK)
            goto fail;
    tx_ = channel;

        i2s_std_config_t format = {};
        format.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(kSampleRate);
        format.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
        format.gpio_cfg.mclk = GPIO_NUM_38;
        format.gpio_cfg.bclk = GPIO_NUM_39;
        format.gpio_cfg.ws = GPIO_NUM_40;
        format.gpio_cfg.dout = GPIO_NUM_41;
        format.gpio_cfg.din = I2S_GPIO_UNUSED;
        if ((err = i2s_channel_init_std_mode(channel, &format)) != ESP_OK ||
            (err = i2s_channel_enable(channel)) != ESP_OK)
            goto fail;
    }

    {
        i2c_device_config_t config = {};
        config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        config.device_address = 0x18;
        config.scl_speed_hz = 100000;
        if ((err = i2c_master_bus_add_device(bus, &config, &codec_)) != ESP_OK)
            goto fail;
        for (const auto &reg : kSetup)
        {
            if ((err = i2c_master_transmit(codec_, reg, sizeof(reg), 40)) != ESP_OK)
                goto fail;
        }
        uint8_t volume = 0;
        if ((err = i2c_master_transmit_receive(codec_, &kDacVolumeReg, 1, &volume, 1, 40)) != ESP_OK)
            goto fail;
        if (volume != kDacVolume)
        {
            err = ESP_ERR_INVALID_RESPONSE;
            goto fail;
        }
    }
    return ESP_OK;

fail:
    deinit();
    return err;
}

esp_err_t Es8311Audio::write_mono(const int16_t *samples, size_t frames)
{
    if (codec_ == nullptr || tx_ == nullptr)
        return ESP_ERR_INVALID_STATE;
    if (samples == nullptr || frames == 0 || frames > kBlockFrames)
        return ESP_ERR_INVALID_ARG;

    static int16_t stereo[kBlockFrames * 2];
    for (size_t frame = 0; frame < frames; ++frame)
    {
        stereo[frame * 2] = samples[frame];
        stereo[frame * 2 + 1] = samples[frame];
    }
    std::fill(stereo + frames * 2, stereo + kBlockFrames * 2, 0);

    if (gpio_get_level(kAmpEnable) == 0)
    {
        const esp_err_t err = gpio_set_level(kAmpEnable, 1);
        if (err != ESP_OK)
            return err;
    }

    const size_t bytes = frames * 2 * sizeof(int16_t);
    size_t written = 0;
    esp_err_t err = i2s_channel_write(tx_, stereo, bytes, &written, 50);
    if (err == ESP_OK && written != bytes)
        err = ESP_FAIL;
    return err;
}

void Es8311Audio::deinit()
{
    if (amp_configured_)
    {
        (void)gpio_set_level(kAmpEnable, 0);
        amp_configured_ = false;
    }
    if (codec_ != nullptr)
    {
        (void)i2c_master_bus_rm_device(codec_);
        codec_ = nullptr;
    }
    if (tx_ != nullptr)
    {
        auto channel = tx_;
        i2s_chan_info_t info = {};
        if (i2s_channel_get_info(channel, &info) == ESP_OK && info.is_enabled)
            (void)i2s_channel_disable(channel);
        (void)i2s_del_channel(channel);
        tx_ = nullptr;
    }
}
