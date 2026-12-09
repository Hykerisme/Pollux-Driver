#pragma once

#include <stddef.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "esp_err.h"

class Es8311Audio
{
public:
    static constexpr size_t kBlockFrames = 160;

    Es8311Audio() = default;
    ~Es8311Audio();
    Es8311Audio(const Es8311Audio &) = delete;
    Es8311Audio &operator=(const Es8311Audio &) = delete;

    esp_err_t init(i2c_master_bus_handle_t bus);
    esp_err_t write_mono(const int16_t *samples, size_t frames);
    void deinit();

private:
    i2c_master_dev_handle_t codec_ = nullptr;
    i2s_chan_handle_t tx_ = nullptr;
    bool amp_configured_ = false;
};
