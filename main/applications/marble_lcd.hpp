#pragma once

#include <stdint.h>

#include "esp_err.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "marble_state.hpp"

class MarbleLcd
{
public:
    esp_err_t init();
    esp_err_t render(const MarbleTelemetry &telemetry);

private:
    static constexpr int kSize = 466;
    static constexpr int kPanelSize = 466;
    static constexpr int kBandRows = 40;
    static constexpr int kStripBytes = kPanelSize * kBandRows * sizeof(uint16_t);

    esp_lcd_panel_handle_t panel_ = nullptr;
    esp_lcd_panel_io_handle_t io_ = nullptr;
    SemaphoreHandle_t dma_sem_ = nullptr;
    uint16_t *background_ = nullptr;
    uint16_t *canvas_ = nullptr;
    uint16_t *bands_[2] = {};
    int last_ball_x_ = 0;
    int last_ball_y_ = 0;
    int last_arrow_x_ = 0;
    int last_arrow_y_ = 0;
    bool rendered_ = false;
    unsigned next_band_ = 0;

    void draw_background();
    esp_err_t submit_rows(int y, int rows);
};
