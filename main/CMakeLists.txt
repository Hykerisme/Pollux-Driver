set(POLLUX_SRCS
    "drivers/bonsai_imu.cpp"
    "drivers/aw86927.cpp"
    "drivers/pi4ioe5v6408.cpp"
)
set(POLLUX_EMBED_TXTFILES)

if(CONFIG_POLLUX_APP_MARBLE)
    list(APPEND POLLUX_SRCS
         "applications/marble_app.cpp"
         "applications/marble_physics.cpp"
         "applications/marble_lcd.cpp"
         "drivers/es8311_audio.cpp")
else()
    list(APPEND POLLUX_SRCS "main.cpp" "applications/bonsai_renderer.cpp")
endif()

idf_component_register(SRCS ${POLLUX_SRCS}
                       INCLUDE_DIRS "." "applications" "drivers" "middleware"
                       EMBED_TXTFILES ${POLLUX_EMBED_TXTFILES}
                       REQUIRES esp_lcd driver esp_timer freertos esp_lcd_sh8601
                                esp_driver_i2c esp_driver_i2s esp_driver_usb_serial_jtag esp_rom)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-error=missing-field-initializers)
