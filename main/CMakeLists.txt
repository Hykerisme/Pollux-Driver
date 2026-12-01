idf_component_register(SRCS "main.cpp"
                            "bonsai_renderer.cpp"
                            "bonsai_imu.cpp"
                       INCLUDE_DIRS "."
                       REQUIRES esp_lcd driver esp_timer freertos esp_lcd_sh8601
                       PRIV_REQUIRES esp_driver_i2s esp_driver_i2c esp_driver_usb_serial_jtag)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-error=missing-field-initializers)
