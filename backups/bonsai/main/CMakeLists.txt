idf_component_register(SRCS "main.cpp"
                            "bonsai_renderer.cpp"
                            "bonsai_imu.cpp"
                       INCLUDE_DIRS "."
                       REQUIRES esp_lcd driver esp_timer freertos esp_lcd_sh8601)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-error=missing-field-initializers)
