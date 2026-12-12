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
elseif(CONFIG_POLLUX_APP_FLUID)
    list(APPEND POLLUX_SRCS "main.cpp" "applications/bonsai_renderer.cpp")
elseif(CONFIG_POLLUX_APP_HYBRID_SCENE)
    set(POLLUX_SCENE_YAML "${CMAKE_CURRENT_SOURCE_DIR}/../scenes/garden.yaml")
    set(POLLUX_SCENE_TEXTURE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../scenes/textures")
    set(POLLUX_SCENE_TEXTURES
        "${POLLUX_SCENE_TEXTURE_DIR}/desk.bmp"
        "${POLLUX_SCENE_TEXTURE_DIR}/cup.bmp"
        "${POLLUX_SCENE_TEXTURE_DIR}/cao.bmp"
        "${POLLUX_SCENE_TEXTURE_DIR}/book.bmp"
        "${POLLUX_SCENE_TEXTURE_DIR}/glass.bmp"
        "${POLLUX_SCENE_TEXTURE_DIR}/0_png.bmp"
        "${POLLUX_SCENE_TEXTURE_DIR}/tex_height.bmp"
        "${POLLUX_SCENE_TEXTURE_DIR}/reftes.bmp"
        "${POLLUX_SCENE_TEXTURE_DIR}/reftes_alpha.bmp"
        "${POLLUX_SCENE_TEXTURE_DIR}/refl_para_height.bmp")
    set(POLLUX_SCENE_GENERATOR "${CMAKE_CURRENT_SOURCE_DIR}/../tools/yaml_to_c.py")
    set(POLLUX_SCENE_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
    set(POLLUX_SCENE_HEADER "${POLLUX_SCENE_DIR}/pollux_scene_garden.h")

    add_custom_command(
        OUTPUT "${POLLUX_SCENE_HEADER}"
        COMMAND ${CMAKE_COMMAND} -E make_directory "${POLLUX_SCENE_DIR}"
        COMMAND "${PYTHON}" "${POLLUX_SCENE_GENERATOR}" "${POLLUX_SCENE_YAML}"
                -o "${POLLUX_SCENE_HEADER}" --prefix pollux_garden
        DEPENDS "${POLLUX_SCENE_YAML}" "${POLLUX_SCENE_GENERATOR}" ${POLLUX_SCENE_TEXTURES}
        COMMENT "Compiling hybrid YAML scene to static C header"
        VERBATIM
    )
    add_custom_target(pollux_scene_data DEPENDS "${POLLUX_SCENE_HEADER}")
    list(APPEND POLLUX_SRCS
         "applications/hybrid_scene_app.cpp"
         "applications/hybrid_scene_renderer.cpp"
         "applications/hybrid_quaternion_camera.cpp")
else()
    list(APPEND POLLUX_SRCS "main.cpp" "applications/bonsai_renderer.cpp")
endif()

idf_component_register(SRCS ${POLLUX_SRCS}
                       INCLUDE_DIRS "." "applications" "drivers" "middleware"
                       EMBED_TXTFILES ${POLLUX_EMBED_TXTFILES}
                       REQUIRES esp_lcd driver esp_timer freertos esp_lcd_sh8601
                                esp_driver_i2c esp_driver_i2s esp_driver_usb_serial_jtag esp_rom)

if(CONFIG_POLLUX_APP_HYBRID_SCENE)
    add_dependencies(${COMPONENT_LIB} pollux_scene_data)
    target_include_directories(${COMPONENT_LIB} PRIVATE "${POLLUX_SCENE_DIR}")
endif()

target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-error=missing-field-initializers)
