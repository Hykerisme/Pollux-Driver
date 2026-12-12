#pragma once

#include <cstddef>
#include <cstdint>

typedef struct pollux_scene_t pollux_scene_t;

class HybridSceneRenderer
{
public:
    static constexpr int kNativeSize = 466;
    static constexpr int kUpscaleSize = 116;

    struct SceneAssets
    {
        const pollux_scene_t *scene;
        size_t vertex_count;
        size_t texture_pixel_count;
        size_t bitplane_bytes;
    };

    bool begin_frame(const SceneAssets &assets, float pitch_deg, float roll_deg, float yaw_deg,
                     double time_seconds, int canvas_size = kNativeSize, float zoom = 1.0f);
    bool draw_rows(uint16_t *dst, int row0, int row1) const;

private:
    struct Vec3
    {
        float x, y, z;
    };

    struct ProjectedVertex
    {
        float x, y, u, v;
    };

    struct DrawItem
    {
        uint16_t primitive_index;
        uint16_t vertex_offset;
        uint16_t vertex_count;
        int8_t active_bit;
        int8_t second_bit;
        uint16_t solid_color;
        float depth;
        float anchor_x;
        float anchor_y;
        float volume_step_x;
        float volume_step_y;
        float ellipse_axis_u_x;
        float ellipse_axis_u_y;
        float ellipse_axis_v_x;
        float ellipse_axis_v_y;
        float volume_blend;
    };

    struct TintLut
    {
        uint16_t tint;
        uint16_t shade_q8;
        bool valid;
        uint16_t red[32];
        uint16_t green[64];
        uint16_t blue[32];
    };

#if defined(CONFIG_POLLUX_HYBRID_PARALLAX_LUT) && CONFIG_POLLUX_HYBRID_PARALLAX_LUT
    struct ParallaxShiftLut
    {
        int32_t strength_q8;
        int32_t max_offset_q16;
        bool postproc;
        float shift[256];
    };

    static constexpr size_t kParallaxShiftLutCount = 4;
#endif
    static constexpr size_t kTintLutCount = 12;
    static constexpr size_t kMaxPrimitives = 256;
    static constexpr size_t kMaxVertices = 1024;

    bool project(float x, float y, float z, float &sx, float &sy, float &depth) const;
    void draw_item(uint16_t *dst, int row0, int row1, const DrawItem &item) const;
    void draw_polygon(uint16_t *dst, int row0, int row1, uint16_t primitive_index,
                      const DrawItem &item, float offset_x = 0.0f, float offset_y = 0.0f,
                      bool postproc = false) const;
    void draw_volume_pair(uint16_t *dst, int row0, int row1, uint16_t primitive_index,
                          const DrawItem &item) const;
    void draw_postproc_pixel(uint16_t *dst, int row0, int row1, int x, int y,
                             uint16_t color, uint8_t alpha, uint8_t blend) const;
    void draw_border(uint16_t *dst, int row0, int row1, uint16_t primitive_index,
                     const DrawItem &item) const;
    void draw_ellipse(uint16_t *dst, int row0, int row1, uint16_t primitive_index,
                      const DrawItem &item, bool border) const;
    void draw_bitmask(uint16_t *dst, int row0, int row1, uint16_t primitive_index,
                      const DrawItem &item, int bit, float offset_x, float offset_y,
                      uint16_t color565, uint8_t alpha, bool odd_pixels_only) const;
    uint16_t sample_texture(const DrawItem &item, int32_t u_q16, int32_t v_q16) const;
    uint8_t sample_texture_gray(int16_t texture_index, int32_t u_q16, int32_t v_q16) const;
    const TintLut &get_tint_lut(uint16_t tint, uint16_t shade_q8) const;
    uint16_t apply_tint_lut(uint16_t source, const TintLut &lut) const;
#if defined(CONFIG_POLLUX_HYBRID_PARALLAX_LUT) && CONFIG_POLLUX_HYBRID_PARALLAX_LUT
    const ParallaxShiftLut *get_parallax_shift_lut(int32_t strength_q8,
                                                    int32_t max_offset_q16, bool postproc) const;
#endif
    void blend_pixel(uint16_t *dst, int row0, int row1, int x, int y,
                     uint16_t color, uint8_t alpha) const;

    const SceneAssets *assets_ = nullptr;
    Vec3 u_{}, v_{}, w_{};
    float world_scale_ = 1.0f;
    float screen_scale_ = 1.0f;
    float center_ = 233.0f;
    int size_ = kNativeSize;
    float pitch_deg_ = 0.0f;
    float roll_deg_ = 0.0f;
    float yaw_deg_ = 0.0f;
    DrawItem items_[kMaxPrimitives]{};
    ProjectedVertex vertices_[kMaxVertices]{};
    uint16_t order_[kMaxPrimitives]{};
    mutable TintLut tint_luts_[kTintLutCount]{};
    mutable size_t next_tint_lut_ = 0;
#if defined(CONFIG_POLLUX_HYBRID_PARALLAX_LUT) && CONFIG_POLLUX_HYBRID_PARALLAX_LUT
    mutable ParallaxShiftLut parallax_shift_luts_[kParallaxShiftLutCount]{};
    mutable size_t parallax_shift_lut_count_ = 0;
#endif
    size_t item_count_ = 0;
    size_t vertex_count_ = 0;
};
