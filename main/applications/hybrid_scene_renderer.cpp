#include "hybrid_scene_renderer.hpp"

#define POLLUX_SCENE_TYPES_ONLY
#include "pollux_scene_garden.h"
#undef POLLUX_SCENE_TYPES_ONLY

static_assert(POLLUX_HYBRID_SCENE_ABI_VERSION == 2u);

#include <algorithm>
#include <cmath>
#include <limits>

#if defined(ESP_PLATFORM)
#include "sdkconfig.h"
#endif

namespace
{
constexpr float kPi = 3.14159265358979323846f;
constexpr uint8_t kVisible = POLLUX_FLAG_VISIBLE;
constexpr uint8_t kBackfaceCull = POLLUX_FLAG_BACKFACE_CULL;
constexpr uint8_t kDrawBorder = POLLUX_FLAG_DRAW_BORDER;
constexpr uint8_t kDitherInterp = POLLUX_FLAG_DITHER_INTERP;
constexpr float kMaxProjectedCoordinate = 1048576.0f;

int bounded_floor(float value)
{
    if (value <= static_cast<float>(std::numeric_limits<int>::min()))
        return std::numeric_limits<int>::min();
    if (value >= static_cast<float>(std::numeric_limits<int>::max()))
        return std::numeric_limits<int>::max();
    return static_cast<int>(std::floor(value));
}

int bounded_ceil(float value)
{
    if (value <= static_cast<float>(std::numeric_limits<int>::min()))
        return std::numeric_limits<int>::min();
    if (value >= static_cast<float>(std::numeric_limits<int>::max()))
        return std::numeric_limits<int>::max();
    return static_cast<int>(std::ceil(value));
}

int bounded_round(float value)
{
    if (value <= static_cast<float>(std::numeric_limits<int>::min()))
        return std::numeric_limits<int>::min();
    if (value >= static_cast<float>(std::numeric_limits<int>::max()))
        return std::numeric_limits<int>::max();
    return static_cast<int>(std::lround(value));
}

float dot3(float ax, float ay, float az, float bx, float by, float bz)
{
    return ax * bx + ay * by + az * bz;
}

uint16_t pack_rgb565(int r, int g, int b)
{
    return static_cast<uint16_t>(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

void unpack_rgb565(uint16_t color, int &r, int &g, int &b)
{
    const int r5 = (color >> 11) & 0x1F;
    const int g6 = (color >> 5) & 0x3F;
    const int b5 = color & 0x1F;
    r = (r5 << 3) | (r5 >> 2);
    g = (g6 << 2) | (g6 >> 4);
    b = (b5 << 3) | (b5 >> 2);
}

uint16_t shade_tint(uint16_t source, uint16_t tint, uint16_t shade_q8)
{
    int sr, sg, sb, tr, tg, tb;
    unpack_rgb565(source, sr, sg, sb);
    unpack_rgb565(tint, tr, tg, tb);
    const int shade = shade_q8;
    return pack_rgb565((sr * tr * shade + 32640) / 65280,
                       (sg * tg * shade + 32640) / 65280,
                       (sb * tb * shade + 32640) / 65280);
}

uint16_t shade_solid(uint16_t source, uint16_t shade_q8)
{
    int r, g, b;
    unpack_rgb565(source, r, g, b);
    return pack_rgb565((r * shade_q8 + 128) >> 8,
                       (g * shade_q8 + 128) >> 8,
                       (b * shade_q8 + 128) >> 8);
}

void fill_rgb565(uint16_t *dst, int count, uint16_t color)
{
    if (count <= 0)
        return;
#if defined(CONFIG_IDF_TARGET_ESP32S3) && defined(__XTENSA__)
    while (count > 0 && (reinterpret_cast<uintptr_t>(dst) & 15U) != 0)
    {
        *dst++ = color;
        --count;
    }
    const uint16_t broadcast_color = color;
    // q0 is compiler-unused under the IDF S3 TIE ABI and stays within this asm block.
    while (count >= 8)
    while (count >= 8)
    {
        const uint16_t *color_ptr = &broadcast_color;
        asm volatile("ee.vldbc.16 q0, %[color]\n\t"
                     "ee.vst.128.ip q0, %[out], 0"
                     : [color] "+&r"(color_ptr)
                     : [out] "r"(dst)
                     : "memory");
        dst += 8;
        count -= 8;
    }
#endif
    while (count-- > 0)
        *dst++ = color;
}
}

#if defined(CONFIG_POLLUX_HYBRID_PERF_TEST) && CONFIG_POLLUX_HYBRID_PERF_TEST
extern "C" bool hybrid_renderer_fill_self_test()
{
    constexpr uint16_t kCanary = 0xA55A;
    constexpr uint16_t kColors[] = {0x0000, 0xFFFF, 0x1234};
    constexpr int kCounts[] = {0, 1, 7, 8, 31, 32, 33, 63, 64, 65};
    alignas(16) uint16_t pixels[96];
    for (size_t offset = 0; offset < 8; ++offset)
    {
        for (uint16_t color : kColors)
        {
            for (int count : kCounts)
            {
                std::fill_n(pixels, 96, kCanary);
                fill_rgb565(pixels + offset, count, color);
                for (size_t i = 0; i < 96; ++i)
                {
                    const uint16_t expected = i >= offset && i < offset + count ? color : kCanary;
                    if (pixels[i] != expected)
                        return false;
                }
            }
        }
    }
    return true;
}
#endif

bool HybridSceneRenderer::begin_frame(const SceneAssets &assets, float pitch_deg, float roll_deg,
                                      float yaw_deg, double time_seconds, int canvas_size, float zoom)
{
    assets_ = &assets;
    item_count_ = 0;
    vertex_count_ = 0;
#if defined(CONFIG_POLLUX_HYBRID_PARALLAX_LUT) && CONFIG_POLLUX_HYBRID_PARALLAX_LUT
    parallax_shift_lut_count_ = 0;
#endif
    pitch_deg_ = pitch_deg;
    roll_deg_ = roll_deg;
    yaw_deg_ = yaw_deg;

    if (canvas_size != kNativeSize && canvas_size != kUpscaleSize)
        return false;
    if (!std::isfinite(zoom) || zoom <= 0.0f)
        return false;
    if (assets.scene == nullptr || assets.scene->primitive_count > kMaxPrimitives ||
        assets.scene->vertices == nullptr || assets.scene->primitives == nullptr ||
        (assets.scene->texture_count != 0 &&
         (assets.scene->textures == nullptr || assets.scene->tex_pixels == nullptr)))
        return false;

    const float pitch = pitch_deg * (kPi / 180.0f);
    const float roll = roll_deg * (kPi / 180.0f);
    const float yaw = yaw_deg * (kPi / 180.0f);
    const Vec3 u0{std::cos(yaw), std::sin(yaw), 0.0f};
    const Vec3 v0{0.0f, 0.0f, 1.0f};
    const Vec3 w0{std::sin(yaw), -std::cos(yaw), 0.0f};
    const Vec3 v1{v0.x * std::cos(pitch) - w0.x * std::sin(pitch),
                  v0.y * std::cos(pitch) - w0.y * std::sin(pitch),
                  v0.z * std::cos(pitch) - w0.z * std::sin(pitch)};
    w_ = {w0.x * std::cos(pitch) + v0.x * std::sin(pitch),
          w0.y * std::cos(pitch) + v0.y * std::sin(pitch),
          w0.z * std::cos(pitch) + v0.z * std::sin(pitch)};
    u_ = {u0.x * std::cos(roll) - v1.x * std::sin(roll),
          u0.y * std::cos(roll) - v1.y * std::sin(roll),
          u0.z * std::cos(roll) - v1.z * std::sin(roll)};
    v_ = {u0.x * std::sin(roll) + v1.x * std::cos(roll),
          u0.y * std::sin(roll) + v1.y * std::cos(roll),
          u0.z * std::sin(roll) + v1.z * std::cos(roll)};
    world_scale_ = assets.scene->world_scale_q8 / 256.0f;
    screen_scale_ = world_scale_ * static_cast<float>(canvas_size) / kNativeSize * zoom;
    if (!std::isfinite(world_scale_) || !std::isfinite(screen_scale_) ||
        std::abs(world_scale_) > kMaxProjectedCoordinate ||
        std::abs(screen_scale_) > kMaxProjectedCoordinate)
        return false;
    size_ = canvas_size;
    center_ = static_cast<float>(canvas_size) * 0.5f;

    for (uint16_t i = 0; i < assets.scene->primitive_count; ++i)
    {
        const pollux_prim_t &primitive = assets.scene->primitives[i];
        if ((primitive.flags & kVisible) == 0)
            continue;
        DrawItem item{};
        item.primitive_index = i;
        item.active_bit = -1;
        item.second_bit = -1;
        const float z_bias = primitive.z_bias_q8 / 256.0f;
        float depth = 0.0f;

        if (primitive.type == POLLUX_PRIM_CONVEX_POLY ||
            primitive.type == POLLUX_PRIM_POSTPROC_LAYER)
        {
            const bool postproc = primitive.type == POLLUX_PRIM_POSTPROC_LAYER;
            const pollux_poly_data_t &poly = postproc ? primitive.u.postproc.poly : primitive.u.poly;
            if (poly.vert_count < 3 || poly.vert_count > kMaxVertices - vertex_count_ ||
                static_cast<size_t>(poly.vert_offset) + poly.vert_count > assets.vertex_count)
                return false;
            if (poly.tex_idx >= 0)
            {
                if (poly.tex_idx >= assets.scene->texture_count)
                    return false;
                const pollux_tex_desc_t &texture = assets.scene->textures[poly.tex_idx];
                if (texture.w == 0 || texture.h == 0 || texture.pixel_offset == UINT32_MAX)
                    return false;
                const size_t texture_end = static_cast<size_t>(texture.pixel_offset) +
                                           static_cast<size_t>(texture.w) * texture.h;
                if (texture_end > assets.texture_pixel_count ||
                    texture_end > assets.scene->texture_pixel_count)
                    return false;
            }
            if (poly.height_tex_idx >= 0)
            {
                if (poly.height_tex_idx >= assets.scene->texture_count)
                    return false;
                const pollux_tex_desc_t &height = assets.scene->textures[poly.height_tex_idx];
                if (height.w == 0 || height.h == 0 || height.gray_offset == UINT32_MAX ||
                    static_cast<size_t>(height.gray_offset) +
                            static_cast<size_t>(height.w) * height.h > assets.scene->texture_gray_count)
                    return false;
            }
            if (poly.alpha_tex_idx >= 0)
            {
                if (poly.alpha_tex_idx >= assets.scene->texture_count)
                    return false;
                const pollux_tex_desc_t &alpha = assets.scene->textures[poly.alpha_tex_idx];
                if (alpha.w == 0 || alpha.h == 0 || alpha.gray_offset == UINT32_MAX ||
                    static_cast<size_t>(alpha.gray_offset) +
                            static_cast<size_t>(alpha.w) * alpha.h > assets.scene->texture_gray_count)
                    return false;
            }

            item.solid_color = shade_solid(primitive.color565, poly.shade_q8);

            const float nx = poly.nx_q14 / 16384.0f;
            const float ny = poly.ny_q14 / 16384.0f;
            const float nz = poly.nz_q14 / 16384.0f;
            if (!postproc && (primitive.flags & kBackfaceCull) != 0 &&
                dot3(nx, ny, nz, w_.x, w_.y, w_.z) <= 0.001f)
                continue;

            item.vertex_offset = static_cast<uint16_t>(vertex_count_);
            item.vertex_count = poly.vert_count;
            for (uint16_t j = 0; j < poly.vert_count; ++j)
            {
                const pollux_poly_vert_t &vertex = assets.scene->vertices[poly.vert_offset + j];
                ProjectedVertex &projected = vertices_[vertex_count_++];
                const float x = vertex.x_q8 / 256.0f;
                const float y = vertex.y_q8 / 256.0f;
                const float z = vertex.z_q8 / 256.0f;
                float vertex_depth = 0.0f;
                float projected_x = 0.0f, projected_y = 0.0f;
                if (!project(x, y, z, projected_x, projected_y, vertex_depth))
                    return false;
                if (postproc)
                {
                    const float screen_x = center_ + x * screen_scale_;
                    const float screen_y = center_ - z * screen_scale_;
                    const float deform = primitive.u.postproc.deform_strength_q8 / 256.0f;
                    projected.x = screen_x + (projected_x - screen_x) * deform;
                    projected.y = screen_y + (projected_y - screen_y) * deform;
                }
                else
                {
                    projected.x = projected_x;
                    projected.y = projected_y;
                }
                projected.u = vertex.u_q16 / 65536.0f;
                projected.v = vertex.v_q16 / 65536.0f;
                depth += vertex_depth;
            }
            depth /= poly.vert_count;
            if (!postproc && (primitive.flags & POLLUX_FLAG_PIXEL_CULL) != 0)
            {
                float twice_area = 0.0f;
                for (uint16_t j = 0; j < poly.vert_count; ++j)
                {
                    const ProjectedVertex &a = vertices_[item.vertex_offset + j];
                    const ProjectedVertex &b = vertices_[item.vertex_offset + (j + 1) % poly.vert_count];
                    twice_area += a.x * b.y - b.x * a.y;
                }
                const float min_area = static_cast<float>(canvas_size) * canvas_size /
                                       (kNativeSize * kNativeSize);
                if (std::abs(twice_area) * 0.5f < min_area)
                {
                    vertex_count_ -= poly.vert_count;
                    continue;
                }
            }
        }
        else if (primitive.type == POLLUX_PRIM_BITMASK_1BIT)
        {
            const pollux_bitmask_data_t &mask = primitive.u.bitmask;
            const size_t mask_bytes = static_cast<size_t>(mask.w) * mask.h;
            if (mask.w == 0 || mask.h == 0 ||
                static_cast<size_t>(mask.bp_offset) + mask_bytes > assets.bitplane_bytes)
                return false;
            if (!project(mask.x_q8 / 256.0f, mask.y_q8 / 256.0f, mask.z_q8 / 256.0f,
                         item.anchor_x, item.anchor_y, depth))
                return false;

            if (mask.mode == POLLUX_BITMASK_ANIM)
            {
                const int frame = static_cast<int>(std::floor(time_seconds * mask.fps_q8 / 256.0));
                item.active_bit = static_cast<int8_t>((frame % 8 + 8) % 8);
            }
            else if (mask.mode == POLLUX_BITMASK_MULTIVIEW)
            {
                const float span = std::max(1.0f / 256.0f,
                                            (mask.angle_max_q8 - mask.angle_min_q8) / 256.0f);
                const float view_angle = mask.view_axis == 0 ? pitch_deg_ :
                                         mask.view_axis == 1 ? roll_deg_ : yaw_deg_;
                const float fraction = std::clamp((view_angle - mask.angle_min_q8 / 256.0f) / span, 0.0f, 1.0f);
                const float frame = fraction * 7.0f;
                const int first = std::clamp(static_cast<int>(std::floor(frame)), 0, 7);
                item.active_bit = static_cast<int8_t>(first);
                const float remainder = frame - first;
                if ((primitive.flags & kDitherInterp) != 0 && first < 7 && remainder > 0.25f && remainder < 0.75f)
                    item.second_bit = static_cast<int8_t>(first + 1);
            }
            else if (mask.mode == POLLUX_BITMASK_VOLUME)
            {
                item.active_bit = 7;
                const float step_x = mask.step_x_q8 / 256.0f;
                const float step_y = mask.step_y_q8 / 256.0f;
                const float step_z = mask.step_z_q8 / 256.0f;
                item.volume_step_x = dot3(step_x, step_y, step_z, u_.x, u_.y, u_.z) * screen_scale_;
                item.volume_step_y = -dot3(step_x, step_y, step_z, v_.x, v_.y, v_.z) * screen_scale_;
                depth += dot3(step_x, step_y, step_z, w_.x, w_.y, w_.z) * world_scale_ * 3.5f;
            }
            else
                return false;
        }
        else if (primitive.type == POLLUX_PRIM_VOLUME_PAIR)
        {
            const pollux_volume_pair_data_t &volume = primitive.u.volume_pair;
            if (volume.w == 0 || volume.h == 0 || !std::isfinite(volume.scale_q8))
                return false;
            const size_t bytes = static_cast<size_t>(volume.w) * volume.h;
            for (const pollux_volume_slice_t &slice : volume.slices)
            {
                if (static_cast<size_t>(slice.bp_offset) + bytes > assets.bitplane_bytes)
                    return false;
            }
            if (!project(volume.x_q8 / 256.0f, volume.y_q8 / 256.0f, volume.z_q8 / 256.0f,
                         item.anchor_x, item.anchor_y, depth))
                return false;
            const float blend_span = std::max(1.0f / 256.0f,
                                              (volume.blend_pitch_max_q8 - volume.blend_pitch_min_q8) / 256.0f);
            item.volume_blend = std::clamp((pitch_deg_ - volume.blend_pitch_min_q8 / 256.0f) / blend_span,
                                           0.0f, 1.0f);
        }
        else if (primitive.type == POLLUX_PRIM_ELLIPSE)
        {
            const pollux_ellipse_data_t &ellipse = primitive.u.ellipse;
            if (!project(ellipse.x_q8 / 256.0f, ellipse.y_q8 / 256.0f, ellipse.z_q8 / 256.0f,
                         item.anchor_x, item.anchor_y, depth))
                return false;
            if (ellipse.has_axes)
            {
                const int32_t *axis_u = ellipse.axes_q8[0];
                const int32_t *axis_v = ellipse.axes_q8[1];
                item.ellipse_axis_u_x = dot3(axis_u[0] / 256.0f, axis_u[1] / 256.0f,
                                             axis_u[2] / 256.0f, u_.x, u_.y, u_.z) * screen_scale_;
                item.ellipse_axis_u_y = -dot3(axis_u[0] / 256.0f, axis_u[1] / 256.0f,
                                              axis_u[2] / 256.0f, v_.x, v_.y, v_.z) * screen_scale_;
                item.ellipse_axis_v_x = dot3(axis_v[0] / 256.0f, axis_v[1] / 256.0f,
                                             axis_v[2] / 256.0f, u_.x, u_.y, u_.z) * screen_scale_;
                item.ellipse_axis_v_y = -dot3(axis_v[0] / 256.0f, axis_v[1] / 256.0f,
                                              axis_v[2] / 256.0f, v_.x, v_.y, v_.z) * screen_scale_;
            }
        }
        else
            return false;

        item.depth = depth + z_bias;
        size_t insert = item_count_;
        const int16_t render_order = primitive.render_order;
        const bool explicit_order = render_order >= 0;
        while (insert > 0)
        {
            const DrawItem &previous = items_[order_[insert - 1]];
            const pollux_prim_t &previous_primitive = assets.scene->primitives[previous.primitive_index];
            const int16_t previous_render_order = previous_primitive.render_order;
            const bool previous_explicit_order = previous_render_order >= 0;
            const bool before = previous_explicit_order < explicit_order ||
                                (previous_explicit_order == explicit_order &&
                                 (previous_render_order < render_order ||
                                  (previous_render_order == render_order && previous.depth <= item.depth)));
            if (before)
                break;
            order_[insert] = order_[insert - 1];
            --insert;
        }
        items_[item_count_] = item;
        order_[insert] = static_cast<uint16_t>(item_count_);
        ++item_count_;
    }
    return true;
}

bool HybridSceneRenderer::project(float x, float y, float z, float &sx, float &sy, float &depth) const
{
    sx = center_ + dot3(x, y, z, u_.x, u_.y, u_.z) * screen_scale_;
    sy = center_ - dot3(x, y, z, v_.x, v_.y, v_.z) * screen_scale_;
    depth = dot3(x, y, z, w_.x, w_.y, w_.z) * world_scale_;
    return std::isfinite(sx) && std::isfinite(sy) && std::isfinite(depth) &&
           std::abs(sx) <= kMaxProjectedCoordinate && std::abs(sy) <= kMaxProjectedCoordinate;
}

bool HybridSceneRenderer::draw_rows(uint16_t *dst, int row0, int row1) const
{
    if (assets_ == nullptr || dst == nullptr || row0 < 0 || row1 < row0 || row1 > size_)
        return false;
    for (int y = row0; y < row1; ++y)
    {
        uint16_t *row = dst + static_cast<size_t>(y - row0) * size_;
        fill_rgb565(row, size_, assets_->scene->bg565);
    }
    for (size_t i = 0; i < item_count_; ++i)
        draw_item(dst, row0, row1, items_[order_[i]]);
    return true;
}

void HybridSceneRenderer::draw_item(uint16_t *dst, int row0, int row1, const DrawItem &item) const
{
    const pollux_prim_t &primitive = assets_->scene->primitives[item.primitive_index];
    if (primitive.type == POLLUX_PRIM_CONVEX_POLY)
    {
        draw_polygon(dst, row0, row1, item.primitive_index, item);
        if ((primitive.flags & kDrawBorder) != 0)
            draw_border(dst, row0, row1, item.primitive_index, item);
    }
    else if (primitive.type == POLLUX_PRIM_POSTPROC_LAYER)
    {
        const pollux_postproc_data_t &post = primitive.u.postproc;
        for (uint16_t layer = 0; layer < post.layers; ++layer)
        {
            const float z_offset = (static_cast<int>(layer) - (post.layers - 1) * 0.5f) *
                                   post.spacing_q8 / 256.0f * screen_scale_;
            draw_polygon(dst, row0, row1, item.primitive_index, item,
                         z_offset * u_.z, -z_offset * v_.z, true);
        }
    }
    else if (primitive.type == POLLUX_PRIM_ELLIPSE)
    {
        draw_ellipse(dst, row0, row1, item.primitive_index, item, false);
        if ((primitive.flags & kDrawBorder) != 0)
            draw_ellipse(dst, row0, row1, item.primitive_index, item, true);
    }
    else if (primitive.type == POLLUX_PRIM_VOLUME_PAIR)
    {
        for (int layer = 0; layer < 8; ++layer)
        {
            DrawItem layer_item = item;
            layer_item.active_bit = static_cast<int8_t>(layer);
            draw_volume_pair(dst, row0, row1, item.primitive_index, layer_item);
        }
    }
    else
    {
        const pollux_bitmask_data_t &mask = primitive.u.bitmask;
        if (mask.mode == POLLUX_BITMASK_VOLUME)
        {
            for (int slice = 0; slice < 8; ++slice)
            {
                draw_bitmask(dst, row0, row1, item.primitive_index, item, slice,
                             item.volume_step_x * (slice - 3.5f), item.volume_step_y * (slice - 3.5f),
                             mask.slice_colors[slice], mask.slice_alpha[slice], false);
            }
        }
        else
        {
            draw_bitmask(dst, row0, row1, item.primitive_index, item, item.active_bit, 0.0f, 0.0f,
                         primitive.color565, primitive.alpha, false);
            if (item.second_bit >= 0)
                draw_bitmask(dst, row0, row1, item.primitive_index, item, item.second_bit, 0.0f, 0.0f,
                             primitive.color565, primitive.alpha, true);
        }
    }
}

void HybridSceneRenderer::draw_polygon(uint16_t *dst, int row0, int row1, uint16_t primitive_index,
                                      const DrawItem &item, float offset_x, float offset_y,
                                      bool postproc) const
{
    const pollux_prim_t &primitive = assets_->scene->primitives[primitive_index];
    const ProjectedVertex *verts = vertices_ + item.vertex_offset;
    const pollux_poly_data_t &poly = postproc ? primitive.u.postproc.poly : primitive.u.poly;
    const pollux_tex_desc_t *texture = poly.tex_idx >= 0
                                            ? &assets_->scene->textures[poly.tex_idx]
                                            : nullptr;
    const pollux_tex_desc_t *height_texture = poly.height_tex_idx >= 0
                                                 ? &assets_->scene->textures[poly.height_tex_idx]
                                                 : nullptr;
    const pollux_tex_desc_t *alpha_texture = poly.alpha_tex_idx >= 0
                                                ? &assets_->scene->textures[poly.alpha_tex_idx]
                                                : nullptr;
#if defined(CONFIG_POLLUX_HYBRID_TINT_LUT) && CONFIG_POLLUX_HYBRID_TINT_LUT
    const TintLut *tint_lut = nullptr;
    if (texture != nullptr)
        tint_lut = &get_tint_lut(primitive.color565, poly.shade_q8);
#endif
    const bool parallax = texture != nullptr && height_texture != nullptr &&
                          poly.parallax_strength_q8 != 0 && poly.parallax_max_offset_q16 > 0;
    const float parallax_strength = poly.parallax_strength_q8 / 256.0f;
    const float parallax_max_offset = poly.parallax_max_offset_q16 / 65536.0f;
    const float parallax_view_denominator = std::max(0.25f, std::abs(w_.y) + 0.25f);
    const auto sample_color = [&](int32_t u_q16, int32_t v_q16) {
        const uint32_t u_fraction = static_cast<uint32_t>(u_q16) & 0xFFFFU;
        const uint32_t v_fraction = static_cast<uint32_t>(v_q16) & 0xFFFFU;
        const size_t x = (u_fraction * texture->w) >> 16;
        const size_t y = (v_fraction * texture->h) >> 16;
        const size_t source_index = static_cast<size_t>(texture->pixel_offset) + y * texture->w + x;
#if defined(CONFIG_POLLUX_HYBRID_TINT_LUT) && CONFIG_POLLUX_HYBRID_TINT_LUT
        return apply_tint_lut(assets_->scene->tex_pixels[source_index], *tint_lut);
#else
        return shade_tint(assets_->scene->tex_pixels[source_index], primitive.color565, poly.shade_q8);
#endif
    };
    const auto sample_gray = [&](const pollux_tex_desc_t &gray_texture, int32_t u_q16, int32_t v_q16) {
        const uint32_t u_fraction = static_cast<uint32_t>(u_q16) & 0xFFFFU;
        const uint32_t v_fraction = static_cast<uint32_t>(v_q16) & 0xFFFFU;
        const size_t x = (u_fraction * gray_texture.w) >> 16;
        const size_t y = (v_fraction * gray_texture.h) >> 16;
        return assets_->scene->tex_gray[gray_texture.gray_offset + y * gray_texture.w + x];
    };
    float min_y = verts[0].y + offset_y, max_y = min_y;
    for (uint16_t i = 1; i < item.vertex_count; ++i)
    {
        min_y = std::min(min_y, verts[i].y + offset_y);
        max_y = std::max(max_y, verts[i].y + offset_y);
    }
    const int y0 = std::max(row0, bounded_ceil(min_y - 0.5f));
    const int y1 = std::min(row1 - 1, bounded_floor(max_y - 0.5f));
    if (y0 > y1)
        return;
#if defined(CONFIG_POLLUX_HYBRID_PARALLAX_LUT) && CONFIG_POLLUX_HYBRID_PARALLAX_LUT
    const ParallaxShiftLut *parallax_lut =
        parallax ? get_parallax_shift_lut(poly.parallax_strength_q8,
                                          poly.parallax_max_offset_q16, postproc)
                 : nullptr;
#endif
    const auto parallax_shift = [&](uint8_t height_sample) {
#if defined(CONFIG_POLLUX_HYBRID_PARALLAX_LUT) && CONFIG_POLLUX_HYBRID_PARALLAX_LUT
        if (parallax_lut != nullptr)
            return parallax_lut->shift[height_sample];
#endif
        const float height = height_sample / 255.0f - 0.5f;
        if (postproc)
            return std::clamp(parallax_strength * height,
                              -parallax_max_offset, parallax_max_offset);
        return std::clamp(parallax_strength * height / parallax_view_denominator,
                          -parallax_max_offset, parallax_max_offset);
    };

    for (int y = y0; y <= y1; ++y)
    {
        const float sample_y = y + 0.5f;
        float left_x = INFINITY, right_x = -INFINITY;
        float left_u = 0.0f, right_u = 0.0f, left_v = 0.0f, right_v = 0.0f;
        for (uint16_t i = 0; i < item.vertex_count; ++i)
        {
            const ProjectedVertex &a = verts[i];
            const ProjectedVertex &b = verts[(i + 1) % item.vertex_count];
            const float ay = a.y + offset_y;
            const float by = b.y + offset_y;
            if ((ay <= sample_y && by > sample_y) || (by <= sample_y && ay > sample_y))
            {
                const float t = (sample_y - ay) / (by - ay);
                const float x = a.x + offset_x + (b.x - a.x) * t;
                const float u = a.u + (b.u - a.u) * t;
                const float v = a.v + (b.v - a.v) * t;
                if (x < left_x)
                {
                    left_x = x;
                    left_u = u;
                    left_v = v;
                }
                if (x > right_x)
                {
                    right_x = x;
                    right_u = u;
                    right_v = v;
                }
            }
        }
        if (!(right_x > left_x))
            continue;
        const int x0 = std::max(0, bounded_ceil(left_x - 0.5f));
        const int x1 = std::min(size_ - 1, bounded_floor(right_x - 0.5f));
        if (x0 > x1)
            continue;
        const float inv_width = 1.0f / (right_x - left_x);
        const bool textured = poly.tex_idx >= 0;
        if (!postproc && !textured && poly.alpha_tex_idx < 0 && primitive.alpha == 255)
        {
            fill_rgb565(dst + static_cast<size_t>(y - row0) * size_ + x0, x1 - x0 + 1, item.solid_color);
            continue;
        }
        int32_t u_q16 = 0, v_q16 = 0, du_q16 = 0, dv_q16 = 0;
        if (textured || poly.alpha_tex_idx >= 0)
        {
            const float start_t = (x0 + 0.5f - left_x) * inv_width;
            u_q16 = static_cast<int32_t>(std::lround((left_u + (right_u - left_u) * start_t) * 65536.0f));
            v_q16 = static_cast<int32_t>(std::lround((left_v + (right_v - left_v) * start_t) * 65536.0f));
            du_q16 = static_cast<int32_t>(std::lround((right_u - left_u) * inv_width * 65536.0f));
            dv_q16 = static_cast<int32_t>(std::lround((right_v - left_v) * inv_width * 65536.0f));
        }
        for (int x = x0; x <= x1; ++x)
        {
            uint16_t color = item.solid_color;
            int32_t sample_u = u_q16;
            int32_t sample_v = v_q16;
            if (parallax)
            {
                const float shift = parallax_shift(sample_gray(*height_texture, u_q16, v_q16));
                if (postproc)
                {
                    sample_u = static_cast<int32_t>(std::lround((u_q16 / 65536.0f + shift) * 65536.0f));
                    sample_v = static_cast<int32_t>(std::lround((v_q16 / 65536.0f + shift) * 65536.0f));
                }
                else
                {
                    const float shifted_u = u_q16 / 65536.0f + shift * (w_.x - w_.z);
                    const float shifted_v = v_q16 / 65536.0f + shift * (w_.z + w_.x);
                    sample_u = static_cast<int32_t>(std::lround(shifted_u * 65536.0f));
                    sample_v = static_cast<int32_t>(std::lround(shifted_v * 65536.0f));
                }
            }
            if (textured)
                color = sample_color(sample_u, sample_v);
            uint8_t alpha = primitive.alpha;
            if (alpha_texture != nullptr)
                alpha = static_cast<uint8_t>(static_cast<unsigned>(alpha) *
                                             sample_gray(*alpha_texture, sample_u, sample_v) / 255U);
            if (postproc)
                draw_postproc_pixel(dst, row0, row1, x, y, color, alpha, primitive.u.postproc.blend);
            else
                blend_pixel(dst, row0, row1, x, y, color, alpha);
            if (textured || poly.alpha_tex_idx >= 0)
            {
                u_q16 += du_q16;
                v_q16 += dv_q16;
            }
        }
    }
}

void HybridSceneRenderer::draw_volume_pair(uint16_t *dst, int row0, int row1,
                                            uint16_t primitive_index, const DrawItem &item) const
{
    const pollux_prim_t &primitive = assets_->scene->primitives[primitive_index];
    const pollux_volume_pair_data_t &volume = primitive.u.volume_pair;
    struct SideProjection
    {
        float cx, cy, ux, uy, vx, vy, determinant, width, height;
        float weight;
        const pollux_volume_slice_t *slice;
        bool valid;
    } sides[2]{};

    const float scale = volume.scale_q8 / 256.0f * screen_scale_;
    const float deform = std::clamp(volume.deform_strength_q8 / 256.0f, 0.0f, 1.0f);
    int union_y0 = row1, union_y1 = row0 - 1;
    int union_x0 = size_, union_x1 = -1;
    for (int side = 0; side < 2; ++side)
    {
        SideProjection &projection = sides[side];
        projection.slice = &volume.slices[side];
        projection.weight = side == 0 ? 1.0f - item.volume_blend : item.volume_blend;
        const pollux_volume_slice_t &slice = *projection.slice;
        const float ux = slice.axis_u_q14[0] / 16384.0f;
        const float uy = slice.axis_u_q14[1] / 16384.0f;
        const float uz = slice.axis_u_q14[2] / 16384.0f;
        const float vx = slice.axis_v_q14[0] / 16384.0f;
        const float vy = slice.axis_v_q14[1] / 16384.0f;
        const float vz = slice.axis_v_q14[2] / 16384.0f;
        projection.ux = (1.0f - deform) + deform * dot3(ux, uy, uz, u_.x, u_.y, u_.z);
        projection.uy = -deform * dot3(ux, uy, uz, v_.x, v_.y, v_.z);
        projection.vx = deform * dot3(vx, vy, vz, u_.x, u_.y, u_.z);
        projection.vy = (1.0f - deform) - deform * dot3(vx, vy, vz, v_.x, v_.y, v_.z);
        projection.determinant = projection.ux * projection.vy - projection.uy * projection.vx;
        projection.width = volume.w * scale;
        projection.height = volume.h * scale;
        const float layer_offset = slice.step_q8 / 256.0f * (item.active_bit - 3.5f);
        const float ox = slice.origin_q8[0] / 256.0f + slice.normal_q14[0] / 16384.0f * layer_offset;
        const float oy = slice.origin_q8[1] / 256.0f + slice.normal_q14[1] / 16384.0f * layer_offset;
        const float oz = slice.origin_q8[2] / 256.0f + slice.normal_q14[2] / 16384.0f * layer_offset;
        float ignored_depth = 0.0f;
        if (projection.weight <= 0.0f || std::abs(projection.determinant) < 0.015f ||
            projection.width <= 0.0f || projection.height <= 0.0f ||
            !project(ox, oy, oz, projection.cx, projection.cy, ignored_depth))
            continue;
        const float extent_x = std::abs(projection.ux * projection.width) * 0.5f +
                               std::abs(projection.vx * projection.height) * 0.5f + 1.0f;
        const float extent_y = std::abs(projection.uy * projection.width) * 0.5f +
                               std::abs(projection.vy * projection.height) * 0.5f + 1.0f;
        const int x0 = std::max(0, bounded_floor(projection.cx - extent_x));
        const int x1 = std::min(size_ - 1, bounded_ceil(projection.cx + extent_x));
        const int y0 = std::max(row0, bounded_floor(projection.cy - extent_y));
        const int y1 = std::min(row1 - 1, bounded_ceil(projection.cy + extent_y));
        if (x0 > x1 || y0 > y1)
            continue;
        union_x0 = std::min(union_x0, x0);
        union_x1 = std::max(union_x1, x1);
        union_y0 = std::min(union_y0, y0);
        union_y1 = std::max(union_y1, y1);
        projection.valid = true;
    }

    if (union_x0 > union_x1 || union_y0 > union_y1)
        return;
    const uint8_t layer_bit = static_cast<uint8_t>(1U << item.active_bit);
    for (int y = union_y0; y <= union_y1; ++y)
    {
        for (int x = union_x0; x <= union_x1; ++x)
        {
            float alpha_acc = 0.0f, red = 0.0f, green = 0.0f, blue = 0.0f;
            for (const SideProjection &projection : sides)
            {
                if (!projection.valid)
                    continue;
                const float dx = x + 0.5f - projection.cx;
                const float dy = projection.cy - (y + 0.5f);
                const float pu = (dx * projection.vy - dy * projection.vx) / projection.determinant;
                const float pv = (dy * projection.ux - dx * projection.uy) / projection.determinant;
                if (std::abs(pu) > projection.width * 0.5f ||
                    std::abs(pv) > projection.height * 0.5f)
                    continue;
                const int tx = std::clamp(static_cast<int>((pu / projection.width + 0.5f) * volume.w),
                                          0, static_cast<int>(volume.w) - 1);
                const int ty = std::clamp(static_cast<int>((0.5f - pv / projection.height) * volume.h),
                                          0, static_cast<int>(volume.h) - 1);
                const size_t index = static_cast<size_t>(projection.slice->bp_offset) +
                                     static_cast<size_t>(ty) * volume.w + tx;
                if ((assets_->scene->bitplanes[index] & layer_bit) == 0)
                    continue;
                const float a = projection.weight * projection.slice->alpha / 255.0f;
                int r, g, b;
                unpack_rgb565(projection.slice->color565, r, g, b);
                alpha_acc += a;
                red += a * r;
                green += a * g;
                blue += a * b;
            }
            if (alpha_acc <= 0.0f)
                continue;
            const float coverage = std::min(1.0f, alpha_acc);
            const float inv_alpha = 1.0f / alpha_acc;
            blend_pixel(dst, row0, row1, x, y,
                        pack_rgb565(static_cast<int>(red * inv_alpha),
                                    static_cast<int>(green * inv_alpha),
                                    static_cast<int>(blue * inv_alpha)),
                        static_cast<uint8_t>(coverage * 255.0f));
        }
    }
}

void HybridSceneRenderer::draw_postproc_pixel(uint16_t *dst, int row0, int row1, int x, int y,
                                              uint16_t color, uint8_t alpha, uint8_t blend) const
{
    if (x < 0 || x >= size_ || y < row0 || y >= row1 || alpha == 0)
        return;
    const uint16_t background = dst[static_cast<size_t>(y - row0) * size_ + x];
    int dr, dg, db, sr, sg, sb;
    unpack_rgb565(background, dr, dg, db);
    unpack_rgb565(color, sr, sg, sb);
    auto combine = [blend](int d, int s) {
        switch (blend)
        {
        case POLLUX_POSTPROC_SCREEN: return 255 - (255 - d) * (255 - s) / 255;
        case POLLUX_POSTPROC_ADD: return std::min(255, d + s);
        case POLLUX_POSTPROC_MULTIPLY: return d * s / 255;
        default: return s;
        }
    };
    blend_pixel(dst, row0, row1, x, y,
                pack_rgb565(combine(dr, sr), combine(dg, sg), combine(db, sb)), alpha);
}

void HybridSceneRenderer::draw_border(uint16_t *dst, int row0, int row1,
                                      uint16_t primitive_index, const DrawItem &item) const
{
    const pollux_prim_t &primitive = assets_->scene->primitives[primitive_index];
    const ProjectedVertex *verts = vertices_ + item.vertex_offset;
    for (uint16_t i = 0; i < item.vertex_count; ++i)
    {
        int x0 = bounded_round(verts[i].x);
        int y0 = bounded_round(verts[i].y);
        const int x1 = bounded_round(verts[(i + 1) % item.vertex_count].x);
        const int y1 = bounded_round(verts[(i + 1) % item.vertex_count].y);
        if (std::max(x0, x1) < 0 || std::min(x0, x1) >= size_ ||
            std::max(y0, y1) < row0 || std::min(y0, y1) >= row1)
            continue;
        const int dx = std::abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
        const int dy = -std::abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
        int error = dx + dy;
        while (true)
        {
            blend_pixel(dst, row0, row1, x0, y0, primitive.border_color565, 255);
            if (x0 == x1 && y0 == y1)
                break;
            const int twice = 2 * error;
            if (twice >= dy)
            {
                error += dy;
                x0 += sx;
            }
            if (twice <= dx)
            {
                error += dx;
                y0 += sy;
            }
        }
    }
}

void HybridSceneRenderer::draw_ellipse(uint16_t *dst, int row0, int row1,
                                       uint16_t primitive_index, const DrawItem &item, bool border) const
{
    const pollux_prim_t &primitive = assets_->scene->primitives[primitive_index];
    const pollux_ellipse_data_t &ellipse = primitive.u.ellipse;
    if (ellipse.has_axes)
    {
        const float ux = item.ellipse_axis_u_x, uy = item.ellipse_axis_u_y;
        const float vx = item.ellipse_axis_v_x, vy = item.ellipse_axis_v_y;
        const float determinant = ux * vy - uy * vx;
        if (std::abs(determinant) < 1e-5f)
            return;
        const float extent_x = std::hypot(ux, vx);
        const float extent_y = std::hypot(uy, vy);
        const int y0 = std::max(row0, bounded_floor(item.anchor_y - extent_y - 1.0f));
        const int y1 = std::min(row1 - 1, bounded_ceil(item.anchor_y + extent_y + 1.0f));
        const uint16_t color = border ? primitive.border_color565 : primitive.color565;
        const uint8_t alpha = border ? 255 : primitive.alpha;
        for (int y = y0; y <= y1; ++y)
        {
            const float dy = y + 0.5f - item.anchor_y;
            const int x0 = std::max(0, bounded_floor(item.anchor_x - extent_x - 1.0f));
            const int x1 = std::min(size_ - 1, bounded_ceil(item.anchor_x + extent_x + 1.0f));
            for (int x = x0; x <= x1; ++x)
            {
                const float dx = x + 0.5f - item.anchor_x;
                const float a = (dx * vy - dy * vx) / determinant;
                const float b = (dy * ux - dx * uy) / determinant;
                const float radius2 = a * a + b * b;
                if (radius2 <= 1.0f && (!border || radius2 >= 0.82f))
                    blend_pixel(dst, row0, row1, x, y, color, alpha);
            }
        }
        return;
    }
    const float rx = std::max(0.5f, ellipse.rx_q8 / 256.0f * screen_scale_);
    const float ry = std::max(0.5f, ellipse.ry_q8 / 256.0f * screen_scale_);
    const int y0 = std::max(row0, bounded_floor(item.anchor_y - ry - 1.0f));
    const int y1 = std::min(row1 - 1, bounded_ceil(item.anchor_y + ry + 1.0f));
    for (int y = y0; y <= y1; ++y)
    {
        const float dy = y + 0.5f - item.anchor_y;
        const float normalized_y = dy * dy / (ry * ry);
        const float threshold = border ? 1.10f - normalized_y : 1.0f - normalized_y;
        if (threshold <= 0.0f)
            continue;
        const float half_width = rx * std::sqrt(threshold);
        int span0 = std::max(0, bounded_ceil(item.anchor_x - half_width - 0.5f));
        int span1 = std::min(size_ - 1, bounded_floor(item.anchor_x + half_width - 0.5f));
        if (span0 > span1)
            continue;

        const uint16_t color = border ? primitive.border_color565 : primitive.color565;
        const uint8_t alpha = border ? 255 : primitive.alpha;
        auto draw_span = [&](int from, int to) {
            if (from > to)
                return;
            if (alpha == 255)
                fill_rgb565(dst + static_cast<size_t>(y - row0) * size_ + from, to - from + 1, color);
            else
                for (int x = from; x <= to; ++x)
                    blend_pixel(dst, row0, row1, x, y, color, alpha);
        };

        if (!border)
        {
            draw_span(span0, span1);
            continue;
        }

        const float inner_threshold = 0.90f - normalized_y;
        if (inner_threshold <= 0.0f)
        {
            draw_span(span0, span1);
            continue;
        }
        const float inner_half = rx * std::sqrt(inner_threshold);
        const int hole0 = bounded_ceil(item.anchor_x - inner_half - 0.5f);
        const int hole1 = bounded_floor(item.anchor_x + inner_half - 0.5f);
        draw_span(span0, std::min(span1, hole0 - 1));
        draw_span(std::max(span0, hole1 + 1), span1);
    }
}

void HybridSceneRenderer::draw_bitmask(uint16_t *dst, int row0, int row1,
                                       uint16_t primitive_index, const DrawItem &item,
                                       int bit, float offset_x, float offset_y,
                                       uint16_t color565, uint8_t alpha, bool odd_pixels_only) const
{
    const pollux_prim_t &primitive = assets_->scene->primitives[primitive_index];
    const pollux_bitmask_data_t &mask = primitive.u.bitmask;
    if (bit < 0 || bit > 7)
        return;
    const float scale = std::max(0.25f, mask.scale_q8 / 256.0f * screen_scale_);
    const float width = mask.w * scale;
    const float height = mask.h * scale;
    const float cx = item.anchor_x + offset_x;
    const float cy = item.anchor_y + offset_y;
    const float left = cx - width * 0.5f;
    const float top = cy - height * 0.5f;
    if (!std::isfinite(left) || !std::isfinite(top) || !std::isfinite(width) || !std::isfinite(height) ||
        std::abs(left) > kMaxProjectedCoordinate || std::abs(top) > kMaxProjectedCoordinate ||
        std::abs(left + width) > kMaxProjectedCoordinate || std::abs(top + height) > kMaxProjectedCoordinate)
        return;
    const int x0 = std::max(0, bounded_floor(left));
    const int x1 = std::min(size_ - 1, bounded_ceil(left + width));
    const int y0 = std::max(row0, bounded_floor(top));
    const int y1 = std::min(row1 - 1, bounded_ceil(top + height));
    if (y0 > y1 || x0 > x1)
        return;
    const uint8_t bit_mask = static_cast<uint8_t>(1U << bit);
    const uint8_t *bits = assets_->scene->bitplanes + mask.bp_offset;
    if (!odd_pixels_only && alpha == 255)
    {
        for (int my = 0; my < mask.h; ++my)
        {
            const int sy0 = std::max(row0, static_cast<int>(std::ceil(top + my * scale - 0.5f)));
            const int sy1 = std::min(row1 - 1, static_cast<int>(std::ceil(top + (my + 1) * scale - 0.5f)) - 1);
            if (sy0 > sy1)
                continue;
            const uint8_t *mask_row = bits + static_cast<size_t>(my) * mask.w;
            int mx = 0;
            while (mx < mask.w)
            {
                while (mx < mask.w && (mask_row[mx] & bit_mask) == 0)
                    ++mx;
                if (mx == mask.w)
                    break;
                const int run_start = mx;
                while (mx < mask.w && (mask_row[mx] & bit_mask) != 0)
                    ++mx;
                const int sx0 = std::max(0, static_cast<int>(std::ceil(left + run_start * scale - 0.5f)));
                const int sx1 = std::min(size_ - 1, static_cast<int>(std::ceil(left + mx * scale - 0.5f)) - 1);
                for (int sy = sy0; sy <= sy1; ++sy)
                    fill_rgb565(dst + static_cast<size_t>(sy - row0) * size_ + sx0, sx1 - sx0 + 1, color565);
            }
        }
        return;
    }
    const int32_t inverse_scale_q16 = static_cast<int32_t>(std::lround((1.0f / scale) * 65536.0f));
    for (int y = y0; y <= y1; ++y)
    {
        const int32_t my_q16 = static_cast<int32_t>(std::lround(((y + 0.5f - top) / scale) * 65536.0f));
        const int my = my_q16 >> 16;
        if (my < 0 || my >= mask.h)
            continue;
        int32_t mx_q16 = static_cast<int32_t>(std::lround(((x0 + 0.5f - left) / scale) * 65536.0f));
        for (int x = x0; x <= x1; ++x, mx_q16 += inverse_scale_q16)
        {
            if (odd_pixels_only && ((x + y) & 1) == 0)
                continue;
            const int mx = mx_q16 >> 16;
            if (mx >= 0 && mx < mask.w && (bits[static_cast<size_t>(my) * mask.w + mx] & bit_mask) != 0)
                blend_pixel(dst, row0, row1, x, y, color565, alpha);
        }
    }
}

const HybridSceneRenderer::TintLut &HybridSceneRenderer::get_tint_lut(uint16_t tint,
                                                                      uint16_t shade_q8) const
{
    for (const TintLut &lut : tint_luts_)
    {
        if (lut.valid && lut.tint == tint && lut.shade_q8 == shade_q8)
            return lut;
    }

    TintLut &lut = tint_luts_[next_tint_lut_];
    next_tint_lut_ = (next_tint_lut_ + 1) % kTintLutCount;
    lut.tint = tint;
    lut.shade_q8 = shade_q8;
    for (size_t i = 0; i < 32; ++i)
    {
        lut.red[i] = shade_tint(static_cast<uint16_t>(i << 11), tint, shade_q8);
        lut.blue[i] = shade_tint(static_cast<uint16_t>(i), tint, shade_q8);
    }
    for (size_t i = 0; i < 64; ++i)
        lut.green[i] = shade_tint(static_cast<uint16_t>(i << 5), tint, shade_q8);
    lut.valid = true;
    return lut;
}

uint16_t HybridSceneRenderer::apply_tint_lut(uint16_t source, const TintLut &lut) const
{
    return static_cast<uint16_t>(lut.red[(source >> 11) & 0x1FU] |
                                 lut.green[(source >> 5) & 0x3FU] |
                                 lut.blue[source & 0x1FU]);
}

#if defined(CONFIG_POLLUX_HYBRID_PARALLAX_LUT) && CONFIG_POLLUX_HYBRID_PARALLAX_LUT
const HybridSceneRenderer::ParallaxShiftLut *HybridSceneRenderer::get_parallax_shift_lut(
    int32_t strength_q8, int32_t max_offset_q16, bool postproc) const
{
    for (size_t i = 0; i < parallax_shift_lut_count_; ++i)
    {
        const ParallaxShiftLut &lut = parallax_shift_luts_[i];
        if (lut.strength_q8 == strength_q8 && lut.max_offset_q16 == max_offset_q16 &&
            lut.postproc == postproc)
            return &lut;
    }
    if (parallax_shift_lut_count_ == kParallaxShiftLutCount)
        return nullptr;

    ParallaxShiftLut &lut = parallax_shift_luts_[parallax_shift_lut_count_];
    lut.strength_q8 = strength_q8;
    lut.max_offset_q16 = max_offset_q16;
    lut.postproc = postproc;
    const float strength = strength_q8 / 256.0f;
    const float max_offset = max_offset_q16 / 65536.0f;
    const float view_denominator = std::max(0.25f, std::abs(w_.y) + 0.25f);
    for (size_t i = 0; i < 256; ++i)
    {
        const float height = static_cast<uint8_t>(i) / 255.0f - 0.5f;
        if (postproc)
            lut.shift[i] = std::clamp(strength * height, -max_offset, max_offset);
        else
            lut.shift[i] = std::clamp(strength * height / view_denominator,
                                      -max_offset, max_offset);
    }
    ++parallax_shift_lut_count_;
    return &lut;
}
#endif

uint16_t HybridSceneRenderer::sample_texture(const DrawItem &item, int32_t u_q16, int32_t v_q16) const
{
    const pollux_prim_t &primitive = assets_->scene->primitives[item.primitive_index];
    const pollux_poly_data_t &poly = primitive.u.poly;
    const pollux_tex_desc_t &texture = assets_->scene->textures[poly.tex_idx];
    const uint32_t u_fraction = static_cast<uint32_t>(u_q16) & 0xFFFFU;
    const uint32_t v_fraction = static_cast<uint32_t>(v_q16) & 0xFFFFU;
    const size_t x = (u_fraction * texture.w) >> 16;
    const size_t y = (v_fraction * texture.h) >> 16;
    const size_t source_index = static_cast<size_t>(texture.pixel_offset) + y * texture.w + x;
    return shade_tint(assets_->scene->tex_pixels[source_index], primitive.color565, poly.shade_q8);
}

uint8_t HybridSceneRenderer::sample_texture_gray(int16_t texture_index, int32_t u_q16,
                                                        int32_t v_q16) const
{
    if (texture_index < 0 || texture_index >= assets_->scene->texture_count)
        return 128;
    const pollux_tex_desc_t &texture = assets_->scene->textures[texture_index];
    if (texture.gray_offset == UINT32_MAX)
        return 255;
    const uint32_t u_fraction = static_cast<uint32_t>(u_q16) & 0xFFFFU;
    const uint32_t v_fraction = static_cast<uint32_t>(v_q16) & 0xFFFFU;
    const size_t x = (u_fraction * texture.w) >> 16;
    const size_t y = (v_fraction * texture.h) >> 16;
    return assets_->scene->tex_gray[texture.gray_offset + y * texture.w + x];
}

void HybridSceneRenderer::blend_pixel(uint16_t *dst, int row0, int row1,
                                     int x, int y, uint16_t color, uint8_t alpha) const
{
    if (x < 0 || x >= size_ || y < row0 || y >= row1 || alpha == 0)
        return;
    uint16_t &pixel = dst[static_cast<size_t>(y - row0) * size_ + x];
    if (alpha == 255)
    {
        pixel = color;
        return;
    }
    const uint32_t inv = 255U - alpha;
    const uint32_t r = ((((color >> 11) & 0x1FU) * alpha) + (((pixel >> 11) & 0x1FU) * inv) + 127U) / 255U;
    const uint32_t g = ((((color >> 5) & 0x3FU) * alpha) + (((pixel >> 5) & 0x3FU) * inv) + 127U) / 255U;
    const uint32_t b = (((color & 0x1FU) * alpha) + ((pixel & 0x1FU) * inv) + 127U) / 255U;
    pixel = static_cast<uint16_t>((r << 11) | (g << 5) | b);
}
