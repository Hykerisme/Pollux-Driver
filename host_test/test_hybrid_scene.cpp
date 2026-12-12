#include "hybrid_scene_renderer.hpp"
#include "pollux_scene_garden.h"

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <fstream>
#include <vector>

int main(int argc, char **argv)
{
    const HybridSceneRenderer::SceneAssets assets = {
        &k_pollux_garden_scene,
        POLLUX_GARDEN_VERTEX_COUNT,
        POLLUX_GARDEN_TEXTURE_PIXEL_COUNT,
        POLLUX_GARDEN_BITPLANE_BYTES,
    };
    HybridSceneRenderer renderer;
    const auto render = [&](int size, float zoom, double time, float pitch, float roll, float yaw) {
        std::vector<uint16_t> full(static_cast<size_t>(size) * size);
        std::vector<uint16_t> stripes(full.size());
        assert(renderer.begin_frame(assets, pitch, roll, yaw, time, size, zoom));
        assert(renderer.draw_rows(full.data(), 0, size));
        for (int y = 0; y < size; y += 40)
        {
            const int end = std::min(y + 40, size);
            assert(renderer.draw_rows(stripes.data() + static_cast<size_t>(y) * size, y, end));
        }
        assert(full == stripes);
        assert(std::count_if(full.begin(), full.end(), [&](uint16_t pixel) {
                   return pixel != k_pollux_garden_scene.bg565;
               }) > size * 10);
        assert(!renderer.draw_rows(full.data(), -1, 10));
        assert(!renderer.draw_rows(full.data(), size - 1, size + 1));
        return full;
    };

    const auto native = render(HybridSceneRenderer::kNativeSize, 1.0f, 0.0, 28.0f, 0.0f, 45.0f);
    const auto low = render(HybridSceneRenderer::kUpscaleSize, 1.0f, 0.0, 28.0f, 0.0f, 45.0f);
    const auto zoomed = render(HybridSceneRenderer::kUpscaleSize, 1.5f, 0.0, 28.0f, 0.0f, 45.0f);
    const auto tilted = render(HybridSceneRenderer::kUpscaleSize, 1.0f, 0.0, 46.0f, -12.0f, 62.0f);
    assert(native != zoomed);
    assert(low != zoomed);
    assert(low != tilted);
    if (argc > 1)
    {
        std::ofstream dump(argv[1], std::ios::binary);
        assert(dump.good());
        const auto write_image = [&](const std::vector<uint16_t> &image) {
            dump.write(reinterpret_cast<const char *>(image.data()),
                       static_cast<std::streamsize>(image.size() * sizeof(uint16_t)));
            assert(dump.good());
        };
        write_image(native);
        write_image(low);
        write_image(zoomed);
        write_image(tilted);

        std::vector<uint8_t> gray(assets.scene->texture_gray_count);
        pollux_scene_t gray_scene = *assets.scene;
        gray_scene.tex_gray = gray.data();
        const HybridSceneRenderer::SceneAssets gray_assets = {
            &gray_scene, assets.vertex_count, assets.texture_pixel_count, assets.bitplane_bytes};
        std::vector<uint16_t> gray_frame(HybridSceneRenderer::kUpscaleSize *
                                         HybridSceneRenderer::kUpscaleSize);
        for (unsigned value = 0; value < 256; ++value)
        {
            std::fill(gray.begin(), gray.end(), static_cast<uint8_t>(value));
            assert(renderer.begin_frame(gray_assets, 28.0f, 0.0f, 45.0f, 0.0,
                                        HybridSceneRenderer::kUpscaleSize, 1.0f));
            assert(renderer.draw_rows(gray_frame.data(), 0, HybridSceneRenderer::kUpscaleSize));
            write_image(gray_frame);
        }

        std::vector<pollux_prim_t> varied_primitives(
            assets.scene->primitives, assets.scene->primitives + assets.scene->primitive_count);
        size_t varied_count = 0;
        for (pollux_prim_t &primitive : varied_primitives)
        {
            if (primitive.type == POLLUX_PRIM_CONVEX_POLY && primitive.u.poly.tex_idx >= 0 &&
                primitive.u.poly.height_tex_idx >= 0)
            {
                primitive.u.poly.parallax_strength_q8 = static_cast<int32_t>((varied_count + 1) * 64);
                primitive.u.poly.parallax_max_offset_q16 = static_cast<int32_t>((varied_count + 1) * 1000);
                ++varied_count;
            }
        }
        assert(varied_count > 4);
        pollux_scene_t varied_scene = *assets.scene;
        varied_scene.primitives = varied_primitives.data();
        const HybridSceneRenderer::SceneAssets varied_assets = {
            &varied_scene, assets.vertex_count, assets.texture_pixel_count, assets.bitplane_bytes};
        assert(renderer.begin_frame(varied_assets, 28.0f, 0.0f, 45.0f, 0.0,
                                    HybridSceneRenderer::kUpscaleSize, 1.0f));
        assert(renderer.draw_rows(gray_frame.data(), 0, HybridSceneRenderer::kUpscaleSize));
        write_image(gray_frame);
    }

    assert(!renderer.begin_frame(assets, 28.0f, 0.0f, 45.0f, 0.0, 300, 1.0f));
    assert(!renderer.begin_frame(assets, 28.0f, 0.0f, 45.0f, 0.0,
                                 HybridSceneRenderer::kUpscaleSize, 0.0f));

    assert(assets.scene->has_view_table == 0);
    assert(assets.scene->primitive_count == POLLUX_GARDEN_PRIMITIVE_COUNT);
    assert(assets.scene->texture_count == POLLUX_GARDEN_TEXTURE_COUNT);
    assert(assets.scene->texture_pixel_count == POLLUX_GARDEN_TEXTURE_PIXEL_COUNT);
    assert(assets.scene->texture_gray_count == POLLUX_GARDEN_TEXTURE_GRAY_COUNT);

    std::vector<pollux_prim_t> alpha_primitives(
        assets.scene->primitives, assets.scene->primitives + assets.scene->primitive_count);
    const auto alpha_primitive = std::find_if(alpha_primitives.begin(), alpha_primitives.end(),
                                              [](const pollux_prim_t &primitive) {
                                                  return primitive.type == POLLUX_PRIM_CONVEX_POLY &&
                                                         primitive.u.poly.tex_idx >= 0 &&
                                                         primitive.u.poly.height_tex_idx >= 0;
                                              });
    assert(alpha_primitive != alpha_primitives.end());
    alpha_primitive->u.poly.alpha_tex_idx = alpha_primitive->u.poly.height_tex_idx;
    pollux_scene_t alpha_scene = *assets.scene;
    alpha_scene.primitives = alpha_primitives.data();
    const HybridSceneRenderer::SceneAssets alpha_assets = {
        &alpha_scene, assets.vertex_count, assets.texture_pixel_count, assets.bitplane_bytes};
    std::vector<pollux_prim_t> opaque_primitives = alpha_primitives;
    const size_t alpha_index = static_cast<size_t>(alpha_primitive - alpha_primitives.begin());
    opaque_primitives[alpha_index].u.poly.alpha_tex_idx = -1;
    pollux_scene_t opaque_scene = *assets.scene;
    opaque_scene.primitives = opaque_primitives.data();
    const HybridSceneRenderer::SceneAssets opaque_assets = {
        &opaque_scene, assets.vertex_count, assets.texture_pixel_count, assets.bitplane_bytes};
    bool alpha_effect_observed = false;
    std::vector<uint16_t> with_alpha(HybridSceneRenderer::kUpscaleSize * HybridSceneRenderer::kUpscaleSize);
    std::vector<uint16_t> without_alpha(with_alpha.size());
    for (float yaw = 0.0f; yaw <= 90.0f && !alpha_effect_observed; yaw += 15.0f)
    {
        assert(renderer.begin_frame(alpha_assets, 28.0f, 0.0f, yaw, 0.0,
                                    HybridSceneRenderer::kUpscaleSize, 1.0f));
        assert(renderer.draw_rows(with_alpha.data(), 0, HybridSceneRenderer::kUpscaleSize));
        assert(renderer.begin_frame(opaque_assets, 28.0f, 0.0f, yaw, 0.0,
                                    HybridSceneRenderer::kUpscaleSize, 1.0f));
        assert(renderer.draw_rows(without_alpha.data(), 0, HybridSceneRenderer::kUpscaleSize));
        alpha_effect_observed = with_alpha != without_alpha;
    }
    assert(alpha_effect_observed);
}
