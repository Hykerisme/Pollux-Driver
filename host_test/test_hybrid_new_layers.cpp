#include "hybrid_scene_renderer.hpp"
#include "pollux_scene_smoke.h"

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <utility>
#include <vector>

int main()
{
    const HybridSceneRenderer::SceneAssets assets = {
        &k_pollux_smoke_scene,
        POLLUX_SMOKE_VERTEX_COUNT,
        POLLUX_SMOKE_TEXTURE_PIXEL_COUNT,
        POLLUX_SMOKE_BITPLANE_BYTES,
    };
    assert(assets.scene->primitive_count == 4);
    assert(assets.scene->primitives[0].type == POLLUX_PRIM_VOLUME_PAIR);
    assert(assets.scene->primitives[1].type == POLLUX_PRIM_POSTPROC_LAYER);
    assert(assets.scene->primitives[1].u.postproc.layers == 2);
    assert(assets.scene->primitives[1].u.postproc.blend == POLLUX_POSTPROC_SCREEN);
    assert(assets.scene->primitives[2].type == POLLUX_PRIM_BITMASK_1BIT);
    assert(assets.scene->primitives[2].u.bitmask.view_axis == 0);
    assert(assets.scene->primitives[3].type == POLLUX_PRIM_ELLIPSE);
    assert(assets.scene->primitives[3].u.ellipse.has_axes != 0);

    HybridSceneRenderer renderer;
    for (const int size : {HybridSceneRenderer::kUpscaleSize, HybridSceneRenderer::kNativeSize})
    {
        std::vector<uint16_t> full(static_cast<size_t>(size) * size);
        std::vector<uint16_t> stripes(full.size());
        assert(renderer.begin_frame(assets, 35.0f, 0.0f, 45.0f, 0.0, size, 1.0f));
        assert(renderer.draw_rows(full.data(), 0, size));
        for (int y = 0; y < size; y += 40)
        {
            const int end = std::min(y + 40, size);
            assert(renderer.draw_rows(stripes.data() + static_cast<size_t>(y) * size, y, end));
        }
        assert(full == stripes);
        assert(std::count_if(full.begin(), full.end(), [&](uint16_t pixel) {
                   return pixel != assets.scene->bg565;
               }) > size);
    }

    std::vector<uint16_t> low_a(HybridSceneRenderer::kUpscaleSize * HybridSceneRenderer::kUpscaleSize);
    std::vector<uint16_t> low_b(low_a.size());
    assert(renderer.begin_frame(assets, 5.0f, 0.0f, 45.0f, 0.0,
                                HybridSceneRenderer::kUpscaleSize, 1.0f));
    assert(renderer.draw_rows(low_a.data(), 0, HybridSceneRenderer::kUpscaleSize));
    assert(renderer.begin_frame(assets, 65.0f, 0.0f, 45.0f, 0.0,
                                HybridSceneRenderer::kUpscaleSize, 1.0f));
    assert(renderer.draw_rows(low_b.data(), 0, HybridSceneRenderer::kUpscaleSize));
    assert(low_a != low_b);

    std::vector<std::vector<uint16_t>> blend_images;
    for (uint8_t blend : {static_cast<uint8_t>(POLLUX_POSTPROC_SCREEN),
                          static_cast<uint8_t>(POLLUX_POSTPROC_ALPHA),
                          static_cast<uint8_t>(POLLUX_POSTPROC_ADD),
                          static_cast<uint8_t>(POLLUX_POSTPROC_MULTIPLY)})
    {
        std::vector<pollux_prim_t> primitives(
            assets.scene->primitives, assets.scene->primitives + assets.scene->primitive_count);
        primitives[1].u.postproc.blend = static_cast<pollux_postproc_blend_t>(blend);
        pollux_scene_t scene = *assets.scene;
        scene.primitives = primitives.data();
        HybridSceneRenderer::SceneAssets mode_assets = {
            &scene, assets.vertex_count, assets.texture_pixel_count, assets.bitplane_bytes};
        std::vector<uint16_t> image(low_a.size());
        assert(renderer.begin_frame(mode_assets, 35.0f, 0.0f, 45.0f, 0.0,
                                    HybridSceneRenderer::kUpscaleSize, 1.0f));
        assert(renderer.draw_rows(image.data(), 0, HybridSceneRenderer::kUpscaleSize));
        blend_images.push_back(std::move(image));
    }
    assert(blend_images[0] != blend_images[1]);
    assert(blend_images[0] != blend_images[2]);
    assert(blend_images[0] != blend_images[3]);
}
