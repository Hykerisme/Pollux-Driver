// Reference render using the original studio renderer (SDF, double math)
// for pixel comparison against the firmware port. Test tooling only.

#include <cmath>
#include <cstdio>
#include <unordered_map>
#include <vector>

#include "bonsai_renderer.hpp"
#include "bonsai_scene.hpp"
#include "studio_scene_gen.h"

constexpr double kPi = 3.14159265358979323846;

static void unpack565(uint16_t c, uint8_t &r, uint8_t &g, uint8_t &b) {
    r = static_cast<uint8_t>(((c >> 11) & 0x1F) * 255 / 31);
    g = static_cast<uint8_t>(((c >> 5) & 0x3F) * 255 / 63);
    b = static_cast<uint8_t>((c & 0x1F) * 255 / 31);
}

static void write_ppm(const char *path, const uint16_t *fb, int w, int h) {
    FILE *f = std::fopen(path, "wb");
    if (!f) return;
    std::fprintf(f, "P6\n%d %d\n255\n", w, h);
    std::vector<uint8_t> row(static_cast<size_t>(w) * 3);
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            uint8_t r, g, b;
            unpack565(fb[y * w + x], r, g, b);
            row[x * 3 + 0] = r;
            row[x * 3 + 1] = g;
            row[x * 3 + 2] = b;
        }
        std::fwrite(row.data(), 1, row.size(), f);
    }
    std::fclose(f);
}

int main() {
    pollux::BonsaiScene scene;
    build_studio_scene(scene);

    pollux::ExprVars v;
    v["time"] = 12345.0;
    v["time_s"] = 12.345;
    v["pitch"] = 22.0;
    v["roll"] = -15.0;
    v["yaw"] = 30.0;
    v["ax"] = std::sin(v["roll"] * kPi / 180.0) * std::cos(v["pitch"] * kPi / 180.0);
    v["ay"] = std::sin(v["pitch"] * kPi / 180.0);
    v["az"] = std::cos(v["roll"] * kPi / 180.0) * std::cos(v["pitch"] * kPi / 180.0);
    v["gx"] = 1.2;
    v["gy"] = -0.8;
    v["gz"] = 2.0;
    v["shake"] = 0.45;
    v["encoder"] = 45.0;

    scene.evaluate_all(v);
    pollux::BonsaiRenderer renderer;
    renderer.render(scene, -1, false, false);
    write_ppm("host_test/studio_ref.ppm", renderer.rgb565_data(),
              pollux::BonsaiRenderer::kSize, pollux::BonsaiRenderer::kSize);
    std::printf("studio reference: drawn px=%d\n", renderer.last_drawn_pixels());
    return 0;
}
