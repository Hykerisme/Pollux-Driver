// Host-side validation for the generated scene + renderer.
// Renders one frame to PPM at native resolution and checks that banded
// rasterization matches a single-pass render byte for byte.

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "bonsai_math.h"
#include "bonsai_renderer.hpp"
#include "bonsai_scene_data.h"

static uint8_t to_u8(float v) {
    if (!(v > 0.0f)) return 0;
    if (v >= 255.0f) return 255;
    return static_cast<uint8_t>(v + 0.5f);
}

static float f_or(float v, float fallback) {
    return std::isfinite(v) ? v : fallback;
}

static void eval_shapes(const BsVars &vars, std::vector<BsDrawShape> &out) {
    out.clear();
    float vals[BS_PROP_COUNT];
    for (int i = 0; i < BONSAI_SHAPE_COUNT; ++i) {
        const bs_shape_desc_t &d = k_bonsai_shapes[i];
        if (!d.visible) continue;
        k_bonsai_eval[i](vars, vals);
        BsDrawShape s{};
        s.type = d.type;
        s.filled = d.filled;
        s.cx = f_or(vals[BS_PROP_X], d.init[BS_PROP_X]);
        s.cy = f_or(vals[BS_PROP_Y], d.init[BS_PROP_Y]);
        s.w = f_or(vals[BS_PROP_W], d.init[BS_PROP_W]);
        s.h = f_or(vals[BS_PROP_H], d.init[BS_PROP_H]);
        s.rot = f_or(vals[BS_PROP_ROT], d.init[BS_PROP_ROT]);
        s.extra = f_or(vals[BS_PROP_EXTRA], d.init[BS_PROP_EXTRA]);
        s.r = to_u8(f_or(vals[BS_PROP_R], d.init[BS_PROP_R]));
        s.g = to_u8(f_or(vals[BS_PROP_G], d.init[BS_PROP_G]));
        s.b = to_u8(f_or(vals[BS_PROP_B], d.init[BS_PROP_B]));
        s.a = to_u8(f_or(vals[BS_PROP_A], d.init[BS_PROP_A]));
        out.push_back(s);
    }
}

static void unpack565(uint16_t c, uint8_t &r, uint8_t &g, uint8_t &b) {
    const uint32_t r5 = (c >> 11) & 0x1Fu;
    const uint32_t g6 = (c >> 5) & 0x3Fu;
    const uint32_t b5 = c & 0x1Fu;
    r = static_cast<uint8_t>((r5 << 3) | (r5 >> 2));
    g = static_cast<uint8_t>((g6 << 2) | (g6 >> 4));
    b = static_cast<uint8_t>((b5 << 3) | (b5 >> 2));
}

static void write_ppm(const char *path, const uint16_t *fb, int w, int h) {
    FILE *f = std::fopen(path, "wb");
    if (!f) {
        std::perror(path);
        return;
    }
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
    BsVars v;
    v.time = 12345.0f;
    v.time_s = 12.345f;
    v.pitch = 22.0f;
    v.roll = -15.0f;
    v.yaw = 30.0f;
    v.ax = std::sin(bs::kDeg2Rad * v.roll) * std::cos(bs::kDeg2Rad * v.pitch);
    v.ay = std::sin(bs::kDeg2Rad * v.pitch);
    v.az = std::cos(bs::kDeg2Rad * v.roll) * std::cos(bs::kDeg2Rad * v.pitch);
    v.gx = 1.2f;
    v.gy = -0.8f;
    v.gz = 2.0f;
    v.shake = 0.45f;
    v.encoder = 45.0f;

    std::vector<BsDrawShape> shapes;
    eval_shapes(v, shapes);
    std::printf("shapes=%zu boat hull: cx=%.1f cy=%.1f w=%.1f h=%.1f rot=%.1f a=%u\n",
                shapes.size(), shapes[18].cx, shapes[18].cy, shapes[18].w,
                shapes[18].h, shapes[18].rot, shapes[18].a);

    const int W = BONSAI_CANVAS_WIDTH;
    const int H = BONSAI_CANVAS_HEIGHT;

    BsRenderer r1;
    if (!r1.init(1)) {
        std::fprintf(stderr, "renderer init failed\n");
        return 1;
    }

    std::vector<uint16_t> fb(static_cast<size_t>(W) * H, 0);
    r1.begin_frame(shapes.data(), static_cast<int>(shapes.size()),
                   BONSAI_BG_R, BONSAI_BG_G, BONSAI_BG_B);
    r1.draw_rows(fb.data(), 0, H);
    write_ppm("host_test/frame_div1.ppm", fb.data(), W, H);
    std::printf("div1: drawn px=%d\n", r1.last_drawn_pixels());

    // Banded render must match the single-pass render exactly.
    std::vector<uint16_t> fb_bands(static_cast<size_t>(W) * H, 0);
    r1.begin_frame(shapes.data(), static_cast<int>(shapes.size()),
                   BONSAI_BG_R, BONSAI_BG_G, BONSAI_BG_B);
    for (int y = 0; y < H; y += 40) {
        const int y1 = (y + 40 < H) ? (y + 40) : H;
        r1.draw_rows(fb_bands.data() + static_cast<size_t>(y) * W, y, y1);
    }
    const bool same = std::memcmp(fb.data(), fb_bands.data(), fb.size() * 2) == 0;
    std::printf("banded=%s\n", same ? "identical" : "MISMATCH");
    if (!same) {
        int diffs = 0;
        int shown = 0;
        for (int y = 0; y < H; ++y) {
            for (int x = 0; x < W; ++x) {
                const size_t idx = static_cast<size_t>(y) * W + x;
                if (fb[idx] != fb_bands[idx]) {
                    ++diffs;
                    if (shown < 12) {
                        std::printf("  diff at (%d,%d): %04x vs %04x\n", x, y,
                                    fb[idx], fb_bands[idx]);
                        ++shown;
                    }
                }
            }
        }
        std::printf("  total diffs=%d\n", diffs);
    }

    // Half-resolution render + 2x upscale (device default path).
    BsRenderer r2;
    if (!r2.init(2)) {
        std::fprintf(stderr, "renderer init div2 failed\n");
        return 1;
    }
    const int half = H / 2;
    std::vector<uint16_t> small(static_cast<size_t>(half) * W / 2, 0);
    r2.begin_frame(shapes.data(), static_cast<int>(shapes.size()),
                   BONSAI_BG_R, BONSAI_BG_G, BONSAI_BG_B);
    r2.draw_rows(small.data(), 0, half);

    std::vector<uint16_t> big(static_cast<size_t>(W) * H, 0);
    for (int y = 0; y < half; ++y) {
        for (int x = 0; x < W / 2; ++x) {
            const uint16_t p = small[y * (W / 2) + x];
            big[(2 * y) * W + 2 * x] = p;
            big[(2 * y) * W + 2 * x + 1] = p;
            big[(2 * y + 1) * W + 2 * x] = p;
            big[(2 * y + 1) * W + 2 * x + 1] = p;
        }
    }
    write_ppm("host_test/frame_div2.ppm", big.data(), W, H);
    std::printf("div2: drawn px=%d\n", r2.last_drawn_pixels());

    // Neutral resting pose (screen flat, no shake).
    BsVars v0{};
    v0.time = 6000.0f;
    v0.time_s = 6.0f;
    v0.az = 1.0f;
    eval_shapes(v0, shapes);
    r1.begin_frame(shapes.data(), static_cast<int>(shapes.size()),
                   BONSAI_BG_R, BONSAI_BG_G, BONSAI_BG_B);
    r1.draw_rows(fb.data(), 0, H);
    write_ppm("host_test/frame_neutral.ppm", fb.data(), W, H);

    // Tilted the other way (sand cut plane should flip to sand colour).
    BsVars v1;
    v1.time = 6000.0f;
    v1.time_s = 6.0f;
    v1.pitch = -30.0f;
    v1.roll = 12.0f;
    v1.yaw = -20.0f;
    v1.ay = std::sin(bs::kDeg2Rad * v1.pitch);
    v1.ax = std::sin(bs::kDeg2Rad * v1.roll) * std::cos(bs::kDeg2Rad * v1.pitch);
    v1.az = std::cos(bs::kDeg2Rad * v1.roll) * std::cos(bs::kDeg2Rad * v1.pitch);
    v1.shake = 1.1f;
    v1.encoder = 200.0f;
    eval_shapes(v1, shapes);
    r1.begin_frame(shapes.data(), static_cast<int>(shapes.size()),
                   BONSAI_BG_R, BONSAI_BG_G, BONSAI_BG_B);
    r1.draw_rows(fb.data(), 0, H);
    write_ppm("host_test/frame_tilt.ppm", fb.data(), W, H);

    return same ? 0 : 2;
}
