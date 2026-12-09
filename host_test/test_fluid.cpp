#include "fluid_demo.hpp"
#include "wall_haptic.hpp"

#include <array>
#include <cassert>
#include <cstdio>
#include <string_view>
#include <vector>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

using namespace fluid_detail;

static void check_reflection()
{
    FluidDemo fluid;
    fluid.splash(FluidSplash::manual(false));
    int at_wall = fluid.height_at(0, 14);
    assert(at_wall > 0 && in_pool(0, 14));
    assert(fluid.height_at(4, 14) == 0);
    bool reflected = false;
    bool propagated = false;
    for (int t = 0; t < 96; ++t)
    {
        const int h = fluid.height_at(0, 14);
        const int lap = fluid.height_at(1, 14) + fluid.height_at(0, 13) + fluid.height_at(0, 15) - 3 * h;
        const int motion = (h - at_wall) * 250;
        const int expected = limit_height(h + round_q8(motion + lap * 64));
        const int pinned = limit_height(h + round_q8(motion + (lap - h) * 64));
        fluid.step();
        assert(fluid.height_at(0, 14) == expected);
        reflected |= expected != pinned;
        propagated |= fluid.height_at(4, 14) != 0;
        at_wall = h;
        assert(fluid.height_at(0, 0) == 0);
    }
    assert(reflected && propagated);
}

static void check_wall_impacts()
{
    FluidDemo still;
    for (int step = 0; step < 200; ++step)
    {
        const auto hit = still.step();
        assert(hit.x == 0 && hit.y == 0);
    }

    FluidDemo left, right, top, bottom, weak, strong, diagonal;
    left.splash(FluidSplash::manual(false));
    right.splash(FluidSplash::manual(true));
    top.splash({3 * kArcQuadrant, 96});
    bottom.splash({kArcQuadrant, 96});
    weak.splash({kArcLeft, kMinSplashStrength});
    strong.splash({kArcLeft, kMaxSplashStrength});
    diagonal.splash({kArcQuadrant / 2, 96});
    int first_x = 0, first_y = 0;
    int peak_weak = 0, peak_normal = 0, peak_strong = 0;
    int last_x = 0;
    bool consecutive_updates = false;
    bool diagonal_hit = false;
    for (int step = 1; step <= 140; ++step)
    {
        const auto l = left.step();
        const auto r = right.step();
        const auto t = top.step();
        const auto b = bottom.step();
        const auto w = weak.step();
        const auto s = strong.step();
        const auto d = diagonal.step();
        assert(l.x == -r.x && l.y == 0 && r.y == 0);
        assert(t.x == 0 && b.x == 0 && t.y == -b.y);
        peak_weak = std::max(peak_weak, w.strength());
        peak_normal = std::max(peak_normal, l.strength());
        peak_strong = std::max(peak_strong, s.strength());
        diagonal_hit |= d.x != 0 && d.y != 0;
        if (l.x != 0 && first_x == 0)
            first_x = step;
        if (t.y != 0 && first_y == 0)
            first_y = step;
        consecutive_updates |= l.x != 0 && last_x != 0 && l.x != last_x;
        last_x = l.x;
    }
    assert(first_x >= 36 && first_x <= 55);
    assert(first_y >= 36 && first_y <= 55);
    assert(peak_weak > 0 && peak_weak < 80 && peak_weak < peak_normal && peak_normal < peak_strong);
    assert(consecutive_updates && diagonal_hit);
}

static void check_haptic_mixer()
{
    using namespace wall_haptic;
    constexpr int test_gain = 203;
    const auto left_source = FluidSplash::manual(false);
    const auto right_source = FluidSplash::manual(true);
    const int left = push(-kArcAxes[left_source.arc].x, left_source.strength);
    const int right = push(-kArcAxes[right_source.arc].x, right_source.strength);
    assert(left == kFullGain && right == -left);
    assert(push(256, 32) < left);
    assert(push(0, 96) > 0 && push(0, 96) <= kBalancedGainLimit);

    const auto weak = hit(1, -1);
    assert(weak.x == 1 && weak.y == 1);
    const auto below_limit = hit(-96, 160);
    assert(below_limit.x == -96 && below_limit.y == 160);
    const auto mixed = hit(-384, -128);
    assert(mixed.x == -192 && mixed.y == 64);
    assert(hit(-384, 128).y == mixed.y);
    assert(hit(384, -128).x == -mixed.x);

    Mixer left_wave(test_gain), right_wave(test_gain);
    assert(left_wave.add_push(left) && right_wave.add_push(right));
    TestPulse push_reference(kPushConfig);
    for (int i = 0; i < test_frames(kPushConfig); ++i)
    {
        const int sample = push_reference.next();
        assert(left_wave.next() == sample && right_wave.next() == -sample);
    }
    assert(left_wave.next() == 0 && right_wave.next() == 0);

    const auto hit_sample = [](unsigned i, int x, int y) {
        const auto tone = [i](int hz) { return sine_q15(i * phase_step(hz) >> 18); };
        const int primary = tone(180);
        return ((primary + tone(280)) * (x * kHitXPeakPcm / (2 * kFullGain)) +
                (primary + tone(190)) * (y * kHitYPeakPcm / (2 * kFullGain))) / 65536;
    };
    constexpr int ramp = Mixer::kHitRampFrames;
    constexpr int gain = 2 * ramp;
    Mixer continuous(test_gain);
    unsigned frame = 0;
    for (; frame < 37; ++frame)
        assert(continuous.next() == 0);
    continuous.set_hit({gain, 0});
    for (int i = 1; i <= ramp; ++i, ++frame)
        assert(continuous.next() == hit_sample(frame, 2 * i, 0));
    continuous.set_hit({-gain, gain});
    for (int i = 1; i <= ramp; ++i, ++frame)
    {
        continuous.set_hit({-gain, gain});
        assert(continuous.next() == hit_sample(frame, gain - 4 * i, 2 * i));
    }
    continuous.set_hit({});
    for (int i = 1; i <= ramp; ++i, ++frame)
        assert(continuous.next() == hit_sample(frame, 2 * i - gain, gain - 2 * i));
    assert(continuous.next() == 0);

    Mixer layered(test_gain), impact_only(test_gain);
    layered.set_hit(hit(64, 16));
    impact_only.set_hit(hit(64, 16));
    assert(layered.add_push(left));
    TestPulse push_a(kPushConfig), push_b, test_a, test_b;
    const TestConfig test{15, 180, 240, 8, 2, 1};
    for (int i = 0; i < test_frames(kPushConfig) + 121; ++i)
    {
        if (i == 40)
        {
            assert(layered.start_test(test));
            test_a = TestPulse(test);
        }
        if (i == 80)
        {
            assert(layered.add_push(right));
            push_b = TestPulse(kPushConfig);
        }
        if (i == 120)
        {
            assert(layered.start_test(test) && !layered.start_test(test));
            test_b = TestPulse(test);
        }
        const int sum = impact_only.next() + push_a.next() - push_b.next() +
                        (test_a.next() + test_b.next()) * test_gain / kFullGain;
        assert(layered.next() == sum);
    }
    assert(!layered.test_active() && layered.add_push(left));

    Mixer bounded(test_gain);
    bounded.set_hit(hit(0, 1000));
    constexpr int mix_limit = 32767 * test_gain / kFullGain;
    const TestConfig full_test{100, 180, 190, 8, 2, 0};
    assert(bounded.start_test(full_test) && bounded.start_test(full_test));
    int peak = 0;
    for (int i = 0; i < test_frames(full_test); ++i)
        peak = std::max(peak, std::abs(bounded.next()));
    assert(peak == mix_limit && !bounded.test_active());
    bounded.set_hit({});
    for (int i = 0; i < ramp; ++i)
        bounded.next();
    assert(bounded.next() == 0);
}

static void check_haptic_test_wave()
{
    using namespace wall_haptic;
    const TestConfig defaults;
    assert(valid_test_config(defaults));
    assert(test_frames(defaults) == 667);
    assert(test_frames({50, 0, 220, 3, 0, 1}) == 219);
    assert(!valid_test_config({101, 180, 0, 8, 2, 0}));
    assert(!valid_test_config({50, 0, 0, 8, 2, 0}));
    assert(!valid_test_config({50, 180, 0, 2, 0, 3}));
    assert(!valid_test_config({50, kMaxTestFrequencyHz + 1, 0, 8, 2, 0}));

    TestPulse single({100, 180, 0, 4, 0, 0});
    TestPulse second_only({100, 0, 180, 4, 0, 0});
    TestPulse mixed({100, 180, 240, 4, 0, 0});
    int peak = 0;
    int mixed_peak = 0;
    int first_difference = -1;
    for (int i = 0; i < test_frames({100, 180, 0, 4, 0, 0}); ++i)
    {
        const int a = single.next();
        const int b = second_only.next();
        const int c = mixed.next();
        assert(a == b);
        peak = std::max(peak, std::abs(a));
        mixed_peak = std::max(mixed_peak, std::abs(c));
        if (first_difference < 0 && c != a)
            first_difference = i;
    }
    assert(peak > 32000 && mixed_peak <= peak && first_difference > 0);
    assert(single.next() == 0 && second_only.next() == 0 && mixed.next() == 0);

    const TestConfig decaying{70, 180, 0, 4, 2, 0};
    TestPulse decay(decaying);
    int pulse_peak = 0;
    int decay_peak = 0;
    for (int i = 0; i < test_frames(decaying); ++i)
    {
        const int value = std::abs(decay.next());
        if (i < 4 * kSampleRate / 180)
            pulse_peak = std::max(pulse_peak, value);
        else
            decay_peak = std::max(decay_peak, value);
    }
    assert(pulse_peak > 0 && decay_peak > 0 && decay_peak < pulse_peak);

    const TestConfig braking{70, 180, 0, 4, 0, 2};
    TestPulse brake(braking);
    int normal_tail_peak = 0;
    int brake_peak = 0;
    for (int i = 0; i < test_frames(braking); ++i)
    {
        const int value = std::abs(brake.next());
        if (i < 4 * kSampleRate / 180)
            normal_tail_peak = std::max(normal_tail_peak, value);
        else
            brake_peak = std::max(brake_peak, value);
    }
    assert(normal_tail_peak > 0 && brake_peak > 0 && brake_peak < normal_tail_peak);
    assert(brake.next() == 0);
}

static void check_motion()
{
    FluidMotion idle;
    const int16_t tilted[3] = {8192, -4096, 13568};
    const int16_t no_sample[3] = {};
    assert(idle.sample(no_sample).strength == 0);
    assert(idle.sample(tilted).strength == 0);
    for (int i = 0; i < 128; ++i)
    {
        const int noise = i % 2 == 0 ? 160 : -160;
        const int16_t sample[] = {static_cast<int16_t>(tilted[0] + noise),
                                  static_cast<int16_t>(tilted[1] - noise), tilted[2]};
        assert(idle.sample(sample).strength == 0);
    }

    const int16_t upright[] = {0, 0, 16384};
    const auto impulse = [&upright](int16_t ax, int16_t ay, int16_t az) {
        FluidMotion motion;
        assert(motion.sample(upright).strength == 0);
        const int16_t shock[] = {ax, ay, az};
        const auto pulse = motion.sample(shock);
        assert(pulse.strength > 0);
        assert(motion.sample(shock).strength == 0);
        return pulse;
    };
    const auto light = impulse(6000, 0, 16384);
    const auto heavy = impulse(20000, 0, 16384);
    const auto opposite = impulse(-6000, 0, 16384);
    const auto vertical = impulse(0, 0, 24000);
    assert(heavy.strength > light.strength && heavy.arc == light.arc);
    assert(light.arc == kArcLeft && opposite.arc == kArcRight);
    assert(impulse(0, 6000, 16384).arc == kArcQuadrant);
    assert(impulse(0, -6000, 16384).arc == 3 * kArcQuadrant);
    assert(vertical.arc == kArcRight);
    assert(impulse(INT16_MIN, INT16_MAX, 16384).arc == kArcQuadrant / 2);
    assert(impulse(INT16_MAX, INT16_MIN, 16384).arc == kArcLeft + kArcQuadrant / 2);
}

static void check_boundary_sources()
{
    for (int arc = 0; arc < kArcCount; ++arc)
    {
        int previous_crests = 0;
        for (const int strength : {kMinSplashStrength, 96, kMaxSplashStrength})
        {
            FluidDemo fluid;
            for (int shot = 0; shot < 12; ++shot)
            {
                fluid.splash({arc, strength});
                int volume = 0;
                int crests = 0;
                for (int y = 0; y < kGrid; ++y)
                {
                    for (int x = 0; x < kGrid; ++x)
                    {
                        const int h = fluid.height_at(x, y);
                        const auto neighbors = kNeighbors[y * kGrid + x];
                        assert(neighbors != 0 || h == 0);
                        assert(std::abs(h) <= kHeightLimit);
                        if (h > 0)
                        {
                            assert(neighbors != kAllNeighbors);
                            assert(arc_weight(kArcAxes[arc], 2 * x - kGrid + 1, 2 * y - kGrid + 1,
                                              arc_taper_q4(strength)) > 0);
                            ++crests;
                        }
                        else if (h < 0)
                            assert(neighbors == kAllNeighbors);
                        volume += h;
                    }
                }
                assert(volume == 0 && crests >= 4 && crests <= 20);
                if (shot == 0)
                {
                    assert(crests > previous_crests);
                    previous_crests = crests;
                }
            }
        }
    }
}

static void check_height_interpolation()
{
    std::array<int16_t, kGrid * kGrid> field{};
    std::array<uint16_t, kSize> row{};
    constexpr uint16_t untouched = 0xdead;
    const auto extended_height = [&field](int x, int y) {
        int left = 0, right = kGrid - 1;
        while (!in_pool(left, y))
            ++left;
        while (!in_pool(right, y))
            --right;
        return static_cast<int>(field[y * kGrid + std::clamp(x, left, right)]);
    };
    const auto reference = [&extended_height](int x, int y, int threshold) {
        const int px = x - (kCenterX - kWaterRx);
        const int xq = std::clamp(((2 * px + 1) * kGrid * 128) / (2 * kWaterRx + 1) - 128,
                                  0, (kGrid - 1) * 256);
        const int yq = std::clamp(((2 * y + 1) * kGrid * 128) / (2 * kWaterRy + 1) - 128,
                                  0, (kGrid - 1) * 256);
        const int gx = xq >> 8, gy = yq >> 8;
        const int fx = xq & 255, fy = yq & 255;
        const int gx1 = std::min(gx + 1, kGrid - 1), gy1 = std::min(gy + 1, kGrid - 1);
        const int left = round_q8(extended_height(gx, gy) * (256 - fy) + extended_height(gx, gy1) * fy);
        const int right = round_q8(extended_height(gx1, gy) * (256 - fy) + extended_height(gx1, gy1) * fy);
        return left * (256 - fx) + right * fx >= threshold * 256;
    };
    const auto check = [&] {
        for (int y = 0; y <= 2 * kWaterRy; ++y)
        {
            const int x0 = kCenterX - kWaterSpans[y], x1 = kCenterX + kWaterSpans[y] + 1;
            for (int layer = 0; layer < 4; ++layer)
            {
                std::array<int16_t, kGrid> heights{};
                interpolate_height_row(field.data(), y, heights.data());
                row.fill(untouched);
                draw_height_layer(row.data(), heights.data(), y, layer);
                for (int x = 0; x < kSize; ++x)
                {
                    const bool filled = x >= x0 && x < x1 && reference(x, y, kThresholds[layer]);
                    if (row[x] != (filled ? kColors[layer] : untouched))
                    {
                        std::fprintf(stderr, "mismatch x=%d y=%d layer=%d got=%x expected=%d\\n", x, y, layer,
                                     row[x], filled);
                        std::abort();
                    }
                }
            }
        }
    };
    for (int layer = 0; layer < 4; ++layer)
    {
        for (int offset : {-1, 0, 1})
        {
            for (int y = 0; y < kGrid; ++y)
                for (int x = 0; x < kGrid; ++x)
                    field[y * kGrid + x] = in_pool(x, y) ? kThresholds[layer] + offset : 16000;
            check();
        }
    }
    for (int pattern = 0; pattern < 4; ++pattern)
    {
        for (int y = 0; y < kGrid; ++y)
        {
            for (int x = 0; x < kGrid; ++x)
            {
                const int height = pattern == 0 ? (x - 16) * 100
                                   : pattern == 1 ? (y - 16) * 100
                                   : pattern == 2 ? (x + y - 31) * 100
                                                  : ((x + y) % 2 == 0 ? kHeightLimit : -kHeightLimit);
                field[y * kGrid + x] = in_pool(x, y) ? height : 16000;
            }
        }
        check();
    }

    int crossing[2]{};
    for (int shift = 0; shift < 2; ++shift)
    {
        for (int y = 0; y < kGrid; ++y)
            for (int x = 0; x < kGrid; ++x)
                field[y * kGrid + x] = (x - 16) * 100 + shift * 25;
        row.fill(untouched);
        draw_height_layer(row.data(), field.data(), kWaterRy, 2);
        crossing[shift] = static_cast<int>(std::find(row.begin(), row.end(), kColors[2]) - row.begin());
    }
    assert(crossing[1] < crossing[0]);
    assert(kGridX[crossing[0] - (kCenterX - kWaterRx)].cell ==
           kGridX[crossing[1] - (kCenterX - kWaterRx)].cell);
}

static void check_height_row_cache()
{
    FluidDemo fluid;
    std::vector<uint16_t> before(kSize * kSize);
    std::vector<uint16_t> after(before.size());
    fluid.splash(FluidSplash::manual(false));
    fluid.draw_rows(before.data(), 0, kSize);
    for (int step = 0; step < 40; ++step)
    {
        fluid.step();
        fluid.draw_rows(after.data(), 0, kSize);
        if (after != before)
            return;
    }
    assert(false);
}

static void check_rim(std::vector<uint16_t> &frame)
{
    constexpr uint64_t half_fade_us = (kGlowSteps / 2) << kGlowTickShift;
    std::vector<uint16_t> unlit(frame.size());
    std::vector<uint16_t> fading(frame.size());
    for (int arc : {kArcRight, kArcQuadrant / 2, kArcQuadrant, kArcLeft, 3 * kArcQuadrant})
    {
        int previous_lit = 0;
        for (const int strength : {kMinSplashStrength, 96, kMaxSplashStrength})
        {
            FluidDemo fluid;
            fluid.splash({arc, strength});
            fluid.draw_rows(frame.data(), 0, kSize);
            fluid.advance_rim(half_fade_us);
            fluid.draw_rows(fading.data(), 0, kSize);
            fluid.advance_rim(2 * half_fade_us);
            fluid.draw_rows(unlit.data(), 0, kSize);
            int lit = 0;
            int dimmed = 0;
            for (int y = 0; y < kSize; ++y)
            {
                const int dy = y - kWaterY;
                for (int x = 0; x < kSize; ++x)
                {
                    const int i = y * kSize + x;
                    assert(fading[i] >= unlit[i] && fading[i] <= frame[i]);
                    if (frame[i] == unlit[i])
                        continue;
                    const int dx = x - kCenterX;
                    assert(std::abs(dy) <= kRimRy && std::abs(dx) <= kRimSpans[dy + kRimRy]);
                    assert(std::abs(dy) > kWaterRy || std::abs(dx) > kWaterSpans[dy + kWaterRy]);
                    assert(arc_weight(kArcAxes[arc], dx * kRimRy, dy * kRimRx, arc_taper_q4(strength)) > 0);
                    ++lit;
                    dimmed += fading[i] > unlit[i] && fading[i] < frame[i];
                }
            }
            assert(lit > previous_lit && dimmed > 0);
            previous_lit = lit;
        }
    }

    constexpr int left = kWaterY * kSize + kCenterX - kRimRx;
    constexpr int right = kWaterY * kSize + kCenterX + kRimRx;
    FluidDemo fluid;
    fluid.splash(FluidSplash::manual(false));
    fluid.advance_rim(half_fade_us);
    fluid.splash(FluidSplash::manual(true));
    fluid.draw_rows(frame.data(), 0, kSize);
    assert(kRim < frame[left] && frame[left] < frame[right]);
    fluid.advance_rim(2 * half_fade_us);
    fluid.draw_rows(frame.data(), 0, kSize);
    assert(frame[left] == kRim && frame[right] > kRim);
    fluid.advance_rim(3 * half_fade_us);
    fluid.draw_rows(frame.data(), 0, kSize);
    assert(frame[left] == kRim && frame[right] == kRim);
}

int main(int argc, char **argv)
{
    const bool output_2x = argc == 2 && std::string_view(argv[1]) == "--ppm-2x";
    if (argc != 1 && !output_2x)
    {
        std::fputs("Usage: test_fluid [--ppm-2x]\n", stderr);
        return 2;
    }
    static_assert(FluidDemo::kSize == 116);
    check_motion();
    check_boundary_sources();
    check_reflection();
    check_wall_impacts();
    check_haptic_mixer();
    check_haptic_test_wave();
    check_height_interpolation();
    check_height_row_cache();

    FluidDemo fluid;
    std::vector<uint16_t> whole(kSize * kSize);
    std::vector<uint16_t> bands(whole.size());
    check_rim(whole);
    constexpr int x = (kColumnCuts[0] + kColumnCuts[1]) / 2;
    constexpr int y = kWaterY - layer_rise(3);
    fluid.draw_rows(whole.data(), 0, kSize);
    assert(whole[y * kSize + x] == kColors[1]);
    fluid.splash(FluidSplash::manual(false));
    fluid.draw_rows(whole.data(), 0, kSize);
    assert(whole[y * kSize + x] == kColors[3]);

    bool seen_colors[4]{};
    std::vector<uint16_t> sample_frame;
    for (int step = 0; step <= 40; ++step)
    {
        if (step != 0)
            fluid.step();
        fluid.draw_rows(whole.data(), 0, kSize);
        for (int layer = 0; layer < 4; ++layer)
            seen_colors[layer] |= std::find(whole.begin(), whole.end(), kColors[layer]) != whole.end();
        if (step == 20)
        {
            fluid.advance_rim(20 * FluidDemo::kStepUs);
            fluid.draw_rows(whole.data(), 0, kSize);
            if (output_2x)
                sample_frame = whole;
            for (int band : {1, 7, 20})
            {
                for (int row = 0; row < kSize; row += band)
                    fluid.draw_rows(bands.data() + row * kSize, row, std::min(row + band, kSize));
                assert(whole == bands);
            }
        }
    }
    for (const bool seen : seen_colors)
        assert(seen);

    if (output_2x)
    {
#ifdef _WIN32
        if (_setmode(_fileno(stdout), _O_BINARY) == -1)
            return 1;
#endif
        if (std::fprintf(stdout, "P6\n%d %d\n255\n", 2 * kSize, 2 * kSize) < 0)
            return 1;
        std::array<uint8_t, 2 * kSize * 3> row;
        for (int py = 0; py < kSize; ++py)
        {
            for (int px = 0; px < kSize; ++px)
            {
                const uint16_t color = sample_frame[py * kSize + px];
                const auto r = static_cast<uint8_t>((color >> 11) * 255 / 31);
                const auto g = static_cast<uint8_t>(((color >> 5) & 63) * 255 / 63);
                const auto b = static_cast<uint8_t>((color & 31) * 255 / 31);
                row[6 * px] = row[6 * px + 3] = r;
                row[6 * px + 1] = row[6 * px + 4] = g;
                row[6 * px + 2] = row[6 * px + 5] = b;
            }
            if (std::fwrite(row.data(), 1, row.size(), stdout) != row.size() ||
                std::fwrite(row.data(), 1, row.size(), stdout) != row.size())
                return 1;
        }
        if (std::fflush(stdout) != 0)
            return 1;
    }
    std::fputs("PASS: boundary arcs, reflections, X-axis impacts, haptic pulses, synthesis tests, height interpolation, and banded rendering\n",
               output_2x ? stderr : stdout);
}
