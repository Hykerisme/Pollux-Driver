#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdlib>

namespace fluid_detail
{
constexpr int kGrid = 32;
constexpr int kSize = 116;
constexpr int kCenterX = kSize / 2;
constexpr int kWaterY = 62;
constexpr int kWaterRx = 46;
constexpr int kWaterRy = 33; // round(46 * sin(45°))
constexpr int kRimRx = kWaterRx + (2 * kWaterRx + kGrid / 2) / kGrid;
constexpr int kRimRy = kWaterRy + (2 * kWaterRy + kGrid / 2) / kGrid;
constexpr int layer_rise(int layer)
{
    return (5 * layer + 1) / 2; // Round the original layer offset at half scale.
}
constexpr int kHeightLimit = 8192;
constexpr int kArcCount = 24;
constexpr int kArcQuadrant = kArcCount / 4;
constexpr int kArcRight = 0;
constexpr int kArcLeft = 2 * kArcQuadrant;
constexpr int kMinSplashStrength = 32;
constexpr int kMaxSplashStrength = 160;
constexpr unsigned kGlowBits = 5;
constexpr unsigned kGlowSteps = 1U << kGlowBits;
constexpr unsigned kGlowTickShift = 14;
constexpr unsigned kRimWeightShift = 19; // Half-size radii reduce the projected weights by about four.
constexpr int kThresholds[] = {-500, -160, 160, 420};
constexpr uint8_t kWest = 1, kEast = 2, kNorth = 4, kSouth = 8, kWet = 16;
constexpr uint8_t kAllNeighbors = kWest | kEast | kNorth | kSouth | kWet;

struct ArcAxis
{
    int16_t x, y;
};

constexpr ArcAxis kArcAxes[kArcCount] = {
    {256, 0}, {247, 66}, {222, 128}, {181, 181}, {128, 222}, {66, 247},
    {0, 256}, {-66, 247}, {-128, 222}, {-181, 181}, {-222, 128}, {-247, 66},
    {-256, 0}, {-247, -66}, {-222, -128}, {-181, -181}, {-128, -222}, {-66, -247},
    {0, -256}, {66, -247}, {128, -222}, {181, -181}, {222, -128}, {247, -66},
};

inline int select_arc(int x, int y)
{
    int best = kArcRight;
    int best_dot = x * kArcAxes[best].x + y * kArcAxes[best].y;
    for (int arc = 1; arc < kArcCount; ++arc)
    {
        const int dot = x * kArcAxes[arc].x + y * kArcAxes[arc].y;
        if (dot > best_dot)
        {
            best_dot = dot;
            best = arc;
        }
    }
    return best;
}

constexpr int arc_taper_q4(int strength)
{
    return 80 - (((strength - kMinSplashStrength) * 7) >> 4);
}

inline int arc_weight(ArcAxis axis, int x, int y, int taper_q4)
{
    return axis.x * x + axis.y * y - ((std::abs(axis.x * y - axis.y * x) * taper_q4) >> 4);
}

constexpr uint16_t rgb565(unsigned r, unsigned g, unsigned b)
{
    return static_cast<uint16_t>(((r & 248) << 8) | ((g & 252) << 3) | (b >> 3));
}

constexpr uint16_t kBackground = rgb565(8, 14, 26);
constexpr uint16_t kRim = rgb565(51, 87, 107);
constexpr uint16_t kBasin = rgb565(10, 25, 43);
constexpr uint16_t kColors[] = {rgb565(14, 54, 91), rgb565(18, 113, 151),
                                rgb565(43, 170, 190), rgb565(126, 225, 222)};

constexpr bool in_pool(int x, int y)
{
    if (x < 0 || x >= kGrid || y < 0 || y >= kGrid)
        return false;
    // Keep cells that overlap the disk so the projected rim has no holes.
    const int dx = std::max({kGrid - 2 - 2 * x, 2 * x - kGrid, 0});
    const int dy = std::max({kGrid - 2 - 2 * y, 2 * y - kGrid, 0});
    return dx * dx + dy * dy < kGrid * kGrid;
}

constexpr auto make_neighbors()
{
    std::array<uint8_t, kGrid * kGrid> result{};
    for (int y = 0; y < kGrid; ++y)
    {
        for (int x = 0; x < kGrid; ++x)
        {
            if (in_pool(x, y))
                result[y * kGrid + x] = kWet | (in_pool(x - 1, y) ? kWest : 0) |
                                        (in_pool(x + 1, y) ? kEast : 0) |
                                        (in_pool(x, y - 1) ? kNorth : 0) |
                                        (in_pool(x, y + 1) ? kSouth : 0);
        }
    }
    return result;
}

constexpr auto kNeighbors = make_neighbors();

struct WallCell
{
    uint16_t index, inward;
    int8_t x, y;
};

constexpr int wall_count()
{
    int count = 0;
    for (const auto mask : kNeighbors)
        count += mask != 0 && mask != kAllNeighbors;
    return count;
}

constexpr auto make_wall()
{
    std::array<WallCell, wall_count()> cells{};
    int n = 0;
    for (int i = 0; i < kGrid * kGrid; ++i)
    {
        if (kNeighbors[i] == 0 || kNeighbors[i] == kAllNeighbors)
            continue;
        const int x = 2 * (i % kGrid) - (kGrid - 1);
        const int y = 2 * (i / kGrid) - (kGrid - 1);
        const int inward = i + ((x < 0 ? -x : x) >= (y < 0 ? -y : y)
                                    ? (x > 0 ? -1 : 1)
                                    : (y > 0 ? -kGrid : kGrid));
        cells[n++] = {static_cast<uint16_t>(i), static_cast<uint16_t>(inward),
                      static_cast<int8_t>(x), static_cast<int8_t>(y)};
    }
    return cells;
}

constexpr auto kWall = make_wall();
static_assert([] {
    for (const auto cell : kWall)
        if (kNeighbors[cell.inward] != kAllNeighbors)
            return false;
    return true;
}());

template <int Rx, int Ry>
constexpr auto ellipse_spans()
{
    std::array<uint8_t, 2 * Ry + 1> spans{};
    int x = Rx;
    for (int y = 0; y <= Ry; ++y)
    {
        while (x * x * Ry * Ry + y * y * Rx * Rx > Rx * Rx * Ry * Ry)
            --x;
        spans[Ry - y] = spans[Ry + y] = x;
    }
    return spans;
}

constexpr auto kWaterSpans = ellipse_spans<kWaterRx, kWaterRy>();
constexpr auto kRimSpans = ellipse_spans<kRimRx, kRimRy>();

constexpr auto make_column_cuts()
{
    std::array<int16_t, kGrid + 1> cuts{};
    for (int x = 0; x <= kGrid; ++x)
        cuts[x] = kCenterX - kWaterRx + ((2 * kWaterRx + 1) * x + kGrid / 2 - 1) / kGrid;
    return cuts;
}

struct GridCoord
{
    uint8_t cell, fraction;
};

template <int Size>
constexpr auto make_grid_coords()
{
    std::array<GridCoord, Size> coords{};
    for (int i = 0; i < Size; ++i)
    {
        const int position = std::clamp(((2 * i + 1) * kGrid * 128) / Size - 128, 0, (kGrid - 1) * 256);
        coords[i] = {static_cast<uint8_t>(position >> 8), static_cast<uint8_t>(position & 255)};
    }
    return coords;
}

constexpr auto kColumnCuts = make_column_cuts();
constexpr auto kGridX = make_grid_coords<2 * kWaterRx + 1>();
constexpr auto kGridY = make_grid_coords<2 * kWaterRy + 1>();

constexpr auto make_grid_spans()
{
    std::array<int16_t, kGrid + 1> spans{};
    int x = 0;
    for (int cell = 0; cell <= kGrid; ++cell)
    {
        while (x < static_cast<int>(kGridX.size()) && kGridX[x].cell < cell)
            ++x;
        spans[cell] = static_cast<int16_t>(kCenterX - kWaterRx + x);
    }
    return spans;
}

constexpr auto make_render_cells()
{
    std::array<uint16_t, kGrid * kGrid> cells{};
    for (int y = 0; y < kGrid; ++y)
    {
        int left = 0, right = kGrid - 1;
        while (left < kGrid && !in_pool(left, y))
            ++left;
        while (right > left && !in_pool(right, y))
            --right;
        for (int x = 0; x < kGrid; ++x)
            cells[y * kGrid + x] = static_cast<uint16_t>(y * kGrid + std::clamp(x, left, right));
    }
    return cells;
}

constexpr auto kGridSpans = make_grid_spans();
constexpr auto kRenderCells = make_render_cells();
static_assert([] {
    for (const auto cell : kRenderCells)
        if (!kNeighbors[cell])
            return false;
    return true;
}());

inline void interpolate_height_row(const int16_t *field, int row, int16_t *heights)
{
    const auto y = kGridY[row];
    const int lower = std::min<int>(y.cell + 1, kGrid - 1);
    for (int x = 0; x < kGrid; ++x)
    {
        const int top = field[kRenderCells[y.cell * kGrid + x]];
        const int bottom = field[kRenderCells[lower * kGrid + x]];
        const int value = top * (256 - y.fraction) + bottom * y.fraction;
        heights[x] = static_cast<int16_t>(value >= 0 ? (value + 128) >> 8 : -((-value + 128) >> 8));
    }
}

inline void draw_height_layer(uint16_t *dst, const int16_t *heights, int row, int layer)
{
    const int x0 = kCenterX - kWaterSpans[row];
    const int x1 = kCenterX + kWaterSpans[row] + 1;
    const int threshold = kThresholds[layer];
    int run_start = -1;
    int run_end = -1;
    const auto flush = [&] {
        if (run_start >= 0)
            std::fill(dst + run_start, dst + run_end, kColors[layer]);
        run_start = -1;
    };
    for (int cell = 0; cell < kGrid; ++cell)
    {
        const int from = std::max<int>(x0, kGridSpans[cell]);
        const int to = std::min<int>(x1, kGridSpans[cell + 1]);
        int fill_from = from;
        int fill_to = from;
        if (from < to)
        {
            const int left = heights[cell];
            const int right = heights[std::min(cell + 1, kGrid - 1)];
            if (left >= threshold && right >= threshold)
                fill_to = to;
            else if ((left >= threshold) != (right >= threshold))
            {
                const auto above_threshold = [&](int x) {
                    const int fraction = kGridX[x - (kCenterX - kWaterRx)].fraction;
                    return left * 256 + (right - left) * fraction >= threshold * 256;
                };
                const bool fill_at_from = above_threshold(from);
                const bool fill_at_to = above_threshold(to - 1);
                if (fill_at_from && fill_at_to)
                    fill_to = to;
                else if (fill_at_from != fill_at_to)
                {
                    int lo = from, hi = to;
                    while (lo < hi)
                    {
                        const int mid = (lo + hi) / 2;
                        if (above_threshold(mid) == fill_at_from)
                            lo = mid + 1;
                        else
                            hi = mid;
                    }
                    fill_from = fill_at_from ? from : lo;
                    fill_to = fill_at_from ? lo : to;
                }
            }
        }
        if (fill_from < fill_to)
        {
            if (run_start < 0)
            {
                run_start = fill_from;
                run_end = fill_to;
            }
            else if (fill_from <= run_end)
                run_end = fill_to;
            else
            {
                flush();
                run_start = fill_from;
                run_end = fill_to;
            }
        }
        else
            flush();
    }
    flush();
}

inline int round_q8(int value)
{
    return value >= 0 ? (value + 128) >> 8 : -((-value + 128) >> 8);
}

inline int16_t limit_height(int height)
{
    return static_cast<int16_t>(std::clamp(height, -kHeightLimit, kHeightLimit));
}

inline uint16_t light_rim(uint16_t base, unsigned alpha)
{
    constexpr uint16_t glow = rgb565(158, 255, 247);
    constexpr unsigned rb = 0xf81f, g = 0x07e0;
    const unsigned keep = kGlowSteps - alpha;
    return ((((base & rb) * keep + (glow & rb) * alpha) >> kGlowBits) & rb) |
           ((((base & g) * keep + (glow & g) * alpha) >> kGlowBits) & g);
}

inline void fill_span(uint16_t *row, int half_span, uint16_t color)
{
    std::fill(row + kCenterX - half_span, row + kCenterX + half_span + 1, color);
}
}

struct FluidSplash
{
    int arc;
    int strength;

    static constexpr FluidSplash manual(bool right)
    {
        return {right ? fluid_detail::kArcRight : fluid_detail::kArcLeft, 96};
    }
};

struct FluidImpact
{
    int x;
    int y;

    int strength() const { return std::abs(x) + std::abs(y); }
};

class FluidMotion
{
public:
    FluidSplash sample(const int16_t (&accel)[3])
    {
        constexpr int kGravityScale = 16;
        constexpr int kDeadband = 1280;
        constexpr int kCooldownSamples = 12;
        if (!seeded_)
        {
            if (std::max({std::abs(accel[0]), std::abs(accel[1]), std::abs(accel[2])}) < 8192)
                return {};
            for (int axis = 0; axis < 3; ++axis)
                gravity_[axis] = accel[axis] * kGravityScale;
            seeded_ = true;
            return {};
        }

        int peak = 0;
        for (int axis = 0; axis < 3; ++axis)
        {
            const int linear = accel[axis] - (gravity_[axis] >> 4);
            gravity_[axis] += linear;
            motion_[axis] += (linear - motion_[axis]) / 4;
            peak = std::max(peak, std::abs(motion_[axis]));
        }
        if (cooldown_ > 0)
            --cooldown_;
        if (cooldown_ > 0 || peak <= kDeadband)
            return {};
        cooldown_ = kCooldownSamples;

        const int x = -motion_[0];
        const int y = motion_[1];
        const int arc = std::max(std::abs(x), std::abs(y)) >= 512 ? fluid_detail::select_arc(x, y) : last_arc_;
        last_arc_ = arc;
        return {arc, std::min(fluid_detail::kMaxSplashStrength, fluid_detail::kMinSplashStrength + (peak - kDeadband) / 32)};
    }

private:
    int gravity_[3]{};
    int motion_[3]{};
    int cooldown_ = 0;
    int last_arc_ = fluid_detail::kArcRight;
    bool seeded_ = false;
};

class FluidDemo
{
public:
    static constexpr int kGrid = fluid_detail::kGrid;
    static constexpr int kSize = fluid_detail::kSize;
    static constexpr int kStepUs = 12500;

    void splash(FluidSplash pulse)
    {
        using namespace fluid_detail;
        invalidate_height_rows();
        const auto axis = kArcAxes[pulse.arc];
        const int taper = arc_taper_q4(pulse.strength);
        for (const auto cell : kWall)
        {
            const int weight = arc_weight(axis, cell.x, cell.y, taper);
            if (weight <= 0)
                continue;

            // Pair each wall crest with an inner trough to keep the added volume at zero.
            const int requested = (weight * pulse.strength) >> 9;
            for (auto &field : heights_)
            {
                const int delta = std::min({requested, kHeightLimit - field[cell.index], kHeightLimit + field[cell.inward]});
                field[cell.index] += delta;
                field[cell.inward] -= delta;
            }
        }
        rim_[pulse.arc] = {kGlowSteps, static_cast<uint8_t>(taper)};
        launch_guard_[pulse.arc] = kLaunchGuardSteps;
    }

    void advance_rim(int64_t now_us)
    {
        using namespace fluid_detail;
        const auto tick = static_cast<uint64_t>(now_us) >> kGlowTickShift;
        const auto elapsed = tick - rim_tick_;
        if (elapsed == 0)
            return;
        rim_tick_ = tick;
        const auto fade = static_cast<int>(std::min<uint64_t>(elapsed, kGlowSteps));
        for (auto &arc : rim_)
            arc.life = std::max(0, static_cast<int>(arc.life) - fade);
    }

    FluidImpact step()
    {
        using namespace fluid_detail;
        const auto &current = heights_[plane_];
        auto &previous = heights_[plane_ ^ 1];
        for (int i = 0; i < kGrid * kGrid; ++i)
        {
            const uint8_t neighbors = kNeighbors[i];
            if (neighbors == 0)
                continue;
            const int h = current[i];
            // A missing neighbor has height h: zero normal flux at the wall.
            int lap = 0;
            if (neighbors & kWest)
                lap += current[i - 1] - h;
            if (neighbors & kEast)
                lap += current[i + 1] - h;
            if (neighbors & kNorth)
                lap += current[i - kGrid] - h;
            if (neighbors & kSouth)
                lap += current[i + kGrid] - h;
            const int delta = (h - previous[i]) * 250 + lap * 64;
            previous[i] = limit_height(h + round_q8(delta));
        }
        const auto impact = wall_impact(current, previous);
        plane_ ^= 1;
        invalidate_height_rows();
        return impact;
    }

    int height_at(int x, int y) const
    {
        return heights_[plane_][y * kGrid + x];
    }

    void draw_rows(uint16_t *dst, int row0, int row1) const
    {
        using namespace fluid_detail;
        uint8_t lit_arcs[kArcCount];
        int lit_count = 0;
        for (int arc = 0; arc < kArcCount; ++arc)
            if (rim_[arc].life != 0)
                lit_arcs[lit_count++] = arc;

        for (int y = row0; y < row1; ++y, dst += kSize)
        {
            std::fill_n(dst, kSize, kBackground);
            const int rim_row = y - kWaterY + kRimRy;
            const bool within_rim = rim_row >= 0 && rim_row <= 2 * kRimRy;
            if (within_rim)
                fill_span(dst, kRimSpans[rim_row], kRim);
            const int basin_row = y - kWaterY + kWaterRy;
            const bool within_basin = basin_row >= 0 && basin_row <= 2 * kWaterRy;
            if (within_basin)
                fill_span(dst, kWaterSpans[basin_row], kBasin);
            for (int layer = 0; layer < 4; ++layer)
            {
                const int row = basin_row + layer_rise(layer);
                if (row < 0 || row > 2 * kWaterRy)
                    continue;
                const int16_t *height_row = interpolated_height_row(row);
                draw_height_layer(dst, height_row, row, layer);
            }
            if (lit_count != 0 && within_rim)
            {
                const int outer = kRimSpans[rim_row];
                const int inner = within_basin ? kWaterSpans[basin_row] : -1;
                const int dy = (y - kWaterY) * kRimRx;
                const auto light_span = [&](int from, int to) {
                    for (int x = from; x <= to; ++x)
                    {
                        int brightness = 0;
                        for (int i = 0; i < lit_count; ++i)
                        {
                            const int arc = lit_arcs[i];
                            const auto glow = rim_[arc];
                            const int weight = arc_weight(kArcAxes[arc], x * kRimRy, dy, glow.taper_q4);
                            brightness = std::max(brightness, weight * glow.life);
                        }
                        const unsigned alpha = brightness >> kRimWeightShift;
                        if (alpha != 0)
                        {
                            auto &pixel = dst[kCenterX + x];
                            pixel = light_rim(pixel, alpha);
                        }
                    }
                };
                if (inner < 0)
                    light_span(-outer, outer);
                else
                {
                    light_span(-outer, -inner - 1);
                    light_span(inner + 1, outer);
                }
            }
        }
    }

private:
    void invalidate_height_rows() const
    {
        std::fill(height_row_valid_, height_row_valid_ + 2 * fluid_detail::kWaterRy + 1, false);
    }

    const int16_t *interpolated_height_row(int row) const
    {
        if (!height_row_valid_[row])
        {
            fluid_detail::interpolate_height_row(heights_[plane_], row, height_rows_[row]);
            height_row_valid_[row] = true;
        }
        return height_rows_[row];
    }

    FluidImpact wall_impact(const int16_t *current, const int16_t *next)
    {
        using namespace fluid_detail;
        ArcAxis emitting[kArcCount];
        int count = 0;
        for (int arc = 0; arc < kArcCount; ++arc)
        {
            if (launch_guard_[arc] != 0)
            {
                --launch_guard_[arc];
                emitting[count++] = kArcAxes[arc];
            }
        }

        int force_x = 0, force_y = 0;
        for (const auto cell : kWall)
        {
            const int h = current[cell.index];
            const int rise = std::min<int>(next[cell.index], next[cell.index] - h);
            const int inward_drop = current[cell.inward] - h;
            const int pressure = std::min(rise, inward_drop);
            if (pressure <= 0)
                continue;

            // The launch half of the pool is still settling after injection, not a new wall hit.
            int src = 0;
            for (; src < count; ++src)
                if (emitting[src].x * cell.x + emitting[src].y * cell.y > 0)
                    break;
            if (src == count)
            {
                force_x -= cell.x * pressure; // Screen X is opposite IMU X.
                force_y += cell.y * pressure;
            }
        }

        impact_ = {(impact_.x + force_x / kGrid) / 2, (impact_.y + force_y / kGrid) / 2};
        return impact_;
    }

    struct RimArc
    {
        uint8_t life, taper_q4;
    };

    static constexpr unsigned kLaunchGuardSteps = 44;
    int16_t heights_[2][kGrid * kGrid]{};
    mutable int16_t height_rows_[2 * fluid_detail::kWaterRy + 1][kGrid]{};
    mutable bool height_row_valid_[2 * fluid_detail::kWaterRy + 1]{};
    RimArc rim_[fluid_detail::kArcCount]{};
    uint8_t launch_guard_[fluid_detail::kArcCount]{};
    uint64_t rim_tick_ = 0;
    unsigned plane_ = 0;
    FluidImpact impact_{};
};
