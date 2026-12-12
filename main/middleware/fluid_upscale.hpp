#pragma once

#include <array>
#include <cstdint>

#if defined(ESP_PLATFORM)
#include "sdkconfig.h"
#endif

namespace fluid_upscale
{
constexpr int kSourceSize = 116;
constexpr int kPanelSize = 466;
constexpr int kRowBytes = 2 * kPanelSize;
constexpr int kStripeAlignment = 4;

namespace detail
{
constexpr int kScale = 4;
constexpr int kExtra = kPanelSize - kScale * kSourceSize;
constexpr int kHalf = kPanelSize / 2;
constexpr int kCenterBegin = kScale * (kSourceSize / 2 - 1);
constexpr int kCenterEnd = kPanelSize - kCenterBegin;
static_assert(kExtra == 2 && kRowBytes % 16 == 4);

constexpr int source_index(int p)
{
    return p < kHalf ? (p < kCenterBegin ? p / kScale : kSourceSize / 2 - 1)
                     : kSourceSize - 1 - source_index(kPanelSize - 1 - p);
}

constexpr auto circle_left()
{
    std::array<uint16_t, kHalf> left{};
    int x = kHalf - 1;
    for (int y = 0; y < kHalf; ++y)
    {
        const int dy = kPanelSize - 1 - 2 * y;
        while (x > 0)
        {
            const int dx = kPanelSize + 1 - 2 * x;
            if (dx * dx + dy * dy > kPanelSize * kPanelSize)
                break;
            --x;
        }
        left[y] = static_cast<uint16_t>(x);
    }
    return left;
}
inline constexpr auto kCircleLeft = circle_left();

inline void store_pixels(unsigned char *out, uint16_t rgb, int count)
{
    const auto hi = static_cast<unsigned char>(rgb >> 8);
    const auto lo = static_cast<unsigned char>(rgb);
    for (int i = 0; i < count; ++i)
    {
        *out++ = hi;
        *out++ = lo;
    }
}

struct Scalar
{
    static constexpr bool kVector = false;
};

struct VectorStats
{
    uint32_t writes = 0;
    uint32_t covered_pixels = 0;
};

// The ESP32-S3 GCC TIE ABI reserves q0 from compiler allocation; keep each use self-contained.
#if defined(CONFIG_IDF_TARGET_ESP32S3) && defined(__XTENSA__) && !defined(FLUID_UPSCALE_DISABLE_S3_SIMD)
template<class Stats>
struct S3Simd
{
    static constexpr bool kVector = true;

    Stats *stats;

    inline void operator()(unsigned char *out, uint16_t a, uint16_t b) const
    {
        const uint16_t wire_a = __builtin_bswap16(a);
        if (a == b)
        {
            const uint16_t *color = &wire_a;
            asm volatile("ee.vldbc.16 q0, %[color]\n\t"
                         "ee.vst.128.ip q0, %[out], 0"
                         : [color] "+&r"(color) : [out] "r"(out) : "memory");
        }
        else
        {
            const uint32_t x = wire_a * 0x00010001u;
            const uint32_t y = __builtin_bswap16(b) * 0x00010001u;
            asm volatile("ee.movi.32.q q0, %[x], 0\n\t"
                         "ee.movi.32.q q0, %[x], 1\n\t"
                         "ee.movi.32.q q0, %[y], 2\n\t"
                         "ee.movi.32.q q0, %[y], 3\n\t"
                         "ee.vst.128.ip q0, %[out], 0"
                         : : [out] "r"(out), [x] "r"(x), [y] "r"(y) : "memory");
        }
        if (stats != nullptr)
        {
            stats->writes++;
            stats->covered_pixels += 8;
        }
    }
};
#endif

template<class Writer>
inline void regular_span(const uint16_t *src, unsigned char *row, int x, int end, int offset, Writer writer)
{
    int column = (x - offset) / kScale;
    int phase = (x - offset) % kScale;
    auto *out = row + 2 * x;
    while (x < end)
    {
        if constexpr (Writer::kVector)
        {
#if defined(FLUID_UPSCALE_VECTOR_ONLY)
            if (end - x >= 8 && (reinterpret_cast<uintptr_t>(out) & 15u) == 0)
            {
                writer(out, src[column], src[column + 1]);
                x += 8;
                out += 16;
                column += 2;
                phase = 0;
                continue;
            }
#else
            if (phase == 0 && end - x >= 8 && (reinterpret_cast<uintptr_t>(out) & 15u) == 0)
            {
                writer(out, src[column], src[column + 1]);
                x += 8;
                out += 16;
                column += 2;
                continue;
            }
#endif
        }
#if defined(FLUID_UPSCALE_VECTOR_ONLY)
        const int remaining = kScale - phase;
        const int count = remaining < end - x ? remaining : end - x;
        x += count;
        out += 2 * count;
        if (count == remaining)
            ++column;
        phase = 0;
#else
#if defined(FLUID_UPSCALE_VECTOR_ONLY)
        const int remaining = kScale - phase;
        const int count = remaining < end - x ? remaining : end - x;
        x += count;
        out += 2 * count;
        if (count == remaining)
            ++column;
        phase = 0;
#else
        const int remaining = kScale - phase;
        const int count = remaining < end - x ? remaining : end - x;
        store_pixels(out, src[column], count);
        x += count;
        out += 2 * count;
        if (count == remaining)
            ++column;
        phase = 0;
#endif
#endif
    }
}

template<class Writer>
inline bool upscale(const uint16_t *src, void *dst, int y, int rows, int row_stride, Writer writer,
                    const uint16_t *background = nullptr)
{
    if (y < 0 || y > kPanelSize || rows < 0 || rows > kPanelSize - y)
        return false;
    if (rows == 0)
        return true;
    if (!src || !dst || row_stride < kRowBytes || (row_stride & 1) != 0 || y % kStripeAlignment != 0 ||
        (rows % kStripeAlignment != 0 && y + rows != kPanelSize))
        return false;

    auto *row = static_cast<unsigned char *>(dst);
    for (int end = y + rows; y < end; ++y, row += row_stride)
    {
        const int left = kCircleLeft[y < kHalf ? y : kPanelSize - 1 - y];
        const int right = kPanelSize - left;
        if (background != nullptr)
        {
#if defined(FLUID_UPSCALE_VECTOR_ONLY)
            store_pixels(row, *background, kPanelSize);
#else
            store_pixels(row, *background, left);
            store_pixels(row + 2 * right, *background, kPanelSize - right);
#endif
        }
        const auto *src_row = src + source_index(y) * kSourceSize;
        if (left < kCenterBegin)
            regular_span(src_row, row, left, kCenterBegin, 0, writer);
        const int middle = left > kCenterBegin ? left : kCenterBegin;
        store_pixels(row + 2 * middle, src_row[kSourceSize / 2 - 1], kHalf - middle);
        store_pixels(row + 2 * kHalf, src_row[kSourceSize / 2], kHalf - middle);
        if (right > kCenterEnd)
            regular_span(src_row, row, kCenterEnd, right, kExtra, writer);
    }
    return true;
}
} // namespace detail

inline bool upscale_stripe(const uint16_t *src, void *dst, int y, int rows, int row_stride = kRowBytes, detail::VectorStats *stats = nullptr)
{
#if defined(FLUID_UPSCALE_DISABLE_S3_SIMD)
    return detail::upscale(src, dst, y, rows, row_stride, detail::Scalar{});
#elif defined(CONFIG_IDF_TARGET_ESP32S3) && defined(__XTENSA__)
    return detail::upscale(src, dst, y, rows, row_stride, detail::S3Simd<detail::VectorStats>{stats});
#else
    (void)stats;
    return detail::upscale(src, dst, y, rows, row_stride, detail::Scalar{});
#endif
}

inline bool upscale_stripe_with_background(const uint16_t *src, void *dst, int y, int rows,
                                           uint16_t background, int row_stride = kRowBytes,
                                           detail::VectorStats *stats = nullptr)
{
#if defined(FLUID_UPSCALE_DISABLE_S3_SIMD)
    return detail::upscale(src, dst, y, rows, row_stride, detail::Scalar{}, &background);
#elif defined(CONFIG_IDF_TARGET_ESP32S3) && defined(__XTENSA__)
    return detail::upscale(src, dst, y, rows, row_stride,
                           detail::S3Simd<detail::VectorStats>{stats}, &background);
#else
    (void)stats;
    return detail::upscale(src, dst, y, rows, row_stride, detail::Scalar{}, &background);
#endif
}
} // namespace fluid_upscale
