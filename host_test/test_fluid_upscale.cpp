#include "../main/middleware/fluid_upscale.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <random>
#include <vector>

namespace
{
constexpr int S = 116, P = 466, RowBytes = P * 2;
constexpr unsigned char Guard = 0xa5;
using Canvas = std::vector<uint16_t>;
using Bytes = std::vector<unsigned char>;

int coordinate(int p)
{
    if (p < 228)
        return p / 4;
    if (p >= 238)
        return (p - 2) / 4;
    return p < 233 ? 57 : 58;
}

bool inside(int x, int y)
{
    const int dx = 2 * x - 465, dy = 2 * y - 465;
    return dx * dx + dy * dy <= P * P;
}

void require(bool ok, const char *message)
{
    if (!ok)
    {
        std::fprintf(stderr, "%s\n", message);
        std::exit(1);
    }
}

struct CheckVector
{
    static constexpr bool kVector = true;
    int &same;
    int &different;

    void operator()(unsigned char *out, uint16_t a, uint16_t b) const
    {
        require((reinterpret_cast<uintptr_t>(out) & 15u) == 0, "unaligned vector store");
        ++(a == b ? same : different);
        for (int lane = 0; lane < 8; ++lane)
        {
            const auto color = lane < 4 ? a : b;
            out[2 * lane] = static_cast<unsigned char>(color >> 8);
            out[2 * lane + 1] = static_cast<unsigned char>(color);
        }
    }
};

Bytes check_stripe(const Canvas &src, int y, int rows, unsigned residue, int vector_kind = 0)
{
    Bytes bytes(rows * RowBytes + 32, Guard);
    const auto addr = reinterpret_cast<uintptr_t>(bytes.data() + 1);
    const int start = 1 + ((residue - addr) & 15u);
    auto *out = bytes.data() + start;
    require(fluid_upscale::upscale_stripe(src.data(), out, y, rows), "valid stripe rejected");
    for (int j = 0; j < rows; ++j)
        for (int x = 0; x < P; ++x)
        {
            const auto expected = inside(x, y + j) ? src[coordinate(y + j) * S + coordinate(x)] : 0xa5a5;
            const int offset = j * RowBytes + 2 * x;
            if (out[offset] != (expected >> 8) || out[offset + 1] != (expected & 0xff))
            {
                std::fprintf(stderr, "pixel mismatch at (%d, %d), stripe [%d, %d), residue %u\n",
                             x, y + j, y, y + rows, residue);
                std::exit(1);
            }
        }
    require(std::all_of(bytes.begin(), bytes.begin() + start, [](auto b) { return b == Guard; }) &&
            std::all_of(bytes.begin() + start + rows * RowBytes, bytes.end(), [](auto b) { return b == Guard; }),
            "stripe overrun");

    Bytes vector_bytes(bytes.size(), Guard);
    const auto vector_addr = reinterpret_cast<uintptr_t>(vector_bytes.data() + 1);
    const int vector_start = 1 + ((residue - vector_addr) & 15u);
    auto *vector_out = vector_bytes.data() + vector_start;
    int same = 0, different = 0;
    require(fluid_upscale::detail::upscale(src.data(), vector_out, y, rows, RowBytes, CheckVector{same, different}),
            "vector stripe rejected");
    require(std::equal(out, out + rows * RowBytes, vector_out), "vector path differs from scalar");
    require(std::all_of(vector_bytes.begin(), vector_bytes.begin() + vector_start, [](auto b) { return b == Guard; }) &&
            std::all_of(vector_bytes.begin() + vector_start + rows * RowBytes, vector_bytes.end(),
                        [](auto b) { return b == Guard; }), "vector stripe overrun");
    if (residue % 4 != 0)
        require(same + different == 0, "incompatible grid phase used vector store");
    else if (vector_kind == 1)
        require(same > 0 && different == 0, "broadcast cases not exercised");
    else if (vector_kind == 2)
        require(different > 0, "mixed-color cases not exercised");
    return Bytes(out, out + rows * RowBytes);
}

Bytes check_background_stripe(const Canvas &src, int y, int rows, unsigned residue,
                             uint16_t background, int stride = RowBytes)
{
    Bytes reference(rows * stride + 64, Guard);
    Bytes actual(rows * stride + 64, Guard);
#if !defined(FLUID_UPSCALE_VECTOR_ONLY)
    Bytes vector_bytes(rows * stride + 64, Guard);
#endif
    const auto aligned_start = [residue](Bytes &bytes) {
        const auto addr = reinterpret_cast<uintptr_t>(bytes.data() + 1);
        return 1 + ((residue - addr) & 15u);
    };
    const int reference_start = aligned_start(reference);
    const int actual_start = aligned_start(actual);
#if !defined(FLUID_UPSCALE_VECTOR_ONLY)
    const int vector_start = aligned_start(vector_bytes);
#endif
    const auto initialize_background = [&](Bytes &bytes, int start) {
        for (int j = 0; j < rows; ++j)
            for (int x = 0; x < P; ++x)
            {
                const size_t offset = static_cast<size_t>(start) +
                                      static_cast<size_t>(j) * stride + 2 * x;
                bytes[offset] = static_cast<unsigned char>(background >> 8);
                bytes[offset + 1] = static_cast<unsigned char>(background);
            }
    };
    initialize_background(reference, reference_start);
    initialize_background(actual, actual_start);
#if !defined(FLUID_UPSCALE_VECTOR_ONLY)
    initialize_background(vector_bytes, vector_start);
#endif

    require(fluid_upscale::upscale_stripe(src.data(), reference.data() + reference_start,
                                          y, rows, stride), "background reference rejected");
    require(fluid_upscale::upscale_stripe_with_background(src.data(), actual.data() + actual_start,
                                                          y, rows, background, stride),
            "background stripe rejected");
#if !defined(FLUID_UPSCALE_VECTOR_ONLY)
    int same = 0, different = 0;
    require(fluid_upscale::detail::upscale(src.data(), vector_bytes.data() + vector_start,
                                           y, rows, stride, CheckVector{same, different},
                                           &background), "background vector stripe rejected");
#endif

    for (int j = 0; j < rows; ++j)
    {
        const size_t offset = static_cast<size_t>(j) * stride;
        require(std::equal(reference.begin() + reference_start + offset,
                           reference.begin() + reference_start + offset + stride,
                           actual.begin() + actual_start + offset),
                "background stripe differs from full-fill reference");
#if !defined(FLUID_UPSCALE_VECTOR_ONLY)
        require(std::equal(reference.begin() + reference_start + offset,
                           reference.begin() + reference_start + offset + stride,
                           vector_bytes.begin() + vector_start + offset),
                "background vector stripe differs from reference");
#endif
    }
    require(std::all_of(reference.begin(), reference.begin() + reference_start,
                        [](auto b) { return b == Guard; }) &&
            std::all_of(actual.begin(), actual.begin() + actual_start,
                        [](auto b) { return b == Guard; }), "background stripe wrote before destination");
#if !defined(FLUID_UPSCALE_VECTOR_ONLY)
    require(std::all_of(vector_bytes.begin(), vector_bytes.begin() + vector_start,
                        [](auto b) { return b == Guard; }), "background vector wrote before destination");
#endif
    require(std::all_of(reference.begin() + reference_start + rows * stride, reference.end(),
                        [](auto b) { return b == Guard; }) &&
            std::all_of(actual.begin() + actual_start + rows * stride, actual.end(),
                        [](auto b) { return b == Guard; }), "background stripe wrote after destination");
#if !defined(FLUID_UPSCALE_VECTOR_ONLY)
    require(std::all_of(vector_bytes.begin() + vector_start + rows * stride, vector_bytes.end(),
                        [](auto b) { return b == Guard; }), "background vector wrote after destination");
#endif
    return Bytes(actual.begin() + actual_start, actual.begin() + actual_start + rows * stride);
}
} // namespace

int main()
{
#if defined(FLUID_UPSCALE_VECTOR_ONLY)
    Canvas canvas(S * S, 0x1234);
    check_background_stripe(canvas, 0, P, 0, 0x5678);
    std::puts("fluid_upscale vector-only background: test passed");
    return 0;
#else
    Canvas canvas(S * S);
    for (uint16_t color : {0x0000, 0xffff, 0xf800, 0x07e0, 0x001f})
    {
        std::fill(canvas.begin(), canvas.end(), color);
        check_stripe(canvas, 0, P, 0, 1);
    }

    std::mt19937 rng(0x3563u);
    for (auto &pixel : canvas)
        pixel = static_cast<uint16_t>(rng());
    const auto full = check_stripe(canvas, 0, P, 0, 2);
    for (unsigned residue = 1; residue < 16; ++residue)
        check_stripe(canvas, 0, P, residue, 2);

    for (uint16_t background : {0x0000, 0xffff, 0x1234})
    {
        const auto background_full = check_background_stripe(canvas, 0, P, 0, background);
        check_background_stripe(canvas, 0, P, 7, background);
        for (int y = 0; y < P;)
        {
            const int rows = std::min(40, P - y);
            const auto stripe = check_background_stripe(canvas, y, rows, rng() % 16, background);
            require(std::equal(stripe.begin(), stripe.end(),
                               background_full.begin() + static_cast<size_t>(y) * RowBytes),
                    "background stripe differs from full frame");
            y += rows;
        }
    }
    check_background_stripe(canvas, 0, 4, 5, 0x1234, RowBytes + 12);

    // Same buffer convention as the app: 40 rows, then 26 at the bottom.
    // Also test other four-row partitions and the smallest two-row tail.
    for (int partition = 0; partition < 3; ++partition)
        for (int y = 0; y < P;)
        {
            const int step = partition == 0 ? 40 : partition == 1 ? 4 * (1 + rng() % 14) : 4;
            const int rows = std::min(step, P - y);
            const auto stripe = check_stripe(canvas, y, rows, rng() % 16);
            require(std::equal(stripe.begin(), stripe.end(), full.begin() + y * RowBytes),
                    "stripe differs from full frame");
            y += rows;
        }

    std::reverse(canvas.begin(), canvas.end());
    const auto rotated = check_stripe(canvas, 0, P, 0);
    for (int p = 0; p < P * P; ++p)
    {
        const int a = 2 * p, b = 2 * (P * P - 1 - p);
        require(full[a] == rotated[b] && full[a + 1] == rotated[b + 1], "asymmetric pixel mapping");
    }

    Bytes padded(4 * (RowBytes + 12), Guard);
    require(fluid_upscale::upscale_stripe(canvas.data(), padded.data(), 0, 4, RowBytes + 12),
            "padded stripe rejected");
    for (int j = 0; j < 4; ++j)
    {
        for (int x = 0; x < P; ++x)
        {
            const auto expected = inside(x, j) ? canvas[coordinate(j) * S + coordinate(x)] : 0xa5a5;
            const int offset = j * (RowBytes + 12) + 2 * x;
            require(padded[offset] == (expected >> 8) && padded[offset + 1] == (expected & 0xff),
                    "padded stripe pixel mismatch");
        }
        require(std::all_of(padded.begin() + j * (RowBytes + 12) + RowBytes,
                            padded.begin() + (j + 1) * (RowBytes + 12),
                            [](unsigned char b) { return b == Guard; }), "padded row overrun");
    }

    Bytes untouched(4 * RowBytes, Guard);
    for (int y : {-1, 1, P, P + 1, std::numeric_limits<int>::max()})
    {
        require(!fluid_upscale::upscale_stripe(canvas.data(), untouched.data(), y, 4), "invalid start accepted");
        require(!fluid_upscale::upscale_stripe_with_background(canvas.data(), untouched.data(), y, 4, 0x1234),
                "background invalid start accepted");
    }
    for (int rows : {-1, 1, 2, 3, 5, std::numeric_limits<int>::max()})
    {
        require(!fluid_upscale::upscale_stripe(canvas.data(), untouched.data(), 0, rows), "invalid length accepted");
        require(!fluid_upscale::upscale_stripe_with_background(canvas.data(), untouched.data(), 0, rows, 0x1234),
                "background invalid length accepted");
    }
    require(!fluid_upscale::upscale_stripe_with_background(canvas.data(), untouched.data(), 0, 4,
                                                          0x1234, RowBytes - 2),
            "background short stride accepted");
    require(!fluid_upscale::upscale_stripe_with_background(canvas.data(), untouched.data(), 0, 4,
                                                          0x1234, RowBytes + 1),
            "background odd stride accepted");
    require(!fluid_upscale::upscale_stripe(nullptr, untouched.data(), 0, 4), "null source accepted");
    require(!fluid_upscale::upscale_stripe_with_background(nullptr, untouched.data(), 0, 4, 0x1234),
            "background null source accepted");
    require(!fluid_upscale::upscale_stripe(canvas.data(), nullptr, 0, 4), "null destination accepted");
    require(!fluid_upscale::upscale_stripe_with_background(canvas.data(), nullptr, 0, 4, 0x1234),
            "background null destination accepted");
    require(fluid_upscale::upscale_stripe(nullptr, nullptr, P, 0), "empty stripe rejected");
    require(fluid_upscale::upscale_stripe_with_background(nullptr, nullptr, P, 0, 0x1234),
            "empty background stripe rejected");
    require(std::all_of(untouched.begin(), untouched.end(), [](unsigned char b) { return b == Guard; }),
            "invalid call wrote output");
    std::puts("fluid_upscale: all tests passed");
#endif
}
