#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>

namespace lsm6dsv16x_sflp
{

struct Quaternion
{
    float x;
    float y;
    float z;
    float w;
};

inline float binary16_to_float(uint16_t value)
{
    const uint32_t sign = static_cast<uint32_t>(value & 0x8000U) << 16;
    uint32_t exponent = (value >> 10) & 0x1FU;
    uint32_t mantissa = value & 0x03FFU;
    uint32_t bits;

    if (exponent == 0)
    {
        if (mantissa == 0)
        {
            bits = sign;
        }
        else
        {
            int shift = 0;
            while ((mantissa & 0x0400U) == 0)
            {
                mantissa <<= 1;
                ++shift;
            }
            mantissa &= 0x03FFU;
            bits = sign | (static_cast<uint32_t>(113 - shift) << 23) | (mantissa << 13);
        }
    }
    else if (exponent == 0x1FU)
    {
        bits = sign | 0x7F800000U | (mantissa << 13);
    }
    else
    {
        bits = sign | ((exponent + 112U) << 23) | (mantissa << 13);
    }

    float result;
    std::memcpy(&result, &bits, sizeof(result));
    return result;
}

inline bool decode_game_rotation(const uint8_t record[7], Quaternion &out)
{
    if ((record[0] & 0xF8U) != 0x98U)
        return false;

    const auto half = [record](int offset) {
        return static_cast<uint16_t>(record[offset]) |
               (static_cast<uint16_t>(record[offset + 1]) << 8);
    };
    float x = binary16_to_float(half(1));
    float y = binary16_to_float(half(3));
    float z = binary16_to_float(half(5));
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
        return false;

    float norm2 = x * x + y * y + z * z;
    if (!std::isfinite(norm2))
        return false;
    if (norm2 > 1.0f)
    {
        const float scale = 1.0f / std::sqrt(norm2);
        x *= scale;
        y *= scale;
        z *= scale;
        norm2 = 1.0f;
    }

    out = {x, y, z, std::sqrt(1.0f - norm2)};
    return true;
}

} // namespace lsm6dsv16x_sflp
