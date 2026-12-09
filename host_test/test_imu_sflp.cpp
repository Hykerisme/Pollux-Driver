#include "../main/drivers/lsm6dsv16x_sflp.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>

int main()
{
    using lsm6dsv16x_sflp::Quaternion;
    using lsm6dsv16x_sflp::binary16_to_float;
    using lsm6dsv16x_sflp::decode_game_rotation;

    assert(binary16_to_float(0x3C00) == 1.0f);
    assert(binary16_to_float(0xC000) == -2.0f);
    assert(std::fabs(binary16_to_float(0x0001) - 5.9604645e-8f) < 1e-12f);

    uint8_t record[7] = {0x98, 0x00, 0x38, 0x00, 0x00, 0x00, 0x00};
    Quaternion q{};
    assert(decode_game_rotation(record, q));
    assert(std::fabs(q.x - 0.5f) < 1e-6f);
    assert(q.y == 0.0f && q.z == 0.0f);
    assert(std::fabs(q.w - std::sqrt(0.75f)) < 1e-6f);
    assert(std::fabs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1.0f) < 1e-6f);

    record[1] = 0x00;
    record[2] = 0x3A;
    record[3] = 0x00;
    record[4] = 0x3A;
    assert(decode_game_rotation(record, q));
    assert(std::fabs(q.x - 0.70710678f) < 1e-4f);
    assert(std::fabs(q.y - 0.70710678f) < 1e-4f);
    assert(q.w == 0.0f);
    assert(std::fabs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1.0f) < 1e-6f);

    record[0] = 0x90;
    assert(!decode_game_rotation(record, q));
    record[0] = 0x98;
    record[1] = 0x00;
    record[2] = 0x7E;
    assert(!decode_game_rotation(record, q));

    std::puts("SFLP quaternion decoding passed");
}
