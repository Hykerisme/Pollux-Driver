#pragma once

#include <stdint.h>

namespace imu_config
{

struct RegisterValue
{
    uint8_t reg;
    uint8_t value;
};

inline constexpr char kName[] = "LSM6DS3TR-C";
inline constexpr uint8_t kWhoAmI = 0x6A;
inline constexpr uint8_t kWhoAmIRegister = 0x0F;
inline constexpr uint8_t kAccelDataRegister = 0x28;
inline constexpr uint8_t kGyroDataRegister = 0x22;
inline constexpr float kAccelScale = 1.0f / 16384.0f;
inline constexpr float kGyroScale = 0.00875f;
inline constexpr RegisterValue kInitRegisters[] = {
    {0x12, 0x44},
    {0x10, 0x40},
    {0x11, 0x40},
};

} // namespace imu_config
