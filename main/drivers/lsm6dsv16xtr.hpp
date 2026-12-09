#pragma once

#include <stdint.h>

namespace imu_config
{

struct RegisterValue
{
    uint8_t reg;
    uint8_t value;
};

inline constexpr char kName[] = "LSM6DSV16XTR";
inline constexpr uint8_t kWhoAmI = 0x70;
inline constexpr uint8_t kWhoAmIRegister = 0x0F;
inline constexpr uint8_t kAccelDataRegister = 0x28;
inline constexpr uint8_t kGyroDataRegister = 0x22;
inline constexpr float kAccelScale = 0.000122f;
inline constexpr float kGyroScale = 0.0175f;
inline constexpr RegisterValue kInitRegisters[] = {
    {0x12, 0x44},
    {0x15, 0x02},
    {0x17, 0x01},
    {0x10, 0x06},
    {0x11, 0x06},
};

} // namespace imu_config
