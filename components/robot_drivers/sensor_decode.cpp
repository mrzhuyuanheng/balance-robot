#include "robot/sensor_decode.hpp"

namespace robot
{
namespace
{
float signed_le(const std::uint8_t *p)
{
    const unsigned raw = static_cast<unsigned>(p[0]) | (static_cast<unsigned>(p[1]) << 8);
    return static_cast<float>(raw >= 32768 ? static_cast<int>(raw) - 65536 : static_cast<int>(raw));
}
} // namespace

ImuSample decode_bmi160(const std::uint8_t *p, TimeUs captured_us)
{
    constexpr float gyro_scale = 3.14159265358979323846f / (180.0f * 32.8f);
    constexpr float accel_scale = 9.80665f / 16384.0f;
    return {
        {signed_le(p + 6) * accel_scale, signed_le(p + 8) * accel_scale,
         signed_le(p + 10) * accel_scale},
        {signed_le(p) * gyro_scale, signed_le(p + 2) * gyro_scale, signed_le(p + 4) * gyro_scale},
        captured_us,
        true};
}

float decode_as5600(std::uint8_t high, std::uint8_t low)
{
    const auto raw = ((static_cast<unsigned>(high) << 8) | low) & 0x0fff;
    return static_cast<float>(raw) * (2 * 3.14159265358979323846f / 4096);
}

bool as5600_magnet_ok(std::uint8_t status)
{
    return (status & 0x38) == 0x20;
}
} // namespace robot
