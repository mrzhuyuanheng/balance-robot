#pragma once

#include "robot/types.hpp"
#include <cstdint>

namespace robot
{
// Diagnostic native sensor axes, not calibrated body axes. Explicit ranges:
// acceleration +/-2 g; gyro +/-1000 deg/s. BMI160 register 0x0c, 12 bytes.
ImuSample decode_bmi160(const std::uint8_t *bytes, TimeUs captured_us);
float decode_as5600(std::uint8_t high, std::uint8_t low);
bool as5600_magnet_ok(std::uint8_t status);

} // namespace robot
