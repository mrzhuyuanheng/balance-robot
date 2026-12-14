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

struct SampleHealth
{
    TimeUs captured_us = 0; // Last successful acquisition, never a query time.
    std::uint32_t failures = 0;
    bool latest_ok = false;

    void success(TimeUs captured)
    {
        captured_us = captured;
        latest_ok = true;
    }

    void failure()
    {
        latest_ok = false;
        ++failures;
    }

    bool valid(TimeUs now, TimeUs max_age) const
    {
        return latest_ok && captured_us <= now && now - captured_us < max_age;
    }
};
} // namespace robot
