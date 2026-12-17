#pragma once
#include "robot/types.hpp"

namespace robot
{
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
