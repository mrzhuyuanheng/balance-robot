#pragma once

#include "robot/runtime.hpp"

namespace robot
{

// Application demonstration limits, NOT parameters for the physical balance robot.
inline RuntimeConfig demo_config()
{
    return {{5'000'000, 2, 3}, 250'000, 0.25f, 1, 0.6f};
}

} // namespace robot
