#pragma once
#include "robot/imu.hpp"
#include "robot/types.hpp"
#include <algorithm>

namespace robot
{
class StationaryDemoImu final : public ImuReader
{
public:
    bool initialize() override
    {
        return true;
    }

    ImuSample read() override
    {
        return {{0, 0, 9.80665f}, {}, 0, true};
    }

    ImuSample read(TimeUs now)
    {
        return {{0, 0, 9.80665f}, {}, now, true};
    }
};

// Only for the stationary synthetic IMU and encoder pair. This is NOT sensor fusion.
class StationaryDemoEstimator final
{
public:
    void reset() {}

    RobotState update(const ImuSample &imu, const WheelFeedback &wheels)
    {
        RobotState state;
        state.captured_us = std::min(imu.captured_us, wheels.captured_us);
        state.valid = imu.valid && wheels.valid;
        return state;
    }
};

} // namespace robot
