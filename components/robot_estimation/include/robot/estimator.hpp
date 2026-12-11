#pragma once

#include "robot/types.hpp"
#include <algorithm>

namespace robot
{

class StateEstimator
{
public:
    virtual ~StateEstimator() = default;
    virtual void reset() = 0;
    virtual RobotState update(const ImuSample &imu, const WheelFeedback &wheels) = 0;
};

// Only for the stationary synthetic IMU and encoder pair. This is NOT sensor fusion.
class StationaryDemoEstimator final : public StateEstimator
{
public:
    void reset() override {}

    RobotState update(const ImuSample &imu, const WheelFeedback &wheels) override
    {
        RobotState state;
        state.captured_us = std::min(imu.captured_us, wheels.captured_us);
        state.valid = imu.valid && wheels.valid;
        return state;
    }
};

} // namespace robot
