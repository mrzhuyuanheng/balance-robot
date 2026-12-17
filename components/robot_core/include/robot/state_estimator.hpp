#pragma once
#include "robot/attitude_filter.hpp"

namespace robot
{
struct GeometryConfig
{
    bool configured = false;
    float wheel_radius_m = 0;
};

// Compose body-frame attitude and direction-normalized wheel feedback. Caller
// validates calibration/frame, age and sample alignment before setting valid.
class StateEstimator
{
public:
    explicit StateEstimator(GeometryConfig geometry) : geometry_(geometry) {}

    void reset();
    RobotState update(const Attitude &attitude, const WheelFeedback &wheels);

private:
    GeometryConfig geometry_;
    double origin_rad_ = 0;
    bool initialized_ = false;
};
} // namespace robot
