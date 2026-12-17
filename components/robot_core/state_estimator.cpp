#include "robot/state_estimator.hpp"
#include "robot/control_math.hpp"
#include <algorithm>
#include <cmath>

namespace robot
{
void StateEstimator::reset()
{
    initialized_ = false;
    origin_rad_ = 0;
}

RobotState StateEstimator::update(const Attitude &a, const WheelFeedback &w)
{
    if (!geometry_.configured || !std::isfinite(geometry_.wheel_radius_m) ||
        geometry_.wheel_radius_m <= 0 || !a.valid || !w.valid || !std::isfinite(a.pitch_rad) ||
        !std::isfinite(a.pitch_rate_radps) || !std::isfinite(a.yaw_rate_radps) ||
        !std::isfinite(w.left_angle_rad) || !std::isfinite(w.right_angle_rad) ||
        !std::isfinite(w.left_speed_radps) || !std::isfinite(w.right_speed_radps))
    {
        return {};
    }
    const double mean = (static_cast<double>(w.left_angle_rad) + w.right_angle_rad) / 2;
    if (!initialized_)
    {
        origin_rad_ = mean;
        initialized_ = true;
    }
    RobotState state;
    state.position_m = static_cast<float>((mean - origin_rad_) * geometry_.wheel_radius_m);
    state.speed_mps =
        geometry_.wheel_radius_m * (0.5f * w.left_speed_radps + 0.5f * w.right_speed_radps);
    state.pitch_rad = a.pitch_rad;
    state.pitch_rate_radps = a.pitch_rate_radps;
    state.yaw_rate_radps = a.yaw_rate_radps;
    state.captured_us = std::min(a.captured_us, w.captured_us);
    state.valid = true;
    if (!valid_state(state))
    {
        return {};
    }
    return state;
}
} // namespace robot
