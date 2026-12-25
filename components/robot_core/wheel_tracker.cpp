#include "robot/wheel_tracker.hpp"
#include <algorithm>
#include <cmath>

namespace robot
{
namespace
{
constexpr float pi = 3.14159265358979323846f;
constexpr float two_pi = 6.28318530717958647692f;

bool valid_axis_config(const AxisTrackerConfig &config)
{
    return std::isfinite(config.velocity_tau_s) && config.velocity_tau_s >= 0 &&
           std::isfinite(config.max_interval_s) && config.max_interval_s > 0 &&
           std::isfinite(config.max_step_rad) && config.max_step_rad > 0 &&
           config.max_step_rad < pi;
}

bool valid_mount_config(const WheelMountConfig &mount)
{
    const bool distinct_axes = (mount.left_axis == 0 && mount.right_axis == 1) ||
                               (mount.left_axis == 1 && mount.right_axis == 0);
    const bool unit_signs = (mount.left_sign == 1 || mount.left_sign == -1) &&
                            (mount.right_sign == 1 || mount.right_sign == -1);
    return mount.configured && distinct_axes && unit_signs && mount.max_age_us > 0;
}
} // namespace

void AxisTracker::reset()
{
    state_ = {};
    seeded_ = false;
}

AxisEstimate AxisTracker::update(const EncoderSample &sample)
{
    if (!valid_axis_config(config_) || !sample.valid || !std::isfinite(sample.angle_rad) ||
        sample.angle_rad < 0 || sample.angle_rad > two_pi)
    {
        reset();
        return state_;
    }
    if (!seeded_)
    {
        seeded_ = true;
        state_ = {sample.angle_rad, static_cast<double>(sample.angle_rad), 0, sample.captured_us,
                  true};
        return state_;
    }
    if (sample.captured_us < state_.captured_us)
    {
        reset();
        return state_;
    }
    if (sample.captured_us == state_.captured_us)
    {
        return state_;
    }
    const float dt_s = static_cast<float>(sample.captured_us - state_.captured_us) * 1e-6f;
    if (!std::isfinite(dt_s) || dt_s <= 0 || dt_s > config_.max_interval_s)
    {
        reset(); // Do not guess full-turn count across a sampling stall.
        return state_;
    }
    const float delta_rad = std::remainder(sample.angle_rad - state_.raw_angle_rad, two_pi);
    if (!std::isfinite(delta_rad) || std::fabs(delta_rad) > config_.max_step_rad)
    {
        reset(); // Ambiguous large single-step jump.
        return state_;
    }

    state_.raw_angle_rad = sample.angle_rad;
    state_.unwrapped_rad += static_cast<double>(delta_rad);
    const float raw_speed = delta_rad / dt_s;
    if (config_.velocity_tau_s == 0)
    {
        state_.speed_radps = raw_speed;
    }
    else
    {
        const float alpha = dt_s / (config_.velocity_tau_s + dt_s);
        state_.speed_radps += alpha * (raw_speed - state_.speed_radps);
        if (delta_rad == 0 && std::fabs(state_.speed_radps) < 1e-6f)
        {
            state_.speed_radps = 0;
        }
    }
    state_.captured_us = sample.captured_us;
    state_.valid = std::isfinite(state_.unwrapped_rad) && std::isfinite(state_.speed_radps);
    if (!state_.valid)
    {
        reset();
    }
    return state_;
}

void WheelTracker::reset()
{
    axes_[0].reset();
    axes_[1].reset();
}

AxisEstimate WheelTracker::update_axis(unsigned axis_index, const EncoderSample &sample)
{
    if (axis_index >= 2)
    {
        return {};
    }
    return axes_[axis_index].update(sample);
}

const AxisEstimate &WheelTracker::axis(unsigned axis_index) const
{
    return axes_[axis_index < 2 ? axis_index : 0].state();
}

WheelFeedback WheelTracker::feedback(TimeUs now, float left_iq_a, float right_iq_a) const
{
    if (!valid_mount_config(mount_) || !std::isfinite(left_iq_a) || !std::isfinite(right_iq_a))
    {
        return {};
    }
    const auto &left = axes_[mount_.left_axis].state();
    const auto &right = axes_[mount_.right_axis].state();
    if (!left.valid || !right.valid)
    {
        return {};
    }
    if (left.captured_us > now || now - left.captured_us >= mount_.max_age_us ||
        right.captured_us > now || now - right.captured_us >= mount_.max_age_us)
    {
        return {};
    }
    const TimeUs skew = left.captured_us >= right.captured_us
                            ? left.captured_us - right.captured_us
                            : right.captured_us - left.captured_us;
    if (skew > mount_.max_skew_us)
    {
        return {};
    }

    WheelFeedback out;
    out.left_angle_rad =
        static_cast<float>(static_cast<double>(mount_.left_sign) * left.unwrapped_rad);
    out.right_angle_rad =
        static_cast<float>(static_cast<double>(mount_.right_sign) * right.unwrapped_rad);
    out.left_speed_radps = static_cast<float>(mount_.left_sign) * left.speed_radps;
    out.right_speed_radps = static_cast<float>(mount_.right_sign) * right.speed_radps;
    out.left_iq_a = left_iq_a;
    out.right_iq_a = right_iq_a;
    out.captured_us = std::min(left.captured_us, right.captured_us);
    out.valid = std::isfinite(out.left_angle_rad) && std::isfinite(out.right_angle_rad) &&
                std::isfinite(out.left_speed_radps) && std::isfinite(out.right_speed_radps);
    return out.valid ? out : WheelFeedback{};
}

} // namespace robot
