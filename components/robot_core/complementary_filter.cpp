#include "robot/complementary_filter.hpp"
#include <cmath>

namespace robot
{
namespace
{
bool finite(Vector3 v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

float blend_angle(float prediction, float observation, float alpha)
{
    constexpr float two_pi = 6.283185307179586f;
    // Shortest angular correction avoids roll discontinuity at +/-pi.
    return std::remainder(
        prediction + (1 - alpha) * std::remainder(observation - prediction, two_pi), two_pi);
}
} // namespace

void ComplementaryFilter::reset()
{
    state_ = {};
}

Attitude ComplementaryFilter::update(const ImuSample &sample)
{
    if (!sample.valid || !finite(sample.acceleration_mps2) || !finite(sample.gyro_radps) ||
        !std::isfinite(config_.time_constant_s) || config_.time_constant_s <= 0 ||
        !std::isfinite(config_.max_interval_s) || config_.max_interval_s <= 0)
    {
        reset();
        return state_;
    }
    const auto &a = sample.acceleration_mps2;
    const float norm = std::hypot(a.x, std::hypot(a.y, a.z));
    if (!std::isfinite(norm) || norm <= 0)
    {
        reset();
        return state_;
    }
    const float roll_acc = std::atan2(a.y, a.z);
    const float pitch_acc = std::atan2(-a.x, std::hypot(a.y, a.z));
    if (!state_.valid)
    {
        state_ = {roll_acc,           pitch_acc, sample.gyro_radps.y, sample.gyro_radps.z,
                  sample.captured_us, true};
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
    if (!std::isfinite(dt_s) || dt_s > config_.max_interval_s)
    {
        reset(); // Do not integrate across a gap; next healthy sample reseeds.
        return state_;
    }
    const float alpha = config_.time_constant_s / (config_.time_constant_s + dt_s);
    // Small-angle body-rate approximation for two-wheel balancing diagnostics.
    // This is not a full 3D orientation/Euler kinematics solution.
    state_.roll_rad = blend_angle(state_.roll_rad + sample.gyro_radps.x * dt_s, roll_acc, alpha);
    state_.pitch_rad = blend_angle(state_.pitch_rad + sample.gyro_radps.y * dt_s, pitch_acc, alpha);
    state_.pitch_rate_radps = sample.gyro_radps.y;
    state_.yaw_rate_radps = sample.gyro_radps.z;
    state_.captured_us = sample.captured_us;
    state_.valid = std::isfinite(state_.roll_rad) && std::isfinite(state_.pitch_rad);
    if (!state_.valid)
    {
        reset();
    }
    return state_;
}
} // namespace robot
