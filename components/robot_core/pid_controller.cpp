#include "robot/pid_controller.hpp"
#include "robot/control_math.hpp"
#include <algorithm>
#include <cmath>

namespace robot
{
bool PidController::ready() const
{
    return config_.configured && std::isfinite(config_.speed_kp) && config_.speed_kp >= 0 &&
           std::isfinite(config_.speed_ki) && config_.speed_ki >= 0 &&
           std::isfinite(config_.pitch_kp) && config_.pitch_kp >= 0 &&
           std::isfinite(config_.pitch_kd) && config_.pitch_kd >= 0 &&
           std::isfinite(config_.yaw_kp) && config_.yaw_kp >= 0 &&
           std::isfinite(config_.max_pitch_rad) && config_.max_pitch_rad > 0 &&
           std::isfinite(config_.max_integral_pitch_rad) && config_.max_integral_pitch_rad >= 0;
}

void PidController::reset()
{
    integral_pitch_rad_ = 0;
}

ControlOutput PidController::step(const RobotState &state, MotionReference reference, float dt_s)
{
    if (!ready() || !valid_state(state) || !std::isfinite(reference.speed_mps) ||
        !std::isfinite(reference.yaw_rate_radps) || !std::isfinite(dt_s) || dt_s <= 0)
    {
        return {};
    }

    // 右手系（x向前、y向左、z向上）：车体前倾为 pitch_rad > 0，需要正的前进轮转矩
    // 把轮轴推回质心下方；外环正的速度误差生成正的目标前倾角，所有增益均为非负数。
    const float speed_error = reference.speed_mps - state.speed_mps;
    const float next_integral = integral_pitch_rad_ + config_.speed_ki * speed_error * dt_s;
    if (!std::isfinite(next_integral))
    {
        return {};
    }

    integral_pitch_rad_ =
        std::clamp(next_integral, -config_.max_integral_pitch_rad, config_.max_integral_pitch_rad);
    const float pitch_reference = std::clamp(config_.speed_kp * speed_error + integral_pitch_rad_,
                                             -config_.max_pitch_rad, config_.max_pitch_rad);
    // 姿态 PD 直接使用陀螺仪俯仰角速度作阻尼，避免对带噪倾角数值差分。
    const float common = config_.pitch_kp * (state.pitch_rad - pitch_reference) +
                         config_.pitch_kd * state.pitch_rate_radps;
    const float differential = config_.yaw_kp * (reference.yaw_rate_radps - state.yaw_rate_radps);
    return {common, differential, std::isfinite(common) && std::isfinite(differential)};
}

bool PidController::set_parameter(TuningParam param, float value)
{
    if (!std::isfinite(value))
    {
        return false;
    }
    constexpr float max_pitch_bound_rad = 1.2f;
    switch (param)
    {
    case TuningParam::PitchKp:
        if (value < 0)
        {
            return false;
        }
        config_.pitch_kp = value;
        break;
    case TuningParam::PitchKd:
        if (value < 0)
        {
            return false;
        }
        config_.pitch_kd = value;
        break;
    case TuningParam::SpeedKp:
        if (value < 0)
        {
            return false;
        }
        config_.speed_kp = value;
        break;
    case TuningParam::SpeedKi:
        if (value < 0)
        {
            return false;
        }
        config_.speed_ki = value;
        break;
    case TuningParam::YawKp:
        if (value < 0)
        {
            return false;
        }
        config_.yaw_kp = value;
        break;
    case TuningParam::MaxPitchRad:
        if (value <= 0 || value > max_pitch_bound_rad)
        {
            return false;
        }
        config_.max_pitch_rad = value;
        break;
    case TuningParam::MaxIntegralPitchRad:
        if (value < 0 || value > max_pitch_bound_rad)
        {
            return false;
        }
        config_.max_integral_pitch_rad = value;
        break;
    default:
        return false;
    }
    reset();
    config_.configured = config_.max_pitch_rad > 0;
    return true;
}

} // namespace robot
