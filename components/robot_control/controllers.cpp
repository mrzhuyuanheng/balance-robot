#include "robot/controllers.hpp"
#include <algorithm>
#include <cmath>

namespace robot
{
bool valid_state(const RobotState &state)
{
    return state.valid && std::isfinite(state.position_m) && std::isfinite(state.speed_mps) &&
           std::isfinite(state.pitch_rad) && std::isfinite(state.pitch_rate_radps) &&
           std::isfinite(state.yaw_rate_radps);
}

MotorCommand allocate_torque(ControlOutput output, float wheel_limit_nm)
{
    if (!output.valid || !std::isfinite(output.common_nm) ||
        !std::isfinite(output.differential_nm) || !std::isfinite(wheel_limit_nm) ||
        wheel_limit_nm <= 0)
    {
        return {};
    }

    // 优先保留维持平衡的共同转矩；转向只能使用剩余的两轮转矩余量。
    const float common = std::clamp(output.common_nm, -wheel_limit_nm, wheel_limit_nm);
    const float headroom = wheel_limit_nm - std::fabs(common);
    const float differential = std::clamp(output.differential_nm, -headroom, headroom);
    return {common - differential, common + differential, true};
}

bool PidController::ready() const
{
    return config_.configured && std::isfinite(config_.speed_kp) &&
           std::isfinite(config_.speed_ki) && std::isfinite(config_.pitch_kp) &&
           std::isfinite(config_.pitch_kd) && std::isfinite(config_.yaw_kp) &&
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

    // 速度 PI 输出目标倾角，积分状态也以倾角为单位，分别限制积分和总倾角。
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
    // 姿态 PD 使用陀螺仪角速度作阻尼，避免对带噪的倾角数值差分。
    const float common = config_.pitch_kp * (pitch_reference - state.pitch_rad) -
                         config_.pitch_kd * state.pitch_rate_radps;
    const float differential = config_.yaw_kp * (reference.yaw_rate_radps - state.yaw_rate_radps);
    return {common, differential, std::isfinite(common) && std::isfinite(differential)};
}

bool LqrController::ready() const
{
    return config_.configured && std::isfinite(config_.yaw_kp) &&
           std::all_of(config_.gain.begin(), config_.gain.end(),
                       [](float value) { return std::isfinite(value); });
}

void LqrController::reset() {}

ControlOutput LqrController::step(const RobotState &state, MotionReference reference, float dt_s)
{
    // Do not silently claim moving-reference tracking before a model is supplied.
    if (!ready() || !valid_state(state) || reference.speed_mps != 0 ||
        !std::isfinite(reference.yaw_rate_radps) || !std::isfinite(dt_s) || dt_s <= 0)
    {
        return {};
    }

    const auto &k = config_.gain;
    const float common = -(k[0] * state.position_m + k[1] * state.speed_mps +
                           k[2] * state.pitch_rad + k[3] * state.pitch_rate_radps);
    const float differential = config_.yaw_kp * (reference.yaw_rate_radps - state.yaw_rate_radps);
    return {common, differential, std::isfinite(common) && std::isfinite(differential)};
}
} // namespace robot
