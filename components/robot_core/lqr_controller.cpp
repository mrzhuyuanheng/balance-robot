#include "robot/lqr_controller.hpp"
#include "robot/control_math.hpp"
#include <algorithm>
#include <cmath>

namespace robot
{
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

bool LqrController::set_parameter(TuningParam param, float value)
{
    if (!std::isfinite(value))
    {
        return false;
    }
    switch (param)
    {
    case TuningParam::LqrK0:
        config_.gain[0] = value;
        break;
    case TuningParam::LqrK1:
        config_.gain[1] = value;
        break;
    case TuningParam::LqrK2:
        config_.gain[2] = value;
        break;
    case TuningParam::LqrK3:
        config_.gain[3] = value;
        break;
    case TuningParam::YawKp:
        config_.yaw_kp = value;
        break;
    default:
        return false;
    }
    reset();
    config_.configured =
        std::any_of(config_.gain.begin(), config_.gain.end(), [](float gain) { return gain != 0; });
    return true;
}
} // namespace robot
