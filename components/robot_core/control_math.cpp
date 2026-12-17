#include "robot/control_math.hpp"
#include "robot/control_math.hpp"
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

} // namespace robot
