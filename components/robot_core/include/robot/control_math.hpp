#pragma once
#include "robot/types.hpp"

namespace robot
{
bool valid_state(const RobotState &state);
MotorCommand allocate_torque(ControlOutput output, float wheel_limit_nm);
} // namespace robot
