#pragma once
#include "robot/types.hpp"

namespace robot
{
class Controller
{
public:
    virtual ~Controller() = default;
    virtual bool ready() const = 0;
    virtual void reset() = 0;
    virtual ControlOutput step(const RobotState &state, MotionReference reference, float dt_s) = 0;

    virtual bool set_parameter(TuningParam param, float value)
    {
        (void)param;
        (void)value;
        return false;
    }
};

} // namespace robot
