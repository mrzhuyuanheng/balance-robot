#pragma once
#include "robot/controller.hpp"

namespace robot
{
struct PidConfig
{
    bool configured = false;
    float speed_kp = 0;
    float speed_ki = 0;
    float pitch_kp = 0;
    float pitch_kd = 0;
    float yaw_kp = 0;
    float max_pitch_rad = 0;
    float max_integral_pitch_rad = 0;
};

class PidController final : public Controller
{
public:
    explicit PidController(PidConfig config) : config_(config) {}

    bool ready() const override;
    void reset() override;
    ControlOutput step(const RobotState &state, MotionReference reference, float dt_s) override;
    bool set_parameter(TuningParam param, float value) override;

private:
    PidConfig config_;
    float integral_pitch_rad_ = 0;
};

} // namespace robot
