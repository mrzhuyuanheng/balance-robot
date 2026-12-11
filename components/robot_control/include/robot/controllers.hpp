#pragma once

#include "robot/types.hpp"
#include <array>

namespace robot
{

class Controller
{
public:
    virtual ~Controller() = default;
    virtual bool ready() const = 0;
    virtual void reset() = 0;
    virtual ControlOutput step(const RobotState &state, MotionReference reference, float dt_s) = 0;
};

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

private:
    PidConfig config_;
    float integral_pitch_rad_ = 0;
};

struct LqrConfig
{
    bool configured = false;
    std::array<float, 4> gain = {};
    float yaw_kp = 0;
};

// Initial LQR supports a stationary longitudinal reference only.
// Moving reference generation and integral augmentation need a physical model.
class LqrController final : public Controller
{
public:
    explicit LqrController(LqrConfig config) : config_(config) {}

    bool ready() const override;
    void reset() override;
    ControlOutput step(const RobotState &state, MotionReference reference, float dt_s) override;

private:
    LqrConfig config_;
};

bool valid_state(const RobotState &state);
MotorCommand allocate_torque(ControlOutput output, float wheel_limit_nm);

} // namespace robot
