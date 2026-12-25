#pragma once
#include "robot/controller.hpp"
#include <array>

namespace robot
{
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
    bool set_parameter(TuningParam param, float value) override;

private:
    LqrConfig config_;
};

} // namespace robot
