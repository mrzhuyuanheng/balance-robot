#pragma once

#include "robot/command_arbiter.hpp"
#include "robot/controller.hpp"
#include "robot/control_math.hpp"

namespace robot
{

struct RuntimeConfig
{
    InputLimits input;
    TimeUs max_state_age_us = 0;
    float max_tick_dt_s = 0;
    float wheel_torque_limit_nm = 0;
};

class Runtime
{
public:
    Runtime(Controller &controller, RuntimeConfig config);
    void start();
    Result handle(const Request &request, TimeUs now);
    MotorCommand tick(const RobotState &state, bool motors_ready, float dt_s, TimeUs now);
    // Owner-task only. Transport revokes hardware separately before notifying Runtime.
    void emergency(TimeUs now);
    Result handle_guarded(const Request &request, TimeUs now, std::uint32_t submitted_generation,
                          std::uint32_t generation, bool latched);

    Snapshot snapshot(TimeUs now);

private:
    bool ready(TimeUs now) const;
    void latch_fault(Fault fault);

    Controller &controller_;
    RuntimeConfig config_;
    CommandArbiter input_;
    Snapshot state_;
    bool motors_ready_ = false;
    bool timing_valid_ = false;
};

} // namespace robot
