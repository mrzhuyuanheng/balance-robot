#pragma once

#include "robot/command_arbiter.hpp"
#include "robot/controller.hpp"
#include "robot/control_math.hpp"
#include "robot/motors.hpp"

namespace robot
{

struct RuntimeConfig
{
    InputLimits input;
    TimeUs max_state_age_us = 0;
    float max_tick_dt_s = 0;
    float wheel_torque_limit_nm = 0;
    float max_tilt_rad = 0;
    TelemetryMode initial_telemetry = TelemetryMode::Text;
};

class Runtime
{
public:
    Runtime(Controller &controller, RuntimeConfig config);
    void start();
    Result handle(const Request &request, TimeUs now);
    MotorCommand tick(const RobotState &state, bool motors_ready, float dt_s, TimeUs now);
    MotorCommand tick(const RobotState &state, bool motors_ready, float dt_s, TimeUs now,
                      CalibrationState calibration);
    // Owner-task only. Transport revokes hardware separately before notifying Runtime.
    void emergency(TimeUs now);
    bool consume_calibration_request();
    Result handle_guarded(const Request &request, TimeUs now, std::uint32_t submitted_generation,
                          std::uint32_t generation, bool latched);

    Snapshot snapshot(TimeUs now);

    float pitch_offset_rad() const
    {
        return state_.pitch_offset_rad;
    }

    TelemetryMode telemetry_mode() const
    {
        return state_.telemetry_mode;
    }

private:
    bool ready(TimeUs now) const;
    void latch_fault(Fault fault);

    Controller &controller_;
    RuntimeConfig config_;
    CommandArbiter input_;
    Snapshot state_;
    CalibrationState calibration_ = CalibrationState::Unavailable;
    bool calibration_requested_ = false;
    bool motors_ready_ = false;
    bool timing_valid_ = false;
};

// Coordinates Runtime and MotorIO on the owner thread: keeps bridges disabled in
// Standby/Fault, starts explicit calibration under permit_generation, and aborts
// immediately on disarm, fault or emergency latch.
MotorCommand step_motor_lifecycle(Runtime &runtime, MotorIO &motors, const RobotState &state,
                                  float dt_s, TimeUs now, std::uint32_t permit_generation,
                                  bool emergency_latched);

} // namespace robot
