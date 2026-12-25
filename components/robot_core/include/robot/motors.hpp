#pragma once

#include "robot/types.hpp"

namespace robot
{

enum class CalibrationState
{
    Unavailable, // Backend cannot drive or calibrate hardware (e.g. NullMotors).
    Idle,        // Peripherals prepared with power off; awaiting explicit calibrate.
    Running,     // Step-by-step alignment active; abortable on any tick.
    Ready,       // Alignment complete; bridges remain disabled in Standby until armed.
    Failed       // Alignment or board-gate permit failed.
};

class MotorIO
{
public:
    virtual ~MotorIO() = default;

    virtual CalibrationState calibration_state() const
    {
        return ready() ? CalibrationState::Ready : CalibrationState::Unavailable;
    }

    virtual bool start_calibration(std::uint32_t permit_generation)
    {
        (void)permit_generation;
        return false;
    }

    virtual void disable() {}

    virtual bool ready() const = 0;

    virtual void set_encoders(const EncoderSample &m0, const EncoderSample &m1)
    {
        (void)m0;
        (void)m1;
    }

    virtual WheelFeedback feedback(TimeUs now) = 0;
    virtual void write(MotorCommand command) = 0;
    virtual void service(TimeUs now) = 0;
};

// Intentionally incapable of enabling hardware. A real FOC adapter replaces this.
class NullMotors final : public MotorIO
{
public:
    bool ready() const override
    {
        return false;
    }

    WheelFeedback feedback(TimeUs now) override
    {
        WheelFeedback feedback;
        feedback.valid = true;
        feedback.captured_us = now;
        return feedback;
    }

    void write(MotorCommand) override {}

    void service(TimeUs) override {}
};

} // namespace robot
