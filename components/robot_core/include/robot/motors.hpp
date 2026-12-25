#pragma once

#include "robot/types.hpp"

namespace robot
{

class MotorIO
{
public:
    virtual ~MotorIO() = default;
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
