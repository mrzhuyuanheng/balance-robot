#pragma once

#include "robot/types.hpp"

namespace robot
{

struct InputLimits
{
    TimeUs lease_us = 0;
    float max_speed_mps = 0;
    float max_yaw_rate_radps = 0;
};

// Owned by the application task. Transports submit requests, never call concurrently.
class CommandArbiter
{
public:
    explicit CommandArbiter(InputLimits limits) : limits_(limits) {}

    Reason acquire(const CommandContext &context, TimeUs now);
    Reason update(const CommandContext &context, MotionReference reference, TimeUs now);
    Reason release(const CommandContext &context, TimeUs now);
    MotionReference reference(TimeUs now);
    Source owner(TimeUs now);
    std::uint32_t session(TimeUs now);
    void stop();
    void clear();

private:
    void expire(TimeUs now);
    bool fresh(const CommandContext &context, TimeUs now) const;

    InputLimits limits_;
    CommandContext owner_;
    MotionReference reference_;
};

} // namespace robot
