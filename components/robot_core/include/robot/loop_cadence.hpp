#pragma once

#include "robot/types.hpp"

namespace robot
{

struct LoopStep
{
    float fast_dt_s = 0;
    float slow_dt_s = 0;
    bool run_slow = false;
};

// Coordinates single-owner dual-rate execution (e.g. 1kHz encoder/FOC inner tick
// and 200Hz IMU/balance outer tick) on one thread without cross-task bus locks.
class LoopCadence
{
public:
    explicit LoopCadence(unsigned slow_divider = 1);

    void reset();
    void seed(TimeUs start_us);
    LoopStep step(TimeUs now);

private:
    unsigned slow_divider_ = 1;
    unsigned phase_ = 0;
    TimeUs last_fast_us_ = 0;
    TimeUs last_slow_us_ = 0;
    bool seeded_ = false;
};

} // namespace robot
