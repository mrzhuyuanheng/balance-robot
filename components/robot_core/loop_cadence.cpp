#include "robot/loop_cadence.hpp"

namespace robot
{

LoopCadence::LoopCadence(unsigned slow_divider) : slow_divider_(slow_divider) {}

void LoopCadence::reset()
{
    phase_ = 0;
    last_fast_us_ = 0;
    last_slow_us_ = 0;
    seeded_ = false;
}

void LoopCadence::seed(TimeUs start_us)
{
    phase_ = 0;
    last_fast_us_ = start_us;
    last_slow_us_ = start_us;
    seeded_ = true;
}

LoopStep LoopCadence::step(TimeUs now)
{
    if (slow_divider_ == 0)
    {
        return {};
    }
    if (!seeded_ || now < last_fast_us_)
    {
        seed(now);
        return {};
    }
    const float fast_dt_s = static_cast<float>(now - last_fast_us_) * 1e-6f;
    last_fast_us_ = now;
    ++phase_;
    if (phase_ >= slow_divider_)
    {
        phase_ = 0;
        const float slow_dt_s = static_cast<float>(now - last_slow_us_) * 1e-6f;
        last_slow_us_ = now;
        return {fast_dt_s, slow_dt_s, true};
    }
    return {fast_dt_s, 0, false};
}

} // namespace robot
