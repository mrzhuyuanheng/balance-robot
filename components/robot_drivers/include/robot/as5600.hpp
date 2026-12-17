#pragma once
#include "robot/register_io.hpp"
#include "robot/sample_health.hpp"

namespace robot
{
struct EncoderSample
{
    float angle_rad = 0; // Native single-turn angle [0,2pi), not wheel odometry.
    std::uint8_t magnet_status = 0;
    TimeUs captured_us = 0;
    bool valid = false;
};

class As5600
{
public:
    explicit As5600(RegisterIO &io) : io_(io) {}

    EncoderSample read();

    const SampleHealth &health() const
    {
        return health_;
    }

private:
    RegisterIO &io_;
    EncoderSample sample_;
    SampleHealth health_;
};
} // namespace robot
