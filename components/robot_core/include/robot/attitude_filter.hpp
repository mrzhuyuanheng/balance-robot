#pragma once
#include "robot/types.hpp"

namespace robot
{
struct Attitude
{
    float roll_rad = 0;
    float pitch_rad = 0;
    float pitch_rate_radps = 0;
    float yaw_rate_radps = 0; // Gyro rate only: no absolute heading from six axes.
    TimeUs captured_us = 0;
    bool valid = false;
};

// Input axes must already match the frame used by the consumer. Algorithms do
// not access sensors or clocks. Repeated timestamps never advance integration.
class AttitudeFilter
{
public:
    virtual ~AttitudeFilter() = default;
    virtual void reset() = 0;
    virtual Attitude update(const ImuSample &sample) = 0;
};
} // namespace robot
