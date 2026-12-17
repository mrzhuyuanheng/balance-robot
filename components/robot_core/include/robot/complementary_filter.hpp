#pragma once
#include "robot/attitude_filter.hpp"

namespace robot
{
struct ComplementaryConfig
{
    float time_constant_s = 0; // Must be explicitly selected by the caller.
    float max_interval_s = 0;  // Reject discontinuous timing, not a vehicle limit.
};

class ComplementaryFilter final : public AttitudeFilter
{
public:
    explicit ComplementaryFilter(ComplementaryConfig config) : config_(config) {}

    void reset() override;
    Attitude update(const ImuSample &sample) override;

private:
    ComplementaryConfig config_;
    Attitude state_;
};
} // namespace robot
