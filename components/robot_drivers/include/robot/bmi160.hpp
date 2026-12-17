#pragma once
#include "robot/imu.hpp"
#include "robot/sample_health.hpp"
#include "robot/register_io.hpp"

namespace robot
{
// Only implemented IMU. Native axes, +/-2g, +/-1000deg/s, 100Hz, no automatic
// bias calibration. No-data-ready retains acquisition time; errors invalidate.
class Bmi160 final : public ImuReader
{
public:
    explicit Bmi160(RegisterIO &io) : io_(io) {}

    bool initialize() override;
    ImuSample read() override;

    bool initialized() const
    {
        return initialized_;
    }

    const SampleHealth &health() const
    {
        return health_;
    }

private:
    bool configure();
    RegisterIO &io_;
    ImuSample sample_;
    SampleHealth health_;
    bool initialized_ = false;
};
} // namespace robot
