#pragma once
#include "robot/register_io.hpp"
#include "robot/sample_health.hpp"

namespace robot
{
class As5600
{
public:
    explicit As5600(RegisterIO &io, unsigned status_interval = 1, unsigned initial_phase = 0)
        : io_(io), status_interval_(status_interval == 0 ? 1 : status_interval),
          initial_phase_(initial_phase)
    {
    }

    EncoderSample read();
    void resync_status_phase();

    const SampleHealth &health() const
    {
        return health_;
    }

private:
    RegisterIO &io_;
    EncoderSample sample_;
    SampleHealth health_;
    unsigned status_interval_ = 1;
    unsigned initial_phase_ = 0;
    unsigned reads_until_status_ = 0;
    bool status_verified_ = false;
    bool phase_seeded_ = false;
};
} // namespace robot
