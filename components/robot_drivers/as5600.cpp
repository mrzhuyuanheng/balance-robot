#include "robot/as5600.hpp"
#include "robot/sensor_decode.hpp"

namespace robot
{
EncoderSample As5600::read()
{
    if (!status_verified_ || reads_until_status_ == 0)
    {
        std::uint8_t status = 0;
        if (!io_.read(0x0b, &status, 1))
        {
            status_verified_ = false;
            health_.failure();
            sample_.valid = false;
            return sample_;
        }
        sample_.magnet_status = status;
        if (!as5600_magnet_ok(status))
        {
            status_verified_ = false;
            health_.failure();
            sample_.valid = false;
            return sample_;
        }
        status_verified_ = true;
        if (status_interval_ <= 1)
        {
            reads_until_status_ = 0;
        }
        else if (!phase_seeded_)
        {
            reads_until_status_ = initial_phase_ % status_interval_;
            phase_seeded_ = true;
        }
        else
        {
            reads_until_status_ = status_interval_ - 1;
        }
    }
    else
    {
        --reads_until_status_;
    }

    std::uint8_t data[2] = {};
    if (!io_.read(0x0c, data, sizeof(data)))
    {
        status_verified_ = false;
        health_.failure();
        sample_.valid = false;
        return sample_;
    }
    sample_.angle_rad = decode_as5600(data[0], data[1]);
    sample_.captured_us = io_.now();
    sample_.valid = true;
    health_.success(sample_.captured_us);
    return sample_;
}

void As5600::resync_status_phase()
{
    if (status_interval_ > 1)
    {
        reads_until_status_ = (initial_phase_ + 1) % status_interval_;
        phase_seeded_ = true;
    }
}
} // namespace robot
