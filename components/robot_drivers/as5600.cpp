#include "robot/as5600.hpp"
#include "robot/sensor_decode.hpp"

namespace robot
{
EncoderSample As5600::read()
{
    std::uint8_t status = 0;
    std::uint8_t data[2] = {};
    if (!io_.read(0x0b, &status, 1))
    {
        health_.failure();
        sample_.valid = false;
        return sample_;
    }
    sample_.magnet_status = status;
    if (!as5600_magnet_ok(status) || !io_.read(0x0c, data, sizeof(data)))
    {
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
} // namespace robot
