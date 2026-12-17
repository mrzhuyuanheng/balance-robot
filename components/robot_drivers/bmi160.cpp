#include "robot/bmi160.hpp"
#include "robot/sensor_decode.hpp"

namespace robot
{
bool Bmi160::initialize()
{
    sample_.valid = false;
    health_.latest_ok = false;
    initialized_ = configure();
    if (!initialized_)
    {
        health_.failure();
    }
    return initialized_;
}

bool Bmi160::configure()
{
    std::uint8_t id = 0;
    if (!io_.read(0x00, &id, 1) || id != 0xd1)
    {
        return false;
    }
    // Soft reset and Bosch normal-mode startup delays, milliseconds. First batch
    // keeps driver power disabled throughout these bounded initialization waits.
    if (!io_.write(0x7e, 0xb6))
    {
        return false;
    }
    io_.wait_ms(10);
    if (!io_.write(0x7e, 0x11))
    {
        return false;
    }
    io_.wait_ms(5);
    if (!io_.write(0x7e, 0x15))
    {
        return false;
    }
    io_.wait_ms(100);
    // ACC_CONF: normal bandwidth, 100Hz; +/-2g. GYR_CONF: normal, 100Hz;
    // GYR_RANGE: +/-1000 deg/s. No auto-calibration commands are issued.
    const std::uint8_t config[] = {0x28, 0x03, 0x28, 0x01};
    for (unsigned i = 0; i < sizeof(config); ++i)
    {
        if (!io_.write(0x40 + i, config[i]))
        {
            return false;
        }
    }
    std::uint8_t actual[4] = {};
    std::uint8_t pmu = 0;
    if (!io_.read(0x40, actual, sizeof(actual)) || !io_.read(0x03, &pmu, 1) || (pmu & 0x3c) != 0x14)
    {
        return false;
    }
    for (unsigned i = 0; i < sizeof(config); ++i)
    {
        if (actual[i] != config[i])
        {
            return false;
        }
    }
    return true;
}

ImuSample Bmi160::read()
{
    if (!initialized_)
    {
        return sample_;
    }
    std::uint8_t status = 0;
    if (!io_.read(0x1b, &status, 1))
    {
        health_.failure();
        sample_.valid = false;
    }
    else if ((status & 0xc0) == 0xc0)
    {
        std::uint8_t data[12] = {};
        if (io_.read(0x0c, data, sizeof(data)))
        {
            sample_ = decode_bmi160(data, io_.now());
            health_.success(sample_.captured_us);
        }
        else
        {
            health_.failure();
            sample_.valid = false;
        }
    }
    return sample_;
}
} // namespace robot
