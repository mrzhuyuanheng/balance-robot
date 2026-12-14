#include "robot/readonly_sensors.hpp"

namespace robot
{
bool ReadonlySensors::initialize_imu()
{
    state_.imu_initialized = false;
    state_.imu.valid = false;
    state_.imu_health.latest_ok = false;
    std::uint8_t id = 0;
    if (!registers_.read(0, 0x00, &id, 1) || id != 0xd1)
    {
        return false;
    }
    // Soft reset and Bosch normal-mode startup delays, milliseconds. First batch
    // keeps driver power disabled throughout these bounded initialization waits.
    if (!registers_.write(0, 0x7e, 0xb6))
    {
        return false;
    }
    registers_.wait_ms(10);
    if (!registers_.write(0, 0x7e, 0x11))
    {
        return false;
    }
    registers_.wait_ms(5);
    if (!registers_.write(0, 0x7e, 0x15))
    {
        return false;
    }
    registers_.wait_ms(100);
    // ACC_CONF: normal bandwidth, 100Hz; +/-2g. GYR_CONF: normal, 100Hz;
    // GYR_RANGE: +/-1000 deg/s. No auto-calibration commands are issued.
    const std::uint8_t config[] = {0x28, 0x03, 0x28, 0x01};
    for (unsigned i = 0; i < sizeof(config); ++i)
    {
        if (!registers_.write(0, 0x40 + i, config[i]))
        {
            return false;
        }
    }
    std::uint8_t actual[4] = {};
    std::uint8_t pmu = 0;
    if (!registers_.read(0, 0x40, actual, sizeof(actual)) || !registers_.read(0, 0x03, &pmu, 1) ||
        (pmu & 0x3c) != 0x14)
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
    state_.imu_initialized = true;
    return true;
}

void ReadonlySensors::poll()
{
    std::uint8_t status = 0;
    if (!state_.imu_initialized || !registers_.read(0, 0x1b, &status, 1))
    {
        state_.imu_health.failure();
        state_.imu.valid = false;
    }
    else if ((status & 0xc0) == 0xc0)
    {
        std::uint8_t data[12] = {};
        if (registers_.read(0, 0x0c, data, sizeof(data)))
        {
            state_.imu = decode_bmi160(data, registers_.now());
            state_.imu_health.success(state_.imu.captured_us);
        }
        else
        {
            state_.imu_health.failure();
            state_.imu.valid = false;
        }
    }
    // No data-ready is not a new sample: keep last success, let age mark stale.
    for (unsigned axis = 0; axis < 2; ++axis)
    {
        auto &encoder = state_.encoders[axis];
        std::uint8_t magnet = 0;
        std::uint8_t angle[2] = {};
        if (!registers_.read(axis + 1, 0x0b, &magnet, 1))
        {
            encoder.health.failure();
            continue;
        }
        encoder.magnet_status = magnet;
        if (!as5600_magnet_ok(magnet) || !registers_.read(axis + 1, 0x0c, angle, sizeof(angle)))
        {
            encoder.health.failure();
            continue;
        }
        encoder.angle_rad = decode_as5600(angle[0], angle[1]);
        encoder.health.success(registers_.now());
    }
}
} // namespace robot
