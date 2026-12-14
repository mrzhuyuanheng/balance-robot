#pragma once

#include "robot/sensor_decode.hpp"
#include <cstddef>

namespace robot
{
// Device slots: BMI160 on bus 0/0x69, AS5600 bus 0/0x36, AS5600 bus 1/0x36.
// Transport returns explicit failure; now() is sampled AFTER a successful read.
class SensorRegisters
{
public:
    virtual ~SensorRegisters() = default;
    virtual bool read(unsigned device, std::uint8_t reg, std::uint8_t *data, std::size_t size) = 0;
    virtual bool write(unsigned device, std::uint8_t reg, std::uint8_t value) = 0;
    virtual void wait_ms(unsigned milliseconds) = 0;
    virtual TimeUs now() = 0;
};

struct EncoderDiagnostic
{
    float angle_rad = 0; // Single-turn native angle [0, 2pi), not wheel odometry.
    std::uint8_t magnet_status = 0;
    SampleHealth health;
};

struct SensorDiagnostics
{
    ImuSample imu;
    SampleHealth imu_health;
    EncoderDiagnostic encoders[2];
    bool imu_initialized = false;
};

// Application-owned, single caller. Raw BMI160 axes, no calibration or fusion.
// Init configures explicit ranges/100Hz ODR then verifies registers. Poll has
// no retries; each failure invalidates immediately without rewriting timestamps.
class ReadonlySensors
{
public:
    explicit ReadonlySensors(SensorRegisters &registers) : registers_(registers) {}

    bool initialize_imu();
    void poll();

    const SensorDiagnostics &snapshot() const
    {
        return state_;
    }

private:
    SensorRegisters &registers_;
    SensorDiagnostics state_;
};
} // namespace robot
