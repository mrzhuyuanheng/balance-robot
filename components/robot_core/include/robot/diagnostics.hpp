#pragma once
#include "robot/attitude_filter.hpp"
#include "robot/sample_health.hpp"

namespace robot
{
struct WheelDiagnostic
{
    float angle_rad = 0;
    float speed_radps = 0;
    std::uint8_t magnet_status = 0;
    SampleHealth health;
};

// Value snapshot only: no device pointers, RTOS types or mutable controllers.
struct DiagnosticFrame
{
    ImuSample imu;
    SampleHealth imu_health;
    Attitude attitude;
    WheelDiagnostic encoders[2];
    TimeUs published_us = 0;
    bool buses_initialized = false;
    bool imu_initialized = false;
    bool imu_endpoint_initialized = false;
    bool m0_endpoint_initialized = false;
    bool m1_endpoint_initialized = false;
};
} // namespace robot
