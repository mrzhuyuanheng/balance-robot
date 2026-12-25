#include "robot/diagnostic_protocol.hpp"
#include "test_support.hpp"
#include <cstring>
#include <limits>
using namespace robot;

int main()
{
    DiagnosticFrame frame;
    frame.imu_initialized = frame.buses_initialized = true;
    frame.imu_endpoint_initialized = frame.m0_endpoint_initialized = frame.m1_endpoint_initialized =
        true;
    frame.imu.valid = true;
    frame.imu.captured_us = 100;
    frame.imu_health.success(100);
    frame.attitude.valid = true;
    frame.attitude.captured_us = 100;
    frame.attitude.pitch_rad = 0.2f;
    char text[1024];
    CHECK(format_diagnostics(frame, 101, text, sizeof(text)));
    CHECK(std::strstr(text, "attitude_valid=1") && std::strstr(text, "pitch_rad=0.200000"));
    CHECK(std::strstr(text, "m0_radps=0.0000") && std::strstr(text, "m1_radps=0.0000"));
    CHECK(std::strstr(text, "coordinates=native") && std::strstr(text, "filter=complementary"));
    CHECK(format_diagnostics(frame, 100100, text, sizeof(text)));
    CHECK(std::strstr(text, "attitude_valid=0") && std::strstr(text, "imu_valid=0"));
    frame.imu_endpoint_initialized = false;
    CHECK(format_diagnostics(frame, 101, text, sizeof(text)));
    CHECK(std::strstr(text, "buses=1 imu_endpoint=0")); // Bus state is independent.
    frame.imu_endpoint_initialized = true;
    CHECK(!format_diagnostics(frame, 101, text, 5));
    frame.attitude.pitch_rad = std::numeric_limits<float>::infinity();
    CHECK(format_diagnostics(frame, 101, text, sizeof(text)));
    CHECK(std::strstr(text, "attitude_valid=0"));
}
