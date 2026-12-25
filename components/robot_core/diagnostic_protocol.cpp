#include "robot/diagnostic_protocol.hpp"
#include <cstdio>
#include <cmath>

namespace robot
{
bool format_diagnostics(const DiagnosticFrame &frame, TimeUs now, char *text, std::size_t capacity)
{
    // 100 ms is a diagnostics display age, NOT a balance safety threshold.
    constexpr TimeUs display_max_age_us = 100000;
    const int written = std::snprintf(
        text, capacity,
        "diag physical_outputs=disabled buses=%u imu_endpoint=%u m0_endpoint=%u m1_endpoint=%u "
        "imu_init=%u imu_valid=%u "
        "imu_us=%llu accel_mps2=%.5f,%.5f,%.5f gyro_radps=%.5f,%.5f,%.5f "
        "imu_errors=%lu m0_valid=%u m0_rad=%.6f m0_radps=%.4f m0_status=0x%02x m0_us=%llu "
        "m0_errors=%lu m1_valid=%u m1_rad=%.6f m1_radps=%.4f m1_status=0x%02x m1_us=%llu "
        "m1_errors=%lu "
        "attitude_valid=%u roll_rad=%.6f pitch_rad=%.6f attitude_us=%llu "
        "coordinates=native calibration=none filter=complementary\n",
        static_cast<unsigned>(frame.buses_initialized),
        static_cast<unsigned>(frame.imu_endpoint_initialized),
        static_cast<unsigned>(frame.m0_endpoint_initialized),
        static_cast<unsigned>(frame.m1_endpoint_initialized),
        static_cast<unsigned>(frame.imu_initialized),
        static_cast<unsigned>(frame.imu_health.valid(now, display_max_age_us)),
        static_cast<unsigned long long>(frame.imu.captured_us),
        static_cast<double>(frame.imu.acceleration_mps2.x),
        static_cast<double>(frame.imu.acceleration_mps2.y),
        static_cast<double>(frame.imu.acceleration_mps2.z),
        static_cast<double>(frame.imu.gyro_radps.x), static_cast<double>(frame.imu.gyro_radps.y),
        static_cast<double>(frame.imu.gyro_radps.z),
        static_cast<unsigned long>(frame.imu_health.failures),
        static_cast<unsigned>(frame.encoders[0].health.valid(now, display_max_age_us)),
        static_cast<double>(frame.encoders[0].angle_rad),
        static_cast<double>(frame.encoders[0].speed_radps), frame.encoders[0].magnet_status,
        static_cast<unsigned long long>(frame.encoders[0].health.captured_us),
        static_cast<unsigned long>(frame.encoders[0].health.failures),
        static_cast<unsigned>(frame.encoders[1].health.valid(now, display_max_age_us)),
        static_cast<double>(frame.encoders[1].angle_rad),
        static_cast<double>(frame.encoders[1].speed_radps), frame.encoders[1].magnet_status,
        static_cast<unsigned long long>(frame.encoders[1].health.captured_us),
        static_cast<unsigned long>(frame.encoders[1].health.failures),
        static_cast<unsigned>(frame.attitude.valid && std::isfinite(frame.attitude.roll_rad) &&
                              std::isfinite(frame.attitude.pitch_rad) &&
                              frame.imu_health.valid(now, display_max_age_us) &&
                              frame.attitude.captured_us == frame.imu.captured_us),
        static_cast<double>(frame.attitude.roll_rad), static_cast<double>(frame.attitude.pitch_rad),
        static_cast<unsigned long long>(frame.attitude.captured_us));
    return written >= 0 && static_cast<std::size_t>(written) < capacity;
}
} // namespace robot
