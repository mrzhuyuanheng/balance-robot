#include "robot/complementary_filter.hpp"
#include "robot/state_estimator.hpp"
#include "robot/wheel_tracker.hpp"
#include "test_support.hpp"
#include <cmath>
#include <limits>
#include <cstring>
using namespace robot;

ImuSample sample(float pitch, TimeUs time)
{
    return {{-9.80665f * std::sin(pitch), 0, 9.80665f * std::cos(pitch)}, {}, time, true};
}

void startup()
{
    ComplementaryFilter filter({0.5f, 0.1f});
    auto a = filter.update(sample(0.2f, 1000));
    CHECK(a.valid && near(a.pitch_rad, 0.2f));
    CHECK(a.captured_us == 1000);
    filter.reset();
    a = filter.update(sample(-0.3f, 2000));
    CHECK(a.valid && near(a.pitch_rad, -0.3f));
    CHECK(!filter.update({}).valid);
}

void variable_dt()
{
    ComplementaryFilter filter({0.5f, 0.1f});
    filter.update(sample(0, 1000));
    auto s = sample(0, 11000);
    s.gyro_radps.y = 1;
    CHECK(near(filter.update(s).pitch_rad, (0.5f / 0.51f) * 0.01f));
    s.captured_us = 31000;
    CHECK(near(filter.update(s).pitch_rad, (0.5f / 0.52f) * ((0.5f / 0.51f) * 0.01f + 0.02f)));
}

void invalid()
{
    ComplementaryFilter filter({0.5f, 0.1f});
    filter.update(sample(0, 1000));
    auto s = sample(0.2f, 1000);
    CHECK(near(filter.update(s).pitch_rad, 0)); // No re-integration of duplicate.
    CHECK(!filter.update(sample(0, 999)).valid);
    CHECK(filter.update(sample(0.3f, 2000)).valid); // Reseed after clock error.
    CHECK(!filter.update(sample(0, 202000)).valid); // Too long a gap, no integration.
    s = sample(0, 203000);
    s.gyro_radps.x = std::numeric_limits<float>::quiet_NaN();
    CHECK(!filter.update(s).valid);
    s = sample(0, 204000);
    s.acceleration_mps2 = {};
    CHECK(!filter.update(s).valid);
    ComplementaryFilter bad({0, 0.1f});
    CHECK(!bad.update(sample(0, 1000)).valid);
}

void estimator()
{
    StateEstimator e({true, 0.1f});
    Attitude a;
    a.valid = true;
    a.pitch_rad = 0.1f;
    a.pitch_rate_radps = 0.2f;
    a.yaw_rate_radps = 0.3f;
    a.captured_us = 100;
    WheelFeedback w;
    w.valid = true;
    w.captured_us = 101;
    w.left_angle_rad = w.right_angle_rad = 2;
    w.left_speed_radps = 1;
    w.right_speed_radps = 3;
    auto s = e.update(a, w);
    CHECK(s.valid && near(s.position_m, 0)); // Reset/first sample establishes origin.
    CHECK(near(s.speed_mps, 0.2f));
    CHECK(near(s.pitch_rad, 0.1f) && near(s.yaw_rate_radps, 0.3f));
    w.left_angle_rad = 3;
    w.right_angle_rad = 5;
    CHECK(near(e.update(a, w).position_m, 0.2f));
    w.valid = false;
    CHECK(!e.update(a, w).valid);
    e.reset();
    w.valid = true;
    CHECK(near(e.update(a, w).position_m, 0));
    StateEstimator invalid_first({true, 0.1f});
    a.pitch_rad = std::numeric_limits<float>::quiet_NaN();
    w.left_angle_rad = w.right_angle_rad = 0;
    CHECK(!invalid_first.update(a, w).valid);
    a.pitch_rad = 0;
    w.left_angle_rad = w.right_angle_rad = 5;
    CHECK(near(invalid_first.update(a, w).position_m, 0)); // Bad first sample cannot set origin.
    StateEstimator unconfigured({false, 0});
    CHECK(!unconfigured.update(a, w).valid);
}

void wheel_unwrap()
{
    constexpr float two_pi = 6.283185307179586f;
    constexpr float lsb = two_pi / 4096.0f;
    AxisTracker tracker({0, 0.05f, 2.0f});
    // Forward wrap across 4095 -> 0 adds +1 LSB instead of jumping -2pi.
    const auto first = tracker.update({4095.0f * lsb, 0x20, 1000, true});
    CHECK(first.valid && near(static_cast<float>(first.unwrapped_rad), 4095.0f * lsb));
    CHECK(near(first.speed_radps, 0));
    const auto second = tracker.update({0.0f, 0x20, 2000, true});
    CHECK(second.valid);
    CHECK(std::fabs(second.unwrapped_rad - static_cast<double>(two_pi)) < 1e-5);
    CHECK(std::fabs(second.speed_radps - lsb / 0.001f) < 1e-3f);

    // Reverse wrap across 0 -> 4095 subtracts 1 LSB cleanly.
    const auto third = tracker.update({4095.0f * lsb, 0x20, 3000, true});
    CHECK(third.valid);
    CHECK(std::fabs(third.unwrapped_rad - static_cast<double>(4095.0f * lsb)) < 1e-5);
    CHECK(std::fabs(third.speed_radps + lsb / 0.001f) < 1e-3f);
}

void wheel_zero_speed()
{
    // Regression test for upstream SimpleFOC Sensor::getVelocity() zero-delta freeze:
    // when the wheel stops (delta == 0), velocity MUST decay to 0 instead of freezing.
    AxisTracker raw({0, 0.05f, 2.0f});
    CHECK(raw.update({1.0f, 0x20, 1000, true}).valid);
    CHECK(std::fabs(raw.update({1.1f, 0x20, 2000, true}).speed_radps - 100.0f) < 1e-2f);
    // Duplicate timestamp does not decay or re-integrate.
    CHECK(std::fabs(raw.update({1.1f, 0x20, 2000, true}).speed_radps - 100.0f) < 1e-2f);
    // Stopped wheel with advancing timestamp immediately drops to 0 when tau=0.
    CHECK(near(raw.update({1.1f, 0x20, 3000, true}).speed_radps, 0.0f));

    AxisTracker filtered({0.010f, 0.05f, 2.0f});
    CHECK(filtered.update({1.0f, 0x20, 1000, true}).valid);
    const float moving = filtered.update({1.1f, 0x20, 2000, true}).speed_radps;
    CHECK(moving > 5.0f);
    float previous = moving;
    for (unsigned i = 1; i <= 80; ++i)
    {
        const float current = filtered.update({1.1f, 0x20, 2000 + i * 1000, true}).speed_radps;
        CHECK(current < previous);
        previous = current;
    }
    CHECK(std::fabs(previous) < 0.01f);
}

void wheel_gaps()
{
    AxisTracker tracker({0.01f, 0.02f, 1.5f});
    CHECK(tracker.update({0.5f, 0x20, 10000, true}).valid);
    // Sampling gap > 20ms could alias full rotations: invalidate rather than guess.
    CHECK(!tracker.update({0.6f, 0x20, 35000, true}).valid);
    // Next healthy sample reseeds cleanly with zero velocity spike.
    const auto reseeded = tracker.update({0.7f, 0x20, 36000, true});
    CHECK(reseeded.valid && near(reseeded.speed_radps, 0));
    // Ambiguous single-step jump (> 1.5 rad) is rejected.
    CHECK(!tracker.update({2.8f, 0x20, 37000, true}).valid);
    // Non-monotonic timestamp and invalid samples are rejected.
    CHECK(tracker.update({0.5f, 0x20, 40000, true}).valid);
    CHECK(!tracker.update({0.5f, 0x20, 39999, true}).valid);
    CHECK(!tracker.update({0.5f, 0x20, 41000, false}).valid);
    // Invalid configuration never produces valid output.
    AxisTracker bad_step({0, 0.05f, 4.0f});
    CHECK(!bad_step.update({0.5f, 0x20, 1000, true}).valid);
}

void wheel_skew_and_signs()
{
    // Map M1 (-1) to left wheel and M0 (+1) to right wheel; max age 10ms, max skew 2ms.
    WheelTracker wheels({0, 0.05f, 2.0f}, {true, 1, 0, -1, 1, 10000, 2000});
    wheels.update_axis(0, {1.0f, 0x20, 1000, true});
    wheels.update_axis(1, {2.0f, 0x20, 1100, true});
    wheels.update_axis(0, {1.1f, 0x20, 2000, true}); // M0 +0.1 rad in 1ms -> right +100 rad/s
    wheels.update_axis(1, {1.8f, 0x20, 2100, true}); // M1 -0.2 rad in 1ms -> left +200 rad/s
    const auto ok = wheels.feedback(2500, -0.3f, 0.4f);
    CHECK(ok.valid);
    CHECK(ok.captured_us == 2000);
    CHECK(near(ok.left_angle_rad, -1.8f) && near(ok.right_angle_rad, 1.1f));
    CHECK(std::fabs(ok.left_speed_radps - 200.0f) < 1e-2f);
    CHECK(std::fabs(ok.right_speed_radps - 100.0f) < 1e-2f);
    CHECK(near(ok.left_iq_a, -0.3f) && near(ok.right_iq_a, 0.4f));

    // Stale data at query time is rejected.
    CHECK(!wheels.feedback(12000).valid);

    // 200ms cross-wheel skew (e.g. one bus stalled earlier) is rejected.
    wheels.update_axis(0, {1.2f, 0x20, 3000, true});
    wheels.update_axis(1, {1.7f, 0x20, 203000, false}); // gap reset then reseed at 203ms
    wheels.update_axis(1, {1.7f, 0x20, 203000, true});
    CHECK(!wheels.feedback(203500).valid);

    // Unconfigured mount keeps per-axis tracking alive for diagnostics but blocks vehicle feedback.
    WheelTracker unconfigured({0, 0.05f, 2.0f}, {});
    CHECK(unconfigured.update_axis(0, {0.5f, 0x20, 1000, true}).valid);
    CHECK(unconfigured.update_axis(1, {0.5f, 0x20, 1000, true}).valid);
    CHECK(!unconfigured.feedback(1000).valid);
}

int main(int argc, char **argv)
{
    CHECK(argc == 2);
    if (!std::strcmp(argv[1], "startup"))
    {
        startup();
    }
    else if (!std::strcmp(argv[1], "variable_dt"))
    {
        variable_dt();
    }
    else if (!std::strcmp(argv[1], "invalid"))
    {
        invalid();
    }
    else if (!std::strcmp(argv[1], "estimator"))
    {
        estimator();
    }
    else if (!std::strcmp(argv[1], "wheel_unwrap"))
    {
        wheel_unwrap();
    }
    else if (!std::strcmp(argv[1], "wheel_zero_speed"))
    {
        wheel_zero_speed();
    }
    else if (!std::strcmp(argv[1], "wheel_gaps"))
    {
        wheel_gaps();
    }
    else if (!std::strcmp(argv[1], "wheel_skew_and_signs"))
    {
        wheel_skew_and_signs();
    }
    else
    {
        return 2;
    }
}
