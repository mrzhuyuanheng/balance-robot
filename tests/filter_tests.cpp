#include "robot/complementary_filter.hpp"
#include "robot/state_estimator.hpp"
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
    else
    {
        return 2;
    }
}
