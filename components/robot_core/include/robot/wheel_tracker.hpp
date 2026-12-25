#pragma once

#include "robot/types.hpp"

namespace robot
{

struct AxisTrackerConfig
{
    float velocity_tau_s = 0; // >= 0; 0 uses raw delta/dt, >0 applies 1st-order LPF (seconds).
    float max_interval_s = 0; // > 0; reject intervals long enough to alias full turns.
    float max_step_rad = 0;   // 0 < max_step_rad < pi; reject ambiguous single-step jumps.
};

struct AxisEstimate
{
    float raw_angle_rad = 0;  // Latest wrapped angle in [0, 2pi).
    double unwrapped_rad = 0; // Continuous multi-turn angle (rad).
    float speed_radps = 0;    // Filtered angular speed (rad/s); decays cleanly to zero at rest.
    TimeUs captured_us = 0;
    bool valid = false;
};

// Unwraps single-turn [0, 2pi) encoder readings and estimates angular velocity
// without the upstream SimpleFOC zero-delta velocity freeze defect.
class AxisTracker
{
public:
    explicit AxisTracker(AxisTrackerConfig config) : config_(config) {}

    void reset();
    AxisEstimate update(const EncoderSample &sample);

    const AxisEstimate &state() const
    {
        return state_;
    }

private:
    AxisTrackerConfig config_;
    AxisEstimate state_;
    bool seeded_ = false;
};

struct WheelMountConfig
{
    bool configured = false;
    unsigned left_axis = 0;  // 0 = M0, 1 = M1.
    unsigned right_axis = 1; // Must map to the opposite physical axis.
    int left_sign = 1;       // +1 or -1 so forward travel yields positive wheel angle/speed.
    int right_sign = 1;      // +1 or -1.
    TimeUs max_age_us = 0;   // > 0; reject stale encoder data at control evaluation time.
    TimeUs max_skew_us = 0;  // >= 0; reject mismatched left/right capture timestamps.
};

// Single-source dual-encoder tracker: each physical AS5600 is read once per fast
// tick, feeding per-axis diagnostics/FOC and direction-normalized WheelFeedback.
class WheelTracker
{
public:
    WheelTracker(AxisTrackerConfig axis_config, WheelMountConfig mount_config)
        : axes_{AxisTracker(axis_config), AxisTracker(axis_config)}, mount_(mount_config)
    {
    }

    void reset();
    AxisEstimate update_axis(unsigned axis_index, const EncoderSample &sample);
    const AxisEstimate &axis(unsigned axis_index) const;
    WheelFeedback feedback(TimeUs now, float left_iq_a = 0, float right_iq_a = 0) const;

private:
    AxisTracker axes_[2];
    WheelMountConfig mount_;
};

} // namespace robot
