#pragma once

#include "robot/attitude_filter.hpp"

namespace robot
{

struct ImuMountConfig
{
    bool configured = false;
    // Body {x forward, y left, z up} mapped from chip {0=x, 1=y, 2=z}.
    // Must form a right-handed signed permutation (determinant == +1).
    unsigned axis[3] = {0, 1, 2};
    int sign[3] = {1, 1, 1};
};

struct ImuBiasConfig
{
    unsigned required_samples = 0; // > 0 consecutive stationary samples required.
    float max_gyro_norm_radps = 0; // > 0 max body |gyro| accepted as stationary.
    float min_accel_norm_mps2 = 0; // > 0 min |accel| (rejects free-fall / dead sensor).
    float max_accel_norm_mps2 = 0; // > min max |accel| (rejects linear shake / impact).
    float max_gyro_span_radps = 0; // > 0 max peak-to-peak axis excursion across window.
};

// Pure C++ preprocessor between native ImuReader and body-frame AttitudeFilter:
// applies validated right-handed axis mapping and stationary gyro bias removal,
// plus mechanical equilibrium pitch trim on fused Attitude.
class ImuConditioner
{
public:
    ImuConditioner(ImuMountConfig mount, ImuBiasConfig bias) : mount_(mount), bias_config_(bias) {}

    void reset_bias();
    ImuSample update(const ImuSample &native_sample);

    bool calibrated() const
    {
        return calibrated_;
    }

    Vector3 gyro_bias_radps() const
    {
        return gyro_bias_radps_;
    }

private:
    ImuMountConfig mount_;
    ImuBiasConfig bias_config_;
    Vector3 gyro_bias_radps_;
    double gyro_sum_[3] = {0, 0, 0};
    float gyro_min_[3] = {0, 0, 0};
    float gyro_max_[3] = {0, 0, 0};
    TimeUs last_captured_us_ = 0;
    unsigned collected_ = 0;
    bool has_timestamp_ = false;
    bool calibrated_ = false;
};

Attitude apply_pitch_offset(const Attitude &attitude, float pitch_offset_rad);

} // namespace robot
