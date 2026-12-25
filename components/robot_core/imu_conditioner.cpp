#include "robot/imu_conditioner.hpp"
#include <algorithm>
#include <cmath>

namespace robot
{
namespace
{
constexpr float two_pi = 6.28318530717958647692f;

bool finite(Vector3 v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

float norm3(Vector3 v)
{
    return std::hypot(v.x, std::hypot(v.y, v.z));
}

bool right_handed_mount(const ImuMountConfig &mount)
{
    if (!mount.configured || mount.axis[0] >= 3 || mount.axis[1] >= 3 || mount.axis[2] >= 3)
    {
        return false;
    }
    const unsigned mask = (1u << mount.axis[0]) | (1u << mount.axis[1]) | (1u << mount.axis[2]);
    if (mask != 0x7u)
    {
        return false;
    }
    for (unsigned i = 0; i < 3; ++i)
    {
        if (mount.sign[i] != 1 && mount.sign[i] != -1)
        {
            return false;
        }
    }
    const bool even = (mount.axis[0] == 0 && mount.axis[1] == 1 && mount.axis[2] == 2) ||
                      (mount.axis[0] == 1 && mount.axis[1] == 2 && mount.axis[2] == 0) ||
                      (mount.axis[0] == 2 && mount.axis[1] == 0 && mount.axis[2] == 1);
    const int parity = even ? 1 : -1;
    return parity * mount.sign[0] * mount.sign[1] * mount.sign[2] == 1;
}

bool valid_bias_config(const ImuBiasConfig &config)
{
    return config.required_samples > 0 && std::isfinite(config.max_gyro_norm_radps) &&
           config.max_gyro_norm_radps > 0 && std::isfinite(config.min_accel_norm_mps2) &&
           config.min_accel_norm_mps2 > 0 && std::isfinite(config.max_accel_norm_mps2) &&
           config.max_accel_norm_mps2 > config.min_accel_norm_mps2 &&
           std::isfinite(config.max_gyro_span_radps) && config.max_gyro_span_radps > 0;
}

Vector3 map_vector(Vector3 v, const ImuMountConfig &mount)
{
    const float src[3] = {v.x, v.y, v.z};
    return {static_cast<float>(mount.sign[0]) * src[mount.axis[0]],
            static_cast<float>(mount.sign[1]) * src[mount.axis[1]],
            static_cast<float>(mount.sign[2]) * src[mount.axis[2]]};
}
} // namespace

void ImuConditioner::reset_bias()
{
    gyro_bias_radps_ = {};
    for (unsigned i = 0; i < 3; ++i)
    {
        gyro_sum_[i] = 0;
        gyro_min_[i] = 0;
        gyro_max_[i] = 0;
    }
    collected_ = 0;
    has_timestamp_ = false;
    last_captured_us_ = 0;
    calibrated_ = false;
}

ImuSample ImuConditioner::update(const ImuSample &native_sample)
{
    if (!right_handed_mount(mount_) || !valid_bias_config(bias_config_))
    {
        return {};
    }
    if (!native_sample.valid || !finite(native_sample.acceleration_mps2) ||
        !finite(native_sample.gyro_radps))
    {
        if (!calibrated_)
        {
            collected_ = 0;
        }
        return {};
    }

    const Vector3 body_accel = map_vector(native_sample.acceleration_mps2, mount_);
    const Vector3 body_gyro = map_vector(native_sample.gyro_radps, mount_);

    if (has_timestamp_)
    {
        if (native_sample.captured_us < last_captured_us_)
        {
            if (!calibrated_)
            {
                collected_ = 0;
            }
            last_captured_us_ = native_sample.captured_us;
            return {};
        }
        if (native_sample.captured_us == last_captured_us_)
        {
            if (!calibrated_)
            {
                return {};
            }
            return {body_accel,
                    {body_gyro.x - gyro_bias_radps_.x, body_gyro.y - gyro_bias_radps_.y,
                     body_gyro.z - gyro_bias_radps_.z},
                    native_sample.captured_us,
                    true};
        }
    }
    has_timestamp_ = true;
    last_captured_us_ = native_sample.captured_us;

    if (!calibrated_)
    {
        const float gyro_norm = norm3(body_gyro);
        const float accel_norm = norm3(body_accel);
        if (!std::isfinite(gyro_norm) || !std::isfinite(accel_norm) ||
            gyro_norm > bias_config_.max_gyro_norm_radps ||
            accel_norm < bias_config_.min_accel_norm_mps2 ||
            accel_norm > bias_config_.max_accel_norm_mps2)
        {
            collected_ = 0;
            return {};
        }

        const float g[3] = {body_gyro.x, body_gyro.y, body_gyro.z};
        if (collected_ == 0)
        {
            for (unsigned i = 0; i < 3; ++i)
            {
                gyro_sum_[i] = g[i];
                gyro_min_[i] = g[i];
                gyro_max_[i] = g[i];
            }
            collected_ = 1;
        }
        else
        {
            float next_min[3];
            float next_max[3];
            for (unsigned i = 0; i < 3; ++i)
            {
                next_min[i] = std::min(gyro_min_[i], g[i]);
                next_max[i] = std::max(gyro_max_[i], g[i]);
                if (next_max[i] - next_min[i] > bias_config_.max_gyro_span_radps)
                {
                    collected_ = 0; // Motion during calibration window: discard whole window.
                    return {};
                }
            }
            for (unsigned i = 0; i < 3; ++i)
            {
                gyro_min_[i] = next_min[i];
                gyro_max_[i] = next_max[i];
                gyro_sum_[i] += g[i];
            }
            ++collected_;
        }

        if (collected_ < bias_config_.required_samples)
        {
            return {};
        }

        const double inv = 1.0 / static_cast<double>(collected_);
        gyro_bias_radps_ = {static_cast<float>(gyro_sum_[0] * inv),
                            static_cast<float>(gyro_sum_[1] * inv),
                            static_cast<float>(gyro_sum_[2] * inv)};
        calibrated_ = finite(gyro_bias_radps_);
        if (!calibrated_)
        {
            reset_bias();
            return {};
        }
    }

    const Vector3 unbiased_gyro{body_gyro.x - gyro_bias_radps_.x, body_gyro.y - gyro_bias_radps_.y,
                                body_gyro.z - gyro_bias_radps_.z};
    if (!finite(body_accel) || !finite(unbiased_gyro))
    {
        return {};
    }
    return {body_accel, unbiased_gyro, native_sample.captured_us, true};
}

Attitude apply_pitch_offset(const Attitude &attitude, float pitch_offset_rad)
{
    if (!attitude.valid || !std::isfinite(attitude.roll_rad) ||
        !std::isfinite(attitude.pitch_rad) || !std::isfinite(attitude.pitch_rate_radps) ||
        !std::isfinite(attitude.yaw_rate_radps) || !std::isfinite(pitch_offset_rad))
    {
        return {};
    }
    Attitude out = attitude;
    out.pitch_rad = std::remainder(attitude.pitch_rad - pitch_offset_rad, two_pi);
    out.valid = std::isfinite(out.pitch_rad);
    return out.valid ? out : Attitude{};
}

} // namespace robot
