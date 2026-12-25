#pragma once

#include "robot/imu_conditioner.hpp"
#include "robot/types.hpp"
#include "robot/wheel_tracker.hpp"
#include <array>
#include <cstdint>

namespace robot::sim
{

// Simulation-only proxy physical parameters (SI units) scaled to the assembled
// 392g / 65.5mm-wheel V4 vehicle. NOT measured hardware identification constants.
struct PlantParams
{
    float body_mass_kg = 0.300f;
    float wheel_mass_kg = 0.046f;
    float wheel_radius_m = 0.03275f;
    float wheel_track_m = 0.146f;
    float com_height_m = 0.022f;
    float imu_height_m = 0.045f;
    float body_pitch_inertia_kgm2 = 0.00024f;
    float body_yaw_inertia_kgm2 = 0.00048f;
    float wheel_inertia_kgm2 = 0.0000247f;
    float joint_damping_nms = 0.0004f;
    float yaw_damping_nms = 0.0008f;
    float motor_tau_s = 0.002f;
    float motor_max_torque_nm = 0.12f;
    float torque_constant_nm_per_a = 0.08f;
    float max_ground_tilt_rad = 1.35f; // Floor contact stop (~77 deg).
};

struct VirtualSensorConfig
{
    // Non-trivial right-handed mount exercises ImuConditioner axis permutation in closed loop.
    ImuMountConfig imu_mount{true, {1, 0, 2}, {1, -1, 1}};
    Vector3 true_gyro_bias_radps{-0.025f, 0.035f, -0.012f};
    float accel_noise_std_mps2 = 0.03f;
    float gyro_noise_std_radps = 0.003f;
    // M1 (-1) on left wheel, M0 (+1) on right wheel exercises WheelTracker mapping & signs.
    WheelMountConfig wheel_mount{true, 1, 0, -1, 1, 20000, 3000};
    unsigned encoder_counts = 4096;
    std::uint32_t noise_seed = 0x56345349u;
};

struct PlantState
{
    double x_m = 0;
    double v_mps = 0;
    double pitch_rad = 0;
    double pitch_rate_radps = 0;
    double yaw_rad = 0;
    double yaw_rate_radps = 0;
    double world_x_m = 0;
    double world_y_m = 0;
    double left_wheel_rad = 0;  // World rotation of left wheel around axle (+forward).
    double right_wheel_rad = 0; // World rotation of right wheel around axle (+forward).
    double applied_left_nm = 0;
    double applied_right_nm = 0;
    double linear_accel_mps2 = 0;
    double pitch_accel_radps2 = 0;
    bool held_stationary = true;
};

class BalancePlant
{
public:
    BalancePlant(PlantParams params = {}, VirtualSensorConfig sensors = {});

    void reset(double initial_pitch_rad = 0, bool held_stationary = true);
    void release_hold();
    void release_hold(double initial_pitch_rad);
    void step(double dt_s, MotorCommand command, double external_pitch_torque_nm = 0);

    ImuSample sample_imu(TimeUs now);
    EncoderSample sample_encoder(unsigned axis_index, TimeUs now) const;

    const PlantState &state() const
    {
        return state_;
    }

    const PlantParams &params() const
    {
        return params_;
    }

    const VirtualSensorConfig &sensor_config() const
    {
        return sensors_;
    }

    float left_iq_a() const;
    float right_iq_a() const;

private:
    float gaussian_noise(float stddev);

    PlantParams params_;
    VirtualSensorConfig sensors_;
    PlantState state_;
    std::uint32_t rng_state_ = 1;
};

// Solves the discrete-time Algebraic Riccati Equation (DARE) for the linearized
// [position_m, speed_mps, pitch_rad, pitch_rate_radps] state order and common
// per-wheel torque output u_common (total axle torque = 2 * u_common).
std::array<float, 4> design_discrete_lqr(const PlantParams &params, float dt_s,
                                         std::array<float, 4> q_diag = {8.0f, 4.0f, 50.0f, 1.5f},
                                         float r_weight = 1200.0f);

} // namespace robot::sim
