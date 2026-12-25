#include "balance_plant.hpp"
#include <algorithm>
#include <cmath>

namespace robot::sim
{
namespace
{
constexpr double gravity_mps2 = 9.80665;
constexpr double two_pi = 6.28318530717958647692;

struct Derivatives
{
    double dx = 0;
    double dv = 0;
    double dpitch = 0;
    double dpitch_rate = 0;
    double dyaw = 0;
    double dyaw_rate = 0;
    double dworld_x = 0;
    double dworld_y = 0;
    double dleft_wheel = 0;
    double dright_wheel = 0;
};

Derivatives evaluate_dynamics(const PlantParams &p, const PlantState &s, double left_torque_nm,
                              double right_torque_nm, double external_pitch_torque_nm)
{
    const double r = p.wheel_radius_m;
    const double w = p.wheel_track_m;
    const double mb = p.body_mass_kg;
    const double l = p.com_height_m;
    const double mt = mb + 2.0 * p.wheel_mass_kg + 2.0 * p.wheel_inertia_kgm2 / (r * r);
    const double jp = p.body_pitch_inertia_kgm2 + mb * l * l;

    const double left_wheel_rate = (s.v_mps - 0.5 * w * s.yaw_rate_radps) / r;
    const double right_wheel_rate = (s.v_mps + 0.5 * w * s.yaw_rate_radps) / r;
    const double net_left =
        left_torque_nm - p.joint_damping_nms * (left_wheel_rate - s.pitch_rate_radps);
    const double net_right =
        right_torque_nm - p.joint_damping_nms * (right_wheel_rate - s.pitch_rate_radps);
    const double sum_torque = net_left + net_right;

    const double c = std::cos(s.pitch_rad);
    const double sn = std::sin(s.pitch_rad);
    const double mbl_c = mb * l * c;
    const double det = mt * jp - mbl_c * mbl_c;

    const double rhs_x = sum_torque / r + mb * l * sn * s.pitch_rate_radps * s.pitch_rate_radps;
    const double rhs_pitch = mb * gravity_mps2 * l * sn - sum_torque + external_pitch_torque_nm;

    Derivatives d;
    d.dx = s.v_mps;
    d.dv = (jp * rhs_x - mbl_c * rhs_pitch) / det;
    d.dpitch = s.pitch_rate_radps;
    d.dpitch_rate = (mt * rhs_pitch - mbl_c * rhs_x) / det;

    const double wheel_eff_mass = p.wheel_mass_kg + p.wheel_inertia_kgm2 / (r * r);
    const double jz = p.body_yaw_inertia_kgm2 + 2.0 * wheel_eff_mass * (0.5 * w) * (0.5 * w);
    d.dyaw = s.yaw_rate_radps;
    d.dyaw_rate =
        (0.5 * w / r) * (net_right - net_left) / jz - (p.yaw_damping_nms / jz) * s.yaw_rate_radps;

    d.dworld_x = s.v_mps * std::cos(s.yaw_rad);
    d.dworld_y = s.v_mps * std::sin(s.yaw_rad);
    d.dleft_wheel = left_wheel_rate;
    d.dright_wheel = right_wheel_rate;
    return d;
}

PlantState advance_state(const PlantState &s, const Derivatives &d, double h)
{
    PlantState next = s;
    next.x_m += h * d.dx;
    next.v_mps += h * d.dv;
    next.pitch_rad += h * d.dpitch;
    next.pitch_rate_radps += h * d.dpitch_rate;
    next.yaw_rad += h * d.dyaw;
    next.yaw_rate_radps += h * d.dyaw_rate;
    next.world_x_m += h * d.dworld_x;
    next.world_y_m += h * d.dworld_y;
    next.left_wheel_rad += h * d.dleft_wheel;
    next.right_wheel_rad += h * d.dright_wheel;
    return next;
}

using Mat4 = std::array<std::array<double, 4>, 4>;
using Vec4 = std::array<double, 4>;

Mat4 mat_mul(const Mat4 &a, const Mat4 &b)
{
    Mat4 out{};
    for (unsigned i = 0; i < 4; ++i)
    {
        for (unsigned k = 0; k < 4; ++k)
        {
            for (unsigned j = 0; j < 4; ++j)
            {
                out[i][j] += a[i][k] * b[k][j];
            }
        }
    }
    return out;
}

Mat4 mat_transpose(const Mat4 &a)
{
    Mat4 out{};
    for (unsigned i = 0; i < 4; ++i)
    {
        for (unsigned j = 0; j < 4; ++j)
        {
            out[i][j] = a[j][i];
        }
    }
    return out;
}

Vec4 mat_vec(const Mat4 &a, const Vec4 &v)
{
    Vec4 out{};
    for (unsigned i = 0; i < 4; ++i)
    {
        for (unsigned j = 0; j < 4; ++j)
        {
            out[i] += a[i][j] * v[j];
        }
    }
    return out;
}
} // namespace

BalancePlant::BalancePlant(PlantParams params, VirtualSensorConfig sensors)
    : params_(params), sensors_(sensors), rng_state_(sensors.noise_seed ? sensors.noise_seed : 1u)
{
}

void BalancePlant::reset(double initial_pitch_rad, bool held_stationary)
{
    state_ = {};
    state_.pitch_rad = initial_pitch_rad;
    state_.held_stationary = held_stationary;
    rng_state_ = sensors_.noise_seed ? sensors_.noise_seed : 1u;
}

void BalancePlant::release_hold()
{
    state_.pitch_rate_radps = 0;
    state_.held_stationary = false;
}

void BalancePlant::release_hold(double initial_pitch_rad)
{
    state_.pitch_rad = initial_pitch_rad;
    state_.pitch_rate_radps = 0;
    state_.held_stationary = false;
}

void BalancePlant::step(double dt_s, MotorCommand command, double external_pitch_torque_nm)
{
    if (dt_s <= 0)
    {
        return;
    }
    if (state_.held_stationary)
    {
        state_.applied_left_nm = 0;
        state_.applied_right_nm = 0;
        state_.v_mps = 0;
        state_.pitch_rate_radps = 0;
        state_.yaw_rate_radps = 0;
        state_.linear_accel_mps2 = 0;
        state_.pitch_accel_radps2 = 0;
        return;
    }

    const double max_t = params_.motor_max_torque_nm;
    const double target_left =
        command.enabled ? std::clamp(static_cast<double>(command.left_nm), -max_t, max_t) : 0.0;
    const double target_right =
        command.enabled ? std::clamp(static_cast<double>(command.right_nm), -max_t, max_t) : 0.0;

    if (params_.motor_tau_s <= 0)
    {
        state_.applied_left_nm = target_left;
        state_.applied_right_nm = target_right;
    }
    else
    {
        const double alpha = dt_s / (static_cast<double>(params_.motor_tau_s) + dt_s);
        state_.applied_left_nm += alpha * (target_left - state_.applied_left_nm);
        state_.applied_right_nm += alpha * (target_right - state_.applied_right_nm);
    }

    const double tl = state_.applied_left_nm;
    const double tr = state_.applied_right_nm;
    const auto k1 = evaluate_dynamics(params_, state_, tl, tr, external_pitch_torque_nm);
    const auto k2 = evaluate_dynamics(params_, advance_state(state_, k1, 0.5 * dt_s), tl, tr,
                                      external_pitch_torque_nm);
    const auto k3 = evaluate_dynamics(params_, advance_state(state_, k2, 0.5 * dt_s), tl, tr,
                                      external_pitch_torque_nm);
    const auto k4 = evaluate_dynamics(params_, advance_state(state_, k3, dt_s), tl, tr,
                                      external_pitch_torque_nm);

    const double sixth = dt_s / 6.0;
    state_.x_m += sixth * (k1.dx + 2.0 * k2.dx + 2.0 * k3.dx + k4.dx);
    state_.v_mps += sixth * (k1.dv + 2.0 * k2.dv + 2.0 * k3.dv + k4.dv);
    state_.pitch_rad += sixth * (k1.dpitch + 2.0 * k2.dpitch + 2.0 * k3.dpitch + k4.dpitch);
    state_.pitch_rate_radps +=
        sixth * (k1.dpitch_rate + 2.0 * k2.dpitch_rate + 2.0 * k3.dpitch_rate + k4.dpitch_rate);
    state_.yaw_rad += sixth * (k1.dyaw + 2.0 * k2.dyaw + 2.0 * k3.dyaw + k4.dyaw);
    state_.yaw_rate_radps +=
        sixth * (k1.dyaw_rate + 2.0 * k2.dyaw_rate + 2.0 * k3.dyaw_rate + k4.dyaw_rate);
    state_.world_x_m += sixth * (k1.dworld_x + 2.0 * k2.dworld_x + 2.0 * k3.dworld_x + k4.dworld_x);
    state_.world_y_m += sixth * (k1.dworld_y + 2.0 * k2.dworld_y + 2.0 * k3.dworld_y + k4.dworld_y);
    state_.left_wheel_rad +=
        sixth * (k1.dleft_wheel + 2.0 * k2.dleft_wheel + 2.0 * k3.dleft_wheel + k4.dleft_wheel);
    state_.right_wheel_rad +=
        sixth * (k1.dright_wheel + 2.0 * k2.dright_wheel + 2.0 * k3.dright_wheel + k4.dright_wheel);

    if (std::fabs(state_.pitch_rad) >= params_.max_ground_tilt_rad)
    {
        state_.pitch_rad =
            std::copysign(static_cast<double>(params_.max_ground_tilt_rad), state_.pitch_rad);
        state_.pitch_rate_radps = 0;
        state_.pitch_accel_radps2 = 0;
        state_.v_mps *= std::exp(-8.0 * dt_s);
        state_.yaw_rate_radps *= std::exp(-8.0 * dt_s);
        state_.linear_accel_mps2 = 0;
    }
    else
    {
        const auto end_d = evaluate_dynamics(params_, state_, tl, tr, external_pitch_torque_nm);
        state_.linear_accel_mps2 = end_d.dv;
        state_.pitch_accel_radps2 = end_d.dpitch_rate;
    }
}

float BalancePlant::gaussian_noise(float stddev)
{
    if (stddev <= 0)
    {
        return 0;
    }
    // Central-limit sum of 6 xorshift32 uniforms in [-0.5, 0.5] -> mean 0, variance 6/12 = 0.5.
    double sum = 0;
    for (unsigned i = 0; i < 6; ++i)
    {
        std::uint32_t x = rng_state_;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        rng_state_ = x;
        sum += (static_cast<double>(x) / 4294967295.0) - 0.5;
    }
    return static_cast<float>(sum * 1.4142135623730951 * static_cast<double>(stddev));
}

ImuSample BalancePlant::sample_imu(TimeUs now)
{
    const double c = std::cos(state_.pitch_rad);
    const double sn = std::sin(state_.pitch_rad);
    const double h = params_.imu_height_m;

    // Specific force f_body = R_WB^T * (a_imu_world - g_world) in body frame {x fwd, y left, z up}.
    const float body_acc[3] = {
        static_cast<float>(state_.linear_accel_mps2 * c + h * state_.pitch_accel_radps2 -
                           gravity_mps2 * sn),
        static_cast<float>(state_.yaw_rate_radps * state_.v_mps),
        static_cast<float>(state_.linear_accel_mps2 * sn -
                           h * state_.pitch_rate_radps * state_.pitch_rate_radps +
                           gravity_mps2 * c)};

    const float body_gyro[3] = {static_cast<float>(-state_.yaw_rate_radps * sn),
                                static_cast<float>(state_.pitch_rate_radps),
                                static_cast<float>(state_.yaw_rate_radps * c)};

    // Inverse mapping from body frame into raw BMI160 chip frame, then add chip bias & noise.
    float chip_acc[3] = {0, 0, 0};
    float chip_gyro[3] = {0, 0, 0};
    const auto &m = sensors_.imu_mount;
    for (unsigned i = 0; i < 3; ++i)
    {
        const unsigned chip_idx = m.axis[i] < 3 ? m.axis[i] : i;
        const float sgn = m.sign[i] >= 0 ? 1.0f : -1.0f;
        chip_acc[chip_idx] = sgn * body_acc[i];
        chip_gyro[chip_idx] = sgn * body_gyro[i];
    }

    chip_acc[0] += gaussian_noise(sensors_.accel_noise_std_mps2);
    chip_acc[1] += gaussian_noise(sensors_.accel_noise_std_mps2);
    chip_acc[2] += gaussian_noise(sensors_.accel_noise_std_mps2);

    chip_gyro[0] += sensors_.true_gyro_bias_radps.x + gaussian_noise(sensors_.gyro_noise_std_radps);
    chip_gyro[1] += sensors_.true_gyro_bias_radps.y + gaussian_noise(sensors_.gyro_noise_std_radps);
    chip_gyro[2] += sensors_.true_gyro_bias_radps.z + gaussian_noise(sensors_.gyro_noise_std_radps);

    return {{chip_acc[0], chip_acc[1], chip_acc[2]},
            {chip_gyro[0], chip_gyro[1], chip_gyro[2]},
            now,
            true};
}

EncoderSample BalancePlant::sample_encoder(unsigned axis_index, TimeUs now) const
{
    const auto &wm = sensors_.wheel_mount;
    double shaft_rad = 0;
    if (axis_index == wm.left_axis)
    {
        shaft_rad = static_cast<double>(wm.left_sign) * (state_.left_wheel_rad - state_.pitch_rad);
    }
    else if (axis_index == wm.right_axis)
    {
        shaft_rad =
            static_cast<double>(wm.right_sign) * (state_.right_wheel_rad - state_.pitch_rad);
    }
    double wrapped = std::fmod(shaft_rad, two_pi);
    if (wrapped < 0)
    {
        wrapped += two_pi;
    }
    const unsigned counts = sensors_.encoder_counts > 0 ? sensors_.encoder_counts : 4096u;
    const unsigned code = static_cast<unsigned>(std::floor((wrapped / two_pi) * counts)) % counts;
    const float quantized = static_cast<float>(static_cast<double>(code) * (two_pi / counts));
    return {quantized, 0x20, now, true};
}

float BalancePlant::left_iq_a() const
{
    return params_.torque_constant_nm_per_a > 0
               ? static_cast<float>(state_.applied_left_nm / params_.torque_constant_nm_per_a)
               : 0.0f;
}

float BalancePlant::right_iq_a() const
{
    return params_.torque_constant_nm_per_a > 0
               ? static_cast<float>(state_.applied_right_nm / params_.torque_constant_nm_per_a)
               : 0.0f;
}

std::array<float, 4> design_discrete_lqr(const PlantParams &p, float dt_s,
                                         std::array<float, 4> q_diag, float r_weight)
{
    const double r = p.wheel_radius_m;
    const double mb = p.body_mass_kg;
    const double l = p.com_height_m;
    const double mt = mb + 2.0 * p.wheel_mass_kg + 2.0 * p.wheel_inertia_kgm2 / (r * r);
    const double jp = p.body_pitch_inertia_kgm2 + mb * l * l;
    const double mbl = mb * l;
    const double det = mt * jp - mbl * mbl;
    const double bw2 = 2.0 * p.joint_damping_nms;

    // Continuous linearized dynamics around upright: state = [x, v, pitch, pitch_rate], u =
    // u_common.
    Mat4 ac{};
    ac[0][1] = 1.0;
    ac[2][3] = 1.0;

    // From [mt, mbl; mbl, jp] * [dv; dw] = [(-bw2/r^2)*v + (bw2/r)*w + (2/r)*u;
    //                                       (mb*g*l)*pitch + (bw2/r)*v - bw2*w - 2*u]
    const double f1_v = -bw2 / (r * r);
    const double f1_w = bw2 / r;
    const double f1_u = 2.0 / r;
    const double f2_v = bw2 / r;
    const double f2_th = mb * gravity_mps2 * l;
    const double f2_w = -bw2;
    const double f2_u = -2.0;

    ac[1][1] = (jp * f1_v - mbl * f2_v) / det;
    ac[1][2] = (-mbl * f2_th) / det;
    ac[1][3] = (jp * f1_w - mbl * f2_w) / det;

    ac[3][1] = (mt * f2_v - mbl * f1_v) / det;
    ac[3][2] = (mt * f2_th) / det;
    ac[3][3] = (mt * f2_w - mbl * f1_w) / det;

    const Vec4 bc = {0.0, (jp * f1_u - mbl * f2_u) / det, 0.0, (mt * f2_u - mbl * f1_u) / det};

    // 4th-order matrix exponential discretization at dt_s.
    const double t = dt_s;
    Mat4 eye{};
    for (unsigned i = 0; i < 4; ++i)
    {
        eye[i][i] = 1.0;
    }
    const Mat4 ac2 = mat_mul(ac, ac);
    const Mat4 ac3 = mat_mul(ac2, ac);
    const Mat4 ac4 = mat_mul(ac3, ac);

    Mat4 ad{};
    Mat4 psi{};
    for (unsigned i = 0; i < 4; ++i)
    {
        for (unsigned j = 0; j < 4; ++j)
        {
            ad[i][j] = eye[i][j] + ac[i][j] * t + ac2[i][j] * (t * t / 2.0) +
                       ac3[i][j] * (t * t * t / 6.0) + ac4[i][j] * (t * t * t * t / 24.0);
            psi[i][j] = eye[i][j] * t + ac[i][j] * (t * t / 2.0) + ac2[i][j] * (t * t * t / 6.0) +
                        ac3[i][j] * (t * t * t * t / 24.0);
        }
    }
    const Vec4 bd = mat_vec(psi, bc);

    Mat4 q{};
    for (unsigned i = 0; i < 4; ++i)
    {
        q[i][i] = static_cast<double>(q_diag[i]) * t;
    }
    Mat4 p_mat = q;
    const double rw = static_cast<double>(r_weight) * t;

    for (unsigned iter = 0; iter < 3000; ++iter)
    {
        const Vec4 pb = mat_vec(p_mat, bd);
        double b_p_b = 0;
        for (unsigned i = 0; i < 4; ++i)
        {
            b_p_b += bd[i] * pb[i];
        }
        const double inv_s = 1.0 / (rw + b_p_b);
        Vec4 k_step{};
        for (unsigned j = 0; j < 4; ++j)
        {
            double sum = 0;
            for (unsigned i = 0; i < 4; ++i)
            {
                sum += pb[i] * ad[i][j];
            }
            k_step[j] = inv_s * sum;
        }
        // Joseph stabilized symmetric update prevents open-loop unstable eigenvalue
        // from amplifying floating-point asymmetry in P.
        Mat4 a_cl = ad;
        for (unsigned i = 0; i < 4; ++i)
        {
            for (unsigned j = 0; j < 4; ++j)
            {
                a_cl[i][j] -= bd[i] * k_step[j];
            }
        }
        const Mat4 acl_t = mat_transpose(a_cl);
        const Mat4 acl_t_p_acl = mat_mul(acl_t, mat_mul(p_mat, a_cl));
        Mat4 raw_p{};
        for (unsigned i = 0; i < 4; ++i)
        {
            for (unsigned j = 0; j < 4; ++j)
            {
                raw_p[i][j] = q[i][j] + acl_t_p_acl[i][j] + k_step[i] * rw * k_step[j];
            }
        }
        for (unsigned i = 0; i < 4; ++i)
        {
            for (unsigned j = 0; j < 4; ++j)
            {
                p_mat[i][j] = 0.5 * (raw_p[i][j] + raw_p[j][i]);
            }
        }
    }

    const Vec4 pb = mat_vec(p_mat, bd);
    double b_p_b = 0;
    for (unsigned i = 0; i < 4; ++i)
    {
        b_p_b += bd[i] * pb[i];
    }
    const double inv_s = 1.0 / (rw + b_p_b);
    std::array<float, 4> k{};
    for (unsigned j = 0; j < 4; ++j)
    {
        double sum = 0;
        for (unsigned i = 0; i < 4; ++i)
        {
            sum += pb[i] * ad[i][j];
        }
        k[j] = static_cast<float>(inv_s * sum);
    }
    return k;
}

} // namespace robot::sim
