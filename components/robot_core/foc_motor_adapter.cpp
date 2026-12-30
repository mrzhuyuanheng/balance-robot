#include "robot/foc_motor_adapter.hpp"

#include <algorithm>
#include <cmath>

namespace robot
{
namespace
{

constexpr float kPi = 3.14159265358979323846f;
constexpr float kTwoPi = 2.0f * kPi;
constexpr float kThreePiOverTwo = 1.5f * kPi;

bool finite_positive(float v)
{
    return std::isfinite(v) && v > 0.0f;
}

bool finite_non_negative(float v)
{
    return std::isfinite(v) && v >= 0.0f;
}

float wrap_2pi(float angle_rad)
{
    float wrapped = std::fmod(angle_rad, kTwoPi);
    if (wrapped < 0.0f)
    {
        wrapped += kTwoPi;
    }
    return wrapped;
}

float clamp_symmetric(float value, float limit)
{
    return std::max(-limit, std::min(limit, value));
}

} // namespace

bool valid_foc_config(const FocDriveConfig &c)
{
    if (!c.configured)
    {
        return false;
    }
    for (unsigned axis = 0; axis < 2; ++axis)
    {
        if (c.pole_pairs[axis] <= 0 || (c.motor_sign[axis] != 1 && c.motor_sign[axis] != -1))
        {
            return false;
        }
    }
    if (!finite_positive(c.torque_constant_nm_per_a) || !finite_positive(c.supply_voltage_v) ||
        !finite_positive(c.voltage_limit_v) || !finite_positive(c.align_voltage_v) ||
        !finite_positive(c.current_limit_a) || !finite_positive(c.current_lpf_tf_s) ||
        !finite_positive(c.min_calibration_move_rad) || !finite_positive(c.max_pole_pair_error_rad))
    {
        return false;
    }
    if (!finite_non_negative(c.current_pi_p_v_per_a) ||
        !finite_non_negative(c.current_pi_i_v_per_as) || !finite_non_negative(c.min_bus_voltage_v))
    {
        return false;
    }
    if (c.voltage_limit_v > 0.5f * c.supply_voltage_v || c.align_voltage_v > c.voltage_limit_v)
    {
        return false;
    }
    return c.gate_settle_us > 0 && c.sweep_duration_us > 0 && c.settle_duration_us > 0 &&
           c.zero_hold_us > 0 && c.max_calibration_us > 0 && c.max_encoder_age_us > 0;
}

FocMotorAdapter::FocMotorAdapter(OutputPermit &permit, FocHardwareStage &stage,
                                 FocDriveConfig config)
    : permit_(permit), stage_(stage), config_(config)
{
}

bool FocMotorAdapter::initialize()
{
    command_ = {};
    active_output_ = false;
    cal_step_ = CalStep::None;
    calibrated_[0] = {};
    calibrated_[1] = {};
    latest_current_[0] = {};
    latest_current_[1] = {};
    last_failure_ = FocCalibrationFailure::None;
    last_failure_axis_ = 0;
    last_moved_rad_ = 0.0f;
    permit_.disable();

    if (!valid_foc_config(config_) || !stage_.initialize_stage(config_))
    {
        stage_.disable_axis(0);
        stage_.disable_axis(1);
        calibration_state_ = CalibrationState::Unavailable;
        return false;
    }

    stage_.disable_axis(0);
    stage_.disable_axis(1);
    calibration_state_ = CalibrationState::Idle;
    return true;
}

void FocMotorAdapter::abort_to(CalibrationState next_state)
{
    command_ = {};
    active_output_ = false;
    cal_step_ = CalStep::None;
    cal_time_seeded_ = false;
    unwrap_seeded_ = false;
    latest_current_[0] = {};
    latest_current_[1] = {};
    stage_.set_open_loop_electrical(0, 0.0f, 0.0f, kThreePiOverTwo);
    stage_.set_open_loop_electrical(1, 0.0f, 0.0f, kThreePiOverTwo);
    stage_.disable_axis(0);
    stage_.disable_axis(1);
    permit_.disable();
    calibration_state_ = next_state;
}

bool FocMotorAdapter::encoders_fresh(TimeUs now) const
{
    for (unsigned axis = 0; axis < 2; ++axis)
    {
        const auto &e = encoders_[axis];
        if (!e.valid || !std::isfinite(e.angle_rad) || e.captured_us > now ||
            (now - e.captured_us) > config_.max_encoder_age_us)
        {
            return false;
        }
    }
    return true;
}

void FocMotorAdapter::update_unwrapped_calibration_angle(unsigned axis, float raw_angle_rad)
{
    if (axis >= 2 || !std::isfinite(raw_angle_rad))
    {
        return;
    }
    const float wrapped = wrap_2pi(raw_angle_rad);
    if (!unwrap_seeded_)
    {
        prev_raw_angle_rad_ = wrapped;
        unwrapped_angle_rad_ = wrapped;
        unwrap_seeded_ = true;
        return;
    }
    float delta = wrapped - prev_raw_angle_rad_;
    if (delta > kPi)
    {
        delta -= kTwoPi;
    }
    else if (delta < -kPi)
    {
        delta += kTwoPi;
    }
    prev_raw_angle_rad_ = wrapped;
    unwrapped_angle_rad_ += delta;
}

bool FocMotorAdapter::start_calibration(std::uint32_t permit_generation)
{
    if (calibration_state_ == CalibrationState::Unavailable)
    {
        return false;
    }
    if (!bus_voltage_ok())
    {
        last_failure_ = FocCalibrationFailure::BusUnderVoltage;
        last_failure_axis_ = 0;
        last_moved_rad_ = 0.0f;
        abort_to(CalibrationState::Failed);
        return false;
    }
    if (permit_.latched() || !encoders_[0].valid || !encoders_[1].valid ||
        !std::isfinite(encoders_[0].angle_rad) || !std::isfinite(encoders_[1].angle_rad))
    {
        last_failure_ = FocCalibrationFailure::InvalidStart;
        last_failure_axis_ = 0;
        last_moved_rad_ = 0.0f;
        abort_to(CalibrationState::Failed);
        return false;
    }

    stage_.disable_axis(0);
    stage_.disable_axis(1);
    if (!permit_.acquire_enable(permit_generation))
    {
        last_failure_ = FocCalibrationFailure::InvalidStart;
        last_failure_axis_ = 0;
        last_moved_rad_ = 0.0f;
        abort_to(CalibrationState::Failed);
        return false;
    }

    command_ = {};
    active_output_ = false;
    active_generation_ = permit_generation;
    calibrated_[0] = {};
    calibrated_[1] = {};
    latest_current_[0] = {};
    latest_current_[1] = {};
    last_failure_ = FocCalibrationFailure::None;
    last_failure_axis_ = 0;
    last_moved_rad_ = 0.0f;
    cal_axis_ = 0;
    cal_step_ = CalStep::GateSettle;
    cal_time_seeded_ = false;
    unwrap_seeded_ = false;
    calibration_state_ = CalibrationState::Running;
    return true;
}

void FocMotorAdapter::disable()
{
    const bool was_active =
        active_output_ || calibration_state_ == CalibrationState::Running || permit_.enabled();
    command_ = {};
    active_output_ = false;
    latest_current_[0] = {};
    latest_current_[1] = {};
    if (was_active)
    {
        stage_.set_open_loop_electrical(0, 0.0f, 0.0f, kThreePiOverTwo);
        stage_.set_open_loop_electrical(1, 0.0f, 0.0f, kThreePiOverTwo);
        stage_.disable_axis(0);
        stage_.disable_axis(1);
    }
    permit_.disable();
    if (calibration_state_ == CalibrationState::Running)
    {
        cal_step_ = CalStep::None;
        cal_time_seeded_ = false;
        unwrap_seeded_ = false;
        calibration_state_ = CalibrationState::Idle;
    }
}

bool FocMotorAdapter::ready() const
{
    return calibration_state_ == CalibrationState::Ready && calibrated_[0].valid &&
           calibrated_[1].valid && !permit_.latched() && bus_voltage_ok();
}

bool FocMotorAdapter::bus_voltage_ok() const
{
    if (config_.min_bus_voltage_v <= 0.0f)
    {
        return true;
    }
    return bus_voltage_valid_ && std::isfinite(bus_voltage_v_) &&
           bus_voltage_v_ >= config_.min_bus_voltage_v;
}

void FocMotorAdapter::set_bus_voltage(float voltage_v, bool valid)
{
    bus_voltage_v_ = voltage_v;
    bus_voltage_valid_ = valid;
}

void FocMotorAdapter::set_encoders(const EncoderSample &m0, const EncoderSample &m1)
{
    encoders_[0] = m0;
    encoders_[1] = m1;
}

WheelFeedback FocMotorAdapter::feedback(TimeUs now)
{
    WheelFeedback fb;
    if (!active_output_ || !latest_current_[0].ok || !latest_current_[1].ok ||
        latest_current_us_ > now || (now - latest_current_us_) > config_.max_encoder_age_us)
    {
        fb.valid = false;
        return fb;
    }
    fb.left_iq_a = static_cast<float>(config_.motor_sign[0]) * latest_current_[0].iq_a;
    fb.right_iq_a = static_cast<float>(config_.motor_sign[1]) * latest_current_[1].iq_a;
    fb.captured_us = latest_current_us_;
    fb.valid = true;
    return fb;
}

void FocMotorAdapter::write(MotorCommand command)
{
    if (calibration_state_ == CalibrationState::Running)
    {
        command_ = {};
        return;
    }
    if (!ready() || !command.enabled || !std::isfinite(command.left_nm) ||
        !std::isfinite(command.right_nm))
    {
        command_ = {};
        if (active_output_ || permit_.enabled())
        {
            active_output_ = false;
            latest_current_[0] = {};
            latest_current_[1] = {};
            stage_.disable_axis(0);
            stage_.disable_axis(1);
            permit_.disable();
        }
        return;
    }

    if (!active_output_)
    {
        active_generation_ = permit_.generation();
        if (!permit_.acquire_enable(active_generation_))
        {
            command_ = {};
            stage_.disable_axis(0);
            stage_.disable_axis(1);
            return;
        }
        stage_.enable_axis(0);
        stage_.enable_axis(1);
        active_output_ = true;
    }

    command_ = command;
}

void FocMotorAdapter::service(TimeUs now)
{
    if (calibration_state_ == CalibrationState::Running)
    {
        if (!bus_voltage_ok())
        {
            last_failure_ = FocCalibrationFailure::BusUnderVoltage;
            last_failure_axis_ = cal_axis_;
            abort_to(CalibrationState::Failed);
            return;
        }
        if (permit_.latched() || !permit_.enabled() || !encoders_fresh(now))
        {
            last_failure_ = FocCalibrationFailure::PermitOrEncoder;
            last_failure_axis_ = cal_axis_;
            abort_to(CalibrationState::Failed);
            return;
        }

        if (!cal_time_seeded_)
        {
            cal_started_us_ = now;
            step_started_us_ = now;
            cal_time_seeded_ = true;
        }
        if (now < cal_started_us_ || (now - cal_started_us_) > config_.max_calibration_us ||
            now < step_started_us_)
        {
            last_failure_ = FocCalibrationFailure::Timeout;
            last_failure_axis_ = cal_axis_;
            abort_to(CalibrationState::Failed);
            return;
        }

        const TimeUs elapsed = now - step_started_us_;

        if (cal_step_ == CalStep::GateSettle)
        {
            if (elapsed >= config_.gate_settle_us)
            {
                cal_axis_ = 0;
                stage_.disable_axis(1);
                stage_.enable_axis(0);
                unwrap_seeded_ = false;
                update_unwrapped_calibration_angle(0, encoders_[0].angle_rad);
                stage_.set_open_loop_electrical(0, config_.align_voltage_v, 0.0f, kThreePiOverTwo);
                step_started_us_ = now;
                cal_step_ = CalStep::SweepForward;
            }
            return;
        }

        if (cal_step_ == CalStep::AxisStart)
        {
            // Deferred to a fresh tick so axis 1 starts with post-driverAlign timestamp & encoder.
            stage_.disable_axis(1u - cal_axis_);
            stage_.enable_axis(cal_axis_);
            unwrap_seeded_ = false;
            update_unwrapped_calibration_angle(cal_axis_, encoders_[cal_axis_].angle_rad);
            stage_.set_open_loop_electrical(cal_axis_, config_.align_voltage_v, 0.0f,
                                            kThreePiOverTwo);
            step_started_us_ = now;
            cal_step_ = CalStep::SweepForward;
            return;
        }

        update_unwrapped_calibration_angle(cal_axis_, encoders_[cal_axis_].angle_rad);

        if (cal_step_ == CalStep::SweepForward)
        {
            const float progress = std::min(
                1.0f, static_cast<float>(elapsed) / static_cast<float>(config_.sweep_duration_us));
            stage_.set_open_loop_electrical(cal_axis_, config_.align_voltage_v, 0.0f,
                                            kThreePiOverTwo + kTwoPi * progress);
            if (elapsed >= config_.sweep_duration_us)
            {
                mid_unwrapped_rad_ = unwrapped_angle_rad_;
                step_started_us_ = now;
                cal_step_ = CalStep::SweepBackward;
            }
            return;
        }

        if (cal_step_ == CalStep::SweepBackward)
        {
            const float progress = std::min(
                1.0f, static_cast<float>(elapsed) / static_cast<float>(config_.sweep_duration_us));
            stage_.set_open_loop_electrical(cal_axis_, config_.align_voltage_v, 0.0f,
                                            kThreePiOverTwo + kTwoPi * (1.0f - progress));
            if (elapsed >= config_.sweep_duration_us)
            {
                step_started_us_ = now;
                cal_step_ = CalStep::SweepSettle;
            }
            return;
        }

        if (cal_step_ == CalStep::SweepSettle)
        {
            stage_.set_open_loop_electrical(cal_axis_, config_.align_voltage_v, 0.0f,
                                            kThreePiOverTwo);
            if (elapsed >= config_.settle_duration_us)
            {
                const float moved = std::fabs(mid_unwrapped_rad_ - unwrapped_angle_rad_);
                const float elec_span = moved * static_cast<float>(config_.pole_pairs[cal_axis_]);
                if (moved < config_.min_calibration_move_rad ||
                    std::fabs(elec_span - kTwoPi) > config_.max_pole_pair_error_rad)
                {
                    last_failure_ = (moved < config_.min_calibration_move_rad)
                                        ? FocCalibrationFailure::RotorNoMove
                                        : FocCalibrationFailure::PolePairMismatch;
                    last_failure_axis_ = cal_axis_;
                    last_moved_rad_ = moved;
                    abort_to(CalibrationState::Failed);
                    return;
                }
                detected_direction_ = (mid_unwrapped_rad_ < unwrapped_angle_rad_) ? -1 : 1;
                step_started_us_ = now;
                cal_step_ = CalStep::ZeroHold;
            }
            return;
        }

        if (cal_step_ == CalStep::ZeroHold)
        {
            stage_.set_open_loop_electrical(cal_axis_, config_.align_voltage_v, 0.0f,
                                            kThreePiOverTwo);
            if (elapsed >= config_.zero_hold_us)
            {
                const float mech = wrap_2pi(encoders_[cal_axis_].angle_rad);
                const float zero_el = wrap_2pi(
                    static_cast<float>(detected_direction_ * config_.pole_pairs[cal_axis_]) * mech);
                stage_.set_open_loop_electrical(cal_axis_, 0.0f, 0.0f, kThreePiOverTwo);

                const FocAxisCalibration cal{detected_direction_, zero_el, true};
                if (!stage_.complete_axis_calibration(cal_axis_, cal))
                {
                    last_failure_ = FocCalibrationFailure::StageAlignFailed;
                    last_failure_axis_ = cal_axis_;
                    abort_to(CalibrationState::Failed);
                    return;
                }
                // Re-check emergency/permit immediately after blocking driverAlign().
                if (permit_.latched() || !permit_.enabled())
                {
                    last_failure_ = FocCalibrationFailure::PermitOrEncoder;
                    last_failure_axis_ = cal_axis_;
                    abort_to(CalibrationState::Failed);
                    return;
                }
                calibrated_[cal_axis_] = cal;
                stage_.disable_axis(cal_axis_);

                if (cal_axis_ == 0)
                {
                    cal_axis_ = 1;
                    cal_step_ = CalStep::AxisStart;
                }
                else
                {
                    cal_step_ = CalStep::None;
                    cal_time_seeded_ = false;
                    unwrap_seeded_ = false;
                    // Return to Standby with shared GPIO12 power OFF until explicit arm.
                    permit_.disable();
                    calibration_state_ = CalibrationState::Ready;
                }
            }
            return;
        }
    }

    if (calibration_state_ == CalibrationState::Ready && active_output_)
    {
        if (permit_.latched() || !permit_.enabled() || !encoders_fresh(now) || !bus_voltage_ok())
        {
            command_ = {};
            active_output_ = false;
            latest_current_[0] = {};
            latest_current_[1] = {};
            stage_.disable_axis(0);
            stage_.disable_axis(1);
            permit_.disable();
            return;
        }

        const float raw_iq0 = (static_cast<float>(config_.motor_sign[0]) * command_.left_nm) /
                              config_.torque_constant_nm_per_a;
        const float raw_iq1 = (static_cast<float>(config_.motor_sign[1]) * command_.right_nm) /
                              config_.torque_constant_nm_per_a;
        const float target_iq0 = clamp_symmetric(raw_iq0, config_.current_limit_a);
        const float target_iq1 = clamp_symmetric(raw_iq1, config_.current_limit_a);

        const auto s0 = stage_.run_closed_loop_iq(0, encoders_[0].angle_rad, target_iq0);
        const auto s1 = stage_.run_closed_loop_iq(1, encoders_[1].angle_rad, target_iq1);
        if (!s0.ok || !s1.ok)
        {
            command_ = {};
            active_output_ = false;
            latest_current_[0] = {};
            latest_current_[1] = {};
            stage_.disable_axis(0);
            stage_.disable_axis(1);
            permit_.disable();
            return;
        }
        latest_current_[0] = s0;
        latest_current_[1] = s1;
        latest_current_us_ = now;
    }
}

} // namespace robot
