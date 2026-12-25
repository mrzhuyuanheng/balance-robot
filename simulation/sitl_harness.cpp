#include "sitl_harness.hpp"

namespace robot::sim
{

bool SimMotors::start_calibration(std::uint32_t permit_generation)
{
    if (permit_generation == 0)
    {
        calibration_ = CalibrationState::Failed;
        return false;
    }
    calibration_ = CalibrationState::Running;
    command_ = {};
    remaining_cal_ticks_ = 30; // 30 ms simulated step-by-step dual-axis alignment.
    return true;
}

void SimMotors::disable()
{
    command_ = {};
    if (calibration_ == CalibrationState::Running)
    {
        calibration_ = CalibrationState::Idle;
        remaining_cal_ticks_ = 0;
    }
}

bool SimMotors::ready() const
{
    return calibration_ == CalibrationState::Ready;
}

WheelFeedback SimMotors::feedback(TimeUs now)
{
    WheelFeedback fb;
    fb.left_iq_a = plant_.left_iq_a();
    fb.right_iq_a = plant_.right_iq_a();
    fb.captured_us = now;
    fb.valid = ready();
    return fb;
}

void SimMotors::write(MotorCommand command)
{
    command_ = ready() ? command : MotorCommand{};
}

void SimMotors::service(TimeUs)
{
    if (calibration_ == CalibrationState::Running && remaining_cal_ticks_ > 0)
    {
        --remaining_cal_ticks_;
        if (remaining_cal_ticks_ == 0)
        {
            calibration_ = CalibrationState::Ready;
        }
    }
}

SitlHarness::SitlHarness(StrategyKind strategy, PlantParams params, VirtualSensorConfig sensors)
    : plant_(params, sensors),
      runtime_(strategy == StrategyKind::Lqr ? static_cast<Controller &>(lqr_)
                                             : static_cast<Controller &>(pid_),
               {{5000000, 1.0f, 3.0f}, 25000, 0.02f, 0, 0}),
      motors_(plant_), imu_conditioner_(sensors.imu_mount, {150, 0.15f, 8.5f, 11.0f, 0.08f}),
      wheels_({0.012f, 0.05f, 2.0f}, sensors.wheel_mount), estimator_({true, params.wheel_radius_m})
{
    runtime_.start();
    cadence_.seed(now_us_);
    // Prime one slow cycle so Runtime observes MotorIO::CalibrationState::Idle at boot.
    step_motor_lifecycle(runtime_, motors_, {}, 0.005f, now_us_, permit_generation_, false);
}

Result SitlHarness::send_command(std::string_view line)
{
    ++sequence_;
    const auto parsed = parse_request(line, {Source::Serial, 1, sequence_, sequence_, now_us_});
    if (!parsed.ok)
    {
        return {sequence_, ResultCode::Rejected, Reason::InvalidArgument,
                runtime_.snapshot(now_us_)};
    }
    if (parsed.request.action == Action::Emergency)
    {
        ++permit_generation_;
        emergency_latched_ = true;
        motors_.disable();
    }
    const auto result = runtime_.handle_guarded(parsed.request, now_us_, permit_generation_,
                                                permit_generation_, emergency_latched_);
    if (result.snapshot.mode != Mode::Balancing && result.snapshot.mode != Mode::Calibrating)
    {
        motors_.write({});
        motors_.disable();
    }
    latest_command_ = motors_.command();
    return result;
}

void SitlHarness::advance_ms(unsigned duration_ms, double external_pitch_torque_nm,
                             bool record_slow_frames)
{
    for (unsigned ms = 0; ms < duration_ms; ++ms)
    {
        now_us_ += 1000;
        const auto slice = cadence_.step(now_us_);

        // 1 kHz fast slice: single-read virtual 12-bit AS5600 encoders + wheel tracking + MotorIO.
        if (emergency_latched_)
        {
            motors_.disable();
            runtime_.emergency(now_us_);
        }
        latest_m0_ = plant_.sample_encoder(0, now_us_);
        latest_m1_ = plant_.sample_encoder(1, now_us_);
        wheels_.update_axis(0, latest_m0_);
        wheels_.update_axis(1, latest_m1_);
        motors_.set_encoders(latest_m0_, latest_m1_);
        motors_.service(now_us_);

        // 200 Hz slow slice: virtual 6-axis BMI160 -> ImuConditioner -> ComplementaryFilter
        // -> apply_pitch_offset -> StateEstimator -> Runtime::tick -> SimMotors.
        if (slice.run_slow)
        {
            const auto raw_imu = plant_.sample_imu(now_us_);
            const auto body_imu = imu_conditioner_.update(raw_imu);
            const auto attitude =
                apply_pitch_offset(filter_.update(body_imu), runtime_.pitch_offset_rad());
            const auto motor_fb = motors_.feedback(now_us_);
            const auto wheel_fb =
                wheels_.feedback(now_us_, motor_fb.left_iq_a, motor_fb.right_iq_a);
            latest_state_ = estimator_.update(attitude, wheel_fb);
            latest_command_ =
                step_motor_lifecycle(runtime_, motors_, latest_state_, slice.slow_dt_s, now_us_,
                                     permit_generation_, emergency_latched_);

            if (record_slow_frames)
            {
                const auto snap = runtime_.snapshot(now_us_);
                const auto &ps = plant_.state();
                SitlFrame f;
                f.time_us = now_us_;
                f.mode = snap.mode;
                f.fault = snap.fault;
                f.output_enabled = motors_.command().enabled;
                f.true_x_m = static_cast<float>(ps.world_x_m);
                f.true_y_m = static_cast<float>(ps.world_y_m);
                f.true_v_mps = static_cast<float>(ps.v_mps);
                f.true_pitch_rad = static_cast<float>(ps.pitch_rad);
                f.true_pitch_rate_radps = static_cast<float>(ps.pitch_rate_radps);
                f.true_yaw_rad = static_cast<float>(ps.yaw_rad);
                f.true_yaw_rate_radps = static_cast<float>(ps.yaw_rate_radps);
                f.true_left_wheel_rad = static_cast<float>(ps.left_wheel_rad);
                f.true_right_wheel_rad = static_cast<float>(ps.right_wheel_rad);
                f.state_valid = latest_state_.valid;
                f.est_x_m = latest_state_.position_m;
                f.est_v_mps = latest_state_.speed_mps;
                f.est_pitch_rad = latest_state_.pitch_rad;
                f.est_pitch_rate_radps = latest_state_.pitch_rate_radps;
                f.m0_wrapped_rad = latest_m0_.angle_rad;
                f.m1_wrapped_rad = latest_m1_.angle_rad;
                f.left_speed_radps = wheel_fb.left_speed_radps;
                f.right_speed_radps = wheel_fb.right_speed_radps;
                f.cmd_speed_mps = snap.reference.speed_mps;
                f.cmd_yaw_rate_radps = snap.reference.yaw_rate_radps;
                f.left_torque_nm = static_cast<float>(ps.applied_left_nm);
                f.right_torque_nm = static_cast<float>(ps.applied_right_nm);
                f.left_iq_a = plant_.left_iq_a();
                f.right_iq_a = plant_.right_iq_a();
                f.ext_pitch_torque_nm = static_cast<float>(external_pitch_torque_nm);
                frames_.push_back(f);
            }
        }

        // Advance physical world by 1 ms under current SimMotors output.
        plant_.step(0.001, motors_.command(), external_pitch_torque_nm);
    }
}

} // namespace robot::sim
