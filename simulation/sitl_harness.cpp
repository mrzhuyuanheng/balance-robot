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
    if (parsed.ok == false)
    {
        const Result rejected{sequence_, ResultCode::Rejected, Reason::InvalidArgument,
                              runtime_.snapshot(now_us_)};
        if (rejected.snapshot.telemetry_mode == TelemetryMode::Binary)
        {
            std::uint8_t wire[kTelemetryMaxWireSize] = {};
            ReplyTelemetryFrame rf{boot_session_, reply_seq_++,   now_us_,
                                   true,          Action::Status, rejected};
            const std::size_t n = encode_reply_telemetry(rf, wire, sizeof(wire));
            binary_wire_.insert(binary_wire_.end(), wire, wire + n);
        }
        return rejected;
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
    if (result.snapshot.telemetry_mode == TelemetryMode::Binary)
    {
        std::uint8_t wire[kTelemetryMaxWireSize] = {};
        if (parsed.request.action != Action::Emergency)
        {
            ReplyTelemetryFrame ack{boot_session_, reply_seq_++,          now_us_,
                                    false,         parsed.request.action, result};
            const std::size_t n_ack = encode_reply_telemetry(ack, wire, sizeof(wire));
            binary_wire_.insert(binary_wire_.end(), wire, wire + n_ack);
        }
        ReplyTelemetryFrame fin{boot_session_, reply_seq_++,          now_us_,
                                true,          parsed.request.action, result};
        const std::size_t n_fin = encode_reply_telemetry(fin, wire, sizeof(wire));
        binary_wire_.insert(binary_wire_.end(), wire, wire + n_fin);
    }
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

            if (runtime_.telemetry_mode() == TelemetryMode::Binary)
            {
                std::uint8_t wire[kTelemetryMaxWireSize] = {};
                if (binary_slow_ticks_ % 4 == 0)
                {
                    FastTelemetryFrame ff;
                    ff.boot_session = boot_session_;
                    ff.sequence = fast_seq_++;
                    ff.timestamp_us = now_us_;
                    if (raw_imu.valid)
                    {
                        ff.flags |= fast_flags::kImuValid;
                    }
                    if (attitude.valid)
                    {
                        ff.flags |= fast_flags::kAttitudeValid;
                    }
                    if (body_imu.valid)
                    {
                        ff.flags |= fast_flags::kBodyCalibrated;
                    }
                    if (latest_m0_.valid)
                    {
                        ff.flags |= fast_flags::kM0Valid;
                    }
                    if (latest_m1_.valid)
                    {
                        ff.flags |= fast_flags::kM1Valid;
                    }
                    if (latest_state_.valid)
                    {
                        ff.flags |= fast_flags::kVehicleStateValid;
                    }
                    if (motors_.command().enabled)
                    {
                        ff.flags |= fast_flags::kControlEnabled;
                    }
                    if (motor_fb.valid)
                    {
                        ff.flags |= fast_flags::kMotorCurrentValid;
                    }
                    const auto &imu_src = body_imu.valid ? body_imu : raw_imu;
                    ff.imu_age_us = (now_us_ >= raw_imu.captured_us)
                                        ? static_cast<std::uint16_t>(now_us_ - raw_imu.captured_us)
                                        : 0;
                    const TimeUs oldest_enc = (latest_m0_.captured_us < latest_m1_.captured_us)
                                                  ? latest_m0_.captured_us
                                                  : latest_m1_.captured_us;
                    ff.encoder_age_us = (now_us_ >= oldest_enc)
                                            ? static_cast<std::uint16_t>(now_us_ - oldest_enc)
                                            : 0;
                    ff.acceleration_mps2 = imu_src.acceleration_mps2;
                    ff.gyro_radps = imu_src.gyro_radps;
                    ff.roll_rad = attitude.roll_rad;
                    ff.pitch_rad = attitude.pitch_rad;
                    ff.m0_angle_rad = latest_m0_.angle_rad;
                    ff.m1_angle_rad = latest_m1_.angle_rad;
                    ff.m0_speed_radps = wheel_fb.left_speed_radps;
                    ff.m1_speed_radps = wheel_fb.right_speed_radps;
                    ff.position_m = latest_state_.position_m;
                    ff.speed_mps = latest_state_.speed_mps;
                    ff.left_torque_nm = motors_.command().left_nm;
                    ff.right_torque_nm = motors_.command().right_nm;
                    ff.left_iq_a = motor_fb.left_iq_a;
                    ff.right_iq_a = motor_fb.right_iq_a;
                    const std::size_t n = encode_fast_telemetry(ff, wire, sizeof(wire));
                    binary_wire_.insert(binary_wire_.end(), wire, wire + n);
                }
                if (binary_slow_ticks_ % 40 == 0)
                {
                    const auto snap = runtime_.snapshot(now_us_);
                    SystemTelemetryFrame sys;
                    sys.boot_session = boot_session_;
                    sys.sequence = sys_seq_++;
                    sys.timestamp_us = now_us_;
                    sys.flags =
                        sys_flags::kBusesInit | sys_flags::kImuEndpointInit |
                        sys_flags::kM0EndpointInit | sys_flags::kM1EndpointInit |
                        sys_flags::kImuChipInit |
                        (imu_conditioner_.calibrated() ? sys_flags::kImuBiasCalibrated : 0u) |
                        (motors_.ready() ? sys_flags::kMotorsReady : 0u);
                    sys.mode = snap.mode;
                    sys.fault = snap.fault;
                    sys.owner = snap.owner;
                    sys.calibration = motors_.calibration_state();
                    sys.m0_magnet_status = latest_m0_.magnet_status;
                    sys.m1_magnet_status = latest_m1_.magnet_status;
                    sys.cmd_speed_mps = snap.reference.speed_mps;
                    sys.cmd_yaw_rate_radps = snap.reference.yaw_rate_radps;
                    sys.pitch_offset_rad = snap.pitch_offset_rad;
                    sys.slow_dt_us = static_cast<std::uint16_t>(slice.slow_dt_s * 1000000.0f);
                    const std::size_t n = encode_system_telemetry(sys, wire, sizeof(wire));
                    binary_wire_.insert(binary_wire_.end(), wire, wire + n);
                }
                ++binary_slow_ticks_;
            }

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
