#include "robot/foc_motor_adapter.hpp"
#include "robot/pid_controller.hpp"
#include "robot/runtime.hpp"
#include "test_support.hpp"

#include <cmath>
#include <cstring>
#include <limits>
#include <string_view>

namespace
{

constexpr float kPi = 3.14159265358979323846f;
constexpr float kTwoPi = 2.0f * kPi;
constexpr float kThreePiOverTwo = 1.5f * kPi;

float wrap_2pi(float angle)
{
    float r = std::fmod(angle, kTwoPi);
    if (r < 0.0f)
    {
        r += kTwoPi;
    }
    return r;
}

// Deterministic virtual BLDC stage whose mechanical rotor tracks open-loop electrical vectors
// according to true pole pairs, true natural sensor direction (+1 CW / -1 CCW) and true offset.
class FakeFocStage final : public robot::FocHardwareStage
{
public:
    bool init_ok = true;
    bool complete_ok = true;
    bool iq_ok = true;
    bool locked_rotor[2] = {false, false};
    int true_pole_pairs[2] = {7, 7};
    int true_sensor_dir[2] = {1, -1};
    float true_zero_elec_rad[2] = {0.85f, 2.15f};

    bool initialized = false;
    bool enabled[2] = {false, false};
    float last_uq_v[2] = {0.0f, 0.0f};
    float last_elec_rad[2] = {0.0f, 0.0f};
    float last_target_iq_a[2] = {0.0f, 0.0f};
    float mech_angle_rad[2] = {0.40f, 1.20f};
    robot::FocAxisCalibration committed[2]{};
    bool ever_both_enabled_in_cal = false;
    bool in_calibration_phase = false;
    robot::TimeUs *sim_now = nullptr;
    robot::TimeUs complete_delay_us = 0;
    robot::MemoryOutputPermit *emergency_on_complete_axis0 = nullptr;
    bool axis1_enabled_ever = false;
    unsigned axis1_sweep_calls = 0;
    robot::TimeUs axis1_first_sweep_us = 0;
    robot::TimeUs axis1_last_sweep_us = 0;

    bool initialize_stage(const robot::FocDriveConfig &) override
    {
        if (!init_ok)
        {
            return false;
        }
        initialized = true;
        enabled[0] = enabled[1] = false;
        return true;
    }

    void enable_axis(unsigned axis) override
    {
        if (axis < 2)
        {
            enabled[axis] = true;
            if (axis == 1)
            {
                axis1_enabled_ever = true;
            }
            if (in_calibration_phase && enabled[0] && enabled[1])
            {
                ever_both_enabled_in_cal = true;
            }
        }
    }

    void disable_axis(unsigned axis) override
    {
        if (axis < 2)
        {
            enabled[axis] = false;
            last_uq_v[axis] = 0.0f;
            last_target_iq_a[axis] = 0.0f;
        }
    }

    void set_open_loop_electrical(unsigned axis, float uq_v, float,
                                  float electrical_angle_rad) override
    {
        if (axis >= 2 || !enabled[axis])
        {
            return;
        }
        last_uq_v[axis] = uq_v;
        last_elec_rad[axis] = electrical_angle_rad;
        if (axis == 1 && std::fabs(uq_v) > 0.05f && sim_now != nullptr)
        {
            if (axis1_sweep_calls == 0)
            {
                axis1_first_sweep_us = *sim_now;
            }
            axis1_last_sweep_us = *sim_now;
            ++axis1_sweep_calls;
        }
        if (std::fabs(uq_v) > 0.05f && !locked_rotor[axis])
        {
            // When Uq > 0 at angle_el, equilibrium rotor electrical angle aligns to
            // (angle_el + pi/2) = 0 mod 2pi when angle_el == 3pi/2!
            // Specifically in SimpleFOC: at setPhaseVoltage(V, 0, angle_el), rotor settles at
            // dir * pp * mech - true_zero_elec = (angle_el - 3pi/2).
            const float target_rotor_elec =
                (electrical_angle_rad - kThreePiOverTwo) + true_zero_elec_rad[axis];
            const float current_elec =
                static_cast<float>(true_sensor_dir[axis] * true_pole_pairs[axis]) *
                mech_angle_rad[axis];
            float err = std::fmod(target_rotor_elec - current_elec, kTwoPi);
            if (err > kPi)
            {
                err -= kTwoPi;
            }
            else if (err < -kPi)
            {
                err += kTwoPi;
            }
            // Fast critically-damped rotor snap per 1ms tick.
            const float delta_mech =
                (0.35f * err) / static_cast<float>(true_sensor_dir[axis] * true_pole_pairs[axis]);
            mech_angle_rad[axis] += delta_mech;
        }
    }

    bool complete_axis_calibration(unsigned axis,
                                   const robot::FocAxisCalibration &calibration) override
    {
        if (axis >= 2 || !complete_ok)
        {
            return false;
        }
        if (sim_now != nullptr)
        {
            *sim_now += complete_delay_us;
        }
        if (axis == 0 && emergency_on_complete_axis0 != nullptr)
        {
            emergency_on_complete_axis0->revoke_emergency();
        }
        committed[axis] = calibration;
        return true;
    }

    robot::FocCurrentSample run_closed_loop_iq(unsigned axis, float, float target_iq_a) override
    {
        if (axis >= 2 || !enabled[axis] || !iq_ok)
        {
            return {};
        }
        last_target_iq_a[axis] = target_iq_a;
        return {0.95f * target_iq_a, 0.0f, target_iq_a * 1.2f, true};
    }

    robot::EncoderSample sample_encoder(unsigned axis, robot::TimeUs now) const
    {
        return {wrap_2pi(mech_angle_rad[axis]), 0x20, now, true};
    }
};

robot::FocDriveConfig valid_cfg()
{
    robot::FocDriveConfig c;
    c.configured = true;
    c.pole_pairs[0] = 7;
    c.pole_pairs[1] = 7;
    c.motor_sign[0] = 1;
    c.motor_sign[1] = -1;
    c.torque_constant_nm_per_a = 0.06f;
    c.supply_voltage_v = 12.0f;
    c.voltage_limit_v = 5.0f;
    c.align_voltage_v = 1.5f;
    c.current_limit_a = 1.5f;
    c.current_pi_p_v_per_a = 1.2f;
    c.current_pi_i_v_per_as = 120.0f;
    c.gate_settle_us = 10000;     // 10 ms in unit test
    c.sweep_duration_us = 100000; // 100 ms forward, 100 ms back
    c.settle_duration_us = 25000; // 25 ms settle
    c.zero_hold_us = 60000;       // 60 ms hold at 3pi/2
    c.max_calibration_us = 1500000;
    c.max_encoder_age_us = 5000;
    return c;
}

robot::PidConfig test_pid_cfg()
{
    return {true, 0.2f, 0.02f, 1.0f, 0.1f, 0.1f, 0.3f, 0.15f};
}

robot::RuntimeConfig test_runtime_cfg()
{
    return {{1000000, 1.0f, 2.0f}, 25000, 0.02f, 0.15f, 0.6f};
}

robot::RobotState upright_state(robot::TimeUs now)
{
    return {0.0f, 0.0f, 0.05f, 0.0f, 0.0f, now, true};
}

void test_unconfigured_and_bad_stage()
{
    robot::MemoryOutputPermit permit;
    FakeFocStage stage;

    // 1. Default FocDriveConfig is unconfigured: refuses init, stays Unavailable, power off.
    robot::FocMotorAdapter unconf(permit, stage, robot::FocDriveConfig{});
    CHECK(!unconf.initialize());
    CHECK(unconf.calibration_state() == robot::CalibrationState::Unavailable);
    CHECK(!unconf.ready());
    CHECK(!permit.enabled());

    // 2. Invalid voltage / sign / Kt bounds rejected, valid_cfg accepted.
    CHECK(robot::valid_foc_config(valid_cfg()));
    auto bad_v = valid_cfg();
    bad_v.voltage_limit_v = 7.0f; // > 0.5 * 12.0V
    CHECK(!robot::valid_foc_config(bad_v));

    auto bad_sign = valid_cfg();
    bad_sign.motor_sign[1] = 0;
    CHECK(!robot::valid_foc_config(bad_sign));

    auto bad_kt = valid_cfg();
    bad_kt.torque_constant_nm_per_a = 0.0f;
    CHECK(!robot::valid_foc_config(bad_kt));

    // 3. Stage hardware failure keeps adapter Unavailable.
    stage.init_ok = false;
    robot::FocMotorAdapter failed_stage(permit, stage, valid_cfg());
    CHECK(!failed_stage.initialize());
    CHECK(failed_stage.calibration_state() == robot::CalibrationState::Unavailable);
}

void test_nonblocking_dual_axis_calibration()
{
    robot::MemoryOutputPermit permit;
    FakeFocStage stage;
    robot::FocMotorAdapter motors(permit, stage, valid_cfg());

    CHECK(motors.initialize());
    CHECK(motors.calibration_state() == robot::CalibrationState::Idle);
    CHECK(!motors.ready());
    CHECK(!permit.enabled());

    robot::PidController pid(test_pid_cfg());
    robot::Runtime runtime(pid, test_runtime_cfg());
    runtime.start();

    robot::TimeUs now = 10000;
    motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
    robot::step_motor_lifecycle(runtime, motors, upright_state(now), 0.005f, now,
                                permit.generation(), permit.latched());

    // Request explicit calibration in Standby.
    robot::Request cal_req;
    cal_req.action = robot::Action::Calibrate;
    cal_req.context = {robot::Source::Serial, 1, 1, 1, now};
    CHECK(runtime.handle(cal_req, now).code == robot::ResultCode::Applied);
    CHECK(runtime.snapshot(now).mode == robot::Mode::Calibrating);

    stage.in_calibration_phase = true;
    bool saw_permit_enabled = false;
    for (unsigned ms = 0; ms < 900; ++ms)
    {
        now += 1000;
        motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
        motors.service(now);
        if (permit.enabled())
        {
            saw_permit_enabled = true;
        }
        if (ms % 5 == 0)
        {
            robot::step_motor_lifecycle(runtime, motors, upright_state(now), 0.005f, now,
                                        permit.generation(), permit.latched());
            if (runtime.snapshot(now).mode == robot::Mode::Standby)
            {
                break;
            }
        }
    }
    stage.in_calibration_phase = false;

    CHECK(saw_permit_enabled);
    CHECK(!stage.ever_both_enabled_in_cal);
    CHECK(motors.calibration_state() == robot::CalibrationState::Ready);
    CHECK(motors.ready());
    CHECK(runtime.snapshot(now).mode == robot::Mode::Standby);

    // Crucial safety invariant: upon returning to Standby, GPIO12 permit & both axes are OFF!
    CHECK(!permit.enabled());
    CHECK(!stage.enabled[0] && !stage.enabled[1]);

    // Check calibrated sensor directions & zero electrical angles against physical truth.
    const auto c0 = motors.axis_calibration(0);
    const auto c1 = motors.axis_calibration(1);
    CHECK(c0.valid && c0.sensor_direction == 1);
    CHECK(c1.valid && c1.sensor_direction == -1);
    float diff0 = std::fabs(c0.zero_electric_angle_rad - stage.true_zero_elec_rad[0]);
    if (diff0 > kPi)
    {
        diff0 = kTwoPi - diff0;
    }
    float diff1 = std::fabs(c1.zero_electric_angle_rad - stage.true_zero_elec_rad[1]);
    if (diff1 > kPi)
    {
        diff1 = kTwoPi - diff1;
    }
    CHECK(diff0 < 0.05f);
    CHECK(diff1 < 0.05f);
}

void test_instant_abort_disarm_and_emergency()
{
    robot::MemoryOutputPermit permit;
    FakeFocStage stage;
    robot::FocMotorAdapter motors(permit, stage, valid_cfg());
    CHECK(motors.initialize());

    robot::PidController pid(test_pid_cfg());
    robot::Runtime runtime(pid, test_runtime_cfg());
    runtime.start();

    robot::TimeUs now = 10000;
    motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
    robot::step_motor_lifecycle(runtime, motors, upright_state(now), 0.005f, now,
                                permit.generation(), permit.latched());

    robot::Request req;
    req.action = robot::Action::Calibrate;
    req.context = {robot::Source::Serial, 1, 1, 1, now};
    CHECK(runtime.handle(req, now).code == robot::ResultCode::Applied);

    // Run 80 ms into Axis 0 sweep, verify power is active, then Disarm -> instant 1ms power cut!
    for (unsigned ms = 0; ms < 80; ++ms)
    {
        now += 1000;
        motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
        if (ms % 5 == 0)
        {
            robot::step_motor_lifecycle(runtime, motors, upright_state(now), 0.005f, now,
                                        permit.generation(), permit.latched());
        }
        motors.service(now);
    }
    CHECK(permit.enabled());
    CHECK(motors.calibration_state() == robot::CalibrationState::Running);

    req.action = robot::Action::Disarm;
    req.context = {robot::Source::Serial, 1, 2, 2, now};
    CHECK(runtime.handle(req, now).code == robot::ResultCode::Applied);
    robot::step_motor_lifecycle(runtime, motors, upright_state(now), 0.005f, now,
                                permit.generation(), permit.latched());
    CHECK(!permit.enabled());
    CHECK(!stage.enabled[0] && !stage.enabled[1]);
    CHECK(motors.calibration_state() == robot::CalibrationState::Idle);
    CHECK(runtime.snapshot(now).mode == robot::Mode::Standby);

    // Repeated disable() while already idle/disabled keeps permit and both axes safely off.
    motors.disable();
    motors.disable();
    CHECK(!permit.enabled());
    CHECK(!stage.enabled[0] && !stage.enabled[1]);

    // Re-start calibration, then pull hardware/RX EmergencyStop -> permanent revoke latch!
    req.action = robot::Action::Calibrate;
    req.context = {robot::Source::Serial, 1, 3, 3, now};
    CHECK(runtime.handle(req, now).code == robot::ResultCode::Applied);
    now += 5000;
    motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
    robot::step_motor_lifecycle(runtime, motors, upright_state(now), 0.005f, now,
                                permit.generation(), permit.latched());
    motors.service(now);
    CHECK(permit.enabled());

    permit.revoke_emergency();
    now += 1000;
    robot::step_motor_lifecycle(runtime, motors, upright_state(now), 0.005f, now,
                                permit.generation(), permit.latched());
    motors.service(now);
    CHECK(!permit.enabled());
    CHECK(!stage.enabled[0] && !stage.enabled[1]);
    CHECK(runtime.snapshot(now).mode == robot::Mode::Fault);
    CHECK(runtime.snapshot(now).fault == robot::Fault::Emergency);

    // Even calling start_calibration directly with the new permit.generation() MUST fail!
    CHECK(!motors.start_calibration(permit.generation()));
    CHECK(!permit.enabled());
}

void test_calibration_faults_rotor_stall_and_encoder_drop()
{
    // 1. Jammed/locked rotor on Axis 1 triggers CalibrationState::Failed & power off.
    {
        robot::MemoryOutputPermit permit;
        FakeFocStage stage;
        stage.locked_rotor[1] = true;
        robot::FocMotorAdapter motors(permit, stage, valid_cfg());
        CHECK(motors.initialize());

        robot::PidController pid(test_pid_cfg());
        robot::Runtime runtime(pid, test_runtime_cfg());
        runtime.start();

        robot::TimeUs now = 10000;
        motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
        robot::step_motor_lifecycle(runtime, motors, upright_state(now), 0.005f, now,
                                    permit.generation(), permit.latched());

        robot::Request req;
        req.action = robot::Action::Calibrate;
        req.context = {robot::Source::Serial, 1, 1, 1, now};
        CHECK(runtime.handle(req, now).code == robot::ResultCode::Applied);

        for (unsigned ms = 0; ms < 900; ++ms)
        {
            now += 1000;
            motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
            motors.service(now);
            if (ms % 5 == 0)
            {
                robot::step_motor_lifecycle(runtime, motors, upright_state(now), 0.005f, now,
                                            permit.generation(), permit.latched());
                if (runtime.snapshot(now).mode == robot::Mode::Fault)
                {
                    break;
                }
            }
        }
        CHECK(motors.calibration_state() == robot::CalibrationState::Failed);
        CHECK(runtime.snapshot(now).mode == robot::Mode::Fault);
        CHECK(runtime.snapshot(now).fault == robot::Fault::Calibration);
        CHECK(!permit.enabled());
        CHECK(!stage.enabled[0] && !stage.enabled[1]);
    }

    // 2. Encoder I2C read drop mid-calibration immediately cuts power and fails calibration.
    {
        robot::MemoryOutputPermit permit;
        FakeFocStage stage;
        robot::FocMotorAdapter motors(permit, stage, valid_cfg());
        CHECK(motors.initialize());

        robot::TimeUs now = 10000;
        motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
        CHECK(motors.start_calibration(permit.generation()));
        now += 20000;
        motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
        motors.service(now);
        CHECK(permit.enabled());

        // Axis 0 encoder drops out!
        now += 1000;
        robot::EncoderSample bad_enc{};
        bad_enc.valid = false;
        motors.set_encoders(bad_enc, stage.sample_encoder(1, now));
        motors.service(now);
        CHECK(motors.calibration_state() == robot::CalibrationState::Failed);
        CHECK(!permit.enabled());
        CHECK(!stage.enabled[0] && !stage.enabled[1]);
    }
}

void test_torque_to_iq_and_stale_encoder_cutoff()
{
    robot::MemoryOutputPermit permit;
    FakeFocStage stage;
    const auto cfg = valid_cfg();
    robot::FocMotorAdapter motors(permit, stage, cfg);
    CHECK(motors.initialize());

    // Calibrate both axes first.
    robot::TimeUs now = 10000;
    motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
    CHECK(motors.start_calibration(permit.generation()));
    for (unsigned ms = 0; ms < 900 && !motors.ready(); ++ms)
    {
        now += 1000;
        motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
        motors.service(now);
    }
    CHECK(motors.ready());
    CHECK(!permit.enabled());

    // Command asymmetric wheel torques: left = +0.042 N*m, right = -0.021 N*m
    // With Kt = 0.06 N*m/A and motor_sign = {+1, -1}:
    // axis 0 target_iq = (+1 * +0.042) / 0.06 = +0.70 A
    // axis 1 target_iq = (-1 * -0.021) / 0.06 = +0.35 A
    now += 1000;
    motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
    motors.write({0.042f, -0.021f, true});
    motors.service(now);

    CHECK(permit.enabled());
    CHECK(stage.enabled[0] && stage.enabled[1]);
    CHECK(near(stage.last_target_iq_a[0], 0.70f));
    CHECK(near(stage.last_target_iq_a[1], 0.35f));

    // Measured Iq is mapped back to vehicle forward sign (+0.95*0.70 = +0.665A, -0.95*0.35 =
    // -0.3325A).
    const auto fb = motors.feedback(now);
    CHECK(fb.valid);
    CHECK(near(fb.left_iq_a, 0.70f * 0.95f));
    CHECK(near(fb.right_iq_a, -0.35f * 0.95f));

    // Torque exceeding Kt * current_limit_a (0.06 * 1.5 = 0.09 N*m) clamps cleanly to +/-1.5 A.
    now += 1000;
    motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
    motors.write({0.50f, 0.50f, true});
    motors.service(now);
    CHECK(near(stage.last_target_iq_a[0], 1.5f));
    CHECK(near(stage.last_target_iq_a[1], -1.5f));

    // Freeze encoder timestamp past max_encoder_age_us (5000 us) -> immediate cutoff!
    now += 10000;
    motors.service(now);
    CHECK(!permit.enabled());
    CHECK(!stage.enabled[0] && !stage.enabled[1]);
    CHECK(!motors.feedback(now).valid);
}

void test_blocking_stage_complete_fresh_axis1_timing_and_emergency()
{
    // A. Simulate 2.2s blocking driverAlign() inside complete_axis_calibration() for each axis.
    // Axis 1 must defer to the next tick (fresh timestamp/encoder) and execute a full sweep.
    {
        robot::MemoryOutputPermit permit;
        FakeFocStage stage;
        auto cfg = valid_cfg();
        cfg.max_calibration_us = 15000000;
        robot::FocMotorAdapter motors(permit, stage, cfg);
        CHECK(motors.initialize());

        robot::TimeUs now = 10000;
        stage.sim_now = &now;
        stage.complete_delay_us = 2200000;
        stage.in_calibration_phase = true;

        motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
        CHECK(motors.start_calibration(permit.generation()));

        for (unsigned ms = 0; ms < 1200 && !motors.ready(); ++ms)
        {
            now += 1000;
            motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
            motors.service(now);
            CHECK(motors.calibration_state() != robot::CalibrationState::Failed);
        }
        CHECK(motors.calibration_state() == robot::CalibrationState::Ready);
        CHECK(motors.ready());
        CHECK(!permit.enabled());
        CHECK(!stage.ever_both_enabled_in_cal);
        CHECK(stage.axis1_enabled_ever);
        // Must have swept across full forward+backward+settle+hold duration (285 ms in valid_cfg).
        CHECK(stage.axis1_last_sweep_us >= stage.axis1_first_sweep_us + 280000);
        CHECK(motors.last_failure() == robot::FocCalibrationFailure::None);
    }

    // B. Emergency stop latched inside complete_axis_calibration(0) must abort immediately without
    // ever enabling axis 1.
    {
        robot::MemoryOutputPermit permit;
        FakeFocStage stage;
        auto cfg = valid_cfg();
        cfg.max_calibration_us = 15000000;
        robot::FocMotorAdapter motors(permit, stage, cfg);
        CHECK(motors.initialize());

        robot::TimeUs now = 10000;
        stage.sim_now = &now;
        stage.complete_delay_us = 2200000;
        stage.emergency_on_complete_axis0 = &permit;

        motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
        CHECK(motors.start_calibration(permit.generation()));

        for (unsigned ms = 0; ms < 600; ++ms)
        {
            now += 1000;
            motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
            motors.service(now);
            if (motors.calibration_state() == robot::CalibrationState::Failed)
            {
                break;
            }
        }
        CHECK(motors.calibration_state() == robot::CalibrationState::Failed);
        CHECK(motors.last_failure() == robot::FocCalibrationFailure::PermitOrEncoder);
        CHECK(motors.last_failure_axis() == 0);
        CHECK(!stage.axis1_enabled_ever);
        CHECK(!permit.enabled());
        CHECK(!stage.enabled[0] && !stage.enabled[1]);
    }

    // C. Verify RotorNoMove and StageAlignFailed diagnostic codes.
    {
        robot::MemoryOutputPermit permit;
        FakeFocStage stage;
        stage.locked_rotor[0] = true;
        robot::FocMotorAdapter motors(permit, stage, valid_cfg());
        CHECK(motors.initialize());
        robot::TimeUs now = 10000;
        motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
        CHECK(motors.start_calibration(permit.generation()));
        for (unsigned ms = 0;
             ms < 500 && motors.calibration_state() == robot::CalibrationState::Running; ++ms)
        {
            now += 1000;
            motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
            motors.service(now);
        }
        CHECK(motors.calibration_state() == robot::CalibrationState::Failed);
        CHECK(motors.last_failure() == robot::FocCalibrationFailure::RotorNoMove);
        CHECK(motors.last_failure_axis() == 0);
    }

    {
        robot::MemoryOutputPermit permit;
        FakeFocStage stage;
        stage.complete_ok = false;
        robot::FocMotorAdapter motors(permit, stage, valid_cfg());
        CHECK(motors.initialize());
        robot::TimeUs now = 10000;
        motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
        CHECK(motors.start_calibration(permit.generation()));
        for (unsigned ms = 0;
             ms < 500 && motors.calibration_state() == robot::CalibrationState::Running; ++ms)
        {
            now += 1000;
            motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
            motors.service(now);
        }
        CHECK(motors.calibration_state() == robot::CalibrationState::Failed);
        CHECK(motors.last_failure() == robot::FocCalibrationFailure::StageAlignFailed);
        CHECK(motors.last_failure_axis() == 0);
    }
}

void test_bus_undervoltage_guard()
{
    struct CountingPermit final : robot::OutputPermit
    {
        robot::MemoryOutputPermit inner;
        unsigned enable_calls = 0;

        std::uint32_t generation() const override
        {
            return inner.generation();
        }

        bool latched() const override
        {
            return inner.latched();
        }

        bool enabled() const override
        {
            return inner.enabled();
        }

        bool acquire_enable(std::uint32_t g) override
        {
            ++enable_calls;
            return inner.acquire_enable(g);
        }

        void disable() override
        {
            inner.disable();
        }

        void revoke_emergency() override
        {
            inner.revoke_emergency();
        }
    };

    CountingPermit permit;
    FakeFocStage stage;
    auto cfg = valid_cfg();
    cfg.min_bus_voltage_v = 9.5f;

    robot::FocMotorAdapter motors(permit, stage, cfg);
    CHECK(motors.initialize());
    robot::TimeUs now = 10000;
    motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));

    // A. Unset or USB-only (4.86 V) bus voltage rejects calibration without enabling GPIO12.
    CHECK(!motors.start_calibration(permit.generation()));
    CHECK(motors.calibration_state() == robot::CalibrationState::Failed);
    CHECK(motors.last_failure() == robot::FocCalibrationFailure::BusUnderVoltage);
    CHECK(permit.enable_calls == 0);

    motors.set_bus_voltage(4.86f, true);
    CHECK(!motors.start_calibration(permit.generation()));
    CHECK(motors.last_failure() == robot::FocCalibrationFailure::BusUnderVoltage);
    CHECK(permit.enable_calls == 0);

    // B. Valid 11.8 V bus allows full calibration to Ready.
    motors.set_bus_voltage(11.8f, true);
    CHECK(motors.start_calibration(permit.generation()));
    for (unsigned ms = 0;
         ms < 2500 && motors.calibration_state() == robot::CalibrationState::Running; ++ms)
    {
        now += 1000;
        motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
        motors.service(now);
    }
    CHECK(motors.calibration_state() == robot::CalibrationState::Ready);
    CHECK(motors.ready());

    // C. Dropping bus voltage below 9.5 V while Ready blocks ready() and write().
    motors.set_bus_voltage(8.9f, true);
    CHECK(!motors.ready());
    motors.write({0.02f, 0.02f, true});
    CHECK(!permit.enabled());

    // Invalid flag or NaN also trips the guard.
    motors.set_bus_voltage(12.0f, false);
    CHECK(!motors.ready());
    motors.set_bus_voltage(std::numeric_limits<float>::quiet_NaN(), true);
    CHECK(!motors.ready());

    // D. Restoring 11.8 V enables closed-loop output; dropping to 9.0 V mid-run cuts power.
    motors.set_bus_voltage(11.8f, true);
    CHECK(motors.ready());
    motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
    motors.write({0.02f, 0.02f, true});
    motors.service(now);
    CHECK(permit.enabled());
    CHECK(motors.feedback(now).valid);

    now += 1000;
    motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
    motors.set_bus_voltage(9.0f, true);
    motors.service(now);
    CHECK(!permit.enabled());
    CHECK(!stage.enabled[0] && !stage.enabled[1]);
    CHECK(!motors.feedback(now).valid);

    // E. Calibration aborts immediately on mid-calibration under-voltage sag.
    motors.set_bus_voltage(11.8f, true);
    CHECK(motors.start_calibration(permit.generation()));
    now += 1000;
    motors.set_encoders(stage.sample_encoder(0, now), stage.sample_encoder(1, now));
    motors.set_bus_voltage(9.0f, true);
    motors.service(now);
    CHECK(motors.calibration_state() == robot::CalibrationState::Failed);
    CHECK(motors.last_failure() == robot::FocCalibrationFailure::BusUnderVoltage);
    CHECK(!permit.enabled());
}

} // namespace

int main(int argc, char **argv)
{
    if (argc != 2)
    {
        return 2;
    }
    const std::string_view name = argv[1];
    if (name == "unconfigured_and_bad_stage")
    {
        test_unconfigured_and_bad_stage();
    }
    else if (name == "nonblocking_dual_axis_calibration")
    {
        test_nonblocking_dual_axis_calibration();
    }
    else if (name == "instant_abort_disarm_and_emergency")
    {
        test_instant_abort_disarm_and_emergency();
    }
    else if (name == "calibration_faults_rotor_stall_and_encoder_drop")
    {
        test_calibration_faults_rotor_stall_and_encoder_drop();
    }
    else if (name == "torque_to_iq_and_stale_encoder_cutoff")
    {
        test_torque_to_iq_and_stale_encoder_cutoff();
    }
    else if (name == "blocking_stage_complete_fresh_axis1_timing_and_emergency")
    {
        test_blocking_stage_complete_fresh_axis1_timing_and_emergency();
    }
    else if (name == "bus_undervoltage_guard")
    {
        test_bus_undervoltage_guard();
    }
    else
    {
        return 2;
    }
    return 0;
}
