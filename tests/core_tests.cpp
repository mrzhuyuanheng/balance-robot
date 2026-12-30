#include "robot/pid_controller.hpp"
#include "robot/lqr_controller.hpp"
#include "robot/loop_cadence.hpp"
#include "robot/runtime.hpp"
#include "robot/demo_robot.hpp"
#include "test_support.hpp"
#include <cstring>
#include <limits>

using namespace robot;

CommandContext context(Source source, unsigned sequence = 1, TimeUs received = 100)
{
    return {source, 7, sequence, sequence, received};
}

RobotState healthy(TimeUs now = 100)
{
    RobotState state;
    state.valid = true;
    state.captured_us = now;
    return state;
}

PidConfig gains()
{
    return {true, 0.5f, 1.0f, 4.0f, 2.0f, 3.0f, 0.3f, 0.1f};
}

RuntimeConfig config()
{
    return {{1000, 2.0f, 3.0f}, 1000, 0.1f, 3.0f, 0.6f};
}

Request request(Action action, unsigned sequence = 1, TimeUs received = 100)
{
    return {action, context(Source::Serial, sequence, received), {}};
}

void ownership()
{
    CommandArbiter arbiter({1000, 2, 3});
    CHECK(arbiter.acquire(context(Source::Serial), 100) == Reason::Ok);
    CHECK(arbiter.acquire(context(Source::Gamepad), 101) == Reason::Busy);
    CHECK(arbiter.update(context(Source::Gamepad, 2), {1, 1}, 101) == Reason::NotOwner);
    CHECK(arbiter.update(context(Source::Serial, 2), {1, 2}, 102) == Reason::Ok);
    CHECK(near(arbiter.reference(102).speed_mps, 1));
    CHECK(arbiter.update(context(Source::Serial, 2), {-1, 0}, 103) == Reason::Stale);
    auto wrong_session = context(Source::Serial, 3);
    wrong_session.session = 9;
    CHECK(arbiter.release(wrong_session, 103) == Reason::NotOwner);
    CHECK(arbiter.release(context(Source::Serial, 3), 104) == Reason::Ok);
    CHECK(near(arbiter.reference(104).speed_mps, 0));
    CHECK(arbiter.acquire(context(Source::Wifi, 1, 105), 105) == Reason::Ok);
}

void expiry()
{
    CommandArbiter arbiter({1000, 2, 3});
    CHECK(arbiter.acquire(context(Source::Serial), 100) == Reason::Ok);
    CHECK(arbiter.update(context(Source::Serial, 2, 200), {1, 0}, 200) == Reason::Ok);
    CHECK(arbiter.owner(1199) == Source::Serial);
    CHECK(near(arbiter.reference(1200).speed_mps, 0));
    CHECK(arbiter.owner(1200) == Source::None);
    CHECK(arbiter.update(context(Source::Serial, 3, 1201), {1, 0}, 1201) == Reason::NotOwner);
    CHECK(arbiter.acquire(context(Source::Wifi, 1, 0), 2000) == Reason::Stale);
}

void invalid_input()
{
    CommandArbiter arbiter({1000, 2, 3});
    CHECK(arbiter.acquire(context(Source::None), 100) == Reason::InvalidArgument);
    auto invalid_session = context(Source::Serial);
    invalid_session.session = 0;
    CHECK(arbiter.acquire(invalid_session, 100) == Reason::InvalidArgument);
    CHECK(arbiter.acquire(context(Source::Serial), 100) == Reason::Ok);
    CHECK(arbiter.update(context(Source::Serial, 2), {3, 0}, 100) == Reason::InvalidArgument);
    CHECK(arbiter.update(context(Source::Serial, 2), {std::numeric_limits<float>::quiet_NaN(), 0},
                         100) == Reason::InvalidArgument);
    CHECK(arbiter.update(context(Source::Serial, 2, 101), {1, 0}, 100) == Reason::Stale);
    CHECK(near(arbiter.reference(100).speed_mps, 0));
}

void pid()
{
    PidController controller(gains());
    CHECK(controller.ready());
    auto state = healthy();
    state.pitch_rad = 0.1f;
    state.pitch_rate_radps = 0.2f;
    state.yaw_rate_radps = 0.1f;
    const auto output = controller.step(state, {0.2f, 0.5f}, 0.1f);
    // Forward lean (pitch > 0, pitch_rate > 0) requires positive forward wheel torque:
    // speed PI -> desired pitch 0.1+0.02=0.12; attitude PD: 4*(0.1-0.12)+2*0.2=+0.32.
    CHECK(output.valid);
    CHECK(near(output.common_nm, 0.32f));
    CHECK(near(output.differential_nm, 1.2f));
    controller.reset();
    CHECK(near(controller.step(healthy(), {}, 0.1f).common_nm, 0));
    CHECK(!controller.step(healthy(), {}, 0).valid);
    auto bad = gains();
    bad.pitch_kp = std::numeric_limits<float>::infinity();
    CHECK(!PidController(bad).ready());
    auto negative_gain = gains();
    negative_gain.pitch_kp = -1.0f;
    CHECK(!PidController(negative_gain).ready());
    CHECK(!PidController({}).ready());
    for (int i = 0; i < 100; ++i)
    {
        CHECK(controller.step(healthy(), {10, 0}, 0.1f).valid);
    }
    // Integral saturates at +0.1 rad desired forward lean -> -0.4 N*m initial kick to pitch
    // forward.
    CHECK(near(controller.step(healthy(), {}, 0.1f).common_nm, -0.4f));
}

void lqr()
{
    LqrController controller({true, {1, 2, 3, 4}, 2});
    auto state = healthy();
    state.position_m = 1;
    state.speed_mps = 2;
    state.pitch_rad = 3;
    state.pitch_rate_radps = 4;
    CHECK(controller.ready());
    CHECK(near(controller.step(state, {}, 0.01f).common_nm, -30));
    CHECK(!controller.step(state, {1, 0}, 0.01f).valid);
    CHECK(!LqrController({}).ready());
    state.pitch_rad = std::numeric_limits<float>::quiet_NaN();
    CHECK(!controller.step(state, {}, 0.01f).valid);
}

void allocation()
{
    const auto output = allocate_torque({2, 2, true}, 3);
    CHECK(output.enabled);
    CHECK(near(output.left_nm, 1));
    CHECK(near(output.right_nm, 3));
    const auto saturated = allocate_torque({-5, 1, true}, 3);
    CHECK(near(saturated.left_nm, -3));
    CHECK(near(saturated.right_nm, -3));
    CHECK(!allocate_torque({1, 1, false}, 3).enabled);
    CHECK(!allocate_torque({1, 1, true}, 0).enabled);
    CHECK(!allocate_torque({std::numeric_limits<float>::infinity(), 0, true}, 3).enabled);
}

void lifecycle()
{
    PidController controller(gains());
    Runtime runtime(controller, config());
    CHECK(runtime.snapshot(100).mode == Mode::Boot);
    runtime.start();
    runtime.tick(healthy(), false, 0.01f, 100);
    CHECK(runtime.handle(request(Action::Arm), 100).reason == Reason::NotReady);
    runtime.tick(healthy(101), true, 0.01f, 101);
    CHECK(runtime.handle(request(Action::Arm, 2, 101), 101).code == ResultCode::Applied);
    CHECK(runtime.tick(healthy(102), true, 0.01f, 102).enabled);
    CHECK(runtime.handle(request(Action::Disarm, 3, 102), 102).code == ResultCode::Applied);
    CHECK(!runtime.snapshot(102).motors.enabled);
    CHECK(runtime.snapshot(102).mode == Mode::Standby);
    CHECK(runtime.handle(request(Action::Arm, 4, 102), 5000).reason == Reason::Stale);
}

void fault()
{
    PidController controller(gains());
    Runtime runtime(controller, config());
    runtime.start();
    runtime.tick(healthy(), true, 0.01f, 100);
    CHECK(runtime.handle(request(Action::Arm), 100).code == ResultCode::Applied);
    auto bad = healthy(101);
    bad.pitch_rad = std::numeric_limits<float>::quiet_NaN();
    CHECK(!runtime.tick(bad, true, 0.01f, 101).enabled);
    CHECK(runtime.snapshot(101).mode == Mode::Fault);
    CHECK(runtime.handle(request(Action::Arm, 2, 101), 101).reason == Reason::Faulted);
    CHECK(runtime.handle(request(Action::Disarm, 3, 101), 101).reason == Reason::Faulted);
    CHECK(runtime.handle(request(Action::Reset, 4, 101), 101).reason == Reason::NotReady);
    runtime.tick(healthy(102), true, 0.01f, 102);
    CHECK(runtime.handle(request(Action::Reset, 5, 102), 102).code == ResultCode::Applied);
    CHECK(runtime.snapshot(102).mode == Mode::Standby);
    CHECK(!runtime.snapshot(102).motors.enabled);
    CHECK(runtime.handle(request(Action::Emergency, 6, 102), 102).code == ResultCode::Applied);
    CHECK(runtime.snapshot(102).fault == Fault::Emergency);
}

void timing()
{
    PidController controller(gains());
    Runtime runtime(controller, config());
    runtime.start();
    runtime.tick(healthy(), true, 0.01f, 100);
    CHECK(runtime.handle(request(Action::Arm), 100).code == ResultCode::Applied);
    CHECK(!runtime.tick(healthy(101), true, 0.2f, 101).enabled);
    CHECK(runtime.snapshot(101).fault == Fault::Timing);
}

void balance_disconnect()
{
    PidController controller(gains());
    Runtime runtime(controller, config());
    runtime.start();
    runtime.tick(healthy(), true, 0.01f, 100);
    CHECK(runtime.handle(request(Action::Arm), 100).code == ResultCode::Applied);
    CHECK(runtime.handle(request(Action::Acquire, 2), 100).code == ResultCode::Applied);
    auto drive = request(Action::Drive, 3);
    drive.reference = {1, 0};
    CHECK(runtime.handle(drive, 100).code == ResultCode::Applied);
    CHECK(near(runtime.snapshot(100).reference.speed_mps, 1));
    CHECK(runtime.tick(healthy(1100), true, 0.01f, 1100).enabled);
    const auto state = runtime.snapshot(1100);
    CHECK(state.owner == Source::None);
    CHECK(near(state.reference.speed_mps, 0));
    CHECK(state.mode == Mode::Balancing);
}

void stop_and_arm()
{
    PidController controller(gains());
    Runtime runtime(controller, config());
    runtime.start();
    runtime.tick(healthy(), true, 0.01f, 100);
    CHECK(runtime.handle(request(Action::Acquire), 100).code == ResultCode::Applied);
    auto drive = request(Action::Drive, 2);
    drive.reference = {1, 0};
    CHECK(runtime.handle(drive, 100).code == ResultCode::Applied);
    CHECK(runtime.handle(request(Action::Arm, 3), 100).code == ResultCode::Applied);
    CHECK(near(runtime.snapshot(100).reference.speed_mps, 0));
    CHECK(runtime.handle(drive, 100).reason == Reason::NotOwner);
    CHECK(runtime.handle(request(Action::Acquire, 4), 100).code == ResultCode::Applied);
    drive.context.sequence = 5;
    CHECK(runtime.handle(drive, 100).code == ResultCode::Applied);
    CHECK(runtime.handle(request(Action::Stop, 6), 100).code == ResultCode::Applied);
    CHECK(runtime.handle(drive, 100).reason == Reason::NotOwner);
    CHECK(runtime.snapshot(100).mode == Mode::Balancing);
    CHECK(runtime.tick(healthy(101), true, 0.01f, 101).enabled);
}

void invalid_control()
{
    // The adapter double models an algorithm fault; assertions target Runtime's
    // real output permission and latched fault, not the double's method calls.
    class InvalidController final : public Controller
    {
    public:
        bool ready() const override
        {
            return true;
        }

        void reset() override {}

        ControlOutput step(const RobotState &, MotionReference, float) override
        {
            return {std::numeric_limits<float>::infinity(), 0, true};
        }
    } controller;

    Runtime runtime(controller, config());
    runtime.start();
    runtime.tick(healthy(), true, 0.01f, 100);
    CHECK(runtime.handle(request(Action::Arm), 100).code == ResultCode::Applied);
    CHECK(!runtime.tick(healthy(101), true, 0.01f, 101).enabled);
    CHECK(runtime.snapshot(101).fault == Fault::InvalidControl);
}

void demo()
{
    DemoRobot robot;
    robot.tick(0.01f, 100);
    CHECK(robot.snapshot(100).state.valid);
    CHECK(!robot.snapshot(100).ready);
    CHECK(robot.handle(request(Action::Arm), 100).reason == Reason::NotReady);
    CHECK(!robot.snapshot(100).motors.enabled);
    StationaryDemoEstimator estimator;
    ImuSample imu;
    WheelFeedback wheels;
    CHECK(!estimator.update(imu, wheels).valid);
    imu.valid = wheels.valid = true;
    imu.captured_us = 100;
    wheels.captured_us = 50;
    CHECK(estimator.update(imu, wheels).captured_us == 50);
}

void cadence()
{
    LoopCadence loop(5);
    loop.seed(1000);
    for (unsigned i = 1; i <= 4; ++i)
    {
        const auto step = loop.step(1000 + i * 1000);
        CHECK(!step.run_slow);
        CHECK(near(step.fast_dt_s, 0.001f));
        CHECK(near(step.slow_dt_s, 0));
    }
    const auto fifth = loop.step(6000);
    CHECK(fifth.run_slow);
    CHECK(near(fifth.fast_dt_s, 0.001f));
    CHECK(near(fifth.slow_dt_s, 0.005f));

    // Variable fast jitter accumulates into exact slow elapsed time.
    CHECK(!loop.step(7200).run_slow);
    CHECK(!loop.step(8100).run_slow);
    CHECK(!loop.step(9050).run_slow);
    CHECK(!loop.step(10000).run_slow);
    const auto tenth = loop.step(11500);
    CHECK(tenth.run_slow);
    CHECK(near(tenth.fast_dt_s, 0.0015f));
    CHECK(near(tenth.slow_dt_s, 0.0055f));

    // Backwards clock resets phase instead of emitting negative dt.
    const auto backwards = loop.step(9000);
    CHECK(!backwards.run_slow);
    CHECK(near(backwards.fast_dt_s, 0));
    for (unsigned i = 1; i <= 4; ++i)
    {
        CHECK(!loop.step(9000 + i * 1000).run_slow);
    }
    CHECK(loop.step(14000).run_slow);

    // Unseeded first call seeds timestamps and waits for a real interval.
    LoopCadence unseeded(2);
    CHECK(!unseeded.step(500).run_slow);
    CHECK(!unseeded.step(1500).run_slow);
    const auto second = unseeded.step(2500);
    CHECK(second.run_slow && near(second.slow_dt_s, 0.002f));

    LoopCadence invalid(0);
    invalid.seed(100);
    CHECK(!invalid.step(200).run_slow && near(invalid.step(300).fast_dt_s, 0));
}

class FakeCalibratingMotors final : public MotorIO
{
public:
    CalibrationState cal = CalibrationState::Idle;
    std::uint32_t expected_generation = 0;
    std::uint32_t started_generation = 0;
    unsigned start_calls = 0;
    unsigned disable_calls = 0;
    MotorCommand last_command{};
    bool fail_on_start = false;

    CalibrationState calibration_state() const override
    {
        return cal;
    }

    bool start_calibration(std::uint32_t permit_generation) override
    {
        ++start_calls;
        started_generation = permit_generation;
        if (fail_on_start || permit_generation != expected_generation)
        {
            cal = CalibrationState::Failed;
            return false;
        }
        cal = CalibrationState::Running;
        return true;
    }

    void disable() override
    {
        ++disable_calls;
        last_command = {};
        if (cal == CalibrationState::Running)
        {
            cal = CalibrationState::Idle;
        }
    }

    bool ready() const override
    {
        return cal == CalibrationState::Ready;
    }

    WheelFeedback feedback(TimeUs now) override
    {
        WheelFeedback fb;
        fb.valid = true;
        fb.captured_us = now;
        return fb;
    }

    void write(MotorCommand command) override
    {
        last_command = command;
    }

    void service(TimeUs) override {}
};

void tilt_safety()
{
    PidController controller(gains());
    // Zero max_tilt_rad refuses to arm.
    Runtime no_tilt(controller, {{1000, 2.0f, 3.0f}, 1000, 0.1f, 3.0f, 0});
    no_tilt.start();
    no_tilt.tick(healthy(), true, 0.01f, 100);
    CHECK(no_tilt.handle(request(Action::Arm), 100).reason == Reason::NotReady);

    Runtime runtime(controller, config());
    runtime.start();
    // Robot lying flat on floor (1.0 rad > 0.6 rad limit) cannot arm.
    auto fallen = healthy(100);
    fallen.pitch_rad = 1.0f;
    runtime.tick(fallen, true, 0.01f, 100);
    CHECK(!runtime.snapshot(100).ready);
    CHECK(runtime.handle(request(Action::Arm), 100).reason == Reason::NotReady);

    // Upright robot arms and outputs torque.
    runtime.tick(healthy(101), true, 0.01f, 101);
    CHECK(runtime.handle(request(Action::Arm, 2, 101), 101).code == ResultCode::Applied);
    CHECK(runtime.tick(healthy(102), true, 0.01f, 102).enabled);

    // Exceeding max_tilt_rad during Balancing immediately cuts output and latches Fault::Tilt.
    auto tipped = healthy(103);
    tipped.pitch_rad = -0.65f;
    const auto cut = runtime.tick(tipped, true, 0.01f, 103);
    CHECK(!cut.enabled && near(cut.left_nm, 0) && near(cut.right_nm, 0));
    CHECK(runtime.snapshot(103).mode == Mode::Fault);
    CHECK(runtime.snapshot(103).fault == Fault::Tilt);

    // Cannot reset while still lying down; recovers to Standby once upright again.
    CHECK(runtime.handle(request(Action::Reset, 3, 103), 103).reason == Reason::NotReady);
    runtime.tick(healthy(104), true, 0.01f, 104);
    CHECK(runtime.handle(request(Action::Reset, 4, 104), 104).code == ResultCode::Applied);
    CHECK(runtime.snapshot(104).mode == Mode::Standby);
    CHECK(!runtime.snapshot(104).motors.enabled);
}

void calibration_lifecycle()
{
    PidController controller(gains());
    Runtime runtime(controller, config());
    runtime.start();

    // NullMotors cannot calibrate: calibrate request is rejected honestly in Standby.
    NullMotors null_motors;
    step_motor_lifecycle(runtime, null_motors, healthy(100), 0.005f, 100, 1, false);
    CHECK(runtime.handle(request(Action::Calibrate, 1, 100), 100).reason == Reason::NotReady);
    CHECK(runtime.snapshot(100).mode == Mode::Standby);

    // Prepared motor backend starts in Standby with power disabled (no auto-calibration).
    FakeCalibratingMotors motors;
    motors.expected_generation = 3;
    step_motor_lifecycle(runtime, motors, healthy(105), 0.005f, 105, 3, false);
    CHECK(motors.start_calls == 0 && motors.disable_calls > 0);
    CHECK(runtime.handle(request(Action::Arm, 2, 105), 105).reason == Reason::NotReady);

    // Explicit calibrate transitions Standby -> Calibrating and begins alignment under
    // generation 3.
    CHECK(runtime.handle(request(Action::Calibrate, 3, 105), 105).code == ResultCode::Applied);
    CHECK(runtime.snapshot(105).mode == Mode::Calibrating);
    step_motor_lifecycle(runtime, motors, healthy(110), 0.005f, 110, 3, false);
    CHECK(motors.start_calls == 1 && motors.started_generation == 3);
    CHECK(motors.cal == CalibrationState::Running);
    CHECK(!motors.last_command.enabled);

    // While calibrating, arm/drive/acquire are rejected with InvalidMode.
    CHECK(runtime.handle(request(Action::Arm, 4, 110), 110).reason == Reason::InvalidMode);
    CHECK(runtime.handle(request(Action::Acquire, 5, 110), 110).reason == Reason::InvalidMode);

    // Completion returns safely to Standby with bridges disabled (never auto-jumps to Balancing).
    motors.cal = CalibrationState::Ready;
    const unsigned disables_before = motors.disable_calls;
    step_motor_lifecycle(runtime, motors, healthy(115), 0.005f, 115, 3, false);
    CHECK(runtime.snapshot(115).mode == Mode::Standby);
    CHECK(motors.disable_calls > disables_before);
    CHECK(!motors.last_command.enabled);

    // Explicit arm now succeeds and enables balance torque.
    CHECK(runtime.handle(request(Action::Arm, 6, 115), 115).code == ResultCode::Applied);
    const auto cmd = step_motor_lifecycle(runtime, motors, healthy(120), 0.005f, 120, 3, false);
    CHECK(cmd.enabled && motors.last_command.enabled);
}

void calibration_abort()
{
    PidController controller(gains());
    Runtime runtime(controller, config());
    runtime.start();
    FakeCalibratingMotors motors;
    motors.expected_generation = 1;
    step_motor_lifecycle(runtime, motors, healthy(100), 0.005f, 100, 1, false);

    // 1. Disarm mid-calibration aborts alignment back to Standby and disables motor power.
    CHECK(runtime.handle(request(Action::Calibrate, 1, 100), 100).code == ResultCode::Applied);
    step_motor_lifecycle(runtime, motors, healthy(105), 0.005f, 105, 1, false);
    CHECK(motors.cal == CalibrationState::Running);
    CHECK(runtime.handle(request(Action::Disarm, 2, 106), 106).code == ResultCode::Applied);
    step_motor_lifecycle(runtime, motors, healthy(110), 0.005f, 110, 1, false);
    CHECK(runtime.snapshot(110).mode == Mode::Standby);
    CHECK(motors.cal == CalibrationState::Idle);

    // 2. Hardware calibration failure latches Fault::Calibration and disables power.
    CHECK(runtime.handle(request(Action::Calibrate, 3, 115), 115).code == ResultCode::Applied);
    motors.fail_on_start = true;
    step_motor_lifecycle(runtime, motors, healthy(120), 0.005f, 120, 1, false);
    CHECK(runtime.snapshot(120).mode == Mode::Fault);
    CHECK(runtime.snapshot(120).fault == Fault::Calibration);

    // 3. Emergency latch mid-calibration aborts immediately and latches Fault::Emergency.
    Runtime runtime2(controller, config());
    runtime2.start();
    FakeCalibratingMotors motors2;
    motors2.expected_generation = 5;
    step_motor_lifecycle(runtime2, motors2, healthy(200), 0.005f, 200, 5, false);
    CHECK(runtime2.handle(request(Action::Calibrate, 1, 200), 200).code == ResultCode::Applied);
    step_motor_lifecycle(runtime2, motors2, healthy(205), 0.005f, 205, 5, false);
    CHECK(motors2.cal == CalibrationState::Running);
    step_motor_lifecycle(runtime2, motors2, healthy(206), 0.005f, 206, 6, true);
    CHECK(runtime2.snapshot(206).mode == Mode::Fault);
    CHECK(runtime2.snapshot(206).fault == Fault::Emergency);
    CHECK(motors2.cal == CalibrationState::Idle);
}

Request tune_request(TuningParam param, float value, unsigned seq = 1, TimeUs now = 100)
{
    Request r = request(Action::SetParam, seq, now);
    r.param = param;
    r.param_value = value;
    return r;
}

void online_tuning_pid()
{
    // Start completely unconfigured (just like V4 diagnostic defaults) and bring up via Request.
    PidController controller(PidConfig{});
    Runtime runtime(controller, {{1000, 2.0f, 3.0f}, 1000, 0.1f, 0, 0});
    runtime.start();
    runtime.tick(healthy(100), true, 0.005f, 100);
    CHECK(!runtime.snapshot(100).ready);

    // Setting pitch_kp alone leaves PID unready until max_pitch > 0, torque_limit > 0, max_tilt >
    // 0.
    CHECK(runtime.handle(tune_request(TuningParam::PitchKp, 4.0f, 1, 100), 100).code ==
          ResultCode::Applied);
    CHECK(runtime.handle(tune_request(TuningParam::PitchKd, 0.5f, 2, 100), 100).code ==
          ResultCode::Applied);
    CHECK(!controller.ready());

    // LQR parameter sent to PID controller is rejected cleanly.
    CHECK(runtime.handle(tune_request(TuningParam::LqrK2, -5.0f, 3, 100), 100).reason ==
          Reason::InvalidArgument);
    // Out-of-domain limits and negative PID gains are rejected.
    CHECK(runtime.handle(tune_request(TuningParam::PitchKp, -1.0f, 4, 100), 100).reason ==
          Reason::InvalidArgument);
    CHECK(runtime.handle(tune_request(TuningParam::MaxPitchRad, 0.0f, 5, 100), 100).reason ==
          Reason::InvalidArgument);
    CHECK(runtime.handle(tune_request(TuningParam::PitchOffsetRad, 0.9f, 6, 100), 100).reason ==
          Reason::InvalidArgument);

    // Supply valid limits and pitch offset in Standby -> controller and runtime become ready!
    CHECK(runtime.handle(tune_request(TuningParam::MaxPitchRad, 0.25f, 7, 100), 100).code ==
          ResultCode::Applied);
    CHECK(runtime.handle(tune_request(TuningParam::WheelTorqueLimitNm, 2.0f, 8, 100), 100).code ==
          ResultCode::Applied);
    CHECK(runtime.handle(tune_request(TuningParam::MaxTiltRad, 0.6f, 9, 100), 100).code ==
          ResultCode::Applied);
    CHECK(runtime.handle(tune_request(TuningParam::PitchOffsetRad, 0.03f, 10, 100), 100).code ==
          ResultCode::Applied);
    CHECK(near(runtime.pitch_offset_rad(), 0.03f));
    runtime.tick(healthy(105), true, 0.005f, 105);
    CHECK(runtime.snapshot(105).ready);

    // Arm and verify forward lean (+0.1 rad) produces positive forward wheel torque (+0.4 N*m).
    CHECK(runtime.handle(request(Action::Arm, 11, 105), 105).code == ResultCode::Applied);
    auto tilted = healthy(110);
    tilted.pitch_rad = 0.1f;
    const auto cmd = runtime.tick(tilted, true, 0.005f, 110);
    CHECK(cmd.enabled && near(cmd.left_nm, 0.4f) && near(cmd.right_nm, 0.4f));
    CHECK(runtime.handle(tune_request(TuningParam::PitchKp, 8.0f, 12, 110), 110).reason ==
          Reason::InvalidMode);
}

void online_tuning_lqr_and_guards()
{
    LqrController controller(LqrConfig{});
    Runtime runtime(controller, config());
    runtime.start();
    runtime.tick(healthy(100), true, 0.005f, 100);
    CHECK(!controller.ready());

    // PID parameter sent to LQR is rejected; zero LQR gains keep LQR unconfigured.
    CHECK(runtime.handle(tune_request(TuningParam::PitchKp, 2.0f, 1, 100), 100).reason ==
          Reason::InvalidArgument);
    CHECK(runtime.handle(tune_request(TuningParam::YawKp, 0.4f, 2, 100), 100).code ==
          ResultCode::Applied);
    CHECK(!controller.ready());

    // Non-zero feedback gain enables LQR readiness.
    CHECK(runtime.handle(tune_request(TuningParam::LqrK2, -6.0f, 3, 100), 100).code ==
          ResultCode::Applied);
    CHECK(runtime.handle(tune_request(TuningParam::LqrK3, -0.8f, 4, 100), 100).code ==
          ResultCode::Applied);
    CHECK(controller.ready());

    // Fault mode blocks tuning until reset back to Standby.
    CHECK(runtime.handle(request(Action::Emergency, 5, 100), 100).code == ResultCode::Applied);
    CHECK(runtime.handle(tune_request(TuningParam::LqrK2, -7.0f, 6, 100), 100).reason ==
          Reason::Faulted);
}

Request telemetry_request(TelemetryMode mode, std::uint32_t id = 1, TimeUs received_us = 100)
{
    auto r = request(Action::SetTelemetry, id, received_us);
    r.telemetry_mode = mode;
    return r;
}

void telemetry_mode_switching()
{
    PidController controller(gains());
    auto cfg = config();
    cfg.initial_telemetry = TelemetryMode::Off;
    Runtime runtime(controller, cfg);

    // Boot mode rejects SetTelemetry before start().
    CHECK(runtime.telemetry_mode() == TelemetryMode::Off);
    CHECK(runtime.handle(telemetry_request(TelemetryMode::Binary, 1, 100), 100).reason ==
          Reason::NotReady);

    runtime.start();
    // Standby switching: Off -> Binary -> Text without acquiring driving lease.
    auto res = runtime.handle(telemetry_request(TelemetryMode::Binary, 2, 100), 100);
    CHECK(res.code == ResultCode::Applied);
    CHECK(res.snapshot.telemetry_mode == TelemetryMode::Binary);
    CHECK(res.snapshot.owner == Source::None);
    CHECK(runtime.telemetry_mode() == TelemetryMode::Binary);

    // Calibrating mode allows telemetry switching without interrupting calibration.
    FakeCalibratingMotors motors;
    motors.expected_generation = 1;
    step_motor_lifecycle(runtime, motors, healthy(110), 0.01f, 110, 1, false);
    CHECK(runtime.handle(request(Action::Calibrate, 3, 110), 110).code == ResultCode::Applied);
    step_motor_lifecycle(runtime, motors, healthy(112), 0.01f, 112, 1, false);
    CHECK(runtime.snapshot(112).mode == Mode::Calibrating);
    res = runtime.handle(telemetry_request(TelemetryMode::Text, 4, 115), 115);
    CHECK(res.code == ResultCode::Applied && res.snapshot.mode == Mode::Calibrating &&
          res.snapshot.telemetry_mode == TelemetryMode::Text);

    motors.cal = CalibrationState::Ready;
    step_motor_lifecycle(runtime, motors, healthy(120), 0.01f, 120, 1, false);
    CHECK(runtime.snapshot(120).mode == Mode::Standby);

    // Balancing mode allows telemetry switching without disarming or perturbing control.
    CHECK(runtime.handle(request(Action::Arm, 5, 125), 125).code == ResultCode::Applied);
    res = runtime.handle(telemetry_request(TelemetryMode::Binary, 6, 130), 130);
    CHECK(res.code == ResultCode::Applied && res.snapshot.mode == Mode::Balancing &&
          res.snapshot.telemetry_mode == TelemetryMode::Binary);

    // Emergency-latched Fault mode still allows fresh SetTelemetry (submitted_generation ==
    // generation) so an operator in Binary mode can switch console back to Text, while rejecting
    // stale pre-emergency queued requests and preserving Fault::Emergency.
    CHECK(runtime.handle_guarded(telemetry_request(TelemetryMode::Text, 7, 135), 135, 1, 2, true)
              .reason == Reason::Stale);
    res = runtime.handle_guarded(telemetry_request(TelemetryMode::Text, 8, 136), 136, 2, 2, true);
    CHECK(res.code == ResultCode::Applied);
    CHECK(res.snapshot.mode == Mode::Fault && res.snapshot.fault == Fault::Emergency);
    CHECK(res.snapshot.telemetry_mode == TelemetryMode::Text);
}

void calibration_fault_reset_retry()
{
    PidController controller(PidConfig{});
    RuntimeConfig bench_cfg{{5000000, 0, 0}, 25000, 0.05f, 0, 0};
    Runtime runtime(controller, bench_cfg);
    runtime.start();
    FakeCalibratingMotors motors;
    motors.expected_generation = 1;
    step_motor_lifecycle(runtime, motors, healthy(100), 0.005f, 100, 1, false);

    // Failed calibration latches Fault::Calibration with outputs disabled.
    motors.fail_on_start = true;
    CHECK(runtime.handle(request(Action::Calibrate, 1, 100), 100).code == ResultCode::Applied);
    step_motor_lifecycle(runtime, motors, healthy(105), 0.005f, 105, 1, false);
    CHECK(runtime.snapshot(105).mode == Mode::Fault);
    CHECK(runtime.snapshot(105).fault == Fault::Calibration);
    CHECK(motors.cal == CalibrationState::Failed);

    // Emergency latch still blocks reset.
    CHECK(runtime.handle_guarded(request(Action::Reset, 2, 106), 106, 1, 1, true).reason ==
          Reason::Faulted);

    // Fresh non-emergency reset clears Fault::Calibration back to Standby even when the
    // controller and balance limits remain unconfigured, while arm remains rejected.
    Runtime retry_runtime(controller, bench_cfg);
    retry_runtime.start();
    FakeCalibratingMotors retry_motors;
    retry_motors.expected_generation = 1;
    retry_motors.fail_on_start = true;
    step_motor_lifecycle(retry_runtime, retry_motors, healthy(200), 0.005f, 200, 1, false);
    CHECK(retry_runtime.handle(request(Action::Calibrate, 1, 200), 200).code ==
          ResultCode::Applied);
    step_motor_lifecycle(retry_runtime, retry_motors, healthy(205), 0.005f, 205, 1, false);
    CHECK(retry_runtime.snapshot(205).mode == Mode::Fault);
    CHECK(retry_runtime.snapshot(205).fault == Fault::Calibration);
    CHECK(retry_motors.cal == CalibrationState::Failed);

    const auto reset_res = retry_runtime.handle(request(Action::Reset, 2, 206), 206);
    CHECK(reset_res.code == ResultCode::Applied);
    CHECK(reset_res.snapshot.mode == Mode::Standby);
    CHECK(reset_res.snapshot.fault == Fault::None);
    CHECK(!reset_res.snapshot.motors.enabled);

    // Arm stays rejected (not_ready), and calibration can be retried cleanly.
    CHECK(retry_runtime.handle(request(Action::Arm, 3, 207), 207).reason == Reason::NotReady);
    retry_motors.fail_on_start = false;
    CHECK(retry_runtime.handle(request(Action::Calibrate, 4, 208), 208).code ==
          ResultCode::Applied);
    step_motor_lifecycle(retry_runtime, retry_motors, healthy(210), 0.005f, 210, 1, false);
    CHECK(retry_runtime.snapshot(210).mode == Mode::Calibrating);
    retry_motors.cal = CalibrationState::Ready;
    step_motor_lifecycle(retry_runtime, retry_motors, healthy(215), 0.005f, 215, 1, false);
    CHECK(retry_runtime.snapshot(215).mode == Mode::Standby);
    CHECK(!retry_runtime.snapshot(215).motors.enabled);

    // If backend becomes Unavailable, reset must reject NotReady.
    Runtime unavail_runtime(controller, bench_cfg);
    unavail_runtime.start();
    FakeCalibratingMotors unavail_motors;
    unavail_motors.expected_generation = 1;
    unavail_motors.fail_on_start = true;
    step_motor_lifecycle(unavail_runtime, unavail_motors, healthy(300), 0.005f, 300, 1, false);
    CHECK(unavail_runtime.handle(request(Action::Calibrate, 1, 300), 300).code ==
          ResultCode::Applied);
    step_motor_lifecycle(unavail_runtime, unavail_motors, healthy(305), 0.005f, 305, 1, false);
    CHECK(unavail_runtime.snapshot(305).fault == Fault::Calibration);
    unavail_motors.cal = CalibrationState::Unavailable;
    step_motor_lifecycle(unavail_runtime, unavail_motors, healthy(310), 0.005f, 310, 1, false);
    CHECK(unavail_runtime.handle(request(Action::Reset, 2, 311), 311).reason == Reason::NotReady);
}

int main(int argc, char **argv)
{
    CHECK(argc == 2);

    const struct
    {
        const char *name;
        void (*run)();
    } cases[] = {{"ownership", ownership},
                 {"expiry", expiry},
                 {"invalid_input", invalid_input},
                 {"pid", pid},
                 {"lqr", lqr},
                 {"allocation", allocation},
                 {"lifecycle", lifecycle},
                 {"fault", fault},
                 {"timing", timing},
                 {"balance_disconnect", balance_disconnect},
                 {"stop_and_arm", stop_and_arm},
                 {"invalid_control", invalid_control},
                 {"demo", demo},
                 {"cadence", cadence},
                 {"tilt_safety", tilt_safety},
                 {"calibration_lifecycle", calibration_lifecycle},
                 {"calibration_abort", calibration_abort},
                 {"online_tuning_pid", online_tuning_pid},
                 {"online_tuning_lqr_and_guards", online_tuning_lqr_and_guards},
                 {"telemetry_mode_switching", telemetry_mode_switching},
                 {"calibration_fault_reset_retry", calibration_fault_reset_retry}};

    for (const auto &test : cases)
    {
        if (std::strcmp(argv[1], test.name) == 0)
        {
            test.run();
            std::puts("PASS");
            return 0;
        }
    }
    return 2;
}
