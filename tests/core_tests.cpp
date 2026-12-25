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
    return {{1000, 2.0f, 3.0f}, 1000, 0.1f, 3.0f};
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
    // speed PI: 0.1+0.02=0.12; attitude: 4*(0.12-0.1)-2*0.2=-0.32.
    CHECK(output.valid);
    CHECK(near(output.common_nm, -0.32f));
    CHECK(near(output.differential_nm, 1.2f));
    controller.reset();
    CHECK(near(controller.step(healthy(), {}, 0.1f).common_nm, 0));
    CHECK(!controller.step(healthy(), {}, 0).valid);
    auto bad = gains();
    bad.pitch_kp = std::numeric_limits<float>::infinity();
    CHECK(!PidController(bad).ready());
    CHECK(!PidController({}).ready());
    for (int i = 0; i < 100; ++i)
    {
        CHECK(controller.step(healthy(), {10, 0}, 0.1f).valid);
    }
    // Integral and desired pitch are bounded independently of elapsed run time.
    CHECK(near(controller.step(healthy(), {}, 0.1f).common_nm, 0.4f));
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
                 {"cadence", cadence}};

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
