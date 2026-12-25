#include "robot/emergency_stop.hpp"
#include "robot/runtime.hpp"
#include "robot/pid_controller.hpp"
#include "test_support.hpp"
#include <cstring>

using namespace robot;

void latch()
{
    unsigned disables = 0;
    EmergencyStop stop([](void *p) { ++*static_cast<unsigned *>(p); }, &disables);
    const auto old = stop.generation();
    CHECK(!stop.latched());
    stop.trigger();
    CHECK(disables == 1);
    CHECK(stop.latched());
    CHECK(stop.generation() != old);
    stop.trigger();
    CHECK(disables == 2);
    CHECK(stop.generation() != old);
}

void dispatch()
{
    PidController controller({});
    Runtime demo(controller, {{1000, 2, 3}, 1000, 0.1f, 1, 0.6f});
    demo.start();
    demo.tick({}, false, 0.01f, 100);
    Request request;
    request.context = {Source::Serial, 1, 1, 1, 100};
    request.action = Action::Acquire;
    CHECK(demo.handle_guarded(request, 100, 0, 1, false).reason == Reason::Stale);
    CHECK(demo.snapshot(100).owner == Source::None);
    CHECK(demo.handle_guarded(request, 100, 1, 1, false).code == ResultCode::Applied);
    CHECK(demo.handle_guarded(request, 100, 1, 2, true).reason == Reason::Faulted);
    CHECK(demo.snapshot(100).fault == Fault::Emergency);
    request.action = Action::Reset;
    CHECK(demo.handle_guarded(request, 100, 2, 2, true).reason == Reason::Faulted);
    request.action = Action::Status;
    CHECK(demo.handle_guarded(request, 100, 1, 2, true).code == ResultCode::Applied);
    CHECK(demo.snapshot(100).mode == Mode::Fault);
    CHECK(!demo.snapshot(100).motors.enabled);
}

int main(int argc, char **argv)
{
    CHECK(argc == 2);
    if (std::strcmp(argv[1], "latch") == 0)
    {
        latch();
    }
    else if (std::strcmp(argv[1], "dispatch") == 0)
    {
        dispatch();
    }
    else
    {
        return 2;
    }
}
