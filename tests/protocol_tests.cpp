#include "robot/pid_controller.hpp"
#include "robot/lqr_controller.hpp"
#include "robot/line_buffer.hpp"
#include "robot/protocol.hpp"
#include "robot/runtime.hpp"
#include "test_support.hpp"
#include <cstring>

using namespace robot;

CommandContext ctx()
{
    return {Source::Serial, 1, 12, 42, 100};
}

void parsing()
{
    const auto parsed = parse_request(" drive -0.25 1.5 \t", ctx());
    CHECK(parsed.ok);
    CHECK(parsed.request.action == Action::Drive);
    CHECK(parsed.request.context.request_id == 42);
    CHECK(near(parsed.request.reference.speed_mps, -0.25f));
    CHECK(near(parsed.request.reference.yaw_rate_radps, 1.5f));

    const struct
    {
        const char *text;
        Action action;
    } cases[] = {
        {"help", Action::Help},       {"status", Action::Status}, {"acquire", Action::Acquire},
        {"release", Action::Release}, {"stop", Action::Stop},     {"calibrate", Action::Calibrate},
        {"arm", Action::Arm},         {"disarm", Action::Disarm}, {"emergency", Action::Emergency},
        {"reset", Action::Reset}};

    for (const auto &test : cases)
    {
        CHECK(parse_request(test.text, ctx()).ok);
        CHECK(parse_request(test.text, ctx()).request.action == test.action);
    }
    CHECK(std::strstr(help_text(), "drive") != nullptr);
    CHECK(std::strstr(help_text(), "calibrate") != nullptr);
}

void malformed()
{
    for (const auto line :
         {"", "drive", "drive 1", "drive 1 2 extra", "drive nan 0", "drive 0 inf", "drive 1e99 0",
          "drive 0x 0", "status garbage", "param set balance.kp 1", "unrecognized"})
    {
        CHECK(!parse_request(line, ctx()).ok);
    }
    CHECK(!parse_request(std::string_view("status\0emergency", 16), ctx()).ok);
}

void framing()
{
    LineBuffer<> buffer;
    for (const char value : std::string_view("statuz\bs"))
    {
        CHECK(buffer.feed(value) == LineEvent::None);
    }
    CHECK(buffer.feed('\r') == LineEvent::Complete);
    CHECK(buffer.line() == "status");
    CHECK(buffer.feed('\n') == LineEvent::None);
    CHECK(buffer.feed('\n') == LineEvent::None);
    for (const char value : std::string_view("arm"))
    {
        buffer.feed(value);
    }
    CHECK(buffer.feed('\n') == LineEvent::Complete);
    CHECK(buffer.line() == "arm");
}

void overflow()
{
    LineBuffer<8> buffer;
    for (const char value : std::string_view("12345678\barm"))
    {
        CHECK(buffer.feed(value) == LineEvent::None);
    }
    CHECK(buffer.feed('\n') == LineEvent::Overflow);
    for (const char value : std::string_view("status"))
    {
        buffer.feed(value);
    }
    CHECK(buffer.feed('\n') == LineEvent::Complete);
    CHECK(buffer.line() == "status");
}

void result()
{
    PidController controller({});
    Runtime runtime(controller, {{1000, 2, 3}, 1000, 0.1f, 1, 0.6f});
    runtime.start();
    const auto parsed = parse_request("arm", ctx());
    CHECK(parsed.ok);
    const auto result = runtime.handle(parsed.request, 100);
    char frame[384];
    CHECK(format_result(result, frame, sizeof(frame)));
    CHECK(std::strstr(frame, "id=42") != nullptr);
    CHECK(std::strstr(frame, "rejected") != nullptr);
    CHECK(std::strstr(frame, "reason=not_ready") != nullptr);
    CHECK(std::strstr(frame, "mode=standby") != nullptr);
    CHECK(std::strstr(frame, "output=disabled") != nullptr);
    CHECK(!format_result(result, frame, 3));
    CHECK(std::strcmp(mode_name(Mode::Calibrating), "calibrating") == 0);
    CHECK(std::strcmp(fault_name(Fault::Tilt), "tilt") == 0);
    CHECK(std::strcmp(fault_name(Fault::Calibration), "calibration") == 0);
}

int main(int argc, char **argv)
{
    CHECK(argc == 2);

    const struct
    {
        const char *name;
        void (*run)();
    } cases[] = {{"parsing", parsing},
                 {"malformed", malformed},
                 {"framing", framing},
                 {"overflow", overflow},
                 {"result", result}};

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
