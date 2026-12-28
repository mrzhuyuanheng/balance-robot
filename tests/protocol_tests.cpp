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
    CHECK(std::strstr(help_text(), "set") != nullptr);
    CHECK(std::strstr(help_text(), "telemetry") != nullptr);

    const auto tel_off = parse_request(" telemetry off ", ctx());
    CHECK(tel_off.ok && tel_off.request.action == Action::SetTelemetry &&
          tel_off.request.telemetry_mode == TelemetryMode::Off);
    const auto tel_text = parse_request("telemetry text", ctx());
    CHECK(tel_text.ok && tel_text.request.action == Action::SetTelemetry &&
          tel_text.request.telemetry_mode == TelemetryMode::Text);
    const auto tel_bin = parse_request("telemetry binary", ctx());
    CHECK(tel_bin.ok && tel_bin.request.action == Action::SetTelemetry &&
          tel_bin.request.telemetry_mode == TelemetryMode::Binary);

    const auto tune = parse_request(" set pitch_kp 3.5 ", ctx());
    CHECK(tune.ok && tune.request.action == Action::SetParam);
    CHECK(tune.request.param == TuningParam::PitchKp && near(tune.request.param_value, 3.5f));
    const auto trim = parse_request("set pitch_offset -0.025", ctx());
    CHECK(trim.ok && trim.request.param == TuningParam::PitchOffsetRad &&
          near(trim.request.param_value, -0.025f));
    const auto k2 = parse_request("set lqr_k2 -8.0", ctx());
    CHECK(k2.ok && k2.request.param == TuningParam::LqrK2 && near(k2.request.param_value, -8.0f));
}

void malformed()
{
    for (const auto line :
         {"", "drive", "drive 1", "drive 1 2 extra", "drive nan 0", "drive 0 inf", "drive 1e99 0",
          "drive 0x 0", "status garbage", "param set balance.kp 1", "set", "set pitch_kp",
          "set unknown_gain 1.0", "set pitch_kp nan", "set pitch_kp 1 2", "telemetry",
          "telemetry raw", "telemetry binary extra", "unrecognized"})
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
    CHECK(std::strstr(frame, "telemetry=text") != nullptr);
    CHECK(!format_result(result, frame, 3));
    CHECK(std::strcmp(telemetry_mode_name(TelemetryMode::Off), "off") == 0);
    CHECK(std::strcmp(telemetry_mode_name(TelemetryMode::Text), "text") == 0);
    CHECK(std::strcmp(telemetry_mode_name(TelemetryMode::Binary), "binary") == 0);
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
