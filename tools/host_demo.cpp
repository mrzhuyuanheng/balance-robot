#include "robot/demo_robot.hpp"
#include "robot/line_buffer.hpp"
#include "robot/protocol.hpp"
#include <chrono>
#include <cstdio>
#include <iostream>

robot::TimeUs now_us()
{
    return static_cast<robot::TimeUs>(std::chrono::duration_cast<std::chrono::microseconds>(
                                          std::chrono::steady_clock::now().time_since_epoch())
                                          .count());
}

int main()
{
    robot::DemoRobot demo;
    robot::LineBuffer<> lines;
    std::uint32_t id = 0;
    std::puts("event demo=host physical_outputs=disabled");
    char byte;
    while (std::cin.get(byte))
    {
        const auto event = lines.feed(byte);
        if (event == robot::LineEvent::None)
        {
            continue;
        }
        ++id;
        if (event == robot::LineEvent::Overflow)
        {
            std::printf("result id=%u rejected reason=line_too_long\n", id);
            continue;
        }

        const auto now = now_us();
        const auto parsed =
            robot::parse_request(lines.line(), {robot::Source::Serial, 1, id, id, now});
        if (!parsed.ok)
        {
            std::printf("result id=%u rejected reason=%s\n", id, parsed.error);
            continue;
        }
        std::printf("accepted id=%u\n", id);
        demo.tick(0.01f, now); // Event-driven host demo; not a realtime physical simulation.
        const auto result = demo.handle(parsed.request, now);
        char frame[384];
        if (robot::format_result(result, frame, sizeof(frame)))
        {
            std::fputs(frame, stdout);
        }
        else
        {
            return 1;
        }
        if (parsed.request.action == robot::Action::Help)
        {
            std::fputs(robot::help_text(), stdout);
        }
        std::cout.flush();
    }
    return 0;
}
