#include "robot/line_protocol.hpp"
#include "robot/transport.hpp"
#include "test_support.hpp"
#include <cstring>
using namespace robot;

class Sink final : public RequestSink
{
public:
    Request last{};
    unsigned count = 0;
    bool busy = false;

    bool submit(const Request &r) override
    {
        if (busy && r.action != Action::Emergency)
        {
            return false;
        }
        last = r;
        ++count;
        return true;
    }
};

int main()
{
    Sink sink;
    LineProtocol protocol(sink, Source::Serial, 1);
    IngressResult result;
    for (char c : std::string_view("acquire\r\n"))
    {
        const auto r = protocol.feed(c, 100);
        if (r.code != IngressCode::Pending)
        {
            result = r;
        }
    }
    CHECK(result.code == IngressCode::Submitted && result.request_id == 1);
    CHECK(sink.count == 1 && sink.last.context.received_us == 100);
    // A byte-stream transport error must discard the unfinished command.
    protocol.feed('a', 100);
    protocol.feed('r', 100);
    protocol.reset_input();
    for (char c : std::string_view("m\n"))
    {
        protocol.feed(c, 101);
    }
    CHECK(sink.count == 1);
    for (char c : std::string_view("status\n"))
    {
        protocol.feed(c, 101);
    }
    CHECK(sink.count == 2 && sink.last.action == Action::Status);
    sink.busy = true;
    for (char c : std::string_view("arm\n"))
    {
        result = protocol.feed(c, 101);
    }
    CHECK(result.code == IngressCode::Rejected && !std::strcmp(result.error, "busy"));
    for (char c : std::string_view("emergency\n"))
    {
        result = protocol.feed(c, 102);
    }
    CHECK(result.code == IngressCode::Submitted && sink.last.action == Action::Emergency);
    for (unsigned i = 0; i < 130; ++i)
    {
        protocol.feed('x', 103);
    }
    for (char c : std::string_view("emergency\n"))
    {
        result = protocol.feed(c, 103);
    }
    CHECK(result.code == IngressCode::Rejected && !std::strcmp(result.error, "line_too_long"));
    CHECK(sink.count == 3);
    for (char c : std::string_view("bogus\n"))
    {
        result = protocol.feed(c, 104);
    }
    CHECK(result.code == IngressCode::Rejected && !std::strcmp(result.error, "invalid_command"));
}
