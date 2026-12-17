#include "robot/transport.hpp"
#include "robot/line_protocol.hpp"
#include "robot/protocol.hpp"
#include "test_support.hpp"
#include <string>
#include <algorithm>
using namespace robot;

// Example of a second transport without any UART/RTOS header. Reads split
// commands arbitrarily, including CRLF, while the same core parser is reused.
class MemoryTransport final : public ByteTransport
{
public:
    std::string incoming = "status\r\narm\n";
    std::string outgoing;

    int read(std::uint8_t *bytes, std::size_t capacity, unsigned) override
    {
        const auto count = std::min({capacity, incoming.size(), std::size_t{3}});
        std::copy_n(incoming.begin(), count, bytes);
        incoming.erase(0, count);
        return static_cast<int>(count);
    }

    bool write(std::string_view frame) override
    {
        outgoing.append(frame);
        return true;
    }
};

class Sink final : public RequestSink
{
public:
    Request requests[2];
    unsigned count = 0;

    bool submit(const Request &r) override
    {
        CHECK(count < 2);
        requests[count++] = r;
        return true;
    }
};

int main()
{
    MemoryTransport transport;
    Sink sink;
    LineProtocol parser(sink, Source::Wifi, 8);
    std::uint8_t bytes[16];
    int count;
    while ((count = transport.read(bytes, sizeof(bytes), 1)) > 0)
    {
        for (int i = 0; i < count; ++i)
        {
            parser.feed(static_cast<char>(bytes[i]), 100);
        }
    }
    CHECK(sink.count == 2);
    CHECK(sink.requests[0].action == Action::Status && sink.requests[1].action == Action::Arm);
    CHECK(sink.requests[1].context.source == Source::Wifi && sink.requests[1].context.session == 8);
    char frame[768];
    Result result;
    result.request_id = sink.requests[1].context.request_id;
    result.reason = Reason::NotReady;
    CHECK(format_result(result, frame, sizeof(frame)));
    CHECK(transport.write(frame));
    CHECK(transport.outgoing.find("id=2") != std::string::npos);
    CHECK(transport.outgoing.find("reason=not_ready") != std::string::npos);
}
