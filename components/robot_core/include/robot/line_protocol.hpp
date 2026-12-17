#pragma once
#include "robot/line_buffer.hpp"
#include "robot/protocol.hpp"
#include "robot/request_sink.hpp"

namespace robot
{
enum class IngressCode
{
    Pending,
    Submitted,
    Rejected
};

struct IngressResult
{
    IngressCode code = IngressCode::Pending;
    std::uint32_t request_id = 0;
    const char *error = "";
};

// One instance per source/session. Feed bytes from any ByteTransport; only the
// RequestSink knows queue/priority/reply admission. No UART or RTOS dependency.
class LineProtocol
{
public:
    LineProtocol(RequestSink &sink, Source source, std::uint32_t session)
        : sink_(sink), source_(source), session_(session)
    {
    }

    IngressResult feed(char byte, TimeUs received_us);

    // Call whenever ByteTransport reports a discontinuity/read error.
    void reset_input()
    {
        lines_.reset();
    }

private:
    RequestSink &sink_;
    Source source_;
    std::uint32_t session_;
    std::uint32_t id_ = 0;
    LineBuffer<> lines_;
};
} // namespace robot
