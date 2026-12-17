#include "robot/line_protocol.hpp"
#include <cstdint>

namespace robot
{
IngressResult LineProtocol::feed(char byte, TimeUs received_us)
{
    const auto event = lines_.feed(byte);
    if (event == LineEvent::None)
    {
        return {};
    }
    const bool exhausted = id_ == UINT32_MAX;
    if (!exhausted)
    {
        ++id_;
    }
    if (event == LineEvent::Overflow)
    {
        return {IngressCode::Rejected, id_, "line_too_long"};
    }
    const auto parsed = parse_request(lines_.line(), {source_, session_, id_, id_, received_us});
    // Revoke survives id exhaustion; a saturated normal sink must also bypass
    // ordinary capacity for Emergency. No partial/overflow line may execute it.
    if (parsed.ok && parsed.request.action == Action::Emergency)
    {
        return sink_.submit(parsed.request) ? IngressResult{IngressCode::Submitted, id_, ""}
                                            : IngressResult{IngressCode::Rejected, id_, "busy"};
    }
    if (exhausted)
    {
        return {IngressCode::Rejected, id_, "session_exhausted"};
    }
    if (!parsed.ok)
    {
        return {IngressCode::Rejected, id_, parsed.error};
    }
    if (!sink_.submit(parsed.request))
    {
        return {IngressCode::Rejected, id_, "busy"};
    }
    return {IngressCode::Submitted, id_, ""};
}
} // namespace robot
