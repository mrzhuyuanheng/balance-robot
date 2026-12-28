#pragma once
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace robot
{
// Byte I/O only. No command parsing, controller or hardware-state knowledge.
// RX/TX may run on separate tasks; one writer owns complete protocol frames.
class ByteTransport
{
public:
    virtual ~ByteTransport() = default;
    // Positive count, zero for timeout, negative for stream discontinuity/error.
    // Caller must reset its framing parser after a negative result.
    virtual int read(std::uint8_t *bytes, std::size_t capacity, unsigned timeout_ms) = 0;
    // TX context only; may wait. True means all bytes accepted by transport,
    // not acknowledged by a remote application. No unbounded zero-progress retries.
    virtual bool write(std::string_view frame) = 0;

    bool write_bytes(const std::uint8_t *bytes, std::size_t size)
    {
        return bytes != nullptr &&
               write(std::string_view(reinterpret_cast<const char *>(bytes), size));
    }
};
} // namespace robot
