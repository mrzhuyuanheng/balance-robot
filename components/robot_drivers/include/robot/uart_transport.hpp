#pragma once
#include "robot/transport.hpp"

namespace robot
{
// One UART0 owner. initialize before starting RX/TX tasks; write only from TX.
class UartTransport final : public ByteTransport
{
public:
    bool initialize();
    int read(std::uint8_t *bytes, std::size_t capacity, unsigned timeout_ms) override;
    bool write(std::string_view frame) override;
};
} // namespace robot
