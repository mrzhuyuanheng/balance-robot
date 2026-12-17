#pragma once
#include "robot/types.hpp"
#include <cstddef>
#include <cstdint>

namespace robot
{
// One device, one borrowed bus endpoint. No global device numbers or registry.
// Driver initialization owns any startup waits; runtime reads have no retries.
class RegisterIO
{
public:
    virtual ~RegisterIO() = default;
    virtual bool read(std::uint8_t reg, std::uint8_t *data, std::size_t size) = 0;
    virtual bool write(std::uint8_t reg, std::uint8_t value) = 0;
    virtual void wait_ms(unsigned milliseconds) = 0;
    virtual TimeUs now() = 0;
};
} // namespace robot
