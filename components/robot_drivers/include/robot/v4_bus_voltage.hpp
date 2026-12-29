#pragma once

#include <cstdint>
#include <memory>

namespace robot
{

// Read-only DengFOC V4 bus voltage ADC wrapper (GPIO13 / ADC2_CH4, divider 8.5).
// Strictly isolated from ADC_UNIT_1 used by esp_simplefoc InlineCurrentSense.
class V4BusVoltage
{
public:
    V4BusVoltage();
    ~V4BusVoltage();

    V4BusVoltage(const V4BusVoltage &) = delete;
    V4BusVoltage &operator=(const V4BusVoltage &) = delete;

    bool initialize();
    bool initialized() const;
    bool read_mv(std::uint16_t &bus_mv);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace robot
