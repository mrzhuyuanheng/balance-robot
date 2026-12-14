#pragma once

#include "robot/readonly_board.hpp"
#include "robot/readonly_sensors.hpp"

namespace robot
{
class IdfSensorRegisters final : public SensorRegisters
{
public:
    bool initialize();
    bool read(unsigned device, std::uint8_t reg, std::uint8_t *data, std::size_t size) override;
    bool write(unsigned device, std::uint8_t reg, std::uint8_t value) override;
    void wait_ms(unsigned milliseconds) override;
    TimeUs now() override;

private:
    ReadonlyBoard board_;
    i2c_master_dev_handle_t devices_[3] = {};
};
} // namespace robot
