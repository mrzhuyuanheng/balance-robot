#pragma once
#include "robot/register_io.hpp"
#include "robot/v4_board.hpp"

namespace robot
{
class I2cRegisterIO final : public RegisterIO
{
public:
    bool initialize(V4Board &board, unsigned bus, unsigned address);
    bool read(std::uint8_t reg, std::uint8_t *data, std::size_t size) override;
    bool write(std::uint8_t reg, std::uint8_t value) override;
    void wait_ms(unsigned milliseconds) override;
    TimeUs now() override;

private:
    i2c_master_dev_handle_t device_ = nullptr; // Borrowed bus, boot lifetime.
};
} // namespace robot
