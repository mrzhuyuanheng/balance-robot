#include "robot/i2c_register_io.hpp"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace robot
{
namespace
{
constexpr int timeout_ms = 5;
} // namespace

bool I2cRegisterIO::initialize(V4Board &board, unsigned bus, unsigned address)
{
    return board.add_device(bus, address, device_) == ESP_OK;
}

bool I2cRegisterIO::read(std::uint8_t reg, std::uint8_t *data, std::size_t size)
{
    return device_ &&
           i2c_master_transmit_receive(device_, &reg, 1, data, size, timeout_ms) == ESP_OK;
}

bool I2cRegisterIO::write(std::uint8_t reg, std::uint8_t value)
{
    const std::uint8_t bytes[] = {reg, value};
    return device_ && i2c_master_transmit(device_, bytes, sizeof(bytes), timeout_ms) == ESP_OK;
}

void I2cRegisterIO::wait_ms(unsigned milliseconds)
{
    vTaskDelay(pdMS_TO_TICKS(milliseconds));
}

TimeUs I2cRegisterIO::now()
{
    return static_cast<TimeUs>(esp_timer_get_time());
}
} // namespace robot
