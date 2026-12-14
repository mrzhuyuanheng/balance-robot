#include "idf_sensor_registers.hpp"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace robot
{
namespace
{
// Diagnostic transaction timeout in milliseconds, not a balance-loop promise.
// No retry loops. Actual fault latency includes driver/scheduler overhead.
constexpr int transaction_timeout_ms = 5;
} // namespace

bool IdfSensorRegisters::initialize()
{
    bool initialized = board_.initialize_buses() == ESP_OK;
    const unsigned buses[] = {0, 0, 1};
    const unsigned addresses[] = {0x69, 0x36, 0x36};
    for (unsigned i = 0; i < 3; ++i)
    {
        if (board_.add_device(buses[i], addresses[i], devices_[i]) != ESP_OK)
        {
            initialized = false;
        }
    }
    return initialized;
}

bool IdfSensorRegisters::read(unsigned device, std::uint8_t reg, std::uint8_t *data,
                              std::size_t size)
{
    return device < 3 && devices_[device] &&
           i2c_master_transmit_receive(devices_[device], &reg, 1, data, size,
                                       transaction_timeout_ms) == ESP_OK;
}

bool IdfSensorRegisters::write(unsigned device, std::uint8_t reg, std::uint8_t value)
{
    const std::uint8_t bytes[] = {reg, value};
    return device < 3 && devices_[device] &&
           i2c_master_transmit(devices_[device], bytes, sizeof(bytes), transaction_timeout_ms) ==
               ESP_OK;
}

void IdfSensorRegisters::wait_ms(unsigned milliseconds)
{
    vTaskDelay(pdMS_TO_TICKS(milliseconds));
}

TimeUs IdfSensorRegisters::now()
{
    return static_cast<TimeUs>(esp_timer_get_time());
}
} // namespace robot
