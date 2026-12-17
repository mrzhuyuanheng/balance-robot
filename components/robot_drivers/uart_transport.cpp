#include "robot/uart_transport.hpp"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace robot
{
namespace
{
constexpr uart_port_t port = UART_NUM_0;
}

bool UartTransport::initialize()
{
    uart_config_t config = {};
    config.baud_rate = 115200;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;
    return uart_param_config(port, &config) == ESP_OK &&
           uart_driver_install(port, 1024, 1024, 0, nullptr, 0) == ESP_OK;
}

int UartTransport::read(std::uint8_t *bytes, std::size_t capacity, unsigned timeout_ms)
{
    return uart_read_bytes(port, bytes, capacity, pdMS_TO_TICKS(timeout_ms));
}

bool UartTransport::write(std::string_view frame)
{
    while (!frame.empty())
    {
        const int count = uart_write_bytes(port, frame.data(), frame.size());
        if (count <= 0 || static_cast<std::size_t>(count) > frame.size())
        {
            return false;
        }
        frame.remove_prefix(count);
    }
    return true;
}
} // namespace robot
