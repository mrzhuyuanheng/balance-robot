#include "robot/readonly_board.hpp"
#include "bsp/esp-bsp.h"

namespace robot
{
esp_err_t initialize_disabled_board()
{
    const auto result = bsp_motor_gate_init();
    if (result == ESP_OK)
    {
        bsp_motor_gate_emergency_stop();
    }
    return result;
}

void revoke_board_outputs(void *)
{
    bsp_motor_gate_emergency_stop();
}

esp_err_t ReadonlyBoard::initialize_buses()
{
    esp_err_t first_error = ESP_OK;
    for (unsigned axis = 0; axis < 2; ++axis)
    {
        const auto result = bsp_i2c_init(axis);
        if (first_error == ESP_OK && result != ESP_OK)
        {
            first_error = result;
        }
    }
    return first_error;
}

esp_err_t ReadonlyBoard::add_device(unsigned bus, unsigned address, i2c_master_dev_handle_t &device)
{
    if (bus >= 2 || device != nullptr)
    {
        return ESP_ERR_INVALID_ARG;
    }
    const auto handle = bsp_i2c_get_handle(bus);
    if (!handle)
    {
        return ESP_ERR_INVALID_STATE;
    }
    i2c_device_config_t config = {};
    config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    config.device_address = address;
    config.scl_speed_hz = 400000;
    return i2c_master_bus_add_device(handle, &config, &device);
}
} // namespace robot
