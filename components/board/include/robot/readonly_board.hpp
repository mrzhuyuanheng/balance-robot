#pragma once

#include "driver/i2c_master.h"
#include "esp_err.h"

namespace robot
{
// Sole owner of both buses for this boot. Devices borrow handles; no runtime
// bus destruction/recreation. No PWM object, ADC, enable or calibration API.
class ReadonlyBoard
{
public:
    esp_err_t initialize_buses();
    esp_err_t add_device(unsigned bus, unsigned address, i2c_master_dev_handle_t &device);
};

// Task context only. Initialize before UART/application tasks. First batch is
// revoke-only: no wrapper exposing the BSP enable operation is provided.
esp_err_t initialize_disabled_board();
void revoke_board_outputs(void *);
} // namespace robot
