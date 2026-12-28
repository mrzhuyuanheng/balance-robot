#pragma once

#include "robot/output_permit.hpp"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"

namespace robot
{

// Wraps DengFOC V4 shared GPIO12 power gate and 6 PWM GPIOs under one atomic
// critical-section permit. Emergency revocation is permanently latched until reboot.
class V4OutputPermit final : public OutputPermit
{
public:
    esp_err_t initialize();

    std::uint32_t generation() const override;
    bool latched() const override;
    bool enabled() const override;
    bool acquire_enable(std::uint32_t expected_generation) override;
    void disable() override;
    void revoke_emergency() override;

    static void revoke_callback(void *context);

private:
    mutable portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    std::uint32_t base_generation_ = 0;
    bool initialized_ = false;
    bool latched_ = false;
};

} // namespace robot
