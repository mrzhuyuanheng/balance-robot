#include "robot/v4_output_permit.hpp"
#include "bsp/esp-bsp.h"

namespace robot
{

esp_err_t V4OutputPermit::initialize()
{
    const esp_err_t err = bsp_motor_gate_init();
    if (err != ESP_OK)
    {
        return err;
    }
    portENTER_CRITICAL(&lock_);
    bsp_motor_gate_disable();
    base_generation_ = bsp_motor_gate_generation();
    initialized_ = true;
    latched_ = false;
    portEXIT_CRITICAL(&lock_);
    return ESP_OK;
}

std::uint32_t V4OutputPermit::generation() const
{
    portENTER_CRITICAL(&lock_);
    const std::uint32_t gen = initialized_ ? (bsp_motor_gate_generation() - base_generation_) : 0u;
    portEXIT_CRITICAL(&lock_);
    return gen;
}

bool V4OutputPermit::latched() const
{
    portENTER_CRITICAL(&lock_);
    const bool value = latched_;
    portEXIT_CRITICAL(&lock_);
    return value;
}

bool V4OutputPermit::enabled() const
{
    portENTER_CRITICAL(&lock_);
    const bool value = initialized_ && !latched_ && bsp_motor_gate_is_enabled();
    portEXIT_CRITICAL(&lock_);
    return value;
}

bool V4OutputPermit::acquire_enable(std::uint32_t expected_generation)
{
    portENTER_CRITICAL(&lock_);
    if (!initialized_ || latched_)
    {
        if (initialized_)
        {
            bsp_motor_gate_disable();
        }
        portEXIT_CRITICAL(&lock_);
        return false;
    }
    const std::uint32_t current = bsp_motor_gate_generation() - base_generation_;
    if (expected_generation != current)
    {
        portEXIT_CRITICAL(&lock_);
        return false;
    }
    const bool ok = bsp_motor_gate_enable(base_generation_ + expected_generation) == ESP_OK;
    portEXIT_CRITICAL(&lock_);
    return ok;
}

void V4OutputPermit::disable()
{
    portENTER_CRITICAL(&lock_);
    if (initialized_)
    {
        bsp_motor_gate_disable();
    }
    portEXIT_CRITICAL(&lock_);
}

void V4OutputPermit::revoke_emergency()
{
    portENTER_CRITICAL(&lock_);
    latched_ = true;
    bsp_motor_gate_emergency_stop();
    portEXIT_CRITICAL(&lock_);
}

void V4OutputPermit::revoke_callback(void *context)
{
    if (context != nullptr)
    {
        static_cast<V4OutputPermit *>(context)->revoke_emergency();
    }
    else
    {
        bsp_motor_gate_emergency_stop();
    }
}

} // namespace robot
