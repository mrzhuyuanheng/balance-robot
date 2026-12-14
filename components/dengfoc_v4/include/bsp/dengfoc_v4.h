/*
 * SPDX-FileCopyrightText: 2026 yhzhu
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once
#include "bsp/config.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Call initialization from one task before starting other users. First init
 * leaves the common power enable and all six PWM GPIOs LOW. Subsequent calls
 * are no-ops, so they cannot disturb an active PWM driver. No motor is started.
 * Do not initialize another GPIO/PWM owner before this first call. */
esp_err_t bsp_motor_gate_init(void);

/* Task-context operations only (NOT ISR-safe). GPIO12 controls the common
 * driver supply; it is not a hardware emergency brake. Both axes are affected.
 * Capture a generation with a start request, then compare+enable atomically.
 * Emergency stop advances it so older queued requests cannot re-enable power. */
uint32_t bsp_motor_gate_generation(void);
esp_err_t bsp_motor_gate_enable(uint32_t expected_generation);
void bsp_motor_gate_disable(void);
bool bsp_motor_gate_is_enabled(void);
void bsp_motor_gate_emergency_stop(void);

/* Axis 0/1 select separate buses. Init/deinit are idempotent, but callers must
 * serialize lifecycle operations and stop transactions before deinit.
 * Remove all client devices first; a failed deinit preserves the bus handle.
 * get_handle returns a borrowed handle (or NULL); do not delete it yourself.
 * These calls do not initialize AS5600 devices, PWM or ADC. */
esp_err_t bsp_i2c_init(unsigned axis);
esp_err_t bsp_i2c_deinit(unsigned axis);
i2c_master_bus_handle_t bsp_i2c_get_handle(unsigned axis);

#ifdef __cplusplus
}
#endif
