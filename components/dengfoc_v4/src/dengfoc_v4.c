/*
 * SPDX-FileCopyrightText: 2026 yhzhu
 * SPDX-License-Identifier: Apache-2.0
 */

#include "bsp/dengfoc_v4.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"

static portMUX_TYPE gate_lock = portMUX_INITIALIZER_UNLOCKED;
static bool gate_ready, gate_enabled;
static uint32_t generation;
static i2c_master_bus_handle_t buses[BSP_MOTOR_AXIS_COUNT];

esp_err_t bsp_motor_gate_init(void) {
    // Lifecycle is serialized by the caller. Runtime gate changes use the lock.
    if (gate_ready) return ESP_OK;
    const bsp_board_config_t *b = bsp_board_get_config();
    esp_err_t err = gpio_set_level(b->shared_enable, !b->enable_active_high);
    if (err != ESP_OK) return err;
    gpio_config_t config = { .pin_bit_mask = 1ULL << b->shared_enable, .mode = GPIO_MODE_OUTPUT };
    if ((err = gpio_config(&config)) != ESP_OK) return err;
    for (unsigned axis = 0; axis < BSP_MOTOR_AXIS_COUNT; ++axis) {
        for (unsigned phase = 0; phase < 3; ++phase) {
            const int pin = b->axes[axis].pwm[phase];
            if ((err = gpio_set_level(pin, 0)) != ESP_OK) return err;
            config.pin_bit_mask = 1ULL << pin;
            if ((err = gpio_config(&config)) != ESP_OK) return err;
        }
    }
    portENTER_CRITICAL(&gate_lock);
    gate_enabled = false;
    gate_ready = true;
    portEXIT_CRITICAL(&gate_lock);
    return ESP_OK;
}

uint32_t bsp_motor_gate_generation(void) {
    portENTER_CRITICAL(&gate_lock);
    uint32_t value = generation;
    portEXIT_CRITICAL(&gate_lock);
    return value;
}

esp_err_t bsp_motor_gate_enable(uint32_t expected_generation) {
    const bsp_board_config_t *b = bsp_board_get_config();
    portENTER_CRITICAL(&gate_lock);
    esp_err_t err = ESP_ERR_INVALID_STATE;
    if (gate_ready && expected_generation == generation) {
        err = gpio_set_level(b->shared_enable, b->enable_active_high);
        if (err == ESP_OK) gate_enabled = true;
    }
    portEXIT_CRITICAL(&gate_lock);
    return err;
}

void bsp_motor_gate_disable(void) {
    const bsp_board_config_t *b = bsp_board_get_config();
    portENTER_CRITICAL(&gate_lock);
    if (gate_ready) gpio_set_level(b->shared_enable, !b->enable_active_high);
    gate_enabled = false;
    portEXIT_CRITICAL(&gate_lock);
}

bool bsp_motor_gate_is_enabled(void) {
    portENTER_CRITICAL(&gate_lock);
    bool value = gate_enabled;
    portEXIT_CRITICAL(&gate_lock);
    return value;
}

void bsp_motor_gate_emergency_stop(void) {
    const bsp_board_config_t *b = bsp_board_get_config();
    portENTER_CRITICAL(&gate_lock);
    ++generation;
    if (gate_ready) gpio_set_level(b->shared_enable, !b->enable_active_high);
    gate_enabled = false;
    portEXIT_CRITICAL(&gate_lock);
}

esp_err_t bsp_i2c_init(unsigned axis) {
    if (axis >= BSP_MOTOR_AXIS_COUNT) return ESP_ERR_INVALID_ARG;
    if (buses[axis]) return ESP_OK;
    const bsp_axis_config_t *pins = &bsp_board_get_config()->axes[axis];
    i2c_master_bus_config_t config = {
        .i2c_port = pins->i2c_port,
        .sda_io_num = pins->sda, .scl_io_num = pins->scl,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true
    };
    i2c_master_bus_handle_t bus = NULL;
    esp_err_t err = i2c_new_master_bus(&config, &bus);
    if (err == ESP_OK) buses[axis] = bus;
    return err;
}

esp_err_t bsp_i2c_deinit(unsigned axis) {
    if (axis >= BSP_MOTOR_AXIS_COUNT) return ESP_ERR_INVALID_ARG;
    if (!buses[axis]) return ESP_OK;
    esp_err_t err = i2c_del_master_bus(buses[axis]);
    if (err == ESP_OK) buses[axis] = NULL;
    return err;
}

i2c_master_bus_handle_t bsp_i2c_get_handle(unsigned axis) {
    return axis < BSP_MOTOR_AXIS_COUNT ? buses[axis] : NULL;
}
