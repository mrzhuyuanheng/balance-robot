/*
 * SPDX-FileCopyrightText: 2026 yhzhu
 * SPDX-License-Identifier: Apache-2.0
 */

#include "bsp/config.h"

/* Wiring: DengFOC V4 schematic. Verify the fitted current-module INA240 suffix;
 * gain 50 is the course/module default, not automatic hardware detection. */
const bsp_board_config_t *bsp_board_get_config(void) {
    static const bsp_board_config_t board = {
        .name = "DengFOC V4", .target = "esp32",
        .shared_enable = BSP_MOTOR_ENABLE, .enable_active_high = true,
        .axes = {
            {{BSP_M0_PWM_A, BSP_M0_PWM_B, BSP_M0_PWM_C},
             BSP_M0_I2C_PORT, BSP_M0_I2C_SDA, BSP_M0_I2C_SCL, BSP_M0_ENCODER_CS,
             {BSP_M0_CURRENT_A, BSP_M0_CURRENT_B}},
            {{BSP_M1_PWM_A, BSP_M1_PWM_B, BSP_M1_PWM_C},
             BSP_M1_I2C_PORT, BSP_M1_I2C_SDA, BSP_M1_I2C_SCL, BSP_M1_ENCODER_CS,
             {BSP_M1_CURRENT_A, BSP_M1_CURRENT_B}}
        },
        .bus_voltage_adc = BSP_BUS_VOLTAGE_ADC,
        .bus_voltage_divider = BSP_BUS_VOLTAGE_DIVIDER,
        .shunt_ohms = BSP_CURRENT_SHUNT_OHMS, .current_gain = BSP_CURRENT_GAIN,
        .rgb = BSP_RGB_LED, .uart_tx = BSP_UART_TX, .uart_rx = BSP_UART_RX
    };
    return &board;
}
