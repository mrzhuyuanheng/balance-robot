/*
 * SPDX-FileCopyrightText: 2026 yhzhu
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once
#include <stdbool.h>

/* Hardware capabilities and wiring. MOTOR_AXES is a DengFOC-specific extension,
 * not an official ESP-BSP motor API. AS5600 and current modules are external. */
#define BSP_BOARD_DENGFOC_V4 1
#define BSP_MOTOR_AXIS_COUNT 2
#define BSP_MOTOR_ENABLE 12
#define BSP_M0_PWM_A 32
#define BSP_M0_PWM_B 33
#define BSP_M0_PWM_C 25
#define BSP_M1_PWM_A 26
#define BSP_M1_PWM_B 27
#define BSP_M1_PWM_C 14
#define BSP_M0_I2C_PORT 0
#define BSP_M0_I2C_SDA 19
#define BSP_M0_I2C_SCL 18
#define BSP_M1_I2C_PORT 1
#define BSP_M1_I2C_SDA 23
#define BSP_M1_I2C_SCL 5
#define BSP_M0_ENCODER_CS 22
#define BSP_M1_ENCODER_CS 21
#define BSP_M0_CURRENT_A 39
#define BSP_M0_CURRENT_B 36
#define BSP_M1_CURRENT_A 35
#define BSP_M1_CURRENT_B 34
#define BSP_BUS_VOLTAGE_ADC 13
#define BSP_RGB_LED 2
#define BSP_UART_TX 1
#define BSP_UART_RX 3
#define BSP_CURRENT_SHUNT_OHMS 0.010f
#define BSP_CURRENT_GAIN 50.0f
#define BSP_BUS_VOLTAGE_DIVIDER 8.5f

typedef struct {
    int pwm[3];
    int i2c_port, sda, scl, encoder_cs;
    int current_adc[2];
} bsp_axis_config_t;

typedef struct {
    const char *name, *target;
    int shared_enable;
    bool enable_active_high;
    bsp_axis_config_t axes[BSP_MOTOR_AXIS_COUNT];
    int bus_voltage_adc;
    float bus_voltage_divider, shunt_ohms, current_gain;
    int rgb, uart_tx, uart_rx;
} bsp_board_config_t;

#ifdef __cplusplus
extern "C" {
#endif
/* Immutable descriptor; no peripherals are initialized by this call. */
const bsp_board_config_t *bsp_board_get_config(void);
#ifdef __cplusplus
}
#endif
