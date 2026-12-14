#pragma once
#include "esp_err.h"
#include <stdint.h>
#include <stddef.h>
typedef struct Bus *i2c_master_bus_handle_t;
typedef struct Device *i2c_master_dev_handle_t;
#define I2C_CLK_SRC_DEFAULT 0
#define I2C_ADDR_BIT_LEN_7 0

typedef struct
{
    int i2c_port, sda_io_num, scl_io_num, clk_source;
    unsigned glitch_ignore_cnt;

    struct
    {
        unsigned enable_internal_pullup;
    } flags;
} i2c_master_bus_config_t;

typedef struct
{
    int dev_addr_length;
    unsigned device_address, scl_speed_hz;
} i2c_device_config_t;
#ifdef __cplusplus
extern "C"
{
#endif
    esp_err_t i2c_new_master_bus(const i2c_master_bus_config_t *, i2c_master_bus_handle_t *);
    esp_err_t i2c_del_master_bus(i2c_master_bus_handle_t);
    esp_err_t i2c_master_bus_add_device(i2c_master_bus_handle_t, const i2c_device_config_t *,
                                        i2c_master_dev_handle_t *);
#ifdef __cplusplus
}
#endif
