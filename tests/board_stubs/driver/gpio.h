#pragma once
#include "esp_err.h"
#include <stdint.h>
typedef int gpio_num_t;
#define GPIO_MODE_OUTPUT 1

typedef struct
{
    uint64_t pin_bit_mask;
    int mode;
} gpio_config_t;
#ifdef __cplusplus
extern "C"
{
#endif
    esp_err_t gpio_config(const gpio_config_t *config);
    esp_err_t gpio_set_level(gpio_num_t pin, uint32_t level);
#ifdef __cplusplus
}
#endif
