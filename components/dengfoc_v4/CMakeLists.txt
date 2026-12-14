# SPDX-FileCopyrightText: 2026 yhzhu
# SPDX-License-Identifier: Apache-2.0

idf_component_register(
    SRCS "src/board_config.c" "src/dengfoc_v4.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_i2c
    PRIV_REQUIRES esp_driver_gpio freertos
)
target_compile_features(${COMPONENT_LIB} PUBLIC c_std_11)
