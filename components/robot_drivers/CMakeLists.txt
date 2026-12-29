idf_component_register(SRCS "bmi160.cpp" "as5600.cpp" "sensor_decode.cpp"
    "v4_board.cpp" "v4_bus_voltage.cpp" "v4_output_permit.cpp" "v4_foc_stage.cpp"
    "i2c_register_io.cpp" "uart_transport.cpp"
    INCLUDE_DIRS "include"
    REQUIRES robot_core dengfoc_v4 esp_driver_i2c esp_driver_uart esp_timer freertos
    PRIV_REQUIRES espressif__esp_simplefoc esp_adc)
