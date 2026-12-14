idf_component_register(SRCS "uart_console.cpp" INCLUDE_DIRS "include"
    REQUIRES robot_types robot_sensors robot_debug esp_driver_uart esp_timer freertos)
