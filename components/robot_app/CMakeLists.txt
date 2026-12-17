idf_component_register(SRCS "app.cpp" "uart_console.cpp"
    INCLUDE_DIRS "include"
    REQUIRES robot_core robot_drivers esp_timer freertos log)
