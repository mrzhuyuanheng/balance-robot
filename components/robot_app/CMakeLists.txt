idf_component_register(SRCS "runtime.cpp" "idf_runtime.cpp" "idf_sensor_registers.cpp" INCLUDE_DIRS "include"
    REQUIRES robot_types robot_control robot_input robot_sensors robot_estimation
    robot_motors robot_comms board esp_timer freertos log)
