idf_component_register(SRCS "runtime.cpp" "idf_runtime.cpp" INCLUDE_DIRS "include"
    REQUIRES robot_types robot_control robot_input robot_sensors robot_estimation
    robot_motors robot_comms esp_timer freertos)
