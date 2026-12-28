idf_component_register(SRCS "command_arbiter.cpp" "runtime.cpp" "protocol.cpp"
    "control_math.cpp" "pid_controller.cpp" "lqr_controller.cpp"
    "complementary_filter.cpp" "state_estimator.cpp" "line_protocol.cpp" "diagnostic_protocol.cpp"
    "loop_cadence.cpp" "wheel_tracker.cpp" "imu_conditioner.cpp" "telemetry_protocol.cpp"
    "foc_motor_adapter.cpp"
    INCLUDE_DIRS "include")
