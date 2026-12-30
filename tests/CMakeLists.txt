add_executable(core_tests core_tests.cpp)
target_link_libraries(core_tests PRIVATE robot_core)
target_include_directories(core_tests PRIVATE ../tools/support)
target_compile_options(core_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)

foreach(case ownership expiry invalid_input pid lqr allocation lifecycle fault timing
             balance_disconnect stop_and_arm invalid_control demo cadence tilt_safety
             calibration_lifecycle calibration_abort online_tuning_pid online_tuning_lqr_and_guards
             telemetry_mode_switching calibration_fault_reset_retry)
    add_test(NAME core.${case} COMMAND core_tests ${case})
endforeach()

add_executable(protocol_tests protocol_tests.cpp)
target_link_libraries(protocol_tests PRIVATE robot_core)
target_compile_options(protocol_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)
foreach(case parsing malformed framing overflow result)
    add_test(NAME protocol.${case} COMMAND protocol_tests ${case})
endforeach()

add_executable(safety_tests safety_tests.cpp)
target_link_libraries(safety_tests PRIVATE robot_core)
target_compile_options(safety_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)
foreach(case latch dispatch)
    add_test(NAME safety.${case} COMMAND safety_tests ${case})
endforeach()
add_executable(sensor_tests sensor_tests.cpp)
target_link_libraries(sensor_tests PRIVATE robot_device_logic)
target_compile_options(sensor_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)
foreach(case imu encoder freshness polling initialization isolated_failures decimated_status)
    add_test(NAME sensor.${case} COMMAND sensor_tests ${case})
endforeach()

add_executable(queue_safety_tests queue_safety_tests.cpp)
target_include_directories(queue_safety_tests BEFORE PRIVATE idf_stubs ../components/robot_app/include)
target_link_libraries(queue_safety_tests PRIVATE robot_core)
target_compile_options(queue_safety_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_test(NAME safety.queue_saturation COMMAND queue_safety_tests)

add_executable(board_tests board_tests.cpp
    ../components/robot_drivers/v4_board.cpp
    ../components/robot_drivers/v4_output_permit.cpp
    ../components/dengfoc_v4/src/board_config.c
    ../components/dengfoc_v4/src/dengfoc_v4.c)
target_include_directories(board_tests BEFORE PRIVATE board_stubs
    ../components/robot_core/include ../components/robot_drivers/include
    ../components/dengfoc_v4/include)
target_compile_features(board_tests PRIVATE c_std_11)
target_compile_options(board_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)
foreach(case disabled shared_buses partial_failure initialization_failure
             permit_atomic_gate permit_permanent_latch)
    add_test(NAME board.${case} COMMAND board_tests ${case})
endforeach()

add_executable(filter_tests filter_tests.cpp)
target_link_libraries(filter_tests PRIVATE robot_core)
target_compile_options(filter_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)
foreach(case startup variable_dt invalid estimator wheel_unwrap wheel_zero_speed wheel_gaps
             wheel_skew_and_signs imu_frame_and_bias imu_motion_rejection pitch_trim)
    add_test(NAME filter.${case} COMMAND filter_tests ${case})
endforeach()
add_executable(line_protocol_tests line_protocol_tests.cpp)
target_link_libraries(line_protocol_tests PRIVATE robot_core)
target_compile_options(line_protocol_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_test(NAME protocol.transport_ingress COMMAND line_protocol_tests)
add_executable(diagnostic_tests diagnostic_tests.cpp)
target_link_libraries(diagnostic_tests PRIVATE robot_core)
target_compile_options(diagnostic_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_test(NAME protocol.diagnostics COMMAND diagnostic_tests)
add_executable(transport_tests transport_tests.cpp)
target_link_libraries(transport_tests PRIVATE robot_core)
target_compile_options(transport_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_test(NAME protocol.byte_transport COMMAND transport_tests)

add_executable(telemetry_tests telemetry_tests.cpp)
target_link_libraries(telemetry_tests PRIVATE robot_sim)
target_compile_options(telemetry_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)
foreach(case wire_budget_and_roundtrip fragmentation_and_coalescing corruption_and_resync
             link_drop_reorder_reboot sitl_binary_stream)
    add_test(NAME telemetry.${case} COMMAND telemetry_tests ${case})
endforeach()

add_executable(foc_adapter_tests foc_adapter_tests.cpp)
target_link_libraries(foc_adapter_tests PRIVATE robot_core)
target_compile_options(foc_adapter_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)
foreach(case unconfigured_and_bad_stage nonblocking_dual_axis_calibration
             instant_abort_disarm_and_emergency calibration_faults_rotor_stall_and_encoder_drop
             torque_to_iq_and_stale_encoder_cutoff
             blocking_stage_complete_fresh_axis1_timing_and_emergency
             bus_undervoltage_guard)
    add_test(NAME foc.${case} COMMAND foc_adapter_tests ${case})
endforeach()

add_executable(sitl_tests sitl_tests.cpp)
target_link_libraries(sitl_tests PRIVATE robot_sim)
target_compile_options(sitl_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)
foreach(case uncontrolled_fall pid_recovery_and_disturbance lqr_return_to_origin drive_and_yaw
             tilt_cutoff floor_robustness_envelope)
    add_test(NAME sitl.${case} COMMAND sitl_tests ${case})
endforeach()

find_package(Python3 COMPONENTS Interpreter REQUIRED)
add_test(NAME pc.telemetry_workbench
         COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/pc_telemetry_tests.py
                 $<TARGET_FILE:robot_sitl>)
