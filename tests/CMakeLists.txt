add_executable(core_tests core_tests.cpp)
target_link_libraries(core_tests PRIVATE robot_core)
target_compile_options(core_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)

foreach(case ownership expiry invalid_input pid lqr allocation lifecycle fault timing
             balance_disconnect stop_and_arm invalid_control demo)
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
target_link_libraries(sensor_tests PRIVATE robot_core)
target_compile_options(sensor_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)
foreach(case imu encoder freshness polling initialization isolated_failures)
    add_test(NAME sensor.${case} COMMAND sensor_tests ${case})
endforeach()

add_executable(queue_safety_tests queue_safety_tests.cpp)
target_include_directories(queue_safety_tests BEFORE PRIVATE idf_stubs)
target_link_libraries(queue_safety_tests PRIVATE robot_core)
target_compile_options(queue_safety_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_test(NAME safety.queue_saturation COMMAND queue_safety_tests)

add_executable(board_tests board_tests.cpp
    ../components/board/readonly_board.cpp
    ../components/dengfoc_v4/src/board_config.c
    ../components/dengfoc_v4/src/dengfoc_v4.c)
target_include_directories(board_tests BEFORE PRIVATE board_stubs
    ../components/board/include ../components/dengfoc_v4/include)
target_compile_features(board_tests PRIVATE c_std_11)
target_compile_options(board_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)
foreach(case disabled shared_buses partial_failure initialization_failure)
    add_test(NAME board.${case} COMMAND board_tests ${case})
endforeach()
