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
