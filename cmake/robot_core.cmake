# Share exact portable implementation lists with firmware; no IDF headers here.
add_library(robot_core
    components/robot_core/command_arbiter.cpp
    components/robot_core/runtime.cpp
    components/robot_core/protocol.cpp
    components/robot_core/control_math.cpp
    components/robot_core/pid_controller.cpp
    components/robot_core/lqr_controller.cpp
    components/robot_core/complementary_filter.cpp
    components/robot_core/state_estimator.cpp
    components/robot_core/line_protocol.cpp
    components/robot_core/diagnostic_protocol.cpp
    components/robot_core/loop_cadence.cpp
    components/robot_core/wheel_tracker.cpp
    components/robot_core/imu_conditioner.cpp)
target_include_directories(robot_core PUBLIC components/robot_core/include)
target_compile_options(robot_core PRIVATE -Wall -Wextra -Wpedantic -Werror)

# Device register logic can be tested without an ESP-IDF toolchain.
add_library(robot_device_logic
    components/robot_drivers/bmi160.cpp
    components/robot_drivers/as5600.cpp
    components/robot_drivers/sensor_decode.cpp)
target_include_directories(robot_device_logic PUBLIC components/robot_drivers/include)
target_link_libraries(robot_device_logic PUBLIC robot_core)
target_compile_options(robot_device_logic PRIVATE -Wall -Wextra -Wpedantic -Werror)

add_executable(robot_demo tools/host_demo.cpp)
target_include_directories(robot_demo PRIVATE tools/support)
target_link_libraries(robot_demo PRIVATE robot_core)
target_compile_options(robot_demo PRIVATE -Wall -Wextra -Wpedantic -Werror)
