set(ROBOT_MODULES robot_types robot_input robot_control robot_app robot_debug
    robot_comms robot_sensors robot_estimation robot_motors board)

add_library(robot_core
    components/robot_input/command_arbiter.cpp
    components/robot_control/controllers.cpp
    components/robot_app/runtime.cpp
    components/robot_sensors/sensor_decode.cpp
    components/robot_sensors/readonly_sensors.cpp
    components/robot_debug/protocol.cpp
)
foreach(module IN LISTS ROBOT_MODULES)
    target_include_directories(robot_core PUBLIC components/${module}/include)
endforeach()
target_compile_options(robot_core PRIVATE -Wall -Wextra -Wpedantic -Werror)

add_executable(robot_demo tools/host_demo.cpp)
target_link_libraries(robot_demo PRIVATE robot_core)
target_compile_options(robot_demo PRIVATE -Wall -Wextra -Wpedantic -Werror)
