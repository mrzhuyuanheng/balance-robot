#include "robot/idf_app.hpp"

extern "C" void app_main()
{
    // main 只负责装配和启动，实际状态与调度由 robot_app 管理。
    robot::start_demo_app();
}
