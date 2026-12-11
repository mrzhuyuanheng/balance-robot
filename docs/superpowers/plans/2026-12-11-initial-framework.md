# 初始软件框架 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 创建可主机验证、可ESP32编译的独立工程，跑通模拟状态、控制权和串口业务。

**Architecture:** 纯 C++ 核心与 ESP-IDF 接入分离。应用单任务拥有运行状态；通信提交有界请求并获得最终结果。传感器与电机默认模拟，禁止物理输出。

**Tech Stack:** C++17、CMake/CTest、ESP-IDF 5.5.x、UART/FreeRTOS。

## Global Constraints

- 硬件参数后定；不猜测控制增益或电机常数。
- 设计在本仓库 `docs/plans/2026-12-11-software-framework-design.md` 维护。
- 原 FOC 和 Bluepad32 仓库不修改。
- 一个UART接收所有者、一个应用状态所有者；非有限输入拒绝。
- 初版只模拟，不声称实现实物平衡、IMU、FOC或无线接入。
- 在独立的新仓库目录实现，不需要修改原仓库工作树。

## Task 1: 设计与构建边界

**Files:** 本设计、`CMakeLists.txt`、`cmake/robot_core.cmake`、`tests/CMakeLists.txt`。

**Interfaces:** `cmake -S . -B build-host -DROBOT_HOST_BUILD=ON` 构建同一份纯 C++ 核心；默认入口构建ESP-IDF。

- [ ] 保存正式设计与历史讨论稿；设计形成首个提交。
- [ ] 建立CMake主机/固件双入口，C++17和有用的编译告警。

```cmake
option(ROBOT_HOST_BUILD "Build the portable core and tests" OFF)
if(ROBOT_HOST_BUILD)
    project(balance_robot LANGUAGES CXX)
    enable_testing()
    add_subdirectory(tests)
endif()
```

## Task 2: 控制权、策略与状态机

**Files:** `components/robot_types/include/robot/types.hpp`、`components/robot_input/`、`components/robot_control/`、`components/robot_app/`、`tests/core_tests.cpp`。

**Interfaces:** `CommandArbiter::acquire/update/release/reference`；`Controller::step/reset`；`Runtime::handle/tick/snapshot`。

- [ ] 先写行为测试：所有者冲突、过期/乱序拒绝、失联归零、未就绪arm拒绝、故障锁存。
- [ ] 运行CTest，观察缺少实现导致的失败；补齐接口后观察行为失败。
- [ ] 实现有限状态/时间检查、有界转矩分配、PID与LQR纯计算边界。
- [ ] 运行测试验证正确输出、限幅、无效数据停机和复位不自动arm。

```cpp
// 使用手算目标检查，禁止从实现计算期望值。
// common=2, differential=2, limit=3 → left=1, right=3。
// 未提供电机就绪状态 → arm 返回 rejected 且输出 disabled。
```

## Task 3: 调试协议、模拟适配与主机演示

**Files:** `components/robot_debug/`、`components/robot_comms/include/robot/line_buffer.hpp`、`components/robot_sensors/`、`components/robot_estimation/`、`components/robot_motors/`、`tools/host_demo.cpp`、`tests/protocol_tests.cpp`。

**Interfaces:** `parse_request(line, context)` 返回明确的解析结果；`LineBuffer::feed` 处理CRLF、退格和整行溢出丢弃；`format_result` 输出带编号的最终状态。

- [ ] 先写拒绝NaN、额外参数、超长行及错误会话的行为测试。
- [ ] 运行测试确认失败，再实现解析与行缓冲。
- [ ] 用同一Runtime装配模拟传感器、估计器和无输出电机。
- [ ] 运行 `printf 'status\narm\nacquire\ndrive 0.2 0\nstop\n' | build-host/robot_demo`。
- [ ] 检查arm明确拒绝、驾驶目标有应答、stop清零；形成核心提交。

## Task 4: ESP-IDF装配与文档

**Files:** `main/app_main.cpp`、`components/robot_app/idf_runtime.cpp`、`components/robot_comms/uart_console.cpp`、组件CMake、`sdkconfig.defaults`、`README.md`、协议与状态文档。

**Interfaces:** main只调用 `start_demo_app()`；通信任务发布请求，应用任务调用纯C++核心，最终结果回送UART任务。

- [ ] 建立有界队列和结果额度，通信发送不阻塞应用任务。
- [ ] 默认模拟传感器和无输出电机；主机与固件共享业务核心。
- [ ] 运行主机CTest、端到端命令演示和格式检查。
- [ ] 使用本机ESP-IDF执行ESP32编译；将实际结果记入验证文档。
- [ ] 完成README、协议、实现清单和后续接入说明；形成固件骨架提交。
- [ ] 将验证后的独立仓库放到 `/home/yhzhu/esp/balance-robot`，确认原仓库干净。

## 验证记录

执行时填写 `docs/validation.md`。行为测试使用独立字面量预期；固件编译成功不等于实机验证。

## 本轮执行进度

- [x] Task 1：正式设计、历史讨论归档与主机/ESP-IDF构建边界。
- [x] Task 2：控制权、PID/LQR计算、限幅和状态机。
- [x] Task 3：串口协议、模拟适配、主机演示及行为测试。
- [x] Task 4：ESP-IDF任务与UART装配、18项CTest、格式检查和ESP32编译。
- [x] README、协议、实现清单、开发指南和验证记录。
- [x] 完成收尾检查，修正可关闭断言中的副作用；独立代理审查未获得报告。
- [x] 已迁移到 /home/yhzhu/esp/balance-robot，正式路径主机构建和18项测试通过；当前FOC仓库保持干净。

提交包含设计、框架代码、收尾修正与归档文档。固件与主机共用代码放在同一框架提交中。
