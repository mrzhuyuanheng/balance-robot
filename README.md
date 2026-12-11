# balance-robot

基于 ESP32 的二轮平衡机器人软件框架。目标是支持 IMU/编码器状态估计、
PID/LQR、双电机 FOC，以及串口、Bluepad32 手柄、手机蓝牙和 Wi-Fi 接入。

**当前阶段：可编译的框架与模拟演示。没有真实电机输出，也尚未实现实车平衡。**
IMU 和电机常数、控制增益、频率、引脚与故障阈值在硬件就位后确定。

## 先读哪些文档

- [软件设计主文档](docs/plans/2026-12-11-software-framework-design.md)：职责、数据、控制链、状态与通信。
- [当前实现清单](docs/implementation-status.md)：明确哪些已实现、哪些只有接口。
- [串口命令和应答](docs/serial-protocol.md)：如何确认命令生效、为何 arm 被拒绝。
- [开发与接入指南](docs/development.md)：构建、测试及后续扩展位置。
- [验证记录](docs/validation.md)：本次执行的检查和未验证范围。
- [早期图文讨论稿](docs/discussion/software-framework-discussion.html)：用于理解总体关系。

设计文档以后都在这个仓库维护。主要入口是 `docs/README.md`。

## 目录

```text
main/                       配置与启动入口，main.cpp不承载控制逻辑
components/
  robot_app/                单所有者运行状态、周期执行与模拟装配
  robot_types/              状态、指令、结果、SI单位和时间
  robot_input/              单一驾驶权、会话、序号与有效期
  robot_control/            PID/LQR纯计算及左右轮转矩分配
  robot_sensors/            六轴样本接口和静止模拟IMU
  robot_estimation/         状态估计接口和静止演示实现
  robot_motors/             电机接口和无输出适配器
  robot_comms/              UART、有界请求入口及行缓冲
  robot_debug/              共用命令解析和应答格式
  board/                    待实物接入的板级配置边界
tests/                      主机行为测试
tools/                      主机交互演示
simulation/                 后续模型和回放约定
third_party/                后续外部依赖集成说明
docs/                       设计、协议、验证和开发说明
```

## 在PC上运行

只需 C++17 编译器和 CMake，无需 ESP-IDF 或电机硬件。

```sh
cmake -S . -B build-host -DROBOT_HOST_BUILD=ON
cmake --build build-host
ctest --test-dir build-host --output-on-failure
./build-host/robot_demo
```

可以输入：

```text
status
arm
acquire
drive 0.2 0
stop
```

`arm` 返回 `rejected reason=not_ready`，因为默认控制器未配置、物理电机未就绪。
`drive` 可以在待机状态验证目标写入，但不会驱动电机。
`stop` 清零目标并释放驾驶权；后续驾驶需要重新 `acquire`。
演示租约为 5 秒，需要周期发送驾驶指令；该数值不是实车参数建议。

PC 演示按输入事件更新，不是定时物理仿真。租约在下一次事件或状态查询时重新评估。

## 编译ESP32固件

需要 ESP-IDF 5.5.x（最低 5.5.2），按本机安装位置激活 SDK。

```sh
. /path/to/esp-idf/export.sh
idf.py -B build-esp32 set-target esp32
idf.py -B build-esp32 build
```

实际烧录时再指定串口：

```sh
idf.py -B build-esp32 -p /dev/ttyUSB0 flash monitor
```

默认 UART0，115200、8N1，使用芯片默认 UART0 引脚。
设备回显关闭；需要时开启终端本地回显。命令以 LF 或 CRLF 结束。
启动日志后出现 `event demo=esp32 physical_outputs=disabled`。

固件中应用任务定期更新模拟状态，独立 UART 任务处理交互；慢速串口发送不会阻塞应用任务。
初始构建使用 SDK 默认 Flash/分区设置，实物接入后需与板载 Flash 容量核对。

## 后续推进

先接一个实际 IMU、姿态估计和双 FOC，完成方向/时序验证，再整定 PID。
Bluepad32、Wi-Fi 和手机蓝牙通过共用业务接口接入。
LQR 需要离线物理模型与增益，当前零参考计算器不等于完整的车辆跟踪控制器。
