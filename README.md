# balance-robot

DengFOC V4 二轮平衡车工程：仅适配 V4、BMI160 与双 AS5600。
采用 ESP-IDF，算法和协议核心可在PC编译测试。目标支持互补/其他姿态滤波、PID与LQR，接口通用，具体实现按需要增加。

**当前是V4只读硬件诊断阶段，尚未上板验证。没有真实电机输出，也没有实车平衡能力。**
固件主线已直接装配V4、BMI160、双AS5600、互补滤波与诊断快照，不再运行静止模拟机器人。诊断姿态仍是未校准原生坐标；PID/LQR配置均未就绪，NullMotors不输出，arm仍拒绝。

## 四个组件

```text
main/app_main.cpp                 只启动应用
components/
  dengfoc_v4/                     从foc引入的BSP快照，保留来源许可
  robot_drivers/                  BMI160、AS5600、V4总线、I²C与UART硬件实现
  robot_core/                     纯C++数据、滤波、状态组合、PID/LQR、运行状态和协议
    include/robot/                通用接口：imu、attitude_filter、controller、transport
  robot_app/                      唯一应用对象、调度、RX/TX与诊断快照
tests/                            行为测试；外设替身不代表实物验证
tools/support/                    主机模拟装配，不进入固件
third_party/                      依赖来源和已跑通配置的归档边界
docs/                             当前设计、实现清单、接入与验证
```

数据路径：`BMI160 → 互补滤波 → 原生姿态诊断`。
后续确认校准/坐标、几何与轮符号后，再组成RobotState交给PID/LQR和真实FOC；现在不将诊断值冒充可控车体状态。

## 通用接口，具体实现

| 头文件（robot_core/include/robot） | 当前实现 |
|---|---|
| imu.hpp | Bmi160：识别、显式量程/ODR、采集与错误 |
| attitude_filter.hpp | ComplementaryFilter：样本dt、重力初始化、间隔/无效值处理 |
| controller.hpp | PidController、LqrController；启动时选择，无在线热切换 |
| transport.hpp、line_protocol.hpp | UartTransport字节IO；传输无关的行命令解析 |

不增加驱动工厂、注册表或Kalman占位类；滤波/控制不依赖寄存器、UART或ESP-IDF。

## 主机运行

```sh
cmake -S . -B build-host -DROBOT_HOST_BUILD=ON
cmake --build build-host
ctest --test-dir build-host --output-on-failure
python3 tools/format.py --check
./build-host/robot_demo
```

主机演示仍可用status、acquire、drive、stop等命令检查业务行为；事件驱动，不是物理仿真。

## ESP32构建

需要外部 ESP-IDF 5.5.x（最低5.5.2），固定esp_simplefoc 1.4.2，依赖锁入库；不引用相邻foc或本机绝对构建路径。

```sh
. /path/to/esp-idf/export.sh
idf.py -B build-esp32 menuconfig
# Balance robot V4：诊断输出、PID/LQR启动选择
idf.py -B build-esp32 build
```

固件始终初始化V4传感器、滤波与只读应用；诊断输出选项默认开启，只控制约1Hz的diag行，不切换成模拟。
旧sdkconfig不会被defaults自动覆盖，需核对有效选项。没有自动烧录或自动电机校准。
UART0 115200/8N1；正常运行期TX独占输出。emergency绕过普通队列/额度并锁存，本阶段仅重启解除。
软件禁用不是硬件急停，关断电气延迟和失效安全仍需验证。

## 文档

- [软件设计](docs/plans/2026-12-11-software-framework-design.md)：当前职责、接口、数据和所有权。
- [实现清单](docs/implementation-status.md)：代码支持与实物验证的区别。
- [V4只读接入](docs/v4-readonly-bringup.md)：接线、独立构建配置和上板检查。
- [串口协议](docs/serial-protocol.md)、[开发指南](docs/development.md)、[验证记录](docs/validation.md)。

下一步验证传感器识别/轴向/错误与禁用，确认校准、轮参数和原FOC有效配置后再接真实电机。
LQR目前为四状态零纵向参考计算；卡尔曼、无线接入、移动参考和实车调参尚未实现。
