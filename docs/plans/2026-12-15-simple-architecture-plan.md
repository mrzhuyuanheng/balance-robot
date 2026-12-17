# V4 简洁架构实施计划

**目标**：按已确认方案收拢为 dengfoc_v4、robot_drivers、robot_core、robot_app 四个 IDF 组件；通用 IMU/滤波/控制/协议收发头文件，具体实现 BMI160、AS5600、互补滤波、PID/LQR、UART。只读实物诊断成为固件主线，真实输出仍关闭。

**约束**：不修改相邻仓库；BSP快照保持原样；核心无IDF头；通信不直接写运行状态/电机；不猜实物增益、阈值、Kt或安装方向；保留独立禁用、队列额度、旧代次拒绝、错误/时间戳语义。无Kalman占位实现，无在线热切换、工厂、注册框架。

## 职责与接口

- robot_core/include/robot：types.hpp、imu.hpp（initialize/read）、attitude_filter.hpp（reset/update）、controller.hpp（ready/reset/step）、transport.hpp（字节收发）。协议解析与传输隔离，硬件无关。
- robot_core：互补滤波（以样本时间计算dt，输出roll/pitch及角速度，无绝对yaw）、状态组合、PID/LQR分文件、运行监督、驾驶权和协议解析。只保留一个具体状态组合器。
- robot_drivers：单设备RegisterIO边界；Bmi160、As5600独立驱动；V4板级资源与有界I²C适配；UartTransport。驱动负责单位/错误，滤波不了解寄存器。
- robot_app：唯一应用任务拥有驱动/滤波/控制/Runtime；通信RX/TX独立，诊断引用同份快照。只读原生坐标姿态不冒充已校准车体状态；Runtime接无效状态、motors_ready=false。
- 主机静止模拟装配迁至tools/support，仅用于演示/测试。NullMotors保持无输出。
- PID/LQR在启动时选择，配置仍未标定/未配置；LQR保留零纵向参考限制。几何、校准和模型未确认前不接实物控制。

## 实施清单

- [x] 1. 基线31项测试；迁移组件/构建清单、分开PID/LQR与公共控制头；保留现有行为测试。
- [x] 2. 先写IMU分设备采集、互补滤波初始化/时间/失效/可变dt、状态组合、字节传输边界测试，观察失败。
- [x] 3. 明确Bmi160/As5600实现；移除混合ReadonlySensors与数字设备槽位；统一V4总线所有权。
- [x] 4. 实现互补滤波与状态组合；通用协议/transport头，UART实现；分离协议格式与硬件IO。
- [x] 5. 固件从DemoRobot改为硬件只读应用，PID/LQR启动选择；模拟装配移出生产头；守卫移至Runtime，保持禁用语义。
- [x] 6. 同步设计/实现清单/接入与验证文档；CTest、格式、默认/诊断和LQR配置ESP32构建；复核无输出与接口隔离。不烧录。

滤波时间常数和超时间隔只作为可配置算法/诊断参数，不是已标定实车参数。IMU样本仍是成功读事务完成的接收时间。原生坐标姿态只用于检查读数；安装坐标与零偏未确认前不对外宣称已完成真实估计。
