# 当前实现清单

更新：2026-12-30。阶段：已完成 DengFOC V4 实板 USB 供电只读上电（`ESP32-D0WD-V3 rev v3.1`、8 MB Flash）、42 分钟静止传感器噪声基线、`ImuMountConfig`（logo 朝后 `-X`）/`WheelMountConfig`（`M0` 左轮 `-1`、`M1` 右轮 `+1`）/标称 65.5 mm `GeometryConfig` 验证（`body_calibrated=true`、`vehicle_state_valid=true`），并在 `CONFIG_ROBOT_V4_BENCH_FOC=y` 台架构建上完成 3S 实时母线电压验证（`11.832 V`）、可重复双轴 FOC 校准（`align=1`）以及首次 10.6 s 零目标闭环 `foc_current` 实测（闭环 `slow_dt_us ≈ 7,004 us`）；**已据此将 CPU1 调度升级为 `2ms + 3ms = 5ms`（400 Hz 均值快环 / 精确 200 Hz 慢环，主机测试与 ESP32 编译已备齐，待烧录上板复测）**；默认生产装配仍为 `NullMotors` 无真实电机输出。

| 能力 | 已实现 | 仍需完成 |
|---|---|---|
| 架构与调度 | 4个组件；CPU0跑UART RX/TX，CPU1单所有者已依据 Stage B 闭环实测负载升级为 `2ms + 3ms = 5ms`（`slow_divider=2`，400Hz均值快环 + 精确200Hz慢环，240MHz + `-O2`） | 重新烧录上板实测双轴闭环 FOC 接入后的 `5000 us / 50.00 Hz` 锁定与最坏耗时 |
| 通用IMU接口 | imu.hpp：initialize/read、SI样本、成功接收时间与valid | 其他IMU按需要实现，当前仅BMI160 |
| BMI160与预处理 | Bmi160实板识别通过（200Hz，启动有界3次重试）；`ImuMountConfig` 已实车标定（logo朝后 `-X`，绕 `+Z` 旋转 180°）并实板验证静止陀螺零偏自动校准完成（`imu_bias_calibrated=true`、`body_calibrated=true`） | 持续监测多轮热复位可靠性与温度漂移 |
| 编码器与轮速 | 双AS5600实板磁体状态 `0x27` 持续健康、零错（含 20 kHz SVPWM 闭环运行期）且单拍读取＋错峰50Hz磁场抽检（已配合 `slow_divider=2` 调整为 `interval=8, phase=0/4` 落在 `3ms` 慢拍，主机回归通过）；`WheelMountConfig` 已实车标定（`M0`左轮 `-1`、`M1`右轮 `+1`） | 烧录复测 `2ms+3ms` 下校准后锁相，并桌面实推复核标称 65.5 mm 有效滚动半径 |
| 通用滤波接口 | AttitudeFilter/reset/update，独立Attitude输出 | 卡尔曼等实现待需要时新增，无占位类 |
| 互补滤波 | 首次重力初始化、实际dt/tau系数、重复/倒退/间隔/非有限值处理；原生轴roll/pitch及角速度 | 车体坐标/平衡零点校准、实测噪声与参数 |
| 状态组合 | 单一StateEstimator接入200Hz慢环并已按标称 65.5 mm 轮径（`0.03275 m`）在实板验证输出有效 `RobotState`（`vehicle_state_valid=true`） | 桌面实推复核里程精度，后续配合控制器增益与 12V 电机标定 |
| 通用控制与在线调参 | Controller/ready/reset/step/set_parameter；Standby态通过Request `set <param> <val>` 安全更新PID/LQR增益、倾角/转矩上限与平衡零点 | 实物参数/模型辨识和完整控制验收 |
| PID | 独立实现速度PI→目标前倾角、姿态PD→前进救车转矩、偏航P→差动；5项增益统一非负并通过SITL闭环验证 | 实车增益整定、目标斜坡、饱和反馈 |
| LQR | 独立四状态零纵向参考反馈；simulation提供200Hz Joseph-DARE离线增益求解与闭环回归测试 | 实车物理参数辨识、移动参考/积分扩展和实车验证 |
| 电机与校准生命周期 | `OutputPermit`＋`V4OutputPermit`实现板级GPIO12临界区代次校验与急停永久单向锁存；`FocMotorAdapter`与`V4SimpleFocStage`在`CONFIG_ROBOT_V4_BENCH_FOC=y`（默认`n`）下已完成两轮可重复实板12V架空校准（`align=1`、`dir=1/1`、`zero=1.0692/4.4163 rad`、`off=1.657,1.658 / 1.665,1.665 V`）及首次 `10.65 s` 零目标闭环 `foc_current` 实测（`left_iq=-0.0134±0.0183 A`、`right_iq=+0.0001±0.0067 A`、零I²C/EMI故障、干净 `disarm`，旧 `3×1+2` 调度下闭环 `slow_dt_us≈7,004 us`）；默认生产`app.cpp`仍保持`NullMotors`永不输出 | 烧录 `2ms+3ms` 调度复测闭环 `5000 us / 50.00 Hz` 锁相；验证非零闭环 `Iq` 力矩符号、`Fault::Tilt` 断电、门控掉电波形、标定真实 `Kt` 与控制增益并完成独立硬件禁用设计后再开放平衡输出 |
| 协议/传输 | ByteTransport、LineProtocol共用；支持`set <param> <val>`、`calibrate`及`telemetry <off|text|binary>`；`telemetry_protocol`实现小端COBS+CRC16-CCITT二进制帧（FastState 88B@50Hz、SystemHealth 48B@5Hz、CommandReply 42B、EventNotice）及流式解码/丢包重启跟踪；TX切换输出模式无裸混编；读错误清半帧；SDK日志隔离 | Foxglove/MCAP可选扩展、无线传输与实机串口负载测量 |
| 安全与倾倒保护 | RX独立旁路撤销GPIO12锁存/代次；Runtime要求正值max_tilt_rad，倒地禁止arm/reset，平衡超角立即切断输出并锁存Fault::Tilt | 实测倾倒角阈值、母线欠压保护、硬件急停/看门狗与关断时序 |
| 诊断与高频遥测 | `Text`模式约1Hz原生诊断行；`Binary`模式已在实板经 Tailscale RFC2217 连续验证零 CRC/零丢包/零 `telemetry_dropped`（`flags=0xFF`）；`V4BusVoltage`（`GPIO13 / ADC2_CH4`，`divider=8.5`，空闲慢拍 `binary_tick%40==1` 采集）实测 12V 关 `4.871 V` 反灌、12V 开 **`11.832 V`**（对齐脉冲最低 `11.790 V`） | 更高波特率与优化后闭环 FOC 负载裕量验证 |
| 主机模拟、SITL与PC调试台 | tools/support提供命令流演示；tools/flash_rfc2217.py支持高延迟RFC2217远程烧录；simulation提供纯C++17二轮倒立摆闭环SITL与COBS导出；`pc/`提供零外部依赖Python二进制编解码、`.cobs`原始录制/只读回放、POSIX/pyserial/RFC2217实时串口桥接（启动前清DTR/RTS防误进下载模式）与三维/多曲线交互调试台 | 实车方向核对后回放、商家3MF/STL网格替换与模型参数辨识 |
| 无线 | 仅保留来源类型/业务边界，无手柄、BLE、Wi-Fi实现 | 后续复用请求层接入，不在本轮扩大范围 |

## 运行边界

- 固件始终运行V4硬件诊断，不再启动DemoRobot。BMI160/双AS5600总会初始化，诊断开关仅控制输出。
- PID或LQR 启动默认仍 `configured=false`（`ImuMountConfig`、`WheelMountConfig` 与标称 `GeometryConfig` 已于 2026-12-29 实车启用，整车规格 `12 V`、`170×65.5×88 mm`、`392 g`、轮径 `65.5 mm`）；max_tilt_rad与转矩上限默认仍为0；NullMotors保持Unavailable/永不ready；arm与calibrate在当前只读固件中均诚实拒绝NotReady。
- 互补姿态是原生轴诊断估计，不等于已校准车体状态，不具有绝对yaw能力；没有真实平衡支持。
- emergency先撤销GPIO12许可，再独立覆盖通知；应用锁存Fault。旧管理请求拒绝；本阶段reset不解除，须重启。
- 软件禁用不是硬件急停；GPIO12电源衰减、启动绑带、CPU失效、串口丢字节和实时延迟未实测。
- 样本时间是成功事务完成的接收时间，失败不刷新；100ms年龄和滤波参数为诊断配置，不是实车阈值。
- GPIO12和六路PWM启动保持低，程序不调用enable、不创建FOC/PWM/电流对象，不自动校准。
- 默认生产装配仍为 `NullMotors` 无输出；`GPIO13` 母线电压 ADC 已实测 `11.832 V`，`CONFIG_ROBOT_V4_BENCH_FOC=y` 已完成架空零目标闭环 `foc_current` 测试，但非零力矩、`Kt`、控制增益和实车平衡均未验证。

## 接入入口

menuconfig → Balance robot V4：干净配置中诊断流默认开启，Controller可选PID或LQR；本机旧sdkconfig可覆盖Kconfig默认。
旧sdkconfig不被defaults覆盖；需核对有效选项。接线/构建与上板检查见 `v4-readonly-bringup.md`。
下一步先验证实际传感器识别、原生轴姿态、总线错误和禁用；确认坐标/零偏/几何后才能接状态估计。
真实FOC前归档原foc实际跑通配置，完成独立硬件禁用与板级供能恢复设计，再受控架空校准。


UART读错误会丢弃未完成协议帧；diag分别报告总线初始化和IMU/M0/M1设备端点初始化。互补姿态仍为native轴，Runtime收到invalid车体状态并拒绝arm。
