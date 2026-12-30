# 当前实现清单

更新：2026-12-30。阶段：已完成 DengFOC V4 实板 USB 供电只读上电（`ESP32-D0WD-V3 rev v3.1`、8 MB Flash）、42 分钟静止传感器噪声基线、`ImuMountConfig`（logo 朝后 `-X`）/`WheelMountConfig`（`M0` 左轮 `-1`、`M1` 右轮 `+1`）/标称 65.5 mm `GeometryConfig` 验证（`body_calibrated=true`、`vehicle_state_valid=true`），并在 `CONFIG_ROBOT_V4_BENCH_FOC=y` 台架构建（`ab385b2`）上完成 3S 实时母线电压验证（`11.832 V`）、12V 实时偏置重测双轴 FOC 校准（`align=1`）、**`2ms + 3ms = 5ms` 闭环 `foc_current` 精确 `5,000 us / 50.00 Hz` 锁相验证（`12.84 s`，零目标 `left_iq=+0.0002±0.0029 A`）、虚拟前倾 `+0.060 A` 双轮前进极性验证（`M0→-63.74`、`M1→+64.03 rad/s`）以及零力矩物理手倾 `Fault::Tilt` 单帧断电与摆正 `reset` 恢复实测（`+14.29°→+14.70°`，累计 `37,672` 包零错）**；默认生产装配仍为 `NullMotors` 无真实电机输出。

| 能力 | 已实现 | 仍需完成 |
|---|---|---|
| 架构与调度 | 4个组件；CPU0跑UART RX/TX，CPU1单所有者运行 `2ms + 3ms = 5ms`（`slow_divider=2`，400Hz均值快环 + 精确200Hz慢环，240MHz + `-O2`），实板闭环 `foc_current`（含 `+0.060 A` 旋转）下已验证 **`slow_dt_us=5,000 us` 100% 锁定**、`FastState` 中位 `20,000 us`（`50.00 Hz`） | 持续监测更长闭环运行时长与最坏耗时裕量 |
| 通用IMU接口 | imu.hpp：initialize/read、SI样本、成功接收时间与valid | 其他IMU按需要实现，当前仅BMI160 |
| BMI160与预处理 | Bmi160实板识别通过（200Hz，启动有界3次重试）；`ImuMountConfig` 已实车标定（logo朝后 `-X`，绕 `+Z` 旋转 180°）并实板验证静止陀螺零偏自动校准完成（`imu_bias_calibrated=true`、`body_calibrated=true`） | 持续监测多轮热复位可靠性与温度漂移 |
| 编码器与轮速 | 双AS5600实板磁体状态 `0x27` 持续健康、零错（含 20 kHz SVPWM 闭环与 `64 rad/s` 旋转期）且单拍读取＋错峰50Hz磁场抽检（`interval=8, phase=0/4` 落在 `3ms` 慢拍，校准后 `590/590` 零抖动锁相 `20,000 us`）；`WheelMountConfig` 已实车标定（`M0`左轮 `-1`、`M1`右轮 `+1`） | 桌面实推复核标称 65.5 mm 有效滚动半径，并核查 `M0/M1` 撤电滑行阻尼差异 |
| 通用滤波接口 | AttitudeFilter/reset/update，独立Attitude输出 | 卡尔曼等实现待需要时新增，无占位类 |
| 互补滤波 | 首次重力初始化、实际dt/tau系数、重复/倒退/间隔/非有限值处理；原生轴roll/pitch及角速度 | 车体坐标/平衡零点校准、实测噪声与参数 |
| 状态组合 | 单一StateEstimator接入200Hz慢环并已按标称 65.5 mm 轮径（`0.03275 m`）在实板验证输出有效 `RobotState`（`vehicle_state_valid=true`） | 桌面实推复核里程精度，后续配合控制器增益与 12V 电机标定 |
| 通用控制与在线调参 | Controller/ready/reset/step/set_parameter；Standby态通过Request `set <param> <val>` 安全更新PID/LQR增益、倾角/转矩上限与平衡零点 | 实物参数/模型辨识和完整控制验收 |
| PID | 独立实现速度PI→目标前倾角、姿态PD→前进救车转矩、偏航P→差动；5项增益统一非负并通过SITL闭环验证 | 实车增益整定、目标斜坡、饱和反馈 |
| LQR | 独立四状态零纵向参考反馈；simulation提供200Hz Joseph-DARE离线增益求解与闭环回归测试 | 实车物理参数辨识、移动参考/积分扩展和实车验证 |
| 电机与校准生命周期 | `OutputPermit`＋`V4OutputPermit`实现板级GPIO12临界区代次校验与急停永久单向锁存；`FocMotorAdapter`与`V4SimpleFocStage`在`CONFIG_ROBOT_V4_BENCH_FOC=y`（默认`n`）下已实现 12V 实时偏置重测与默认引脚恢复（`ab385b2`）及非急停 `Fault::Calibration` `reset` 重试；已完成实板校准（`align=1`、`dir=1/1`、`zero=1.0692/4.4163 rad`、`off=1.656,1.656 / 1.664,1.664 V`）、`12.84 s` 零目标闭环（`slow_dt_us` **`64/64` 锁定 `5,000 us`**、`left_iq=+0.0002±0.0029 A`、`right_iq=+0.0022±0.0100 A`）、虚拟前倾 `+0.060 A` 双轮前进极性验证（`M0→-63.74`、`M1→+64.03 rad/s`）及零力矩物理手倾 `Fault::Tilt` 实时断电与 `reset` 恢复（`37,672` 包零 I²C/EMI/CRC 故障）；默认生产`app.cpp`仍保持`NullMotors`永不输出 | 验证后倾对称极性、电流环 PI 带宽（观察到 `>45 rad/s` 下 `Iq` 上升至 `0.151/0.167 A`）、门控掉电波形、标定真实 `Kt` 与控制增益并完成独立硬件禁用设计后再开放平衡输出 |
| 协议/传输 | ByteTransport、LineProtocol共用；支持`set <param> <val>`、`calibrate`及`telemetry <off|text|binary>`；`telemetry_protocol`实现小端COBS+CRC16-CCITT二进制帧（FastState 88B@50Hz、SystemHealth 48B@5Hz、CommandReply 42B、EventNotice）及流式解码/丢包重启跟踪；TX切换输出模式无裸混编；读错误清半帧；SDK日志隔离 | Foxglove/MCAP可选扩展、无线传输与实机串口负载测量 |
| 安全与倾倒保护 | RX独立旁路撤销GPIO12锁存/代次；Runtime要求正值max_tilt_rad，倒地禁止arm/reset，平衡超角单帧切断输出并锁存Fault::Tilt（**已实板零力矩手倾验证：`+14.29°→+14.70°` 切断，故障态拒收 `arm`，摆正后 `reset` 恢复 `standby`**） | 实测实车动态倾倒角阈值、母线欠压保护、硬件急停/看门狗与门控电气关断波形 |
| 诊断与高频遥测 | `Text`模式约1Hz原生诊断行；`Binary`模式已在实板经 Tailscale RFC2217 连续验证零 CRC/零丢包/零 `telemetry_dropped`（`flags=0xFF`）；`V4BusVoltage`（`GPIO13 / ADC2_CH4`，`divider=8.5`，空闲慢拍 `binary_tick%40==1` 采集）实测 12V 关 `4.871 V` 反灌、12V 开 **`11.832 V`**（对齐脉冲最低 `11.790 V`） | 更高波特率与优化后闭环 FOC 负载裕量验证 |
| 主机模拟、SITL与PC调试台 | tools/support提供命令流演示；tools/flash_rfc2217.py支持高延迟RFC2217远程烧录；simulation提供纯C++17二轮倒立摆闭环SITL与COBS导出；`pc/`提供零外部依赖Python二进制编解码、`.cobs`原始录制/只读回放、POSIX/pyserial/RFC2217实时串口桥接（启动前清DTR/RTS防误进下载模式）与三维/多曲线交互调试台 | 实车方向核对后回放、商家3MF/STL网格替换与模型参数辨识 |
| 无线 | 仅保留来源类型/业务边界，无手柄、BLE、Wi-Fi实现 | 后续复用请求层接入，不在本轮扩大范围 |

## 运行边界

- 固件始终运行V4硬件诊断，不再启动DemoRobot。BMI160/双AS5600总会初始化，诊断开关仅控制输出。
- PID或LQR 启动默认仍 `configured=false`（`ImuMountConfig`、`WheelMountConfig` 与标称 `GeometryConfig` 已于 2026-12-29 实车启用，整车规格 `12 V`、`170×65.5×88 mm`、`392 g`、轮径 `65.5 mm`）；max_tilt_rad与转矩上限默认仍为0；NullMotors保持Unavailable/永不ready；arm与calibrate在当前只读固件中均诚实拒绝NotReady。
- 互补姿态是原生轴诊断估计，不等于已校准车体状态，不具有绝对yaw能力；没有真实平衡支持。
- emergency先撤销GPIO12许可，再独立覆盖通知；应用锁存Fault。旧管理请求拒绝；本阶段emergency锁存reset不解除，须重启（`Fault::Calibration` 在非急停且后端可用时可 `reset` 回 `standby` 重试）。
- 软件禁用不是硬件急停；GPIO12电源衰减、启动绑带、CPU失效、串口丢字节和实时延迟未实测。
- 样本时间是成功事务完成的接收时间，失败不刷新；100ms年龄和滤波参数为诊断配置，不是实车阈值。
- GPIO12和六路PWM启动保持低，程序不调用enable、不创建FOC/PWM/电流对象，不自动校准。
- 默认生产装配仍为 `NullMotors` 无输出；`GPIO13` 母线电压 ADC 已实测 `11.832 V`，`CONFIG_ROBOT_V4_BENCH_FOC=y`（`ab385b2`）已完成架空零目标闭环 `5,000 us` 锁相、虚拟前倾 `+0.060 A` 正向极性测试与零力矩手倾 `Fault::Tilt` 单帧断电/`reset` 恢复，但门控电气掉电波形、电流环高速特性、`Kt`、控制增益和实车平衡均未验证。

## 接入入口

menuconfig → Balance robot V4：干净配置中诊断流默认开启，Controller可选PID或LQR；本机旧sdkconfig可覆盖Kconfig默认。
旧sdkconfig不被defaults覆盖；需核对有效选项。接线/构建与上板检查见 `v4-readonly-bringup.md`。
下一步先验证实际传感器识别、原生轴姿态、总线错误和禁用；确认坐标/零偏/几何后才能接状态估计。
真实FOC前归档原foc实际跑通配置，完成独立硬件禁用与板级供能恢复设计，再受控架空校准。


UART读错误会丢弃未完成协议帧；diag分别报告总线初始化和IMU/M0/M1设备端点初始化。互补姿态仍为native轴，Runtime收到invalid车体状态并拒绝arm。
