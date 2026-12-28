# 当前实现清单

更新：2026-12-28。阶段：完成CPU1双速率（1kHz/200Hz）调度、编码器多圈展开与测速追踪、IMU预处理、待机在线调参、纯C++17闭环SITL、紧凑二进制遥测协议、PC三维与曲线调试台、板级单向锁存输出许可（`V4OutputPermit`）及双轴非阻塞FOC适配骨架（`FocMotorAdapter`＋`V4SimpleFocStage`）；尚未上板，生产装配默认仍为`NullMotors`无真实电机输出。

| 能力 | 已实现 | 仍需完成 |
|---|---|---|
| 架构与调度 | 4个组件；CPU0跑UART RX/TX，CPU1单所有者跑1kHz快环+200Hz慢环（LoopCadence），同线程串行访问I²C0无锁争用 | 上板实测真实双轴FOC接入后的最坏周期耗时 |
| 通用IMU接口 | imu.hpp：initialize/read、SI样本、成功接收时间与valid | 其他IMU按需要实现，当前仅BMI160 |
| BMI160与预处理 | Bmi160独立实现（200Hz）；core内ImuConditioner实现右手正交轴映射（det=+1）、静止陀螺零偏采集与晃动/冲击重采、apply_pitch_offset平衡零点微调 | 实机确认安装轴向后开启ImuMountConfig |
| 编码器与轮速 | As5600 1kHz单次读取＋错峰50Hz磁场状态抽检（异常立即重检）；core内AxisTracker/WheelTracker实现多圈展开、停轮零速归零滤波、漏采/跳变拒绝、双轮年龄与时间差校验，并经set_encoders供MotorIO复用 | 实测确认左右轮映射、正反转符号与有效滚动半径后开启WheelMountConfig/GeometryConfig |
| 通用滤波接口 | AttitudeFilter/reset/update，独立Attitude输出 | 卡尔曼等实现待需要时新增，无占位类 |
| 互补滤波 | 首次重力初始化、实际dt/tau系数、重复/倒退/间隔/非有限值处理；原生轴roll/pitch及角速度 | 车体坐标/平衡零点校准、实测噪声与参数 |
| 状态组合 | 单一StateEstimator接入200Hz慢环：配置半径后合并姿态和WheelTracker归一轮反馈 | 固件WheelMountConfig/GeometryConfig仍configured=false，不向Runtime注入未标定状态 |
| 通用控制与在线调参 | Controller/ready/reset/step/set_parameter；Standby态通过Request `set <param> <val>` 安全更新PID/LQR增益、倾角/转矩上限与平衡零点 | 实物参数/模型辨识和完整控制验收 |
| PID | 独立实现速度PI→目标前倾角、姿态PD→前进救车转矩、偏航P→差动；5项增益统一非负并通过SITL闭环验证 | 实车增益整定、目标斜坡、饱和反馈 |
| LQR | 独立四状态零纵向参考反馈；simulation提供200Hz Joseph-DARE离线增益求解与闭环回归测试 | 实车物理参数辨识、移动参考/积分扩展和实车验证 |
| 电机与校准生命周期 | `OutputPermit`＋`V4OutputPermit`实现板级GPIO12临界区代次校验与急停永久单向锁存（防TOCTOU）；`FocMotorAdapter`实现1kHz非阻塞逐轴校准（1ms可中止、校准完回Standby自动关GPIO12）、`N·m→Iq`换算与编码器超龄切电；`V4SimpleFocStage`封装`esp_simplefoc`与零二次I²C的`CachedEncoderSensor`；生产`app.cpp`默认仍保持`NullMotors`永不输出 | 实车架空确认电机极对数/Kt/轴符号/门控掉电波形后再在受控配置下切换`FocMotorAdapter`及接入母线电压采样 |
| 协议/传输 | ByteTransport、LineProtocol共用；支持`set <param> <val>`、`calibrate`及`telemetry <off|text|binary>`；`telemetry_protocol`实现小端COBS+CRC16-CCITT二进制帧（FastState 88B@50Hz、SystemHealth 48B@5Hz、CommandReply 42B、EventNotice）及流式解码/丢包重启跟踪；TX切换输出模式无裸混编；读错误清半帧；SDK日志隔离 | Foxglove/MCAP可选扩展、无线传输与实机串口负载测量 |
| 安全与倾倒保护 | RX独立旁路撤销GPIO12锁存/代次；Runtime要求正值max_tilt_rad，倒地禁止arm/reset，平衡超角立即切断输出并锁存Fault::Tilt | 实测倾倒角阈值、母线欠压保护、硬件急停/看门狗与关断时序 |
| 诊断与高频遥测 | `Text`模式约1Hz原生诊断行；`Binary`模式CPU1非阻塞投递50Hz状态帧＋5Hz健康/背压帧（满队计数不阻塞控制，未测物理量有效位保持0） | 实机采集波形、丢包率与串口高波特率裕量验证 |
| 主机模拟、SITL与PC调试台 | tools/support提供命令流演示；simulation提供纯C++17二轮倒立摆非线性动力学、虚拟6轴IMU/12-bit编码器、1kHz/200Hz闭环SITL与COBS二进制流导出；`pc/`提供零外部依赖Python二进制编解码（与C++逐字节一致）、`.cobs`原始录制/只读回放/诚实CSV导出、POSIX串口实时桥接与三维/多曲线交互调试台（只读回放物理阻断命令出口） | 实车采集数据回放、商家3MF/STL网格替换与模型参数辨识 |
| 无线 | 仅保留来源类型/业务边界，无手柄、BLE、Wi-Fi实现 | 后续复用请求层接入，不在本轮扩大范围 |

## 运行边界

- 固件始终运行V4硬件诊断，不再启动DemoRobot。BMI160/双AS5600总会初始化，诊断开关仅控制输出。
- PID或LQR、ImuMountConfig、WheelMountConfig、GeometryConfig启动默认仍configured=false；max_tilt_rad与转矩上限默认仍为0；NullMotors保持Unavailable/永不ready；arm与calibrate在当前只读固件中均诚实拒绝NotReady。
- 互补姿态是原生轴诊断估计，不等于已校准车体状态，不具有绝对yaw能力；没有真实平衡支持。
- emergency先撤销GPIO12许可，再独立覆盖通知；应用锁存Fault。旧管理请求拒绝；本阶段reset不解除，须重启。
- 软件禁用不是硬件急停；GPIO12电源衰减、启动绑带、CPU失效、串口丢字节和实时延迟未实测。
- 样本时间是成功事务完成的接收时间，失败不刷新；100ms年龄和滤波参数为诊断配置，不是实车阈值。
- GPIO12和六路PWM启动保持低，程序不调用enable、不创建FOC/PWM/电流对象，不自动校准。
- 没有ADC/相电流/母线电压采样；未猜Kt、采样增益、控制增益或实物限值。

## 接入入口

menuconfig → Balance robot V4：干净配置中诊断流默认开启，Controller可选PID或LQR；本机旧sdkconfig可覆盖Kconfig默认。
旧sdkconfig不被defaults覆盖；需核对有效选项。接线/构建与上板检查见 `v4-readonly-bringup.md`。
下一步先验证实际传感器识别、原生轴姿态、总线错误和禁用；确认坐标/零偏/几何后才能接状态估计。
真实FOC前归档原foc实际跑通配置，完成独立硬件禁用与板级供能恢复设计，再受控架空校准。


UART读错误会丢弃未完成协议帧；diag分别报告总线初始化和IMU/M0/M1设备端点初始化。互补姿态仍为native轴，Runtime收到invalid车体状态并拒绝arm。
