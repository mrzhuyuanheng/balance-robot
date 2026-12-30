# 二轮平衡车软件设计

更新：2026-12-30。目标硬件仅 DengFOC V4、BMI160、双 AS5600、2208直驱电机。
当前：已完成 DengFOC V4 实板 USB 上电验证、42 分钟静止基线、车体/双轮极性标定、标称 65.5 mm `StateEstimator`、只读母线电压（`11.832 V`）、12V 实时偏置重测双轴 FOC 校准（`align=1`）、`2ms + 3ms = 5ms` 闭环 `5,000 us / 50.00 Hz` 锁相、虚拟前倾 `+0.060 A` 正向极性、零力矩物理手倾 `Fault::Tilt` 单帧断电与 `reset` 恢复，以及 3S `9.5 V` 母线欠压保护（USB 实测 `code=7` 瞬时拒校与 `reset` 回待机）。默认生产装配仍挂载 `NullMotors` 禁用真实电机输出。
本文件维护当前设计；完成情况以 `docs/implementation-status.md` 为准。历史方案见Git与discussion。

## 1. 结构：四个组件

| 组件 | 职责 | 依赖边界 |
|---|---|---|
| dengfoc_v4 | foc a9491a8的BSP原样快照：引脚、公共门控、双I²C | ESP-IDF；保留LICENSE/NOTICE |
| robot_drivers | Bmi160、As5600、单设备I²C寄存器适配、V4BusVoltage（GPIO13/ADC2_CH4只读母线电压）、UART字节收发、V4资源入口 | BSP/IDF与core接口；不依赖app |
| robot_core | SI数据、滤波、状态组合、PID/LQR、运行监督、驾驶权、文本与COBS二进制协议 | 纯C++17，不含ESP-IDF/FreeRTOS头 |
| robot_app | 唯一应用对象、周期/请求编排、独立RX/TX、值快照 | 装配core和drivers |

main只调用start_app。小职责以文件分开，不再各建只有一两个头文件的IDF组件。
生产固件不含DemoRobot、simulation与pc。主机静止命令演示位于tools/support，纯C++17二轮倒立摆闭环SITL位于simulation/，零第三方重型依赖的Python二进制遥测编解码、录制回放、实时串口桥接与三维/曲线调试台位于pc/（均不参与ESP32固件构建）。
不引入插件注册、工厂、动态驱动选择或尚未实现的设备类。

## 2. 通用头文件和具体实现

| 通用接口 | 约定 | 当前实现 |
|---|---|---|
| imu.hpp / ImuReader | initialize、read；返回SI ImuSample、成功接收时间、valid | robot_drivers/Bmi160；不实现其他IMU |
| attitude_filter.hpp / AttitudeFilter | reset、update(ImuSample)；输出Attitude | ComplementaryFilter；不写Kalman占位类 |
| controller.hpp / Controller | ready、reset、step(RobotState, MotionReference, dt) | 独立pid_controller.cpp和lqr_controller.cpp |
| transport.hpp / ByteTransport | 有界read；完整帧write（TX可等待） | UartTransport；主机测试用MemoryTransport |
| line_protocol.hpp / LineProtocol | 按字节组行/解析，提交RequestSink | 与UART/RTOS无关；可由其他传输复用 |
| motors.hpp / MotorIO | calibration_state、start_calibration、disable、ready、set_encoders、feedback、write、service | 生产默认NullMotors无输出；FocMotorAdapter已实现非阻塞逐轴校准与N·m→Iq协调 |
| output_permit.hpp / OutputPermit | 板级供电门控代次、单向急停永久锁存与原子比较使能（acquire_enable） | robot_drivers/V4OutputPermit封装GPIO12与六路PWM，急停后重启前不可再使能 |
| foc_motor_adapter.hpp / FocHardwareStage | 纯C++双轴3PWM/电流环硬件级接口与非阻塞1kHz校准/力矩协调 | robot_drivers/V4SimpleFocStage封装esp_simplefoc＋零I²C CachedEncoderSensor |
| wheel_tracker.hpp / WheelTracker | 单圈[0,2pi)多圈展开、零速可归零轮速滤波、漏采/跳变拒绝、双轮年龄与时间差校验 | core纯C++实现，单次读取喂给诊断/控制/未来FOC |
| imu_conditioner.hpp / ImuConditioner | 右手正交轴映射（det=+1）、静止陀螺零偏采集与晃动重采、机械平衡零点偏置 | core纯C++实现，固件ImuMountConfig待实车确认 |
| loop_cadence.hpp / LoopCadence | 单所有者快/慢环分频节拍与真实dt核算 | 依据闭环实测升级为 `2ms + 3ms = 5ms` 预算（`slow_divider=2`，400Hz 均值快环 + 200Hz 慢环；待上板复测），跨回退时钟自动重置 |
| telemetry_protocol.hpp / TelemetryDecoder | 小端定长二进制帧、CRC16-CCITT、COBS定界、有效位掩码与重启/丢包链路跟踪 | FastState(88B@50Hz)＋SystemHealth(48B@5Hz)＋应答/通知，固件与SITL共用 |

不处处增加virtual：StateEstimator为一个具体状态组合器，板级为明确V4Board。
RegisterIO仅表示一个设备的寄存器端点，不存在数字设备槽位/全局注册表。
Bmi160/As5600分别只了解自身寄存器；滤波不知道硬件，控制不知道UART或FOC对象。

## 3. 数据链与单位

目标控制链为：BMI160 → ImuConditioner（右手车体坐标映射＋静止陀螺零偏） → 姿态滤波 → apply_pitch_offset（平衡零点微调） → StateEstimator（加WheelTracker归一轮反馈） → PID/LQR → 转矩分配 → FOC。
**当前固件已接通上述全部纯C++处理链，`ImuMountConfig`（logo 朝后 `-X`，BMI160 绕 `+Z` 旋转 180°）、`WheelMountConfig`（`M0` 左轮 `-1`、`M1` 右轮 `+1`）与 `GeometryConfig`（标称 65.5 mm 轮径，`wheel_radius_m = 0.03275 m`）均已在实板启用并跑通完整 `RobotState` 估计（`body_calibrated=true`、`vehicle_state_valid=true`）；PID/LQR 增益、`max_tilt_rad`、力矩上限与 `NullMotors` 仍保持未配置/禁用。**

使用m、s、rad、m/s²、rad/s、N·m、A、V；所有本地时间为单调微秒。
ImuSample默认是传感器原生轴，成功事务完成后记录接收时间，不声称硬件同步采样时间。
Attitude输出roll/pitch、pitch_rate、gyro yaw_rate，不提供无漂移绝对yaw。
WheelFeedback要求调用方归一左右轮方向，角度是展开角，速度rad/s。
RobotState必须是校准后车体坐标；位移m、速度m/s、俯仰rad及角速度rad/s。
诊断的单圈编码器读数不能直接当作展开轮反馈。无效或陈旧数据不能被查询时间重新盖章为有效。

## 4. BMI160与滤波

Bmi160仅通过借用的单设备RegisterIO访问I²C0/0x69。初始化检查chip ID、复位、PMU，显式设置并回读
±2g、±1000°/s、200Hz和正常带宽；无自动零偏校准。read检查data-ready并读取数据块。
未就绪保留原成功时间；读错立即invalid并累计错误；初始化失败保持不可用。无无限重试。
AS5600各在总线0/1的0x36，启动及恢复后必检0x0B磁场状态，稳定运行期按错峰50Hz周期（`slow_divider=2` 下每8拍、相位0与4，分别落在 `3ms` 慢环拍 `2, 10, 18...` 与 `6, 14, 22...` 上）抽检0x0B并每拍读取0x0C双字节原始角度，任何读取或磁场异常立即强制下一拍重检状态；阻塞校准重锚定节拍后调用`resync_status_phase()`将抽检重新对齐至`3ms`慢环拍。
`V4BusVoltage`独占`ADC_UNIT_2`（`GPIO13 / ADC2_CH4`，`divider=8.5`）与`esp_simplefoc`使用的`ADC_UNIT_1`完全隔离，在空闲慢拍`binary_tick % 40 == 1`（拍 `4, 84, ...`，避开 `M0/M1 0x0B` 抽检拍）执行2次均值校准采样（5Hz），避免同拍竞争。
同一颗AS5600每拍仅通过RegisterIO读取一次，经WheelTracker完成多圈展开与一阶低通测速（停轮零增量正常衰减归零，避免上游SimpleFOC Sensor零速冻结缺陷），同时通过set_encoders供MotorIO复用，绝不二次建i2c_bus重复读取。

ComplementaryFilter首次有效样本以重力倾角初始化；后续用样本时间差计算dt与alpha=tau/(tau+dt)。
重复时间戳不积分；时间倒退、过大间隔、非有限输入、零重力向量与无效配置返回invalid，随后健康样本重建状态。
roll使用最短角差避免±pi跳变。当前是平衡车附近的小角度体轴速率近似，不是完整三维姿态解算。
诊断配置tau=0.5s、最大间隔0.1s，仅为可配置诊断算法参数，不是实车整定结论。
后续卡尔曼滤波只需新增AttitudeFilter实现，复用同一输入输出；现在不增加空框架。

StateEstimator将Attitude与归一轮反馈组合成RobotState：v=r(ωL+ωR)/2，x以第一次健康轮角为原点。
半径必须显式configured且有限正值；无效输入不建立原点。样本年龄/坐标/对齐由调用方检查。
目前只在主机验证计算，固件未确认有效半径、坐标/零偏和轮符号，因此不调用它生成可控状态。

## 5. PID、LQR与输出

右手系（x向前、y向左、z向上）下车体前倾为pitch_rad>0，需要正的前进轮转矩把轮轴推回质心下方。
PID采用速度PI→目标前倾角、姿态PD（`pitch_kp*(pitch - pitch_ref) + pitch_kd*pitch_rate`）→共同转矩、偏航速率P→差动转矩；五项增益（speed_kp/ki、pitch_kp/kd、yaw_kp）统一为非负数，负增益在ready与set_parameter中直接拒绝。
LQR保留四状态`[position_m, speed_mps, pitch_rad, pitch_rate_radps]`零纵向参考反馈`u = -K*x`；simulation提供同状态顺序与离散周期的Joseph稳定型DARE求解器，尚不支持移动参考/积分跟踪。
两个算法各自配置、各自实现，共用Controller。menuconfig在启动时选择PID或LQR，不在线热切换。
启动默认两种配置均configured=false，不猜增益/限值；在Mode::Standby下可通过Request通道（`set <param> <val>`）由Runtime唯一校验并更新控制器增益、max_tilt_rad、wheel_torque_limit_nm和pitch_offset_rad，Balancing/Calibrating/Fault态一律拒绝在线改参以避免力矩阶跃冲击。

分配为left=common-differential、right=common+differential，共同量优先，差动受余量限制。
电机边界仍为N·m。FocMotorAdapter在FocDriveConfig显式配置极对数、正反转符号、转矩常数Kt、母线与限幅电压/电流及可选`min_bus_voltage_v`后，按`target_iq = clamp(sign * torque_nm / Kt, ±current_limit_a)`驱动FocHardwareStage，并在快环执行非阻塞逐轴开环扫角测向与电零点对齐，在轴对齐结束时调用`V4SimpleFocStage::complete_axis_calibration`先恢复默认BSP引脚/增益并在12V与`GPIO12=HIGH`下以中心对称零差压PWM重测零电流ADC偏置，再执行真实`InlineCurrentSense::driverAlign()`校验/修正INA240相序与极性（完成后立即复查急停锁存并将轴1启动推迟到下一拍以获取新鲜时间戳和编码器读数，彻底避开陈旧状态与重复对齐；通过`CachedEncoderSensor`复用单次AS5600读数、不二次创建`i2c_bus`）。`V4SimpleFocStage::initialize_stage`在`GPIO12=LOW`期间执行`current->init()`与`motor.init(); motor.disable();`并保留偏置与对齐诊断字段。校准完成回Standby时立即调用`OutputPermit::disable`拉低GPIO12；当`min_bus_voltage_v>0`且母线无效或低于阈值（例如USB 5V反灌）时，`start_calibration()`在拉高`GPIO12`之前即刻拒绝并上报`FocCalibrationFailure::BusUnderVoltage`，校准中/运行中跌压则立即切电；编码器读数超龄或急停锁存时同样切电；校准失败时保存`FocCalibrationFailure`枚举与故障轴/位移以便上报。
`FocMotorAdapter::disable()`在已处于未激活态时仅执行防御性`permit_.disable()`并跳过重复SVPWM/MCPWM写入，消除待机慢环冗余开销。
默认生产装配（`CONFIG_ROBOT_V4_BENCH_FOC=n`）继续挂载`NullMotors`保持永不ready、不拉高GPIO12、不猜测任何实物电机参数。仅在显式开启`CONFIG_ROBOT_V4_BENCH_FOC=y`的台架/自平衡准备构建中切换至`V4SimpleFocStage + FocMotorAdapter`（采用`6.0 V`半母线电压上限、`3.0 V`对齐电压、`1.0 A`电流限幅、`P=2.0 / I=350.0`电流环PI、`9.5 V` 3S欠压保护与占位`Kt`；5 Hz `V4BusVoltage`轮询独立于遥测模式持续运行），且PID/LQR增益、`max_tilt_rad`与`wheel_torque_limit_nm`上电默认仍保持未配置/`0`，确保开机`arm`持续拒绝`not_ready`，仅允许在显式校准与Standby调参后受控启用。

## 6. 状态、安全与所有权

Runtime包含Boot/Standby/Calibrating/Balancing/Fault五种模式，支持显式calibrate/arm/disarm/reset、驾驶来源/会话/序号和过期撤权语义。
Standby和Fault下step_motor_lifecycle强制调用MotorIO::disable关闭电机功率，禁止上电自动转轮校准。
calibrate仅允许在Standby且后端非Unavailable时触发（NullMotors直接拒绝NotReady），携带当前门控代次启动非阻塞校准；校准期间可被disarm退回Standby或被emergency立即中止并锁存Fault::Emergency，校准失败锁存Fault::Calibration（在非急停锁存且后端非Unavailable时允许reset回Standby以便重试，而arm仍强制完整ready(now)），校准完成后回到Standby保持输出关闭，等待直立且显式arm。
RuntimeConfig要求显式配置正值max_tilt_rad：倒地超倾角时禁止arm/reset，Balancing期间一旦|pitch_rad|>max_tilt_rad立即清零输出、调用disable并锁存Fault::Tilt防飞车。
状态失效、控制无效或时序异常关闭输出并锁存；stop是目标归零，disarm退出校准或平衡，emergency撤销驱动。
真实电机前仍需电源/温度/过流策略与实测倾倒/门控阈值确定。

应用任务独占驱动、滤波、控制和Runtime。通信只提交Request，或调用只撤销安全回调，不直接改Runtime/电机。
EmergencyStop与V4OutputPermit共用单调递增门控代次与单向永久锁存：RX触发先通过`V4OutputPermit::revoke_emergency`在临界区内将`latched_`置真、拉低GPIO12并递增BSP代次，再覆盖通知应用。一旦锁存，直至MCU重启前即使传入最新代次调用`acquire_enable`也会在临界区内原子拒绝（消除先查代次再使能的TOCTOU竞态）。
它绕过普通请求队列与回复额度，TX阻塞不阻塞RX。应用消费后锁存Fault，旧代次管理请求拒绝。
本阶段reset不清软件禁用锁存，只能重启；重启仍默认禁止输出。

固件在任务启动前把GPIO12和六路PWM GPIO置低，不创建PWM外设。GPIO12是公共驱动电源控制，
拉低不保证立即高阻/制动；启动绑带、电源衰减、硬件急停与CPU失效安全尚未验证。
这套软件旁路不是硬件急停，串口丢字节、RX饿死等也不由它保证。

## 7. 协议与调度

ByteTransport只做字节收发；LineProtocol只做组行/解析；RequestSink只做请求接纳。
UART0目前唯一实现，115200/8N1。RX和TX分离，TX唯一普通运行期写者，SDK普通日志在启动前关闭/丢弃；ROM/panic例外。
下行控制始终保持可读ASCII行命令（含`telemetry <off|text|binary>`切换与`emergency`直达旁路）；上行输出按`TelemetryMode`切换：
- `Off`/`Text`模式输出可读文本应答，其中`Text`模式额外输出约1Hz原生诊断行（`CONFIG_ROBOT_V4_READONLY_DIAGNOSTICS`决定启动初始为`Text`或`Off`）。
- `Binary`模式将全部上行帧统一为COBS（`0x00`定界）＋CRC-16/CCITT-FALSE小端数据包，严禁文本换行与二进制字节裸混编：`FastState`（88B线长，50Hz，4400B/s）、`SystemHealth`（48B线长，5Hz，240B/s）、`CommandReply`（42B线长，优先于遥测排空）与`EventNotice`，持续遥测合计4640B/s（约占115200串口容量40.3%）。
正常请求有界入队、预留最终回复额度；TX优先排空`emergency_reply`与`replies`再发遥测。CPU1投递高频`FastState`使用有界非阻塞队列（满队立即丢弃并累加`telemetry_dropped`写入`SystemHealth`，绝不阻塞控制循环）；未标定或未测物理量（如`NullMotors`电流、未接母线电压、未标定车体坐标）通过显式`flags`位保持0，绝不伪装成有效0值。
`TelemetryLinkTracker`按`boot_session`、各主题独立回绕`uint16`序号与设备单调微秒时间戳识别丢包、拒绝乱序/重复并在MCU重启时自动切分新时间段。传输故障/断线不保证远端收到结果，客户端按id/超时处理。

UART RX/TX固定在CPU0，唯一控制所有者任务robot_app固定在CPU1，默认240MHz与`-O2`（`CONFIG_COMPILER_OPTIMIZATION_PERF`）编译，依据Stage B闭环实测耗时（双AS5600+双轴`loopFOC`+`4×ADC1`快拍约`1.11ms`，含BMI160/`0x0B`慢拍约`2.36ms`）按`2ms + 3ms = 5ms`确定性分片预算（`slow_divider=2`、400Hz均值快环与精确200Hz慢环）运行。
每拍快环检查急停锁存、单次读取双AS5600、更新WheelTracker并服务MotorIO；每5ms的3ms慢环拍在同一线程串行读取I²C0上的BMI160、运行滤波/状态组合/请求处理与Runtime::tick，无需跨任务I²C锁。该`2ms + 3ms`配置已通过主机测试与ESP32编译，闭环`5000 us`锁相待重新烧录上板实测验证。
ROBOT_V4_READONLY_DIAGNOSTICS只控制约1Hz输出，不是硬件/模拟切换，默认y；旧sdkconfig保留旧值，需menuconfig核对。成功时间与100ms显示年龄不代表实物安全阈值。
I²C每事务设置5ms超时无重试；允许孤立单tick超期由下一拍吸收尾差以锁住200Hz，连续或跨多tick超期立即让出1 tick并重排程，避免追赶挤占系统。FOC真实电流环单步耗时仍待实机测量。

运行监督每轮接收到无效RobotState、motors_ready=false。status显示不可用状态，不再显示合成健康姿态；arm拒绝。
未来手柄/蓝牙/Wi-Fi只能复用Request边界，不在本轮实现；BTstack共存、授权和负载测试另行开展。

## 8. 构建、来源和验收

BSP来自foc a9491a8快照，保留许可，不修改相邻foc/bluepad32；不引入本机绝对路径构建依赖。
esp_simplefoc固定1.4.2，dependencies.lock记录解析版本；依赖已构建不等于运行FOC。
原foc的defaults与现存sdkconfig不同，未确认实际跑通配置前不迁入其增益/电压/电流限制。

每次变更运行主机CTest与格式检查，共用/固件变更还需ESP32构建；本轮检查PID、诊断输出、LQR选择。
关键测试覆盖单位/方向、采样失败与时间、滤波时序、控制计算、协议分包与安全锁存。
编译和替身测试不替代实物识别、轴向、校准、UART负载、门控电气与实际控制验收。
