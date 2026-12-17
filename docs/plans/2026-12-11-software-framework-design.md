# 二轮平衡车软件设计

更新：2026-12-15。目标硬件仅 DengFOC V4、BMI160、双 AS5600、2208直驱电机。
当前：硬件只读诊断、互补姿态滤波和纯C++控制计算；没有真实电机输出或实车平衡验证。
本文件维护当前设计；完成情况以 `docs/implementation-status.md` 为准。历史方案见Git与discussion。

## 1. 结构：四个组件

| 组件 | 职责 | 依赖边界 |
|---|---|---|
| dengfoc_v4 | foc a9491a8的BSP原样快照：引脚、公共门控、双I²C | ESP-IDF；保留LICENSE/NOTICE |
| robot_drivers | Bmi160、As5600、单设备I²C寄存器适配、UART字节收发、V4资源入口 | BSP/IDF与core接口；不依赖app |
| robot_core | SI数据、滤波、状态组合、PID/LQR、运行监督、驾驶权、文本协议 | 纯C++17，不含ESP-IDF/FreeRTOS头 |
| robot_app | 唯一应用对象、周期/请求编排、独立RX/TX、值快照 | 装配core和drivers |

main只调用start_app。小职责以文件分开，不再各建只有一两个头文件的IDF组件。
生产固件不含DemoRobot。主机静止模拟装配位于tools/support，只用于robot_demo和行为测试。
不引入插件注册、工厂、动态驱动选择或尚未实现的设备类。

## 2. 通用头文件和具体实现

| 通用接口 | 约定 | 当前实现 |
|---|---|---|
| imu.hpp / ImuReader | initialize、read；返回SI ImuSample、成功接收时间、valid | robot_drivers/Bmi160；不实现其他IMU |
| attitude_filter.hpp / AttitudeFilter | reset、update(ImuSample)；输出Attitude | ComplementaryFilter；不写Kalman占位类 |
| controller.hpp / Controller | ready、reset、step(RobotState, MotionReference, dt) | 独立pid_controller.cpp和lqr_controller.cpp |
| transport.hpp / ByteTransport | 有界read；完整帧write（TX可等待） | UartTransport；主机测试用MemoryTransport |
| line_protocol.hpp / LineProtocol | 按字节组行/解析，提交RequestSink | 与UART/RTOS无关；可由其他传输复用 |
| motors.hpp / MotorIO | ready、feedback、write、service | NullMotors无输出；真实FOC待接 |

不处处增加virtual：StateEstimator为一个具体状态组合器，板级为明确V4Board。
RegisterIO仅表示一个设备的寄存器端点，不存在数字设备槽位/全局注册表。
Bmi160/As5600分别只了解自身寄存器；滤波不知道硬件，控制不知道UART或FOC对象。

## 3. 数据链与单位

目标控制链为：BMI160 → 零偏/车体坐标 → 姿态滤波 → 状态组合（加轮反馈） → PID/LQR → 转矩分配 → FOC。
**当前固件仅接通原生IMU→互补滤波→诊断快照；没有把诊断姿态注入车辆控制。**

使用m、s、rad、m/s²、rad/s、N·m、A、V；所有本地时间为单调微秒。
ImuSample默认是传感器原生轴，成功事务完成后记录接收时间，不声称硬件同步采样时间。
Attitude输出roll/pitch、pitch_rate、gyro yaw_rate，不提供无漂移绝对yaw。
WheelFeedback要求调用方归一左右轮方向，角度是展开角，速度rad/s。
RobotState必须是校准后车体坐标；位移m、速度m/s、俯仰rad及角速度rad/s。
诊断的单圈编码器读数不能直接当作展开轮反馈。无效或陈旧数据不能被查询时间重新盖章为有效。

## 4. BMI160与滤波

Bmi160仅通过借用的单设备RegisterIO访问I²C0/0x69。初始化检查chip ID、复位、PMU，显式设置并回读
±2g、±1000°/s、100Hz和正常带宽；无自动零偏校准。read检查data-ready并读取数据块。
未就绪保留原成功时间；读错立即invalid并累计错误；初始化失败保持不可用。无无限重试。
AS5600各在总线0/1的0x36，读取磁场状态和单圈角度，失败保留成功时间。

ComplementaryFilter首次有效样本以重力倾角初始化；后续用样本时间差计算dt与alpha=tau/(tau+dt)。
重复时间戳不积分；时间倒退、过大间隔、非有限输入、零重力向量与无效配置返回invalid，随后健康样本重建状态。
roll使用最短角差避免±pi跳变。当前是平衡车附近的小角度体轴速率近似，不是完整三维姿态解算。
诊断配置tau=0.5s、最大间隔0.1s，仅为可配置诊断算法参数，不是实车整定结论。
后续卡尔曼滤波只需新增AttitudeFilter实现，复用同一输入输出；现在不增加空框架。

StateEstimator将Attitude与归一轮反馈组合成RobotState：v=r(ωL+ωR)/2，x以第一次健康轮角为原点。
半径必须显式configured且有限正值；无效输入不建立原点。样本年龄/坐标/对齐由调用方检查。
目前只在主机验证计算，固件未确认有效半径、坐标/零偏和轮符号，因此不调用它生成可控状态。

## 5. PID、LQR与输出

PID采用速度PI→目标倾角、姿态PD→共同转矩、偏航速率P→差动转矩，姿态阻尼直接使用角速度。
LQR保留四状态零纵向参考反馈；K需模型确定，不支持未实现的移动参考/积分跟踪。
两个算法各自配置、各自实现，共用Controller。menuconfig在启动时选择PID或LQR，不在线热切换。
当前两种配置均configured=false；没有猜增益/限值。选择LQR不代表模型/实物控制已经完成。

分配为left=common-differential、right=common+differential，共同量优先，差动受余量限制。
电机边界仍为N·m。真实FOC需Kt与Iq定义/符号/有效限幅一致，不能把N·m直接当作A或V。
本轮保留NullMotors永不ready，无电机/PWM/电流对象，不执行校准或输出。

## 6. 状态、安全与所有权

Runtime保留Boot/Standby/Balancing/Fault、显式arm/disarm/reset、驾驶来源/会话/序号和过期撤权语义。
状态失效、控制无效或时序异常关闭输出并锁存；stop是目标归零，disarm退出平衡，emergency撤销驱动。
真实电机前仍需跌倒/电源/温度/过流策略、校准可中止与恢复许可，阈值实测确定。

应用任务独占驱动、滤波、控制和Runtime。通信只提交Request，或调用只撤销安全回调，不直接改Runtime/电机。
EmergencyStop为原子只撤销锁存，无恢复/enable API；RX触发先撤销板级门控，再覆盖通知应用。
它绕过普通请求队列与回复额度，TX阻塞不阻塞RX。应用消费后锁存Fault，旧代次管理请求拒绝。
本阶段reset不清软件禁用锁存，只能重启；重启仍默认禁止输出。真实enable必须在板级原子校验许可，不依赖先检查后执行。

固件在任务启动前把GPIO12和六路PWM GPIO置低，不创建PWM外设。GPIO12是公共驱动电源控制，
拉低不保证立即高阻/制动；启动绑带、电源衰减、硬件急停与CPU失效安全尚未验证。
这套软件旁路不是硬件急停，串口丢字节、RX饿死等也不由它保证。

## 7. 协议与调度

ByteTransport只做字节收发；LineProtocol只做组行/解析；RequestSink只做请求接纳。
UART0目前唯一实现，115200/8N1。RX和TX分离，TX唯一普通运行期写者，SDK普通日志在启动前关闭/丢弃；ROM/panic例外。
正常请求有界入队、预留最终回复额度；TX输出accepted/result。busy和解析错误通知最佳努力，饱和可丢；
emergency独立覆盖邮箱，只保证最后事件的回复。传输故障/断线不保证远端收到结果，客户端按id/超时处理。
快照按值复制到覆盖邮箱，不让TX访问传感器或控制对象。协议/诊断格式化在core，可主机测试。

硬件应用总是初始化BMI160/两编码器并按10ms诊断节奏轮询。ROBOT_V4_READONLY_DIAGNOSTICS只控制约1Hz输出，
不是硬件/模拟切换，默认y；旧sdkconfig保留旧值，需menuconfig核对。成功时间与100ms显示年龄不代表实物安全阈值。
I²C每事务设置5ms超时无重试；轮询超期主动让出tick、重排程，避免追赶挤占RX。FOC真实多速率调度仍待测量。

运行监督每轮接收到无效RobotState、motors_ready=false。status显示不可用状态，不再显示合成健康姿态；arm拒绝。
未来手柄/蓝牙/Wi-Fi只能复用Request边界，不在本轮实现；BTstack共存、授权和负载测试另行开展。

## 8. 构建、来源和验收

BSP来自foc a9491a8快照，保留许可，不修改相邻foc/bluepad32；不引入本机绝对路径构建依赖。
esp_simplefoc固定1.4.2，dependencies.lock记录解析版本；依赖已构建不等于运行FOC。
原foc的defaults与现存sdkconfig不同，未确认实际跑通配置前不迁入其增益/电压/电流限制。

每次变更运行主机CTest与格式检查，共用/固件变更还需ESP32构建；本轮检查PID、诊断输出、LQR选择。
关键测试覆盖单位/方向、采样失败与时间、滤波时序、控制计算、协议分包与安全锁存。
编译和替身测试不替代实物识别、轴向、校准、UART负载、门控电气与实际控制验收。
