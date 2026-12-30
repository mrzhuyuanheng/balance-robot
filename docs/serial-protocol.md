# 初始串口协议

UART0、115200、8N1，无流控。设备回显默认关闭，需要时启用终端本地回显。
每行最多127个字符，LF/CR/CRLF结束；支持退格和DEL。空行忽略。
超长行全部丢弃到换行，返回 `line_too_long`，不会执行尾部片段。
首版针对ASCII行命令，控制字符和非ASCII字节不参与命令内容。

## 命令

| 命令 | 行为 |
|---|---|
| help | 输出命令帮助 |
| status | 当前模式、就绪、驾驶权、目标和故障 |
| acquire | 申请驾驶权；已有来源时返回busy |
| release | 仅所有者可释放驾驶权并清零目标 |
| drive `<speed_mps>` `<yaw_rate_radps>` | 更新目标，续租；要求已取得驾驶权 |
| stop | 目标立即归零、撤销驾驶权，健康平衡继续 |
| set `<param>` `<val>` | 仅在standby态更新调参项（pitch_offset、max_tilt、torque_limit、pitch_kp/kd、speed_kp/ki、yaw_kp、max_pitch、max_i_pitch、lqr_k0..k3）；跨策略或运行态拒绝 |
| telemetry `<off|text|binary>` | 切换上行遥测与应答编码模式（待机/校准/平衡/故障态均可切换，不续租、不改变电机状态） |
| calibrate | 在待机态显式请求电机校准；NullMotors拒绝not_ready，校准完成后回standby保持输出关闭 |
| arm | 就绪且倾角在max_tilt_rad内时从待机申请进入平衡；清除旧驾驶目标 |
| disarm | 退出校准或平衡并禁用输出；不能绕过故障锁存 |
| emergency | ESP32中独立撤销GPIO12许可并锁存，中止校准或平衡，绕过普通队列/回复额度；不是硬件急停 |
| reset | 普通核心故障（如直立恢复后的tilt等）恢复至standby；Fault::Calibration在非急停锁存且后端可用时也可reset回standby以便重试；本批ESP32软件emergency锁存不可reset，须重启 |

速度单位m/s，偏航角速度rad/s。拒绝NaN、Inf、超范围和额外参数。
V4诊断装配的两项目标上限均为零，取得驾驶权后发送 drive（包括 0 0）也会被拒绝；PID/LQR未配置，Runtime状态无效，motor ready恒false。测试夹具中的速度限制仅为合成值，不用于实车。租约5秒是本次串口会话管理时间。
持续控制时定期发送drive，即使摇杆未变化。status不续租。
过期后必须重新acquire；迟到drive不能恢复驾驶权。

## 应答

UART接入任务自动分配本次启动内递增的请求编号。下例为主机演示的 drive 应答，不代表 V4 允许驾驶。

```text
accepted id=4
result id=4 applied reason=ok mode=standby ready=0 owner=serial session=1 speed=0.2000 yaw_rate=0.0000 output=disabled fault=none telemetry=text
```

accepted仅表示解析通过且成功入队。最终result表示应用层处理结果。
ESP32的accepted由TX在预留最终result前发送，可能已晚于业务执行；不是实时入队时刻。
applied表示目标或状态已写入，不表示实际电机已经跟随。
入队失败会尝试发送 `result id=... rejected reason=busy`，不会先返回accepted。
解析错误/busy通知使用有界最佳努力队列；拥塞时可丢失，不得在客户端假设无应答即执行成功。
正常已入队命令仍预留最终result额度，不能静默丢失。
多个请求的accepted和result可交错，按id关联，不依赖输出行的相邻关系。

```text
accepted id=2
result id=2 rejected reason=not_ready mode=standby ready=0 owner=none session=0 speed=0.0000 yaw_rate=0.0000 output=disabled fault=none telemetry=text
```

arm在V4硬件诊断装配中始终返回not_ready：车体状态无效、PID/LQR未配置且NullMotors永不ready。这是有意的输出许可检查。

| reason | 含义 |
|---|---|
| ok | 应用成功 |
| invalid_command | 未知命令、参数个数或格式错误 |
| invalid_argument | 数值越界或无效来源/会话 |
| not_owner | 当前会话无驾驶权 |
| busy | 驾驶权被占用，或接入队列/结果额度已满 |
| stale | 指令过期、未来时间或序号不递增 |
| not_ready | 状态、控制器、电机或周期未就绪 |
| faulted | 故障锁存，需先解除原因再reset |
| invalid_mode | 当前模式不允许此操作 |
| line_too_long | 整行超长，未执行 |

ESP32的emergency在RX解析后先触发只撤销锁存，再覆盖独立通知邮箱；即使普通请求队列与回复额度满也生效。
重复emergency可合并，应用仅保证最后邮箱请求的result（不先发送accepted）；实际禁用不等待应答。
普通管理请求携带提交代次，旧代次拒绝stale；锁存后除help/status/telemetry/emergency外拒绝faulted（保留`telemetry text|off`使紧急停机后终端可随时退回可读文本）。
UART发送阻塞不阻塞RX，但串口溢出丢字节、RX无法调度、CPU/电源失效不受此机制保证。
本批门控无恢复/供能入口；独立硬件联锁、校准可撤销和电气关断时序需在真实驱动前完成。
启动阶段ESP-IDF/ROM日志先于应用协议出现；程序应从event行之后解析。

## V4只读诊断

BMI160、AS5600和互补滤波在V4固件启动时始终运行；CONFIG_ROBOT_V4_READONLY_DIAGNOSTICS仅控制是否约1Hz输出diag行，不是订阅命令。
accel_mps2 / gyro_radps为原生轴（200Hz配置）；m0_rad/m1_rad为单圈角度，m0_radps/m1_radps为1kHz展开追踪的一阶低通轮速（rad/s，静止归零）；buses 仅表示两条总线创建成功。m0_endpoint/m1_endpoint 表示端点注册，不能证明编码器在线。当前 imu_endpoint 还包含 BMI160 初始化检查，失败时需同时排查端点与芯片配置。
imu_us/m0_us/m1_us是最近成功事务完成时刻。
*_valid结合本次读取成功与TX格式化时的年龄计算（100ms显示阈值，不是实车安全限值）。无data-ready不刷新时间。
*_errors累计读取/初始化不可用次数，magnet status为0x20表示磁场有效。
physical_outputs=disabled表示程序没有使能/PWM输出路径，不是物理测量结果。
status不再展示静止模拟RobotState，而显示无效/未就绪车体状态；diag姿态仍是native轴、未校准，不能误认为可控车辆姿态。

运行期普通SDK日志已在协议启动前关闭并重定向至丢弃回调，避免I²C错误从应用任务同步写UART0。设备错误仍通过diag计数暴露；ROM/panic输出不在普通协议保证内。

valid是格式化时刻的判断，不是客户端收到时的实时保证；TX等待和线路延迟会增加年龄，客户端须结合时间戳与接收间隔处理。


当前固件传输边界为core的ByteTransport/LineProtocol/TelemetryDecoder和drivers的UartTransport。字节读取返回错误表示流不连续；RX必须重置当前未完成行，禁止错误前后字节拼成命令。
UART仍是当前唯一固件实现。换成内存/无线传输时复用同一LineProtocol与RequestSink，不让通用解析层包含UART/FreeRTOS头文件。

## 紧凑二进制遥测模式（`telemetry binary`）

当客户端发送 `telemetry binary` 后，下行命令仍使用上述 ASCII 行协议（包括 `emergency` 与 `telemetry text` / `telemetry off`），上行全部数据包（含本次切换的 `accepted`/`result` 应答、后续遥测与异步通知）统一封装为 **COBS（末尾单字节 `0x00` 定界）+ 小端编码 + CRC-16/CCITT-FALSE（`poly=0x1021, init=0xFFFF`）**，避免裸文本 `\n` 与二进制载荷中的 `0x0A` 相互污染。

- 公共包头（16B）：`version(u8=1)`、`topic(u8)`、`flags(u8)`、`payload_length(u8)`、`boot_session(u16)`、`sequence(u16)`、`timestamp_us(u64)`。
- 四个主题与线长预算（115200 8N1 理论上限 11,520 B/s）：
  - `FastState`（`0x01`，68B 载荷 → **88B 线长**，固件默认 50 Hz = 4,400 B/s）：含 `imu_age_us`、`encoder_age_us`、三轴加速度、三轴角速度、roll/pitch、双轮角度与角速度、估计位移与车速、左右轮指令力矩（`0.1 mN·m` `i16`）与反馈 `Iq`（`1 mA` `i16`）。`flags` 显式区分 `kImuValid`、`kAttitudeValid`、`kBodyCalibrated`、`kM0Valid`、`kM1Valid`、`kVehicleStateValid`、`kControlEnabled`、`kMotorCurrentValid`；当前 V4 只读装配中 `kBodyCalibrated`、`kVehicleStateValid`、`kMotorCurrentValid` 诚实保持 `0`。
  - `SystemHealth`（`0x02`，28B 载荷 → **48B 线长**，固件默认 5 Hz = 240 B/s）：含运行模式、故障码、驾驶源、校准状态、双编码器磁场状态、母线电压（`kBusVoltageValid=0`）、目标车速/偏航、平衡零点偏置、慢环周期微秒、各传感器累计错误以及 CPU1 非阻塞入队满丢弃计数 `telemetry_dropped`。50 Hz 快帧 + 5 Hz 系统帧合计 **4,640 B/s（约占 115200 串口 40.3%）**。
  - `CommandReply`（`0x03`，22B 载荷 → **42B 线长**）：承载二进制模式下的 `accepted`（`kFinalResult=0`）与最终 `result`（`kFinalResult=1`），TX 任务始终优先于遥测队列发送。
  - `EventNotice`（`0x04`，0..128B 载荷）：承载二进制模式下的 RX 行溢出/解析拒绝与帮助摘要。
- 链路恢复与重启分段：接收端使用 `TelemetryDecoder` 逐字节流式解码（任意分片、粘包或单帧 CRC/COBS 损坏后在下一个 `0x00` 边界立即恢复同步），并通过 `TelemetryLinkTracker` 按 `boot_session`、各主题独立回绕 `u16` 序号及单调时间戳统计丢包、拒绝乱序/重复并在 MCU 重启时切分新时间轴分段。
