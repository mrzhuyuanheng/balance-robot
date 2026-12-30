# 初始框架验证记录

日期：2026-12-11。范围：软件骨架、模拟适配与ESP32交叉编译。

## 环境

- 主机：Linux，GNU C++ 11.4.0，C++17。
- ESP-IDF：v5.5.4-1037-g1576525dac（本机现有SDK）。
- ESP32工具链：xtensa-esp-elf GCC 14.2.0，esp-14.2.0_20260121。
- clang-format：19.1.7。
- 初版没有下载或编译esp_simplefoc、Bluepad32或BTstack。

## 执行结果

| 检查 | 结果 |
|---|---|
| 主机配置与编译 | 通过，核心启用-Wall/-Wextra/-Wpedantic/-Werror |
| CTest | 18项通过，0失败 |
| 命令演示 | status、arm、acquire、drive、stop连续执行并关联最终结果 |
| arm默认许可 | 拒绝not_ready，输出保持disabled |
| drive写入/stop | 应答显示speed=0.2000，stop后为0且驾驶权释放 |
| 格式检查 | tools/format.py --check通过 |
| ESP32编译 | 通过，生成balance_robot.bin |
| 镜像大小 | 0x33eb0字节，默认1MiB应用分区剩余80% |

核心测试覆盖驾驶权冲突、会话/序号、租约过期、非有限输入、PID手算结果、
LQR零参考计算、转矩分配、状态转换、未就绪arm拒绝、故障锁存、周期异常、
断线保持平衡、停车撤销驾驶权、无效控制输出、默认模拟输出禁止。
协议测试覆盖解析、无效命令、CRLF/退格、超长整行拒绝及最终应答格式。

最初的9项核心行为测试在空实现上失败，补齐实现后通过。
随后串口测试在空解析/行缓冲上观察到4项失败，再补齐实现后通过。
后续4项集成测试增加了跨模块行为覆盖。

## 编译中修正的配置

最初把CMAKE_CXX_EXTENSIONS=OFF设为全局，影响ESP-IDF内部日志宏编译。
已改为仅用于主机构建，ESP-IDF保留GNU扩展；修正后完整编译通过。

收尾检查还移除了configASSERT中的任务创建和队列发送副作用，避免关闭断言时跳过这些操作。
独立代理审查因任务上下文传递失败未产出报告；本记录不将其记为审查通过。

## 未验证范围

没有烧录或实机串口测试，没有真实IMU/编码器/电流采样/FOC/PWM输出，
没有实际PID/LQR平衡、无线连接、蓝牙/Wi-Fi共存、实时压力或物理故障测试。
编译通过和模拟测试不能替代这些验证。

初版不具备可靠物理急停入口；第一批已新增独立软件禁用，仍未验证电气关断或硬件失效安全，见下节。

## 复现

```sh
cmake -S . -B build-host -DROBOT_HOST_BUILD=ON
cmake --build build-host
ctest --test-dir build-host --output-on-failure
python3 tools/format.py --check
printf 'status\narm\nacquire\ndrive 0.2 0\nstop\n' | build-host/robot_demo
```

```sh
. /path/to/esp-idf/export.sh
idf.py -B build-esp32 build
```


## V4第一批只读接入历史快照（2026-12-14）

以下记录反映12月14日首次接入完成时的结构；当前结构和结果见后续12月15日重构记录。

本节是当前验证，以上为初始框架的历史记录。没有烧录、没有连接开发板、没有执行任何电机动作。

| 检查 | 结果 |
|---|---|
| 主机CTest | 31/31通过（原18项＋新增13项） |
| 格式 | tools/format.py --check通过；保持原始BSP快照不重新格式化 |
| 差异空白 | git diff --check通过 |
| 默认ESP32 | ESP-IDF v5.5.4-1037-g1576525dac构建/链接/分区检查通过，镜像0x36320字节 |
| 只读诊断ESP32 | CONFIG_ROBOT_V4_READONLY_DIAGNOSTICS=y独立配置构建通过，镜像0x3a760字节 |
| BSP来源核对 | src/include/CMake/idf_component/README/LICENSE/NOTICE与foc a9491a8原文件一致；仅新增UPSTREAM说明，未复制组件示例 |
| FOC边界检查 | 生产应用未调用bsp_motor_gate_enable，未创建BLDCMotor/InlineCurrentSense/PWM对象，NullMotors保持不变 |

新增测试覆盖：
- EmergencyStop重复撤销、锁存/代次；旧请求拒绝、锁存后reset拒绝与查询保留。
- 生产QueueRequestSink面对普通队列满和结果额度耗尽仍执行撤销回调/独立覆盖邮箱；正常失败返还额度。
- BMI160 SI单位/负数、AS5600单圈解码和磁场状态；过期/未来时间拒绝、失败不更新成功时间戳、恢复读取。
- ReadonlySensors初始化chip ID、PMU/量程配置回读；无data-ready不制造新样本；传输失败invalid、重新初始化失败清有效标记。
- 真实BSP C代码和ReadonlyBoard在外设替身下验证默认GPIO低、旧BSP代次拒绝、双总线只初始化一次、部分失败不阻止另一总线、初始化失败可重试。

观察到RED后实现/修正：最初安全/解码测试因接口未实现编译失败；传感器重新初始化失败测试发现旧valid未清除，修正后通过。
调度复核补充：只读轮询超期时主动让出一个tick并重新排程，避免高优先级应用追赶旧周期挤占UART RX。
独立审查指出IDF I²C超时会同步发日志并可能与UART协议竞争；应用启动时将普通SDK日志重定向到丢弃函数并关闭级别，故障由只读诊断计数呈现。ROM/panic日志不在此拦截范围。
独立审查另促使强化GPIO测试：初始电平设为未知，并记录/核对输出配置与GPIO12先于PWM的顺序；增加BMI160数据块和单一编码器失败隔离测试。

最终镜像SHA256（日志隔离修正后）：
- 默认：04368e8ad59ad7b26d86cab3ce53362654a3292183f560c0f07a9700e670ce3f
- 诊断：8c27b2983b17f5fa6246d4cf965a17cf832784b56eb261e2e8c26ee997bbd94e

### 不能由这些结果推出的结论

外设替身不模拟真实抢占、电气关断、I²C波形、实际传感器寄存器行为或UART缓冲溢出。
未验证BMI160/AS5600实物识别、轴向、零偏、接线、实际采样时间、断线恢复、最大延迟或电源时序。
软件禁用已在代码中实现，不代表硬件急停、看门狗或GPIO12掉电达到高阻的延迟已经验证。
本批次只读原生坐标未完成安装校准，不可用于实物平衡；没有电流/母线电压采样、Kt或实际控制参数。
当前固件始终初始化V4传感器与互补滤波，但Runtime接收invalid车体状态；PID/LQR未配置与NullMotors使arm仍拒绝。

复现诊断配置见[v4-readonly-bringup.md](v4-readonly-bringup.md)；所有构建命令仅编译，不自动烧录。

独立审查复核确认日志干扰问题已关闭，未发现新的重要/严重生产问题。另修正无data-ready测试，使其先恢复一次成功样本再验证年龄过期；全部31项主机测试、格式与空白检查重新通过。UART端到端阻塞/抢占以及真正物理禁用仍未实测。


## V4简洁结构重构（2026-12-15；当前验证）

- IDF组件从多个按细小头文件拆分的组件收拢为dengfoc_v4、robot_drivers、robot_core、robot_app；core仍按职责保留独立文件。
- 固件主线改为V4硬件诊断：BMI160→互补姿态滤波→只读快照；M0/M1 AS5600分别是独立设备驱动。机器人状态仍invalid、NullMotors仍禁用，PID/LQR均unconfigured。
- 增加ByteTransport、LineProtocol接口测试，确认内存传输和UART复用同一解析器。读错误后重置半帧，防止跨错误拼命令。
- ComplementaryFilter使用真实样本dt；测试重力初始化、非有限输入、重复/倒退时间、超时间隙。StateEstimator拒绝未配置几何/无效姿态，不以坏样本初始化里程原点。
- PID默认ESP32构建、诊断流开启PID独立构建、诊断流开启LQR独立构建均通过。主机CTest 38/38、格式检查与git diff --check通过。无烧录/实物验证。
- 独立审查发现并修正两点：ByteTransport负读后清协议半帧；buses_initialized不再混入设备端点成功状态，diag另列三个端点状态。

结果边界：native轴互补姿态仍未做安装轴/零偏校准；0.5s时间常数与0.1s断点只是诊断配置。未估计真实轮反馈到车辆Runtime；几何未配置、控制参数未配置、无电机驱动输出。ROM/panic日志、UART抢占与设备电气时序未上板验证。


## 精简架构重构附加复核（2026-12-15）

独立审查发现UART读错误可能把错误前后字节拼成命令，已增加LineProtocol.reset_input并在负读时清半帧；对应回归测试覆盖“ar / read error / m\n”不提交arm。
审查发现buses状态误合并设备端点状态，现diag分别报告bus、imu/m0/m1端点；BMI160初始化结果另报imu_init。
复跑主机CTest和PID/LQR ESP32构建，具体结果见本节最终摘要。


最终核验（结构重构完成状态）：主机CTest 38/38通过，`tools/format.py --check`与`git diff --check`通过；ESP-IDF v5.5.4-1037-g1576525dac下默认PID、诊断PID、诊断LQR三种ESP32构建均通过。
| 配置 | 关键选项 | 镜像 |
|---|---|---|
| 本机默认sdkconfig | PID；诊断串流因本机旧sdkconfig保留为关闭 | 0x3b680 |
| 独立诊断PID | 诊断开启，PID | 0x3b730 |
| 独立诊断LQR | 诊断开启，LQR | 0x3b730 |

三种均未烧录。菜单干净默认诊断开启，但已有sdkconfig会覆盖默认值；验证差异见各构建目录下的 `config/sdkconfig.h`。
独立审查复核UART错误清半帧和bus/endpoint状态分离，未发现相关路径新增问题。


## 双速率调度、编码器追踪与校准/倾倒安全架构升级（2026-12-25；当前验证）

- 调度与采样节拍：新增纯C++ `LoopCadence`，将UART RX/TX固定于CPU0、唯一控制所有者 `robot_app` 固定于CPU1（1ms快环 + 5分频200Hz慢环），同一线程串行访问I²C0消除BMI160与M0 AS5600并发争用；BMI160升至200Hz（`0x29`），AS5600在启动/恢复必检`0x0B`磁场状态并在稳定1kHz期间错峰50Hz抽检（避开200Hz慢环同拍），异常后下一拍立即强制重检。
- 编码器单次读取与多圈/轮速追踪：新增纯C++ `AxisTracker` 与 `WheelTracker`，每拍单次读取AS5600喂给诊断、车轮追踪及 `MotorIO::set_encoders`；覆盖`0 ↔ 2π`跨零展开、停轮零增量正常衰减归零（消除上游SimpleFOC `Sensor::getVelocity()` 零速冻结缺陷）、漏采超间隔/大跳变拒绝、双轮最大年龄与跨轴时间戳差（skew）拒绝。
- 校准与倾倒安全状态机：`RuntimeConfig` 新增 `max_tilt_rad`，倒地超角禁止arm/reset，平衡超角立即切断输出并锁存 `Fault::Tilt`；新增 `Mode::Calibrating`、`Action::Calibrate`、`Fault::Calibration`、`MotorIO` 校准/关断接口及 `step_motor_lifecycle`，确保Standby/Fault强制关闭功率，校准可随时被 `disarm` 或 `emergency` 中止，`NullMotors` 保持 `Unavailable` 诚实拒绝校准。
- 传感器预处理与在线调参：新增纯C++ `ImuConditioner`（校验det=+1右手正交轴映射、上电静止陀螺零偏采集、晃动/冲击自动丢弃重采）与 `apply_pitch_offset` 平衡零点微调；扩展协议 `set <param> <val>`（`Action::SetParam`），仅在 `Mode::Standby` 下由 `Runtime` 唯一校验并更新 PID/LQR 增益、`max_tilt_rad`、`wheel_torque_limit_nm` 和 `pitch_offset_rad`，运行/校准/故障态一律拒绝改参。
- 验证结果：全部14项新增行为测试均先观察到RED失败再补齐实现转GREEN；主机CTest **52/52** 通过，`tools/format.py --check`、`git diff --check` 与 `robot_demo` 冒烟执行通过；ESP-IDF v5.5.4-1037-g1576525dac下三种ESP32配置均构建通过：

| 配置 | 关键选项 | 镜像 |
|---|---|---|
| 本机默认sdkconfig (`build-esp32`) | PID；诊断串流因旧sdkconfig为关闭 | 0x3d190 |
| 独立诊断PID (`build-v4-pid`) | 诊断开启，PID | 0x3d270 |
| 独立诊断LQR (`build-v4-lqr`) | 诊断开启，LQR | 0x3d2b0 |

未烧录、未连接开发板或电机；固件中 `ImuMountConfig`、`WheelMountConfig`、`GeometryConfig`、PID/LQR增益与 `max_tilt_rad` 启动默认均保持未配置/`0`，`NullMotors` 保持禁用输出。


## 纯 C++17 二轮倒立摆闭环 SITL 与 PID 物理极性统一（2026-12-25；当前验证）

- PID 物理极性统一：右手系（`x`向前、`y`向左、`z`向上）下车体前倾为 `pitch_rad > 0`，需正的前进轮转矩救车；将 `PidController` 姿态内环统一为 `pitch_kp * (pitch - pitch_ref) + pitch_kd * pitch_rate`，五项增益（`speed_kp/ki`、`pitch_kp/kd`、`yaw_kp`）全部强制非负。
- 纯 C++17 闭环 SITL 与 LQR 求解（仅 `ROBOT_HOST_BUILD=ON` 编译，不进入固件）：新增 `simulation/balance_plant.cpp`（二轮差速倒立摆非线性拉格朗日动力学 1 ms RK4 积分、电机一阶响应与饱和、虚拟六轴 BMI160 比力/安装旋转/零偏/噪声、虚拟双 12-bit AS5600 定子相对跨零量化、Joseph 稳定型离散 DARE LQR 求解器 `design_discrete_lqr`）及 `simulation/sitl_harness.cpp` / `sitl_main.cpp`。
- 闭环测试与全量构建：新增 5 项闭环测试（无控倾倒、PID `+6°` 起立与外力脉冲恢复、LQR `+6°` 起立回归原点、PID 弧线行驶与停车、强外力击倒触发 `Fault::Tilt` 自动切输出）均先观察 RED 失败再转 GREEN；主机 CTest **57/57** 通过，`tools/format.py --check`（已纳入 `simulation/`）与 `git diff --check` 通过；三种 ESP32 配置均构建通过（`build-esp32`: `0x3d260`，`build-v4-pid`: `0x3d330`，`build-v4-lqr`: `0x3d2b0`）。`PlantParams` 为仿真代理值，不作为实车参数或实物验证结论。


## 紧凑二进制遥测协议与无裸混编通道集成（2026-12-28；当前验证）

- 紧凑小端 COBS + CRC16-CCITT 协议（`robot_core/telemetry_protocol.cpp`，纯 C++17，不含 ESP-IDF 头）：定义 16B 公共包头（版本号、`topic`、`flags`、`payload_length`、`boot_session`、每主题回绕 `u16` 序号、设备单调微秒时间戳）、`FastState`（68B 载荷 → **88B 线长**，50 Hz 占 4,400 B/s）、`SystemHealth`（28B 载荷 → **48B 线长**，5 Hz 占 240 B/s，合计 4,640 B/s ≈ 115200 8N1 容量的 40.3%）、`CommandReply`（22B 载荷 → **42B 线长**）与 `EventNotice`；提供逐字节流式 `TelemetryDecoder` 与 `TelemetryLinkTracker`（丢包计数、乱序/重复拒绝、跨 MCU 重启分段）。
- 模式切换、背压与诚实有效位：新增 `telemetry <off|text|binary>`（待机/校准/平衡/故障锁存态均可切换，避免紧急停机后终端锁在二进制流）；CPU0 `robot_tx` 按快照 `telemetry_mode` 原子切换上行编码格式，严禁裸文本与二进制混编，命令应答优先于遥测发送；CPU1 `robot_app` 以有界非阻塞队列投递高频帧（满队立即丢弃并累加 `telemetry_dropped`，绝不阻塞控制线程），未标定/未测量项（`kBodyCalibrated`、`kVehicleStateValid`、`kMotorCurrentValid`、`kBusVoltageValid`）诚实保持 `0`。
- TDD 与全量构建验证：新增 6 项测试（`telemetry.wire_budget_and_roundtrip`、`telemetry.fragmentation_and_coalescing`、`telemetry.corruption_and_resync`、`telemetry.link_drop_reorder_reboot`、`telemetry.sitl_binary_stream`、`core.telemetry_mode_switching`）及协议解析断言，全部先观察 RED 失败再实现转 GREEN；主机 CTest **63/63** 通过，`tools/format.py --check`、`git diff --check` 与 `robot_sitl --bin`（6s 闭环精确导出 28,008B COBS 二进制流）通过；三种 ESP32 配置均构建通过（`build-esp32`: `0x3e8c0`，`build-v4-pid`: `0x3e920`，`build-v4-lqr`: `0x3e8b0`）。未烧录实机，串口高负载实际丢包率待硬件在手后实测。


## PC 端二进制遥测解码、录制回放与三维/多曲线调试台（2026-12-28；当前验证）

- 跨语言逐字节一致编解码与录制（`pc/telemetry_codec.py`、`pc/recorder.py`，仅依赖 Python 3 标准库）：完整镜像 C++ 小端 `FastState`（88B）、`SystemHealth`（48B）、`CommandReply`（42B）与 `EventNotice` 的 COBS + CRC16-CCITT 编解码以及 `TelemetryLinkTracker`（`u16` 序号回绕、丢包计数、乱序拒绝、`boot_session`/时钟回退分段）；对 `kBodyCalibrated=0`、`kVehicleStateValid=0`、`kMotorCurrentValid=0`、`kBusVoltageValid=0` 的未标定/未测量通道在会话与 CSV 导出中诚实输出 `None`/空单元格，绝不伪造 `0.0` SI 测量值。
- 三维与多曲线交互调试台及实时串口桥（`pc/ui_template.py`、`pc/workbench.py`）：提供 `sitl`、`replay`、`live` 三种入口；单文件零外部 CDN 界面支持拖拽三维车体姿态与双轮编码器辐条同步旋转、`0.1×~2.0×` 慢放/逐帧步进、三条跨通道时间轴联动示波器（跨 MCU 重启分段自动断线不插值）；`LiveSerialBridge` 基于 POSIX `termios` 原始字节流实现非阻塞 COBS 解码、`.cobs` 同步落盘与命令下发，回放模式物理关闭命令出口并对 `POST /api/cmd` 返回 `403`。
- TDD 与全量验证：新增 `pc.telemetry_workbench`（含 C++ `robot_sitl --bin` 334 帧双向逐字节重编码一致性、损坏重同步与重启分段、未标定有效位与单文件 HTML/CSV 导出、只读回放 `403` 拦截及 Linux `pty` 伪终端双向实时串口联调）先观察 RED 失败再实现转 GREEN；主机 CTest **64/64** 全部通过，`tools/format.py --check` 与 `git diff --check` 通过。


## 板级单向锁存输出许可与双轴非阻塞 FOC 适配骨架（2026-12-28；当前验证）

- 板级原子输出许可与统一急停代次（`robot_core/include/robot/output_permit.hpp`、`robot_drivers/v4_output_permit.cpp`）：在临界区内统一封装 `dengfoc_v4` 的 `GPIO12` 公共门控与单向永久急停锁存 `latched_`；修复此前 `EmergencyStop` 与底层 BSP 门控初始代次分离的问题，且一旦触发 `revoke_emergency`，直至 MCU 重启前即便传入最新代次调用 `acquire_enable` 也会在临界区内原子失败（消除先查代次再使能的 TOCTOU 窗口）。
- 非阻塞 1 kHz 双轴 FOC 协调器与零二次 I²C 硬件级（`robot_core/foc_motor_adapter.cpp`、`robot_drivers/v4_foc_stage.cpp`）：`FocDriveConfig` 默认全部 `configured=false` 且零参数（不猜任何实物电机常数）；`FocMotorAdapter` 按 1 ms 节拍逐轴执行开环扫角测向、极对数一致性校验与电零点对齐（校准期间绝不同时使能两轴，收到 `disarm`/`emergency` 或编码器丢样本 1 ms 内切电，校准完成回 `Standby` 自动拉低 `GPIO12`），运行期执行 `N·m → Iq` 换算与编码器超龄切电；`V4SimpleFocStage` 将 Arduino/SimpleFOC 头文件严格隔离在 `.cpp` 内部，通过 `CachedEncoderSensor` 喂入 `CPU1` 单次读取的 AS5600 角度（零二次 `i2c_bus` 访问）并采用 `move → loopFOC` 无延迟电流环顺序。生产装配 `app.cpp` 已切换至 `V4OutputPermit`，同时严格保持默认 `NullMotors` 不输出真实电机信号。
- TDD 与全量构建验证：新增 7 项测试（`board.permit_atomic_gate`、`board.permit_permanent_latch`、`foc.unconfigured_and_bad_stage`、`foc.nonblocking_dual_axis_calibration`、`foc.instant_abort_disarm_and_emergency`、`foc.calibration_faults_rotor_stall_and_encoder_drop`、`foc.torque_to_iq_and_stale_encoder_cutoff`）全部先观察 RED 失败再实现转 GREEN（其间捕获并修复了校准态 `write({})` 误关电源许可的边界）；主机 CTest **71/71** 全部通过，`tools/format.py --check` 与 `git diff --check` 通过；三种 ESP32 配置均编译链接通过（`build-esp32`: `0x3eb60`，`build-v4-pid`: `0x3ebb0`，`build-v4-lqr`: `0x3eb40`）。尚未上板接电机实测电流环耗时或门控掉电波形。


## 实板首轮 USB 只读上电、42 分钟静止基线与 200Hz/50Hz 时序锁定（2026-12-29；当前验证）

- 硬件与安全边界：真实 DengFOC V4 板通过 Tailscale RFC2217 远程连接验证（`ESP32-D0WD-V3 revision v3.1`、40 MHz 晶振、检测到 **8 MB SPI Flash `8192k`**、`MAC f8:b3:b7:aa:d9:f8`）；全程仅 **USB 供电、未接 12V**，`NullMotors` 禁用物理输出。`status` 返回 `mode=standby ready=0 output=disabled`，`arm` 返回 `rejected reason=not_ready`，二进制遥测诚实保持 `body_calibrated=0`、`vehicle_state_valid=0`、`motor_current_valid=0`、`bus_voltage_valid=0`。
- 工具修复与远程烧录：`pc/workbench.py` 在打开 `rfc2217://` 前清零 `dtr/rts`（避免 `esp_rfc2217_server` 收到 `SET_CONTROL_DTR_ON` 误入下载模式）、省略 `write_timeout` 并增加启动后重试 `telemetry binary`（`2b35713`）；新增 `tools/flash_rfc2217.py`（可配置 `--network-timeout` 默认 12 s 与 `esptool` 同步超时），适配高延迟 `DERP(lax/sfo)` 约 363–506 ms RTT。
- 42 分钟静止传感器噪声与漂移基线（修复前 160 MHz Debug 固件，样本 `57,344` 条 `FastState` + `5,735` 条 `SystemHealth`，持续 `2523.09 s`，`63,080` 包零 CRC/零丢包/零 I²C 错误）：
  - BMI160：`accel_x = -0.1155 ± 0.0144 m/s²`，`accel_y = +0.1006 ± 0.0137 m/s²`，`accel_z = +9.4320 ± 0.0181 m/s²`，`|accel| = 9.4332 ± 0.0181 m/s²`（范围 `[9.3599, 9.5171]`，位于 `default_imu_bias_config` `[8.5, 11.0]` 内）。
  - BMI160 陀螺仪（原生未校准）：`gyro_x = -0.00776 ± 0.00127 rad/s`，`gyro_y = -0.00791 ± 0.00111 rad/s`，`gyro_z = +0.00103 ± 0.00105 rad/s`，60 s 均值标准差 `< 0.0001 rad/s`，最大 `|gyro| = 0.01437 rad/s`（限值 `0.15`），峰峰值 `0.01224 rad/s`（限值 `0.08`）。
  - 双 AS5600：`m0/m1` 磁体状态全部为 `0x27`（健康），静态峰峰值抖动均为 `1.00 LSB`（`0.001534 rad`）；经 `WheelTracker` 滤波后产生最高 `±0.0903 rad/s` 量化脉冲，但全局均值趋零（`m0 = -0.000002`、`m1 = +0.000007 rad/s`）。
- 实板控制周期诊断与三阶段实测对比：

| 阶段 | 配置 | `slow_dt_us` | `FastState` 周期 / 频率 | `imu_age_us` | `encoder_age_us` | 错包 / I²C 错 |
|---|---|---:|---:|---:|---:|---:|
| 优化前 | 160 MHz Debug、`1ms×5`、超期即让出 tick | `11000` (5735/5735) | `44000 us` / `22.73 Hz` | `84..88` | `1167..1218` | `0 / 0` |
| 中间验证 | 240 MHz `-O2`、`1ms×5`、单拍容错 | `5461` (35/36), `6543` (1/36) | `24000 us` / `41.66 Hz` | `96..97` | `976..1056` | `0 / 0` |
| 最终锁定 | 240 MHz `-O2`、`3×1ms+1×2ms=5ms`、50Hz 抽检落在 2ms 慢拍 | **`5000` (41/41)** | **`20000 us` / `50.00 Hz`** (400/401) | **`69..73`** | **`1156..1226`** | **`0 / 0`** |

- 待加固观察：在连续复位烧录后首次冷/热启动期间曾捕获 1 次 `imu_endpoint_init=false`、`imu_chip_init=false`、`imu_failures=1`（再次干净复位后恢复 `imu_chip_init=true`、`imu_failures=0`），后续建议在 `Bmi160::initialize()` 或启动阶段补充有界重试与 I²C0 总线恢复检查。
- 最终三套 ESP32 固件构建（240 MHz + `CONFIG_COMPILER_OPTIMIZATION_PERF=y`）：`build-esp32`: `0x3b5e0`（243,168 B），`build-v4-pid`: `0x3b5e0`（243,168 B），`build-v4-lqr`: `0x3b590`（243,088 B），最小 1 MiB 应用分区剩余 77%；主机 CTest **71/71**、`tools/format.py --check` 与 `git diff --check` 通过。
- 仍未验证范围：实物车体/IMU 轴向与左右轮正反转方向核对、12V 供电与电机极对数/Kt 标定、真实电流环 FOC 耗时与门控掉电波形、实车自平衡控制。


## 实车 IMU 车体坐标映射、左右轮极性标定与零偏校准实测（2026-12-29；当前验证）

- 4 组实车动作反算（USB 供电、未接 12V，选定 **logo 面朝后 `-X`**）：
  - `ImuMountConfig v4_imu_mount{true, {0, 1, 2}, {-1, -1, 1}}`（绕 `+Z` 旋转 180°，`det = +1`）：直立静止 `roll = -0.06°`、`pitch = -2.61°`；车头前倾 `pitch = +30.31°`、峰值 `gyro_y = +1.02 rad/s`、`roll = -0.39°`；向左歪斜 `roll = -35.49°`、峰值 `gyro_x = -0.90 rad/s`。
  - `WheelMountConfig v4_wheel_mount{true, 0, 1, -1, 1, 25000, 5000}`：仅拨左轮向前时 `M0` 减小 `-4.16 rad`（`dL = +4.16 rad`、`dR = +0.05 rad`）；仅拨右轮向前时 `M1` 增大 `+6.99 rad`（`dL = -0.02 rad`、`dR = +6.99 rad`）；与车头前倾瞬间双轮相对角变化交叉一致。
- BMI160 启动加固：`Application::initialize()` 在 `imu_endpoint` 成功后对 `bmi160_.initialize()` 增加有界 3 次重试（间隔 20 ms）。
- 实板烧录后验证（`build-v4-pid` `--app-only`，抓包 `32,309 B` / `366` 包，零 CRC/零丢包/零 I²C 错）：`first_sys_bias_cal=false` → **`last_sys_bias_cal=true`（`imu_bias_calibrated=true`、`body_calibrated=true`）**；去零偏后静止体轴陀螺仪 `(+0.00041, -0.00176, -0.00163) rad/s`，直立 `accel = (+0.0401, -0.0144, +9.4403) m/s²`、`roll = -0.0056 rad`、`pitch = -0.0082 rad`；`slow_dt_us = 5000`（34/34），`FastState = 20000 us` / **`50.00 Hz`**（322/330），`imu_age_us = 126..163 us`，`encoder_age_us = 1190..1323 us`，`m0/m1_magnet_status = 0x27`，`telemetry_dropped = 0`。`vehicle_state_valid=false`、`motor_current_valid=false`、`bus_voltage_valid=false` 保持诚实未启用。
- 三套 240 MHz `-O2` 固件构建大小：`build-esp32` / `build-v4-pid`: `0x3b590`（243,088 B），`build-v4-lqr`: `0x3b550`（243,024 B）；主机 CTest **71/71**、`tools/format.py --check`、`git diff --check` 通过。
- 仍未验证范围：实际轮胎外径（`GeometryConfig` 仍 `configured=false`）、12V 供电与电机极对数/Kt 标定、真实 FOC 电流环耗时与门控掉电波形、PID/LQR 实车自平衡。


## 标称 65.5 mm 轮径启用 `StateEstimator` 与 I²C 读后时间戳修复（2026-12-29；当前验证）

- 整车规格与几何参数：按用户提供的整车规格（`12 V`、`170×65.5×88 mm`、`392 g`、标称轮径 `65.5 mm`），在 `app.cpp` 启用 `GeometryConfig v4_geometry{true, 0.03275f}`。
- 实板捕获并修复的时间戳 Bug：首次启用后实板抓包发现 `vehicle_state_valid=false`，定位到 `application_task()` 在 `service_fast()` 读取双 AS5600 **之前**采样 `now`，导致 `m0/m1.captured_us > now` 恒触发 `WheelTracker::feedback()` 的未来时间戳拒绝；修复为 `motors_.service(now_us())` 及 `tick_slow()` 在 `bmi160_.read()` 之后采样 `eval_now = now_us()` 统一驱动 IMU 新鲜度、`motors_.feedback()`、`wheels_.feedback()` 与 `step_motor_lifecycle()`。
- 修复后实板验证（`build-v4-pid` `--app-only`，抓包 `30,114 B` / `324` 包，零 CRC/零丢包/零 I²C 错）：`first_vehicle_state_valid=false` → **`last_vehicle_state_valid=true`**，`imu_bias_calibrated=true`，`body_calibrated=true`，`position_m=0.0`，`speed_mps=0.0`，`roll=-0.00952 rad`，`pitch=-0.00992 rad`，`gyro=(+0.00125, +0.00051, +0.00099) rad/s`；`slow_dt_us=5000`（29/30，1×`5003`），`FastState=20000 us` / **`50.00 Hz`**，`m0/m1_magnet_status=0x27`，`telemetry_dropped=0`；`control_enabled=false`、`motor_current_valid=false`、`bus_voltage_valid=false` 保持诚实禁用。
- 三套 240 MHz `-O2` 固件构建大小：`build-esp32` / `build-v4-pid`: `0x3b5c0`（243,136 B），`build-v4-lqr`: `0x3b560`（243,040 B）；主机 CTest **71/71**、`tools/format.py --check`、`git diff --check` 通过。
- 仍未验证范围：桌面实推复核滚动半径精度、12V 供电与电机极对数/Kt/电零点标定、真实 FOC 电流环耗时与门控掉电波形、PID/LQR 实车自平衡。


## 可选架空台架 FOC 校准构建与 USB 供电待机实测（2026-12-29；当前验证）

- 关键修复与隔离开关：
  - `FocMotorAdapter` 新增 `FocCalibrationFailure` 枚举与故障轴/位移诊断、`complete_axis_calibration()` 阻塞对齐后的急停/门控复查以及 `CalStep::AxisStart`（将轴 1 启动推迟至下一拍以取得新鲜时间戳与编码器样本）。
  - `V4SimpleFocStage` 补充 `V4FocAxisDiagnostics`（偏置检查前保存实测 ADC 零点电压）、在 `GPIO12=LOW` 期间执行 `motor.init(); motor.disable();`，并在 `complete_axis_calibration()` 中执行真实 `InlineCurrentSense::driverAlign()`（避免跳过相序/极性校验，同时跳过 `initFOC()` 内重复对齐）。
  - `main/Kconfig.projbuild` 新增默认关闭的 `CONFIG_ROBOT_V4_BENCH_FOC`（`default n`）；开启时仅替换 `NullMotors` 为 `V4SimpleFocStage + FocMotorAdapter`（`3.0 V` 电压/对齐限幅、`0.3 A` 电流限幅、`P=0.5 / I=10.0`、`pole_pairs={7,7}`、`motor_sign={-1,1}`、占位 `Kt=0.05`），PID/LQR 增益与 `max_tilt_rad`/`wheel_torque_limit_nm` 仍保持未配置/`0`，确保 `arm` 持续拒绝 `not_ready`。阻塞对齐后自动重锚定 `LoopCadence`，`robot_app` 任务栈升至 `8192`。
- 主机构建与四套 ESP32 隔离构建：
  - `tools/format.py --check` 与 `git diff --check` 通过；主机 CTest **72/72** 全部通过（1.68 s，含新增 `foc.blocking_stage_complete_fresh_axis1_timing_and_emergency`）。
  - ESP-IDF `v5.5.4-1037-g1576525dac` 四套 240 MHz `-O2` 构建全部通过：
    - `build-esp32`（`# CONFIG_ROBOT_V4_BENCH_FOC is not set`）：`0x3b5c0`（243,136 B，23.2% of 1 MiB）
    - `build-v4-pid`（`# CONFIG_ROBOT_V4_BENCH_FOC is not set`）：`0x3b5c0`（243,136 B，23.2% of 1 MiB）
    - `build-v4-lqr`（`# CONFIG_ROBOT_V4_BENCH_FOC is not set`）：`0x3b570`（243,056 B，23.2% of 1 MiB）
    - `build-v4-bench-foc`（`CONFIG_ROBOT_V4_BENCH_FOC=y`、`CONFIG_ROBOT_V4_READONLY_DIAGNOSTICS=y`、`CONFIG_ROBOT_CONTROLLER_PID=y`）：`0x7b1b0`（504,240 B，48.1% of 1 MiB，剩余 52%）
- 实板 USB 供电待机验证（**12V 电池开关保持关闭，未下发 `calibrate`**）：
  - 经 `tools/flash_rfc2217.py`（`--app-only --network-timeout 25`）烧录 `build-v4-bench-foc`：写入 `504,240 B`（压缩 `280,016 B`），耗时 `83.3 s`，哈希校验通过并复位。
  - 启动输出：`event board=dengfoc_v4 physical_outputs=bench_calibration_only uart=115200`、`Current Driver uses Mcpwm GroupId:0/1`、**`foc_init ok=1 cal=idle m0_off=1.658,1.658 m1_off=1.665,1.665`**。
  - 二进制遥测与安全检查（`3095` 包，`crc_errors=0`，`framing_errors=1` 仅启动切换，`dropped_packets=0`，`out_of_order_packets=0`，`session_resets=0`，`telemetry_dropped=0`）：`buses_init=true`、`imu_endpoint_init=true`、`m0/m1_endpoint_init=true`、`imu_chip_init=true`、`imu_bias_calibrated=true`、`body_calibrated=true`、`vehicle_state_valid=true`、`m0/m1_magnet_status=0x27`、`imu/m0/m1_failures=0`；`mode=standby`、`fault=none`、`calibration=idle`、`motors_ready=false`、`control_enabled=false`、`motor_current_valid=false`、`bus_voltage_valid=false`；`slow_dt_us`（127 帧）：`{4789:1, 4998:1, 4999:31, 5000:68, 5001:26}`；`FastState`（1264 帧）：中位周期 `20000 us`（`50.00 Hz`，1133 次精确 `20000 us`，范围 `20000..21009 us`），`imu_age_us=290..1350`、`encoder_age_us=1291..2613`。
  - 命令检查：`status` → `applied`（上报 `EventNotice`：`foc_stat cal=idle m0_off=1.658,1.658 m1_off=1.665,1.665 fail=0`）；`arm` → `rejected reason=not_ready`（`output_enabled=false`，`mode=standby`）。
- 尚未验证：尚未接入 12V 电池电源，尚未执行 `calibrate` 逐轴对齐，未实测 `driverAlign()` 返回码、电零点、极对数、门控掉电波形、实际 `Kt` 与平衡控制。


## 首次 12V 架空台架双轴 FOC 校准实测（2026-12-29；当前验证）

- 测试条件：`build-v4-bench-foc`（提交 `cb98ddf`，`CONFIG_ROBOT_V4_BENCH_FOC=y`），用户确认双轮悬空、3S 电池 12V 机械开关已开启；仅下发 `calibrate` 与只读 `status`，未下发 `arm`/`drive`。
- 校准过程与耗时：总时长 **`7.74 s`**（`229,823,453 us` → `237,567,585 us`），逐轴低电压对齐（`3.0 V`、`0.3 A` 限幅）期间 `fault=none`、`imu/m0/m1_failures=0`、`session_resets=0`。
  - `M0` 编码器展开跨度：`1.2287 rad`（`2.5188 → 3.0649 rad`）
  - `M1` 编码器展开跨度：`1.0983 rad`（`4.9364 → 5.4134 rad`）
- 实测校准结果（`EventNotice` 原始回报）：
  - **`foc_m0 dir=1 zero=1.0692 align=1 pin=39,36 g=2.0,2.0 off=1.658,1.658`**
  - **`foc_m1 dir=1 zero=4.4163 align=1 pin=35,34 g=2.0,2.0 off=1.665,1.665`**
  - 双轴 `align=1`（相序与极性无需交换或反相，未触发上游 SimpleFOC `CurrentSense.cpp:270` 的 A-B 交换已知缺陷）；`pin=39,36` / `pin=35,34` 与原理图一致，`g=2.0 A/V` 与 `10 mΩ × 50 V/V` 一致。
  - 双轴 `sensor_direction = +1 (CW)`，`zero_electric_angle_rad` 分别为 `M0=1.0692 rad`、`M1=4.4163 rad`，验证 `pole_pairs={7,7}` 与默认容差通过。
- 校准后安全状态与遥测（`12,996` 包，`crc_errors=0`，`dropped_packets=0`，`out_of_order_packets=0`，`telemetry_dropped=0`，`framing_errors=1` 仅启动切换）：
  - `mode=standby`、`calibration=ready`、`motors_ready=true`、`fault=none`；`control_enabled=false`、`motor_current_valid=false`（`GPIO12` 校准完成后自动拉低），`m0/m1_magnet_status=0x27`，`imu/m0/m1_failures=0`。
  - **待修观察**：校准结束执行 `cal_blocked` 重锚定后，`slow_dt_us` 稳定在 `5999..6001 us`（`6 ms`，原为 `5000 us`），原因是 `cadence.seed()` 将相位归零后仍落入当前慢拍的 `2 ms` 延时（多出 1 ms 错相）。后续代码变更中将在 `cal_blocked` 后直接 `continue` 或按快拍延时消除。
- 仍未验证：尚未验证母线电压 ADC（`GPIO13`）、闭环 `Iq` 力矩极性与真实电流波形、`Kt` 参数辨识、门控掉电电气波形以及 PID/LQR 实车自平衡控制。


## 母线电压 ADC（`GPIO13`）、`50 Hz` 锁相优化与 RFC2217 超时修复（2026-12-29；当前验证）

- **改动与根因修复**：
  - `As5600::resync_status_phase()` + `app.cpp` 在 `cal_blocked` 重锚定后重同步 `M0/M1` 的 `0x0B` 抽检相位，并以快拍延时结束当前拍（修复校准后 `6 ms` 错相）。
  - 新增 `V4BusVoltage`（`GPIO13 / ADC2_CH4`，`divider=8.5`，显式拒绝 `ADC_UNIT_1` 以隔离 `esp_simplefoc` 电流采样）。初版在 `binary_tick % 40 == 0` 做 4 次采样，与 `FastState`/`M0 0x0B` 同拍且叠加 `FocMotorAdapter::disable()` 冗余 SVPWM 写入（`imu_age_us ≈ 380 us`），实板在 `seq=10→13` 滑入 `22,000 us` 稳态。
  - 修复：`FocMotorAdapter::disable()` 在未激活时幂等快速返回（仍调用 `permit_.disable()` 防御性拉低 `GPIO12`）；`V4BusVoltage` 改为 2 次均值并错峰至空闲慢拍 `binary_tick % 40 == 1`（5 Hz）。
  - 修复 `tools/flash_rfc2217.py`：`esptool.loader` 在导入时将 `DEFAULT_TIMEOUT=3.0s` 绑定进方法 `__defaults__`，直接改模块属性无效；改为包装 `ESPLoader.command` 强制最小超时下限（实测晚间 `DERP(lax)` RTT `354..1178 ms`、0% 丢包，修复前连续失败，修复后 `505,968 B` 一次烧录成功，`93.8 s`，哈希校验通过）。
- **主机与四套 ESP32 隔离构建**：
  - `tools/format.py --check`、`git diff --check`、`python3 -m py_compile tools/flash_rfc2217.py` 通过；主机 CTest **72/72** 全部通过（含 `resync_status_phase` 回归与幂等 `disable()` 断言）。
  - 四套 240 MHz `-O2` 构建：`build-esp32` / `build-v4-pid`: `0x3dee0`（253,664 B，24.2%，`# CONFIG_ROBOT_V4_BENCH_FOC is not set`），`build-v4-lqr`: `0x3de40`（253,504 B，24.2%，`# CONFIG_ROBOT_V4_BENCH_FOC is not set`），`build-v4-bench-foc`: `0x7b870`（505,968 B，48.3%，`CONFIG_ROBOT_V4_BENCH_FOC=y`）。
- **实板 USB 供电待机实测（12V 机械开关关闭，未下发 `calibrate`）**：
  - `v4_live_bench_vbus2.cobs` 解码（`1,218` 包 → 续采至 `1,933` 包，`crc_errors=0`，`framing_errors=1` 仅启动切换，`dropped_packets=0`，`out_of_order_packets=0`，`session_resets=0`，`telemetry_dropped=0`）：
  - **`slow_dt_us`**：`111 / 111` 全部精确 **`5000 us`**；`SystemHealth` 间距中位数 **`200,000 us`**（`87/110` 精确，范围 `199,514..200,486 us`）。
  - **`FastState`（`1,102` 帧，`seq>=2`）**：**`958` 次精确 `20,000 us`（`50.00 Hz`）**，稳态范围 `19,500..20,486 us`，中位 **`20,000 us`**，彻底消除 `22,000 us` 漂移。
  - **延迟裕量**：`imu_age_us` 中位数从 `380 us` 降至 **`86 us`**；`enc_age_us` 中位数从 `1,330 us` 降至 **`1,041 us`**。
  - **母线电压与安全状态**：`bus_voltage_valid=true`（`111/111`），12V 关断下读得 `4.790..4.888 V`（最近 `4.871 V`，USB-C 5V 经肖特基反灌）；`m0/m1_magnet_status=0x27`，`imu/m0/m1_failures=0`，`body_calibrated=true`，`vehicle_state_valid=true`；`status` 返回 `foc_stat cal=idle m0_off=1.657,1.658 m1_off=1.665,1.665 fail=0`；`arm` 被拒绝 `not_ready`（`output_enabled=false`）。
- 尚未验证：12V 机械开关打开后的实时 3S 电池电压、`calibrate` 后 `5000 us / 50.00 Hz` 锁相验证、架空超低电流闭环 `Iq` 力矩极性与耗时、门控掉电波形、`Kt` 与平衡控制。


## 12V 实板双轴校准锁相与 10.6s 零目标闭环 `foc_current` 实测（2026-12-29；当前验证）

- **Stage A：3S 实时母线电压与校准后 `50.00 Hz` 锁相**：
  - 打开 3S 电池开关后，`GPIO13 / ADC2_CH4` 读数由 USB 反灌 `4.871 V` 稳定跳升至 **`11.832 V`**（对齐脉冲期间最低 `11.790 V`，`bus_voltage_valid=true`）。
  - 执行 `calibrate`（`3.0 V`、`0.3 A` 限幅）一次通过，与首轮电零点逐位一致：
    - `foc_m0 dir=1 zero=1.0692 align=1 pin=39,36 g=2.0,2.0 off=1.657,1.658`
    - `foc_m1 dir=1 zero=4.4163 align=1 pin=35,34 g=2.0,2.0 off=1.665,1.665`
  - `flags=0xFF`（全部 8 项 `SystemHealth` 标志为真），`resync_status_phase()` 彻底消除此前 `6 ms` 错相：校准后 **`238/238` 帧 `FastState` 精确 `20,000 us`（`50.00 Hz`）**，**`23/23` 帧 `SystemHealth` 精确 `200,000 us`（`5.00 Hz`）**，`imu_age_us=95 us`，`enc_age_us=1048..1049 us`，`slow_dt_us=5005..5006 us`。
- **Stage B：`0.000 A` 零目标闭环 `foc_current`（RAM 参数：`max_tilt=0.5, torque_limit=0.005, max_pitch=0.2, 所有 PID 增益=0`）**：
  - 经 Tailscale `DERP(lax)` 连续采集 **`10.649 s`**（`356` 帧 `FastState`、`36` 帧 `SystemHealth`），无故障触发，随后两次 `disarm` 干净退回 `standby`（`control_enabled=false`，`motor_current_valid=false`，`slow_dt_us` 恢复 `4994 us`）。
  - **闭环电流与静止性**：`motor_current_valid=356/356`，`left_iq_a = -0.0134 ± 0.0183 A`（`[-0.0510, +0.0260]`），`right_iq_a = +0.0001 ± 0.0067 A`（`[-0.0150, +0.0170]`）；`m0_speed = [-0.094, +0.094] rad/s`，`m1_speed = [-0.093, +0.091] rad/s`（仅 1-LSB 静止量化）；`bus_voltage_v = 11.824..11.832 V`。
  - **EMI 与链路健康**：20 kHz SVPWM 闭环运行下 **`m0/m1_magnet_status={0x27}`、`imu/m0/m1_failures=0`、`crc_errors=0`、`dropped_packets=0`、`telemetry_dropped=0`**（累计 `16,143` 包）。
  - **关键实时负载实测（优化依据）**：双轴 `loopFOC()` + `4×ADC1` 在 `1 ms` 快拍上叠加双 AS5600 I²C 读取使单拍超出 `1 ms`：`active slow_dt_us` 集中于 **`7,004 us`**（25/36，范围 `6,396..8,000 us`，约 `133..143 Hz`），`FastState` 中位数 **`30,000 us`**（`33.33 Hz`，范围 `28,976..31,624 us`），`imu_age_us` 中位数 **`374 us`**（待机 `95 us`），`enc_age_us` 中位数 **`1,878 us`**（待机 `1,049 us`）。后续应在接非零力矩/平衡前把快拍预算调整至匹配实测耗时（如 `2 ms` 快拍或 `1 kHz` 双轴错峰/异步 I²C）以消除闭环超期。
- 尚未验证：非零闭环 `Iq` 力矩极性（前倾车轮正转验证）、`Fault::Tilt` 实车断电保护、门控掉电波形、实际 `Kt` 参数辨识与 PID/LQR 平衡控制。


## CPU1 `2ms + 3ms = 5ms` 闭环预算升级与 USB 待机实测（2026-12-30；当前验证）

- **升级依据**：基于 Stage B 真实双轴闭环 `foc_current` 实测负载（快拍约 `1.11 ms`、慢拍约 `2.36 ms`，原 `3×1ms+2ms` 调度滑入 `7,004 us`），将 `app.cpp` 调整为 `fast_period_ms=2`、`slow_slice_ms=3`、`slow_divider=2`（`400 Hz` 均值快环 / 精确 `200 Hz` 外环），AS5600 `0x0B` 抽检调整为 `encoder_status_interval=8`、`m0_status_phase=0`、`m1_status_phase=4`（分别落在 `3 ms` 慢拍 `2, 10, 18...` 与 `6, 14, 22...`，`V4BusVoltage` `binary_tick%40==1` 落在空闲慢拍 `4, 84...`）。
- **主机与四套 ESP32 隔离构建**：
  - `tools/format.py --check`、`git diff --check` 通过；主机 CTest **72/72** 全部通过（含新增 `sensor.decimated_status` `(interval=8, phase=0/4)` 初始及 `resync_status_phase()` 回归断言）。
  - 四套 240 MHz `-O2` 构建全部通过且配置隔离不变：
    - `build-esp32` / `build-v4-pid`（`# CONFIG_ROBOT_V4_BENCH_FOC is not set`）：`0x3dee0`（253,664 B，24.2% of 1 MiB）
    - `build-v4-lqr`（`# CONFIG_ROBOT_V4_BENCH_FOC is not set`）：`0x3de40`（253,504 B，24.2% of 1 MiB）
    - `build-v4-bench-foc`（`CONFIG_ROBOT_V4_BENCH_FOC=y`）：`0x7b870`（505,968 B，48.3% of 1 MiB，剩余 52%）
- **实板烧录与 USB 供电待机实测（`37a918b`，12V 机械开关关闭，未下发 `calibrate`）**：
  - 经 `tools/flash_rfc2217.py`（`--app-only`）烧录 `build-v4-bench-foc`：写入 `505,968 B`（压缩 `281,130 B`），耗时 `52.3 s`，哈希校验通过并复位。
  - `v4_live_2ms3ms.cobs` 解码（`152,135 B`，`39.320 s`，`boot_session=1423`，`1,766` 包，`crc_errors=0`，`framing_errors=1` 仅启动切换，`dropped_packets=0`，`out_of_order_packets=0`，`session_resets=0`，`telemetry_dropped=0`）：
    - **`slow_dt_us`**：`159 / 160` 精确 **`5000 us`**（仅启动首帧 `seq=0` 为 `1596 us`）；`SystemHealth` 间距 **`157 / 159` 精确 `200,000 us`（`5.00 Hz`）**，其余两帧为 `199,933 us`（首帧）与 `200,001 us`。
    - **`FastState`（`1,596` 帧，稳态 `idx>=2` 共 `1,593` 间隔）**：**`1,590 / 1,593` 精确 `20,000 us`（`50.00 Hz`）**，范围 `19,882..20,119 us`（仅 `seq=52` 完成零偏校准瞬间出现单次 `+119 / -118 us` 抖动，下一拍立即恢复）；`imu_age_us` 中位 **`85 us`**（稳态 `84..203 us`），`enc_age_us` 中位 **`1,047 us`**（稳态 `1,046..1,165 us`），零序列空洞。
    - **母线电压与安全互锁**：`bus_voltage_valid=160/160`，读得 `4.786..4.875 V`（中位 `4.858 V`，最近 `4.849 V`，确认 12V 关断、仅 USB 反灌）；`mode=standby`、`fault=none`、`calibration=idle`、`motors_ready=false`、`control_enabled=false`、`body_calibrated=true`（`seq>=52`，共 `1,544/1,596`）、`vehicle_state_valid=true`（`1,544/1,596`）、`m0/m1_magnet_status=0x27`、`imu/m0/m1_failures=0`。
    - **命令核验**：`status` → `applied`（`EventNotice`：`foc_stat cal=idle m0_off=1.659,1.659 m1_off=1.666,1.665 fail=0`）；`arm` → `rejected reason=not_ready`（`output_enabled=false`）。
- **尚未验证**：12V 机械开关打开后的 `calibrate` 与 `2ms + 3ms` 闭环 `foc_current` `5000 us / 50.00 Hz` 锁相复测、非零前倾极性（`0.060 A`）与 `Fault::Tilt` 断电保护、门控掉电波形、实际 `Kt` 与 PID/LQR 自平衡控制。


## Stage 1 校准失败诊断与两项修复（2026-12-30；已构建待烧录）

- **实板现象（`build-v4-bench-foc`，`37a918b`，12V 开关开启 `11.832 V`）**：
  - 下发 `calibrate` 后，`M0` 开环扫角正常（`2.6860 → 3.6647 → 2.8455 rad`，`vbus` 最低 `11.794 V`），通过 `RotorNoMove` 与 `PolePairMismatch` 检查；进入 `InlineCurrentSense::driverAlign(3.0f, true)` 后阻塞 `2.224 s` 返回 `0`（`EventNotice`：`foc_fail axis=0 code=6 moved=0.000 align=0,-1 off0=1.66,1.66 off1=1.67,1.67`），安全锁存 `mode=fault`、`fault=calibration`、`GPIO12=LOW`、`slow_dt_us=5000`、`imu/m0/m1_failures=0`、`crc_errors=0`、`dropped_packets=0`。
- **根因定位**：
  1. 启动期零电流偏置在 USB 5V 反灌、`GPIO12=LOW` 下采集，与 12V 导通后的 INA240 共模/偏置存在偏移，叠加 `3.0 V` 对齐电压在 SimpleFOC `alignBLDCDriver()` 的 `1.5f` 相电流比值判据边缘失败；且 `driverAlign()` 失败前可能已改写 `pinA/pinB/pinC/gain`，污染重试。
  2. `Runtime` 的 `Action::Reset` 此前要求完整 `ready(now)`，导致 `bench_foc` 未配置平衡参数时 `Fault::Calibration` 无法通过 `reset` 回 `standby` 重试（死锁至重启）。
- **修复内容**：
  - `robot_core/runtime.cpp`：`Action::Reset` 在 `Fault::Calibration` 且后端非 `Unavailable`（且非急停锁存）时允许清回 `standby` 以便重试，`arm` 仍强制完整 `ready(now)`。
  - `robot_drivers/v4_foc_stage.{hpp,cpp}`：新增 `pin_c` 诊断字段并缓存默认 BSP 引脚/增益；`complete_axis_calibration()` 在 `driverAlign()` 前恢复默认引脚/增益，并在 12V、`GPIO12=HIGH` 与 50% 中心对称零差压 PWM 下（等待 `20 ms` 后采样 `200` 次均值）重测零电流 ADC 偏置并校验 `[0.3, 3.0] V`。
  - `robot_app/app.cpp`：`max_calibration_us` 由 `15 s` 调至 `20 s`；`foc_fail` 增报故障轴 `p=%d,%d,%d` 与三位小数 `off0/off1`。
- **验证结果（本次未烧录，因 12V 机械开关当前保持开启）**：
  - TDD 回归 `core.calibration_fault_reset_retry` 先观察到 RED（`runtime.cpp` 改动前 `reset` 被拒），实现后转 GREEN；`tools/format.py --check`、`git diff --check` 通过；主机 CTest **73/73** 通过（`1.67 s`）。
  - 四套 240 MHz `-O2` 构建均通过且隔离不变：
    - `build-esp32` / `build-v4-pid`（`# CONFIG_ROBOT_V4_BENCH_FOC is not set`）：`0x3def0`（`253,680 B`，`24.2% of 1 MiB`）
    - `build-v4-lqr`（`# CONFIG_ROBOT_V4_BENCH_FOC is not set`）：`0x3de50`（`253,520 B`，`24.2% of 1 MiB`）
    - `build-v4-bench-foc`（`CONFIG_ROBOT_V4_BENCH_FOC=y`）：`0x7ba60`（`506,464 B`，`48.3% of 1 MiB`，剩余 `52%`）
- **待执行**：待用户关闭 3S 12V 开关后核对 `bus_voltage_v` 回落至 `~4.85 V`，烧录 `build-v4-bench-foc` 并恢复 12V 校准、`5,000 us` 闭环锁相与非零力矩极性测试。


## `ab385b2` 12V 校准复测、`2ms + 3ms` 闭环 `5,000 us` 锁相与前倾极性实测（2026-12-30；当前验证）

- **录制文件与链路**：`v4_live_ab385b2.cobs`（`boot_session=29119`，累计 `19,176` 包，`crc_errors=0`，`framing_errors=1` 仅启动切换，`dropped_packets=0`，`out_of_order_packets=0`，`session_resets=0`，`telemetry_dropped=0`，`imu/m0/m1_failures=0`）。
- **烧录与 USB 待机（12V 关闭，未发 `calibrate`）**：
  - `build-v4-bench-foc/balance_robot.bin`（`506,464 B`）写入耗时 `50.5 s`，哈希校验通过并复位。
  - `bus_voltage_valid=133/133`（`4.786..4.871 V`，USB 反灌），`slow_dt_us=5,000`（`132/133`，首帧 `1,637 us`），`FastState` 稳态 `1,215/1,326` 精确 `20,000 us`（范围 `19,982..20,080 us`），`SystemHealth` `123/132` 精确 `200,000 us`（`199,979..200,080 us`）；`status` 返回 `foc_stat cal=idle m0_off=1.658,1.659 m1_off=1.665,1.665 fail=0`，`arm` 返回 `rejected reason=not_ready`。
- **Stage 1：12V 实时偏置重测双轴校准与锁相**：
  - 12V 开启 `11.832 V`（对齐脉冲最低 `11.777 V`），`calibrate` 一次通过，耗时 `~8.245 s`：
    - `foc_m0 dir=1 zero=1.0692 align=1 pin=39,36 g=2.0,2.0 off=1.656,1.656`（较 USB 启动降 `2..3 mV`）
    - `foc_m1 dir=1 zero=4.4163 align=1 pin=35,34 g=2.0,2.0 off=1.664,1.664`（较 USB 启动降 `1 mV`）
  - 校准后锁相：`flags=0xFF`（`60/60`）、`slow_dt_us=5,000`（`60/60`）、`SystemHealth dt=200,000 us`（`59/59`）、`FastState dt=20,000 us`（**`590/590` 零抖动**）、`imu_age=233 us`、`enc_age=1,394 us`。
- **Stage 2：`0.000 A` 零目标闭环 `foc_current`（`12.840 s`，RAM 限值 `max_tilt=0.5, torque_limit=0.005, max_pitch=0.2`）**：
  - **`active slow_dt_us`**：**`64/64` 精确 `5,000 us`**（彻底消除此前 `3×1ms+2ms` 的 `7,004 us` 超期）。
  - `active FastState dt`：`19,950..20,150 us`（中位 **`20,000 us` / `50.00 Hz`**，`643` 帧）；`SystemHealth dt`：`199,950..200,050 us`（`5.00 Hz`）；`imu_age=435 us`（`431..536`），`enc_age=2,059 us`（`2,050..2,186`）。
  - `motor_current_valid=643/643`；**`left_iq_a = +0.0002 ± 0.0029 A`**（`[-0.0070, +0.0190]`，较此前 `-0.0134 A` 零偏降约 67 倍），**`right_iq_a = +0.0022 ± 0.0100 A`**（`[-0.0280, +0.0240]`）；双轮静止（`m0 ∈ [-0.0902, +0.0788]`、`m1 ∈ [-0.0886, +0.0892] rad/s`）；`vbus=11.815..11.832 V`、`mag=0x27`、零错包。
- **Stage 3A：虚拟前倾 `+0.060 A` 极性验证（`pitch_offset=-0.10` → `pitch_rad=+0.0921 rad`，`torque_limit=0.003 N·m`，`pitch_kp=0.05`）**：
  - 受 Tailscale `DERP` 延迟影响，计划 `2 s` 短脉冲实际持续 `6.460 s`（`324` 帧 `FastState`、`32` 帧 `SystemHealth`）。
  - **极性通过**：`left_torque_nm = right_torque_nm = +0.003 N·m` → `M0` 加速 `0 → -63.74 rad/s`（左轮前进）、`M1` 加速 `0 → +64.03 rad/s`（右轮前进）、`speed_mps = +2.0875 m/s`、`position_m = -0.0001 → +6.2869 m`。
  - **高速运转期时序与链路**：`active slow_dt_us = 32/32` 精确 `5,000 us`，`FastState dt = 19,922..20,077 us`（中位 `20,000 us`），`vbus = 11.811..11.832 V`，`mag = 0x27`，`fault = none`，零 I²C/CRC 错。
  - **物理与电流环工程观察**（因此跳过后倾 Stage 3B，避免在 DERP 延迟下再次拉至空载极速）：
    1. `3.0 V` 限压下空载稳态极速约 `63.6 rad/s`（`~607 RPM`），初步反电动势量级 `Ke ≈ 0.04–0.047 V/(rad/s)`；
    2. 加速段（`0..38 rad/s`）`Iq ≈ +0.025..+0.038 A`（保守 `current_pi_i=10.0` 下存在斜坡跟踪误差）；高速段（`> 45 rad/s`，电频率 `> 50 Hz`）受 `400 Hz` FOC 采样/角度滞后与 d/q 耦合影响，`Iq` 升至 `+0.151 / +0.167 A`（实际自平衡轮速一般 `< 15 rad/s` 位于线性低速区）；
    3. 撤电滑行期间 `M0` 约 `0.45 s` 停转并有微小回弹，而 `M1` 自由滑行更久（提醒实物复核左轮是否有轻触支架/线束或机械阻尼差异）。
  - **清理核验**：`disarm` 后下发 `set pitch_offset 0 / pitch_kp 0 / torque_limit 0.005`（`request_id` 17/18/19 均 `applied / ok`），安全回到 `standby`、`pitch_offset_rad=0.0`、`control_enabled=false`、`motor_current_valid=false`。
- **Stage 4：零力矩物理手倾 `Fault::Tilt` 自动断电与直立 `reset` 恢复实测（`max_tilt=0.25 rad ≈ 14.3°`，`pitch_kp=0`）**：
  - 零力矩进入 `balancing`（`left/right_torque=0.0`、`left_iq=-0.007 A`、`right_iq=0.000 A`、`slow_dt_us=5,000`）。
  - 用户用手前倾触发精准单帧切断：`seq=30167`（`pitch_rad=+0.2495 rad / +14.29°`，`control_enabled=true`、`motor_current_valid=true`、`l_iq=-0.002 A`、`r_iq=-0.002 A`）→ **`seq=30168`（`pitch_rad=+0.2566 rad / +14.70°`，`control_enabled=false`、`motor_current_valid=false`、`l_iq=None`、`r_iq=None`）**，峰值倾角 **`+1.1931 rad`（`+68.36°`）**，`SystemHealth` 同步锁存 `mode=fault`、`fault=tilt`、`slow_dt_us=5,000`、`vbus=11.811 V`（累计 **`37,672` 包**，零 CRC / 零丢包 / 零 I²C 错误 / 零 `telemetry_dropped`）。
  - 摆正至 `pitch_rad=-0.0084 rad` 后核验互锁与恢复：`arm`（`request_id=22`）→ **`rejected reason=faulted`**（`mode=fault`、`fault=tilt`、`output_enabled=false`）；`reset`（`request_id=23`）→ **`applied ok`**（`mode=standby`、`fault=none`、`output_enabled=false`）；`set max_tilt 0.5`（`request_id=24`）→ **`applied ok`**（`ready=true`、`mode=standby`、`control_enabled=false`）。
- **尚未验证**：后倾对称极性、电流环 PI 带宽整定、`Kt` 实测辨识、门控掉电电气波形（示波器/硬件层面）以及 PID/LQR 实车自平衡控制。


## 3S `9.5 V` 母线欠压保护、电流环 PI 升级与 USB 实板拦截实测（2026-12-30；当前验证）

- **改动内容**：
  - `robot_core/foc_motor_adapter.{hpp,cpp}`：新增 `FocDriveConfig::min_bus_voltage_v`、`FocCalibrationFailure::BusUnderVoltage (=7)` 及 `set_bus_voltage(v, valid)`；开启时（`>0`）若母线无效/NaN/低于阈值，在 `start_calibration()` 拉高 `GPIO12` 之前即刻拒校，`ready()` 返回 `false`，校准中或运行中跌压则立即关闭双轴与 `permit_`。
  - `robot_app/app.cpp`：`CONFIG_ROBOT_V4_BENCH_FOC=y`（默认仍为 `n` / `NullMotors`）升级为 `voltage_limit_v=6.0`（半母线上限，`align_voltage_v` 保持 `3.0 V`）、`current_limit_a=1.0`、`current_pi_p=2.0`、`current_pi_i=350.0`、`min_bus_voltage_v=9.5`（PID/LQR 增益与运行限值上电仍为 `0`）；`slow_tick` 将 5 Hz `V4BusVoltage` 采样移出遥测模式分支并喂给 `motors_`，`report_foc_transitions()` 在 `Idle → Failed` 同样上报 `foc_fail`。
- **主机 TDD 与四套 ESP32 隔离构建**：
  - 新增 `foc.bus_undervoltage_guard`（先观察到 RED 失败再实现转 GREEN）；`tools/format.py --check`、`git diff --check` 通过；主机 CTest **74/74** 通过（`1.68 s`）。
  - 四套 240 MHz `-O2` 构建全部通过且配置隔离不变：
    - `build-esp32` / `build-v4-pid`（`# CONFIG_ROBOT_V4_BENCH_FOC is not set`）：`0x3df00`（`253,696 B`，`24.2% of 1 MiB`）
    - `build-v4-lqr`（`# CONFIG_ROBOT_V4_BENCH_FOC is not set`）：`0x3dec0`（`253,632 B`，`24.2% of 1 MiB`）
    - `build-v4-bench-foc`（`CONFIG_ROBOT_V4_BENCH_FOC=y`）：`0x7bb20`（`506,656 B`，`48.3% of 1 MiB`，剩余 `52%`）
- **实板烧录与 USB 供电安全实测（`v4_live_balance_prep.cobs`，12V 开关关闭）**：
  - `tools/flash_rfc2217.py --app-only` 写入 `506,656 B`，耗时 `50.3 s`，哈希校验通过并复位。
  - `boot_session=20489`，累计 `7,091` 包（`crc_errors=0`、`framing_errors=1` 仅启动切换、`dropped_packets=0`、`out_of_order_packets=0`、`session_resets=0`、`telemetry_dropped=0`、`imu/m0/m1_failures=0`、`m0/m1_magnet_status=0x27`）：
    - `bus_voltage_valid=644/644`（`4.790..4.888 V`，USB 反灌）；`slow_dt_us=5,000`（`643/644`，首帧 `1,616 us`）；`FastState` 稳态 `6,428/6,432` 精确 `20,000 us`（`50.00 Hz`）。
    - 下发 `calibrate` → **`8 ms` 即刻拦截**（未拉高 `GPIO12`，`control_enabled=0`、`motor_current_valid=0`），上报 **`foc_fail axis=0 code=7 moved=0.000 align=-1,-1 p=39,36,-12345 off0=1.659,1.659 off1=1.665,1.666`**，`mode=fault`、`fault=calibration`、`calibration=failed`。
    - 下发 `reset`（`request_id=5`）→ **`applied ok`**（`mode=standby`、`fault=none`、`output_enabled=false`）；下发 `arm`（`request_id=6`）→ **`rejected reason=not_ready`**（`output_enabled=false`）。
- **尚未验证**：`6.0 V / 1.0 A / P=2.0 / I=350.0` 在 12V 上电后的电流环阶跃响应、`M0/M1` 机械阻尼复核、地面直立机械零点 `pitch_offset_rad`、实测 `Kt`、门控电气掉电波形与首次地面自平衡控制。
