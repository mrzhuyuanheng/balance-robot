# 蓝牙手柄操控与多通道单一控制权设计

2026-12-28 · 方案讨论，代码基线 `f5c0530`。**尚未实现蓝牙手柄接入、全动作控制锁升级、BLE/Wi-Fi 传输或每通道独立遥测开关。**
当前真实交付范围见[实现清单](../implementation-status.md)，现行架构与串口行为见[软件设计主文档](../plans/2026-12-11-software-framework-design.md)和[串口协议](../serial-protocol.md)。

## 1. 设计目标：单一控制源 + 多通道独立观察

当平衡车同时存在有线串口、蓝牙游戏手柄（八位堂 / 北通）以及后续预留的手机 BLE 或 PC Wi-Fi 连接时，通信通道遵循**“同一时刻最多只有一个控制源，其余通道只能独立订阅遥测或保持静默”**的总体原则：

| 权限层级 | 涵盖动作 | 并发与仲裁规则 |
|---|---|---|
| **控制权（严格独占）** | `acquire`、`release`、`arm`、`disarm`、`drive`、`stop`、`calibrate`、`set <param>`、`reset` | 全局同一时刻最多允许 1 个 `(Source, session)` 持有控制锁。未持有控制锁的通道发送任何控制或改参动作一律拒绝 `not_owner`（申请抢占时返回 `busy`）；仅在当前控制源主动 `release` 或断线/租约超时后释放。 |
| **遥测观察权（每通道独立）** | `status`、`help`、本通道 `telemetry <off\|text\|binary>` | 任意已连接通道均可只读查询状态，且各自独立维护本通道的遥测输出模式（例如手柄不收遥测、USB 串口开 50 Hz `binary` 供 PC 三维调试、BLE/Wi-Fi 选 `off` 或低频订阅），互不覆盖。 |
| **紧急停机（安全特权）** | `emergency` | 允许任意通道随时触发只撤销安全锁存（只减不增）：立即撤销板级驱动门控并进入 `Mode::Fault`，但任何非控制源均不能反向 `reset` 或 `arm`。 |

### 与基线 `f5c0530` 的差距

- 现有 [command_arbiter.cpp](../../components/robot_core/command_arbiter.cpp) 已定义 `Source::Gamepad` / `PhoneBluetooth` / `Wifi` 并对 `acquire`、`drive`、`release` 实施单来源租约互斥；但 [runtime.cpp](../../components/robot_core/runtime.cpp) 中的 `arm`、`disarm`、`stop`、`calibrate`、`set`、`reset` 尚未校验当前控制权持有者。
- 现有 `Snapshot::telemetry_mode` 为 `Runtime` 单一字段（当前仅服务 `UART0`）；引入第二条可观测链路前，需下沉为各传输端点独立持有的输出模式状态。

## 2. 八位堂 / 北通手柄选型与 BLE / Wi-Fi 预留边界

DengFOC V4 主控为经典款 ESP32（ESP32-WROOM-32，4 MB Flash，无外置 PSRAM），硬件射频支持双模蓝牙（Classic BT BR/EDR + BLE）与 2.4 GHz Wi-Fi：

1. **手柄协议栈选型（推荐 `Bluepad32 + BTstack` 双模）**
   - 八位堂（8BitDo）与北通（Beitong）手柄通常提供多档蓝牙模式（Switch `S` 档多走经典蓝牙 BR/EDR HID，XInput `X` 档或新版固件多走 BLE HOGP，Android `D` 档走通用 HID）。
   - `Bluepad32` 基于 `CONFIG_BT_CONTROLLER_ONLY=y` 与双模 `BTDM` 运行 BTstack，已内置 `uni_hid_parser_8bitdo.c`、Switch、Xbox One 及 Android 通用 HID 解析器，可同时兼容两类蓝牙档位，并支持震动与指示灯反馈。
   - 运行期限制单手柄席位（`MAX_DEVICES = 1` 或白名单绑定单设备），从连接层阻止第二把无线手柄接入。

2. **BLE 与 Wi-Fi 的协议复用与经典 ESP32 射频约束**
   - **协议层完全复用**：[line_protocol.hpp](../../components/robot_core/include/robot/line_protocol.hpp) 与 [telemetry_protocol.hpp](../../components/robot_core/include/robot/telemetry_protocol.hpp)（88B `FastState` / 48B `SystemHealth` COBS+CRC16 二进制包）均不依赖 UART；后续 BLE GATT Notify/Write 或 Wi-Fi UDP/WebSocket 直接收发同一二进制帧格式，PC 侧解码与回放工具无需重写。
   - **BLE 从机共存**：BTstack 双模支持在担任主机连接蓝牙手柄的同时，挂载自定义 BLE GATT 从机服务，可用于手机低频状态观察或待机参数配置。
   - **Wi-Fi 按需启停**：经典 ESP32 内部 SRAM 约 328 KiB 且 Wi-Fi 与蓝牙分时共用同一 2.4 GHz 天线。若“蓝牙手柄高频控车 + Wi-Fi 高频发包”同时满载，易引发内存紧张与无线延迟尖峰。各无线模块须通过 Kconfig 独立裁剪，运动控车期间优先使用 **蓝牙手柄 + 有线串口 / 低频无线遥测**，待机导日志或纯 Wi-Fi 调试时再开启高速 Wi-Fi。

## 3. 双核隔离、键位映射与失联策略

```mermaid
flowchart LR
    subgraph CPU0["CPU0 · 通信与无线核"]
        BT["Bluepad32 / BTstack 任务"]
        MAP["GamepadMapper (robot_core 纯C++)"]
        UART["UART0 RX / TX 任务"]
        BT -->|原始轴/按键 + 连接态| MAP
    end

    subgraph IPC["无锁/有界跨核边界"]
        ESTOP["EmergencyStop 原子门控锁存"]
        GPMB["手柄目标覆盖邮箱 + 边沿动作队列"]
        REQ["串口请求/应答队列"]
    end

    subgraph CPU1["CPU1 · 1kHz/200Hz 唯一控制核"]
        APP["robot_app (传感器/滤波/Runtime/FOC)"]
    end

    MAP -->|L1+R1 急停| ESTOP
    MAP -->|50Hz 保活目标 / 按键动作| GPMB
    UART -->|emergency| ESTOP
    UART <-->|ASCII命令 / COBS遥测| REQ
    ESTOP --> APP
    GPMB --> APP
    REQ <--> APP
```

### 纯 C++17 `GamepadMapper`（放入 `robot_core`，支持主机与 SITL 测试）

- **摇杆分离与平滑整形**：
  - 左摇杆纵向（`LY`）映射目标前进速度 `speed_mps`，右摇杆横向（`RX`）映射目标转向角速度 `yaw_rate_radps`（前后与转向分置双手，减少推杆串轴）。
  - 采用连续重映射死区（如 `|u| < 0.12` 输出 `0`，`[0.12, 1.0]` 线性映射至 `[0, 1]`）叠加轻度三次方曲线（Expo），并对输出目标施加最大加减速斜坡（Slew-rate Limit），防止摇杆瞬时弹回或反推引发电机力矩饱和摔车。
- **上升沿按键安全状态机（连接成功绝不自动使能电机）**：
  - `Start`（上升沿）：申请或释放 `Source::Gamepad` 控制权（`Acquire` / `Release`，可通过短震动提示控制权状态）；
  - `A`（上升沿）：仅在已持有控制权、双摇杆位于死区内且车体倾角处于允许范围时提交 `Arm`；
  - `B`（上升沿）：提交 `Stop`（目标速度清零，维持自平衡原地刹停）；
  - `Y`（上升沿）：提交 `Disarm`（退出平衡回到 `Standby` 关闭电机功率）；
  - `L1 + R1` 同按：直接触发 `EmergencyStop::trigger()` 旁路撤销驱动门控并锁存 `Fault::Emergency`。
- **独立通道，不挤占串口应答额度**：手柄 50 Hz 目标更新走专用深度 1 覆盖邮箱，不写入 `uart_console` 的 `replies` 队列；控制权归属与目标值由 `SystemHealth` 二进制遥测帧统一向观察端公布。

## 4. 经典 ESP32 集成必防的四个工程风险

1. **“摇杆静止不发包”与“无线真断线”区分**：部分蓝牙手柄在摇杆静止不动时停止发送 HID 报告。CPU0 手柄适配层须基于底层蓝牙连接存活标志，在连接正常时以本地 50 Hz 定时续租当前目标，同时将手柄控制租约缩短至 **`250~300 ms`**；一旦收到 `on_device_disconnected` 或底层链路监督超时，立即停止续租并提交平滑减速回零（**保持本地 200 Hz 自平衡站立，严禁因手柄断线直接切电机电源**）。
2. **NVS Flash 写配对密钥挂起双核 Cache**：ESP32 向 SPI Flash 写入新蓝牙配对信息时会短暂挂起双核 Cache。固件须**仅在 `Mode::Standby` 允许蓝牙扫描与新配对**；进入 `Calibrating` 或 `Balancing` 前自动停止扫描，禁止运行期擦写 Flash。
3. **`UART0` 单写者与 COBS 二进制流隔离**：Bluepad32 默认开启 `btstack_stdio_init()` 与控制台日志，会向 `UART0` 混入裸文本并破坏 COBS 二进制遥测帧定界。集成时必须关闭 `CONFIG_BLUEPAD32_USB_CONSOLE_ENABLE`、`btstack_stdio_init()` 及蓝牙默认标准输出日志。
4. **Flash 分区容量与自包含构建约束**：双模蓝牙栈 + Bluepad32 约占 `500~750 KiB` Flash，叠加当前控制固件（约 `250 KiB`）逼近默认 `1 MiB` 单应用分区上限；启用蓝牙时需切换 4 MB Flash 下的 `2 MiB` 应用自定义分区表（含 NVS 配对存储区）。遵守仓库规范：**不修改相邻 `bluepad32` 仓库，不在构建脚本中写死本机绝对路径**，默认主机构建与无蓝牙固件构建保持零外部路径依赖。

## 5. 建议实施分期

1. **无硬件核心与仿真期**：在 `robot_core` 补齐“单一控制源全动作仲裁 + 每通道遥测模式解耦”与纯 C++ `GamepadMapper` 单元测试，并在 `robot_sitl` 中验证摇杆斜坡驾驶、非控制源指令拒绝与 `250 ms` 断线原地刹停。
2. **固件可选编译期**：增加 4 MB Flash 自定义分区表与可选 `CPU0` Bluepad32 适配层（隔离 `UART0` 日志、`Standby` 扫描门控），验证交叉编译与 SRAM/IRAM 余量。
3. **硬件到手联调期**：在 `NullMotors` 禁用功率输出条件下实测八位堂/北通各档位连接、按键/摇杆遥测、拔电断线延迟，以及蓝牙收包对 CPU1 `slow_dt_us` 周期抖动的影响；本地直立平衡稳定后再开放手柄驾驶联动。
