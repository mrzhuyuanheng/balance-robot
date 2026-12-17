# DengFOC V4 的 Zephyr 适配初评

2026-12-17 · 编译探测与选型记录，项目基线 `a016564`。**保留 ESP-IDF 实车主线，Zephyr 作为可选验证目标。**
这不是迁移决定。仓库没有可烧录的 Zephyr 版 V4 应用，当前功能以[实现清单](../implementation-status.md)为准。

## 为什么不直接切换

如果近期目标是让这台 V4 站起来，优先利用已有 ESP-IDF 电机工程的验证经验。当前 `robot_core` 已经能独立在 PC 构建，
[数字孪生与仿真](2026-12-17-digital-twin.md)不以 RTOS 迁移为前提。若未来需要跨 MCU 复用、设备树管理或统一自动化测试，Zephyr 值得继续验证。

| 路线 | 收益 | 成本与决定条件 |
|---|---|---|
| 继续 ESP-IDF | 保留已有 V4 BSP、FOC 和工具链经验 | 当前推荐；先完成传感器和控制链路 |
| 共享核心，增加 Zephyr 只读入口 | 验证另一平台的驱动、调度、协议可移植性 | 有明确跨板需求时做；不复制算法，不增加全局 OS 抽象层 |
| 全面迁移 Zephyr | 长期统一平台 | 必须先验证双轴 FOC、最坏故障延迟、硬件禁用和手柄路线；当前不建议 |

## 仓库外编译实验

| 项目 | 本次条件与结果 |
|---|---|
| Zephyr | 4.4.99 开发快照 `7d713288b4baab1cffecadf16f258d9a3885d713`；非正式版本结论 |
| 工具 | Zephyr SDK 1.0.1、west 1.5.0、CMake 4.5.1、Xtensa ESP32 工具链 |
| 目标 | `esp32_devkitc/esp32/procpu` 加临时 overlay；不是完整 V4 板定义 |
| 项目源码 | 编译 `components/robot_core` 的 10 个 `.cpp` 及 `robot_drivers` 的 `bmi160.cpp`、`as5600.cpp`、`sensor_decode.cpp` |
| 原生驱动 | ESP32 I²C、UART、ADC 和 Zephyr 的 BMI160、AS5600 驱动配置生效。未启用 PWM |
| 结果 | 生成 `zephyr.elf` 和 192,512 字节（188 KiB）的 `zephyr.bin`。状态估计器有两处 `-Wdouble-promotion` 警告 |

临时入口引用了控制器、Runtime、互补滤波、协议格式化及设备就绪查询。项目寄存器逻辑参与编译，但未接 Zephyr 的 `RegisterIO`。
未使用的代码可被链接器移除，不能按测试镜像大小比较两个完整系统。临时脚手架和镜像没有入库。
**没有烧录、运行传感器、测量 ADC/PWM 或验证双轴控制。探测镜像没有 V4 启动门控，不能直接上车。**

### 重建相同条件时要核对的配置

1. 在工作区外创建最小 Zephyr 应用，用 `target_sources` 添加上述源文件，并添加 core 和 drivers 的 `include`。不要将本机路径写入仓库。正式适配时用相对路径共享源清单，不长期复制源码。
2. `prj.conf` 选择 `CONFIG_CPP=y`、`CONFIG_STD_CPP17=y`、`CONFIG_REQUIRES_FULL_LIBCPP=y`、`CONFIG_PICOLIBC_IO_FLOAT=y`、`CONFIG_MAIN_STACK_SIZE=8192`，开启 `I2C`、`SENSOR`、`ADC`、`SERIAL`。第一次尝试选择 Newlib 未生效；最终用 Picolibc 和 libstdc++，注意检查浮点文本输出。
3. overlay 同时覆盖 pinctrl 和 SDA/SCL GPIO 属性。通用开发板默认引脚不是 V4 引脚，不应直接沿用。两条总线均为 400 kHz，另启用 `adc0` 节点（此芯片的 ADC 单元 1）。
4. 在探测应用目录运行 `west build -p always -b esp32_devkitc/esp32/procpu .`。检查 `build/zephyr/.config`、`zephyr.dts` 及构建日志，而不只看是否生成镜像。

| 总线 | SDA / SCL | 设备节点 |
|---|---|---|
| I²C0 | GPIO19 / 18 | `bosch,bmi160` 0x69、`ams,as5600` 0x36 |
| I²C1 | GPIO23 / 5 | `ams,as5600` 0x36 |

## 复用边界

- **核心**：保留 [C++ 算法和协议](../../components/robot_core/CMakeLists.txt)。主机 CTest 和 MuJoCo 不应依赖 Zephyr。`native_sim` 可补充 OS 线程与队列测试，但不能模拟真实 ESP32 的外设时序。
- **传感器**：首个只读版本优先移植 `RegisterIO` 并复用当前读数语义。若改用 Zephyr Sensor API，则通过薄适配统一 SI、时间戳和错误；两条路径选一条，同一设备不能由两套驱动同时初始化或轮询。
- **板级**：复用 [V4 引脚表](../../components/dengfoc_v4/include/bsp/config.h)，重做 GPIO、双总线生命周期、启动禁用和代次校验。GPIO12 是共享门控，GPIO22/21 不是独立电机使能。
- **应用**：按需用线程、`k_msgq`、信号量和单调时钟替换 FreeRTOS 调用。保持应用任务唯一所有者、串口收发分离、应答额度、独立撤销及旧请求拒绝。UART0 上的日志与 Shell 不得抢写协议帧。
- **无线**：蓝牙控制器支持不等于 Bluepad32/BTstack 已移植。手柄协议、主机栈选择、授权及与 Wi-Fi 的共存负载另行验证，本实验不包含无线。

## 决定能否替换实车平台的风险

以下源码位置均针对上面的 Zephyr 提交，不概括所有版本或芯片硬件能力。

| 风险 | 源码证据 | 后续验收 |
|---|---|---|
| PWM 分辨率与三相更新 | `drivers/pwm/pwm_mc_esp32.c:258` 先把占空比舍入到整数百分比，第 128 行再计算比较值；既有 esp_simplefoc 1.4.2 的 `esp_hal_bldc_3pwm.cpp:677–679` 直接按周期写比较值 | 对比低转矩分辨率、三相同步、双 MCPWM 组资源与最坏更新延迟。必要时评估专用适配，不能假定通用 PWM 等价 |
| 电流反馈 | `esp_simplefoc` 使用 IDF 的 MCPWM 与 ADC oneshot/校准 API。`CONFIG_ADC_ESP32=y` 只证明驱动参与构建 | 核对 M0 GPIO39/36、M1 GPIO35/34 的相序、极性、零偏、增益、采样时刻以及双轴耗时 |
| I²C 阻塞 | `drivers/i2c/i2c_esp32.c:58,466` 命令等待使用 500 ms 超时，另有信号量等待；`drivers/sensor/bosch/bmi160/bmi160.c:868` 轮询数据就绪 | 对比现有 IDF 单次事务 5 ms 超时配置。两者均不是端到端上界。注入断线、总线卡住和无新样本，验证撤销路径不会一起阻塞 |
| 供能安全 | 通用 DevKitC 配置没有 V4 的电源门控策略。`esp_simplefoc` 依赖 IDF 组件，不能直接当作 Zephyr 模块 | 启动、复位、校准失败及旧代次重启请求一律保持禁用。先完成独立硬件禁用设计，实测输出关断时间 |

**下一次决策点**：先在禁止输出的条件下，用两平台跑相同的传感器与协议用例，记录丢帧、任务抖动、最大等待和撤销延迟。
若无法满足控制时间预算，或必须长期维护第二套专用 FOC 驱动而没有跨板需求，则止步于只读验证。若结果满足目标，再单独评审真实供能与双轴适配方案。
