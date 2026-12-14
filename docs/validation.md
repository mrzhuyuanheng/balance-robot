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


## V4第一批只读接入（2026-12-14）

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
本批只读原生坐标未校准/未融合，不可用于实物平衡；没有电流/母线电压采样、Kt或实际控制参数。
默认与诊断模式都继续使用模拟状态、未配置PID与NullMotors，arm仍拒绝。

复现诊断配置见[v4-readonly-bringup.md](v4-readonly-bringup.md)；所有构建命令仅编译，不自动烧录。

独立审查复核确认日志干扰问题已关闭，未发现新的重要/严重生产问题。另修正无data-ready测试，使其先恢复一次成功样本再验证年龄过期；全部31项主机测试、格式与空白检查重新通过。UART端到端阻塞/抢占以及真正物理禁用仍未实测。
