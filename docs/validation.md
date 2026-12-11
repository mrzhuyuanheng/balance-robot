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

初版不具备可靠物理急停入口；接真实电机前必须先完成独立紧急禁用路径。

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
