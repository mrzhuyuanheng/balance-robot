# DengFOC V4 BSP

面向经典 ESP32 / DengFOC V4 的第三方板级支持包，采用 ESP-BSP 的组件及 C API 组织方式。
不是乐鑫官方收录的板包，也尚未发布到 Component Registry。SDK 安装在组件外。

支持 ESP-IDF 5.5.x（最低5.5.2）。公共入口为 `#include "bsp/esp-bsp.h"`，C/C++ 均可使用。
仅查询引脚和参数时可以包含 `bsp/config.h`，不需要 SDK 头文件。

## 提供的能力

- 完整引脚描述、双轴资源和电流采样物理默认值。
- 公共电机驱动电源使能：首次初始化保持关闭，并将六路PWM引脚设为低电平。
- 原子的停止代数检查和使能，防止紧急停止前排队的旧启动请求重新上电。
- 两路独立I2C总线的初始化、句柄访问、释放；不创建传感器设备。

不包含 FOC/PID、传感器对齐、串口控制台、控制任务或自动启动电机。
PWM/ADC 由上层选用的驱动管理；本仓库电机示例使用 esp_simplefoc。
RGB和母线采样只提供引脚描述，本版没有对应的驱动接口。

## 引脚与板级事实

| 资源 | M0 | M1 |
|---|---|---|
| PWM A/B/C | 32/33/25 | 26/27/14 |
| I2C控制器 | 0 | 1 |
| SDA/SCL | 19/18 | 23/5 |
| 编码器CS（AS5600不用） | 22 | 21 |
| 相电流ADC A/B | 39/36 | 35/34 |

GPIO12 高电平开启两轴共用的驱动电源。它控制BL9342电源EN，并不是独立功率桥刹车；
关闭后的实际关断时间取决于硬件。另一轴即使PWM为零，也可能在公共使能开启时处于被动制动状态。
两个外接AS5600地址均为0x36，必须使用各自总线。
电流模块默认10mΩ、50 V/V；模块外接且INA240后缀需按实物核对，默认值不代表自动识别。
母线采样为GPIO13/ADC2，分压系数8.5；WS2812在GPIO2；UART0 TX/RX为1/3。

## 独立使用

最小示例只依赖本BSP和外部SDK，不下载SimpleFOC：

```sh
cd components/dengfoc_v4/examples/board_info
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

示例初始化使能和I2C，打印引脚后释放总线，全程保持电机电源使能关闭。

其他工程可以将本目录复制到自己的 `components/dengfoc_v4`，或在其顶层CMake中设置
`EXTRA_COMPONENT_DIRS` 为本目录的绝对路径（在包含IDF project.cmake之前）。
调用方在 `main/CMakeLists.txt` 中声明 `REQUIRES dengfoc_v4`。
不需要本仓库的 examples/common、cmake、tests 或任何其他组件。

```c
#include "bsp/esp-bsp.h"

void app_main(void) {
    ESP_ERROR_CHECK(bsp_motor_gate_init());
    ESP_ERROR_CHECK(bsp_i2c_init(0));
    i2c_master_bus_handle_t bus = bsp_i2c_get_handle(0);
    // 使用 bus 添加I2C设备；完成后先移除设备，再调用 bsp_i2c_deinit(0)。
    (void)bus;
}
```

## 生命周期与并发

- 先调用一次 `bsp_motor_gate_init()`，再初始化PWM驱动或启动其他任务。
  后续成功的重复初始化不改GPIO，避免打断正在运行的PWM。
- gate运行接口支持任务间互斥，不提供ISR调用保证。它们只管理共享使能，
  不检查磁场、电流或电机校准；上层必须完成这些检查才允许使能。
- `bsp_motor_gate_generation()` 在接收启动请求时取值，执行请求时交给
  `bsp_motor_gate_enable()`；代数不匹配或尚未初始化会返回 `ESP_ERR_INVALID_STATE`。
  `bsp_motor_gate_emergency_stop()` 关使能并递增代数；普通disable不递增。
- I2C生命周期由同一控制上下文串行管理。init/deinit幂等；句柄由BSP拥有，调用者借用。
  释放前停止事务并移除所有设备；删除失败时BSP保留句柄。不要自行删除借用的bus。
- BSP只管理总线；FOC示例直接使用原生AS5600自行管理总线，不调用BSP的I2C初始化/销毁。
- 不要让其他代码同时接管GPIO12、I2C控制器，或在PWM驱动启动后重新配置其引脚。

## 验证与许可

主机替身测试验证接口状态和失败路径，不证明真实GPIO时序、并发和电机性能。
组件尚未完成实物验证。

本目录的原创BSP代码、构建文件、文档和自带board_info示例采用
[Apache-2.0](LICENSE)，版权声明见 [NOTICE](NOTICE)。
此授权不覆盖仓库其他目录、下载的第三方依赖、课程代码、原理图或数据手册；
它们分别遵循原有许可。BSP尚未发布到组件仓库。

参考：[ESP-BSP开发指南](https://github.com/espressif/esp-bsp/blob/master/docu/BSP_development_guide.md)。
本组件电机接口是DengFOC扩展，不宣称为官方通用电机BSP接口。
双I2C接口显式接受axis参数，与官方常见的单默认总线无参接口不同；本版参考其组件组织方式，
不宣称可直接替换任意官方BSP或接入通用板型选择器。
