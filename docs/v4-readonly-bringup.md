# V4 第一批只读接入指南

## 范围

软件已构建，尚未烧录/接实物验证。默认仍使用DemoRobot与NullMotors。
本批只诊断 BMI160/双AS5600，不采电流/母线电压、不生成PWM、不校准电机、不平衡。

V4 BSP源自用户已跑通的foc工程a9491a8；不是从头重写驱动。其电流/校准循环留待第二批封装。
依赖与有效配置归档限制见 `../third_party/README.md`；本批没有猜测电流增益、Kt或控制参数。

## 构建模式

默认模式不创建I²C对象，但固件启动时也会把GPIO12和六路PWM配置为低。
启用只读模式：

```sh
idf.py -B build-esp32 menuconfig
# Balance robot first-stage bring-up
# [*] Read-only V4 BMI160 and AS5600 diagnostics
idf.py -B build-esp32 build
```

可复现的独立配置（不覆盖根目录sdkconfig）：

```sh
mkdir -p build-v4-diag
printf 'CONFIG_ROBOT_V4_READONLY_DIAGNOSTICS=y\n' > build-v4-diag/diagnostics.defaults
idf.py -B build-v4-diag -D SDKCONFIG=build-v4-diag/sdkconfig \
  -D 'SDKCONFIG_DEFAULTS=sdkconfig.defaults;build-v4-diag/diagnostics.defaults' build
```

若已有生成配置，defaults不会覆盖已有值；用对应build目录menuconfig确认有效配置。
构建不自动烧录。本批不提供自动动作/自动校准脚本，烧录和供电前先核对板型、引脚和连接。

## 接线与观测

| 设备 | 总线与地址 |
|---|---|
| BMI160 | I²C0 SDA19/SCL18，0x69 |
| M0 AS5600 | I²C0，0x36 |
| M1 AS5600 | I²C1 SDA23/SCL5，0x36 |

速率400kHz；原生驱动不创建额外总线。缺失一条总线或设备会标错误，不在启动时无限等待。
约1Hz输出diag：accel_mps2、gyro_radps、单圈m0_rad/m1_rad、有效性、磁场状态、最近成功接收时间及错误累计。
手动转轮检查角度变化/过零；倾斜车体检查加速度轴向。不要把物理M0/M1直接当作左/右正向。
BMI160明确设置100Hz、±2g、±1000°/s；原生坐标、未校准、未融合，不能用于实际arm。
样本为事务完成接收时间，不是同步硬件采样时刻。100ms为显示过期阈值，非实车安全阈值。

## 软件禁用验证

串口115200发送emergency：RX先直接调用只撤销板级回调，独立于普通队列/回复额度；应用随后进入Fault。
多条emergency的反馈覆盖合并，最后请求有result。正常命令accepted/result额度仍保留；busy/解析错误通知拥塞可丢失。
TX阻塞不应阻塞RX；需上板检查突发流量、UART缓冲溢出和最大撤销延迟。串口绝不代替硬件急停。
本批锁存无恢复操作；reset也拒绝，重启后仍默认禁用。旧代次的管理请求不能复用许可。

注意：GPIO12控制公共驱动10V电源，其掉电/高阻延迟不由软件保证。主机测试验证的是调用与状态逻辑，
不验证实际关断。独立硬件禁用、看门狗/电源失败和启动绑带必须在第二批真实输出前完成。

## 本批尚未实现

- 相电流/母线电压采集、FOC对象与架空电流校准。
- BMI160零偏和车体坐标变换、真实估计器、轮速里程。
- Kt与N·m/Iq换算、控制增益/阈值/实时周期整定。
- 校准中止与恢复输出授权、硬件失效安全、实机故障验收。
