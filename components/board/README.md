# DengFOC V4 第一批板级适配

`components/dengfoc_v4` 是 foc `a9491a8` 中原 BSP 的仓库内快照，保留许可和来源。
`ReadonlyBoard` 是本阶段唯一的双 I²C 生命周期入口；设备借用句柄，直到重启不销毁总线。
不创建 SimpleFOC 对象，不让多个驱动重复初始化或销毁 I²C。

- 固件启动时，在 UART 和应用任务前初始化 GPIO12 与六路 PWM GPIO 为低，并撤销 BSP 代次许可。
- 应用只调用 init/emergency_stop，不调用 BSP enable，不创建 PWM 外设。
- 诊断选择启用后创建 I²C0 SDA19/SCL18 和 I²C1 SDA23/SCL5。
- BMI160：I²C0/0x69；M0 AS5600：I²C0/0x36；M1 AS5600：I²C1/0x36；400 kHz。
- GPIO22/21 是编码器 CS，AS5600 I²C 接法不使用，不作为电机使能。
- `revoke_board_outputs` 是任务上下文专用、只撤销、不恢复的回调，不是 ISR API。

本阶段没有输出许可恢复操作。软件 emergency 锁存后须重启；普通 reset 不能清除它。
GPIO12 控制公共驱动电源；关断延迟、上电绑带、电容衰减和硬件急停独立性仍需设计/实测。
不能把软件已拉低 GPIO 或主机测试通过理解为电气隔离已经验证。

电流模块实际增益、极对数、Kt、左右轮映射及运行阈值尚未归档确认。
BSP 的原始默认采样参数只用于描述来源，不作为本批有效运行配置；不初始化 ADC。
