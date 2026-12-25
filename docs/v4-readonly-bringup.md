# V4 硬件诊断接入

## 当前边界

固件启动时始终初始化V4的BMI160与双AS5600驱动，并运行互补滤波供诊断查看。串流选项只控制是否约1Hz输出diag。
诊断姿态是传感器原生轴，尚未做安装方向/零偏校准。它不会作为有效车体RobotState交给Runtime。
PID/LQR可在启动时选择，但均configured=false；轮几何未配置、NullMotors永不ready、输出转矩限值为零。
因此status保持未就绪、arm始终拒绝。固件没有电机/PWM对象、自动校准或真实平衡。尚未烧录/实物验证。

## 配置与构建

```sh
idf.py -B build-esp32 menuconfig
# Balance robot V4
# 选择 Stream V4 sensor and complementary-filter diagnostics
# 选择 PID 或 LQR（两者当前均未配置）
idf.py -B build-esp32 build
```

诊断串流在干净默认配置中开启。menuconfig若已有旧sdkconfig，会优先使用保存值；检查其开关。
BMI160/AS5600初始化不受串流开关影响。
可建独立LQR诊断配置：

```sh
mkdir -p build-v4-lqr
printf 'CONFIG_ROBOT_CONTROLLER_PID=n\nCONFIG_ROBOT_CONTROLLER_LQR=y\nCONFIG_ROBOT_V4_READONLY_DIAGNOSTICS=y\n' > build-v4-lqr/lqr.defaults
idf.py -B build-v4-lqr -D SDKCONFIG=build-v4-lqr/sdkconfig \
  -D 'SDKCONFIG_DEFAULTS=sdkconfig.defaults;build-v4-lqr/lqr.defaults' build
```

命令只构建，不自动烧录。

## V4接线与diag

| 设备 | 总线 | 地址 | diag字段 |
|---|---|---|---|
| BMI160 | I²C0 SDA19/SCL18 | 0x69 | imu_endpoint、imu_init、imu_valid、accel_mps2、gyro_radps、imu_us、imu_errors |
| M0 AS5600 | I²C0 | 0x36 | m0_endpoint、m0_valid、m0_rad、m0_radps、m0_status、m0_us、m0_errors |
| M1 AS5600 | I²C1 SDA23/SCL5 | 0x36 | m1_endpoint、m1_valid、m1_rad、m1_radps、m1_status、m1_us、m1_errors |

`buses`仅表示两条I²C总线创建成功；设备端点单独报告。I²C为400kHz，事务5ms超时、无重试。
CPU0运行UART RX/TX，CPU1单一所有者任务运行1ms快环（双AS5600单次采集＋错峰50Hz磁场状态抽检＋WheelTracker多圈/轮速追踪）和5ms慢环（同线程串行采集BMI160＋姿态滤波）。
BMI160设置±2g、±1000°/s、200Hz；成功事务完成时间是接收时间，不是硬件同步采样时间。
WheelMountConfig和GeometryConfig保持未配置，单圈m0_rad/m1_rad与原生轮速m0_radps/m1_radps尚未映射为左右车轮方向。

互补滤波输出`attitude_valid`、`roll_rad`、`pitch_rad`、`attitude_us`。使用实际样本dt，初始化基于重力方向。
当前按小角度体轴近似融合；没有安装轴变换、静止零偏/中立倾角校准，也没有绝对yaw。Runtime仍收到invalid车体状态，diag不会被当成车辆状态。
输出仍标记`coordinates=native calibration=none`。tau=0.5s与最大间隔0.1s仅是诊断参数，不是实车整定值。

## 软件禁用和恢复

启动时GPIO12与六路PWM GPIO置低。UART `emergency`在RX独立撤销公共门控并锁存，然后应用转入Fault；不依赖普通请求队列/回复额度。
UART读错误会清理不完整行，避免拼接错误前后字节。TX唯一普通运行期写者；SDK常规日志被抑制，ROM/panic输出除外。
本阶段emergency不能reset清除，需重启；重启仍默认禁用。GPIO12电气关断时间、启动绑带、真正硬件急停与CPU失效安全未实测。
软件禁用不等同硬件急停。发送无应答也不能推断设备已执行或未执行。

## 尚未实现

- BMI160安装坐标/零偏校准与车体姿态估计验收。
- 轮角展开、左右方向和实测有效滚动半径。
- 电流/母线电压采集、FOC、校准可中止、Kt与N·m/Iq换算。
- 有效PID/LQR增益、动力学模型、移动参考和真实输出授权。
- 板级独立硬件急停/看门狗、GPIO12掉电延迟和故障注入实测。
