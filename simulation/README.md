# 纯 C++17 软件在环仿真（SITL）与 LQR 离线求解

本目录提供**零外部依赖、仅在主机构建（`ROBOT_HOST_BUILD=ON`）编译**的二轮差速倒立摆闭环仿真器，不进入任何 ESP32 固件镜像。

## 模块职责

| 文件 | 职责 |
|---|---|
| `balance_plant.hpp/.cpp` | 二轮差速倒立摆非线性拉格朗日动力学（1 ms RK4 积分、电机一阶响应与饱和、触地限位）、虚拟六轴 BMI160（比力/线加速度耦合、非单位右手芯片安装旋转、真实陀螺零偏与噪声）、虚拟双 12-bit AS5600（定子相对转角、`[0, 2π)` 单圈跨零量化、左右轮映射符号）及 Joseph 稳定型离散 DARE LQR 增益求解器 `design_discrete_lqr` |
| `sitl_harness.hpp/.cpp` | 复用与固件一致的单所有者 1 kHz 快环 / 200 Hz 慢环 `robot_core` 全链路（`LoopCadence → ImuConditioner → ComplementaryFilter → apply_pitch_offset → WheelTracker → StateEstimator → Runtime → PID/LQR → SimMotors`），支持直接通过串口文本命令（`calibrate`、`set`、`arm`、`acquire`、`drive`、`stop`、`emergency`）驱动闭环 |
| `sitl_main.cpp` | 主机命令行仿真入口 `robot_sitl`，运行 PID 起立抗扰、LQR 起立回归原点、PID 弧线转向行驶与强外力击倒 `Fault::Tilt` 断电四组场景，支持 `--json <path>` 导出 40 Hz 回放轨迹 |

## 运行方式

```sh
cmake -S . -B build-host -DROBOT_HOST_BUILD=ON
cmake --build build-host -j
ctest --test-dir build-host --output-on-failure -R "sitl\."
./build-host/robot_sitl
./build-host/robot_sitl --json build-host/sitl_runs.json
```

## 重要边界

- `PlantParams`（整车 392 g、轮径 65.5 mm 拆分出的质量、质心高度、转动惯量与阻尼）均为**显式标注的仿真代理参数**，不是实车辨识结果，也不会写入固件默认配置。
- SITL 通过证明了 `robot_core` 坐标系、传感器预处理、多圈展开、控制器反馈极性与保护状态机在非线性物理闭环中的一致性，**不代表真实电机 FOC、电源门控时序或实车自平衡已经完成硬件验证**。
