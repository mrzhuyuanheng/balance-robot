# DengFOC V4 首次地面自平衡调试手册

更新：2026-12-30。适用固件：`CONFIG_ROBOT_V4_BENCH_FOC=y`（当前提交 `e7caf10` 起，含 3S `9.5 V` 欠压保护、`6.0 V / 1.0 A / P=2.0 / I=350.0`、`align=3.0 V`）。默认生产构建仍为 `NullMotors` 禁用输出。

> **重要声明**：下文所有起始 PID / LQR 增益均来自纯 C++ SITL 代理模型（`392 g`、`r=32.75 mm`、`Kt=0.045`、假设质心与惯量），**不是已经过实车地面验证的最终参数**。首次上地必须手护、分阶段抬升限幅，并随时准备触发 `emergency` 或切断 3S 机械开关。

## 串口命令批处理规则

ESP32 `channels.requests` 队列容量为 **`4`**，经高延迟 Tailscale RFC2217 下发时，**单批最多发送 3 条命令**（实时调试台的「下发调参」面板已自动按 `300 ms` 逐条间隔发送）。

---

## Phase 0：12V 关闭（仅 USB，约 `4.87 V`）

1. **核查左右轮机械阻尼**：断电用手轻拨 `M0`（左轮）与 `M1`（右轮），确认自由滑行均顺畅、无轻触支架或线束。
   - 此前 Stage 3A 撤电滑行中 `M0` 约 `0.45 s` 停转并有微小回弹，而 `M1` 滑行更久，上地前务必确认左轮无擦碰。
2. **测定地面直立机械零点 `pitch_offset_rad`**：
   - 将车轻放平整桌面，双指轻扶车身至自然平衡直立位置保持约 `3 s`。
   - 打开实时调试台 `http://100.113.159.123:8766/`，展开「Standby 调参」点击 **「读取当前 Pitch 为零点」** 记录数值（仅填输入框，先不急于下发）。
   - 经验检查：直立静置时 `|pitch_rad|` 通常在 `±0.05 rad`（`±3°`）以内。

---

## Phase 1：12V 开启、双轮架空

1. 确认双轮悬空且周围无遮挡，打开 3S 电池机械开关，确认调试台顶部 `Vbus` 徽章变绿（约 `11.8 V`）。
2. 发送 `calibrate`，等待约 `8.3 s`：
   - 预期 `EventNotice`：`foc_m0 dir=1 zero≈1.0692 align=1 ...` 与 `foc_m1 dir=1 zero≈4.4163 align=1 ...`、`flags=0xFF`、`slow_dt_us=5000`、`FastState=20,000 us (50.00 Hz)`。
3. **升级后电流环阶跃复核（`P=2.0 / I=350.0`）**：
   - 若要复核低速电流跟踪，在 `standby` 按 3 条一批设置：`set max_tilt 0.5`、`set torque_limit 0.003`（`0.060 A` 上限）、`set max_pitch 0.2`，再发 `set pitch_kp 0.05` 与 `set pitch_offset -0.10`，`arm` `1–2 s` 后立即 `disarm`，观察 `0..30 rad/s` 低速区 `Iq` 是否快速收敛至 `~0.060 A`。
   - 完成后立即恢复：`set pitch_offset 0`、`set pitch_kp 0`、`set torque_limit 0.005`。

---

## Phase 2：12V 开启、地面手护分级试跑

### Level 1：轻柔直立抓地（无速度外环，仅检验姿态反馈与救车方向）

在 `standby` 下分两批下发（先将 `<measured_offset>` 替换为 Phase 0 实测值）：

批 1：
```text
set pitch_offset <measured_offset>
set max_tilt 0.40
set torque_limit 0.035
```
批 2：
```text
set max_pitch 0.20
set max_i_pitch 0.00
set pitch_kp 0.25
```
批 3：
```text
set pitch_kd 0.025
set speed_kp 0.00
set speed_ki 0.00
```

- 双手虚扶车体于直立点附近，发送 `arm`。
- 预期：轻推前倾时两轮向前追车产生柔和回正力矩；超过 `0.40 rad`（`≈22.9°`）立刻触发 `Fault::Tilt` 切断输出。

### Level 2：SITL 推荐起始 PID（独立站立 + 速度外环收敛）

在 `standby` 下（`disarm` 或 `reset` 后）分批调整：

批 1：
```text
set torque_limit 0.045
set max_tilt 0.45
set max_i_pitch 0.08
```
批 2：
```text
set pitch_kp 0.42
set pitch_kd 0.038
set speed_kp 0.14
```
批 3：
```text
set speed_ki 0.04
set yaw_kp 0.025
```

- 以上参数来自 `build-host/robot_sitl --study`：`com_height_m ∈ {0.022, 0.032, 0.042} m` × `motor_tau_s ∈ {0.005, 0.015, 0.025, 0.035} s` 共 `12/12` 组全部通过 `+6°` 起立与 `60 ms × 35 mN·m` 外力扰动（稳态 `0.02°..0.34°`，峰值转矩 `17.5..26.9 mN·m` ≈ `0.39..0.60 A`，峰值轮速 `2.7..4.5 rad/s`）。

### Level 3：抗扰与 LQR 对比（`CONFIG_ROBOT_CONTROLLER_LQR=y` 固件）

SITL 基于 `com_height_m=0.032 m`、`dt=5 ms` 求解的起始增益（需重新编译刷入 LQR 固件且开启 `BENCH_FOC`，默认构建仍保持 `NullMotors`）：

```text
set torque_limit 0.050
set max_tilt 0.45
set yaw_kp 0.025
set lqr_k0 -0.0369
set lqr_k1 -0.0682
set lqr_k2 -0.1573
set lqr_k3 -0.0185
```

---

## 现场调参速查表

| 现象 | 最可能原因 | 调整动作（必须在 `standby` 下） |
|---|---|---|
| 前倾时车轮反而往后退 | 姿态/电机极性异常 | 立刻 `emergency` 断电，复核 `logo` 朝后与 `calibrate` `dir=1/1` |
| 直立附近高频发抖 / 嗡鸣 | `pitch_kd` 或 `pitch_kp` 偏高 | 先将 `pitch_kd` 每次降 `0.005~0.008`，再适当降 `pitch_kp` |
| 推一把来回慢摆、幅度逐渐变大 | `pitch_kp` 不足或 `pitch_kd` 过小 | 优先将 `pitch_kp` 每次加 `0.05`，仍发摆再加 `pitch_kd` `0.005` |
| 站得稳但一直慢速朝一侧跑 | `pitch_offset` 偏离真实质心或地面不平 | 微调 `pitch_offset`（每步 `±0.005 rad ≈ ±0.3°`）；正 `speed` 朝前跑时减小 `pitch_offset` |
| 刚起立几秒后突然切断 `Fault::Tilt` | `max_tilt` 过紧或 `torque_limit` 偏小 | 先看录制曲线判断是追车力矩饱和还是真发散；仅在极性确认正确且无震荡时放宽 |
| `calibrate` 报 `code=7` | 3S 母线低于 `9.5 V`（如 12V 未开或亏电） | 检查 12V 开关与电池电压，充电/开电后再 `reset` → `calibrate` |

## 复现 SITL 扫参

```sh
cmake --build build-host --target robot_sitl
./build-host/robot_sitl --study
```
