# 初始串口协议

UART0、115200、8N1，无流控。设备回显默认关闭，需要时启用终端本地回显。
每行最多127个字符，LF/CR/CRLF结束；支持退格和DEL。空行忽略。
超长行全部丢弃到换行，返回 `line_too_long`，不会执行尾部片段。
首版针对ASCII行命令，控制字符和非ASCII字节不参与命令内容。

## 命令

| 命令 | 行为 |
|---|---|
| help | 输出命令帮助 |
| status | 当前模式、就绪、驾驶权、目标和故障 |
| acquire | 申请驾驶权；已有来源时返回busy |
| release | 仅所有者可释放驾驶权并清零目标 |
| drive `<speed_mps>` `<yaw_rate_radps>` | 更新目标，续租；要求已取得驾驶权 |
| stop | 目标立即归零、撤销驾驶权，健康平衡继续 |
| arm | 就绪时从待机申请进入平衡；清除旧驾驶目标 |
| disarm | 退出平衡并禁用输出；不能绕过故障锁存 |
| emergency | ESP32中独立撤销GPIO12许可并锁存，绕过普通队列/回复额度；不是硬件急停 |
| reset | 普通核心故障恢复；本批ESP32软件emergency锁存不可reset，须重启 |

速度单位m/s，偏航角速度rad/s。拒绝NaN、Inf、超范围和额外参数。
演示最大目标为2m/s和3rad/s，租约5秒；这些是合成测试值，不用于实车。
持续控制时定期发送drive，即使摇杆未变化。status不续租。
过期后必须重新acquire；迟到drive不能恢复驾驶权。

## 应答

UART接入任务自动分配本次启动内递增的请求编号。

```text
accepted id=4
result id=4 applied reason=ok mode=standby ready=0 owner=serial session=1 speed=0.2000 yaw_rate=0.0000 output=disabled fault=none
```

accepted仅表示解析通过且成功入队。最终result表示应用层处理结果。
ESP32的accepted由TX在预留最终result前发送，可能已晚于业务执行；不是实时入队时刻。
applied表示目标或状态已写入，不表示实际电机已经跟随。
入队失败会尝试发送 `result id=... rejected reason=busy`，不会先返回accepted。
解析错误/busy通知使用有界最佳努力队列；拥塞时可丢失，不得在客户端假设无应答即执行成功。
正常已入队命令仍预留最终result额度，不能静默丢失。
多个请求的accepted和result可交错，按id关联，不依赖输出行的相邻关系。

```text
accepted id=2
result id=2 rejected reason=not_ready mode=standby ready=0 owner=none session=0 speed=0.0000 yaw_rate=0.0000 output=disabled fault=none
```

arm在默认模拟装配中始终返回not_ready，这是有意的输出许可检查。

| reason | 含义 |
|---|---|
| ok | 应用成功 |
| invalid_command | 未知命令、参数个数或格式错误 |
| invalid_argument | 数值越界或无效来源/会话 |
| not_owner | 当前会话无驾驶权 |
| busy | 驾驶权被占用，或接入队列/结果额度已满 |
| stale | 指令过期、未来时间或序号不递增 |
| not_ready | 状态、控制器、电机或周期未就绪 |
| faulted | 故障锁存，需先解除原因再reset |
| invalid_mode | 当前模式不允许此操作 |
| line_too_long | 整行超长，未执行 |

ESP32的emergency在RX解析后先触发只撤销锁存，再覆盖独立通知邮箱；即使普通请求队列与回复额度满也生效。
重复emergency可合并，应用仅保证最后邮箱请求的result（不先发送accepted）；实际禁用不等待应答。
普通管理请求携带提交代次，旧代次拒绝stale；锁存后除help/status/emergency外拒绝faulted。
UART发送阻塞不阻塞RX，但串口溢出丢字节、RX无法调度、CPU/电源失效不受此机制保证。
本批门控无恢复/供能入口；独立硬件联锁、校准可撤销和电气关断时序需在真实驱动前完成。
启动阶段ESP-IDF/ROM日志先于应用协议出现；程序应从event行之后解析。

## 可选只读诊断

启用CONFIG_ROBOT_V4_READONLY_DIAGNOSTICS后约1Hz输出diag行，不是订阅命令。
accel_mps2 / gyro_radps为原生轴；m0_rad/m1_rad为单圈角度；imu_us/m0_us/m1_us是最近成功事务完成时刻。
*_valid结合本次读取成功与TX格式化时的年龄计算（100ms显示阈值，不是实车安全限值）。无data-ready不刷新时间。
*_errors累计读取/初始化不可用次数，magnet status为0x20表示磁场有效。
physical_outputs=disabled表示程序没有使能/PWM输出路径，不是物理测量结果。
status仍展示模拟RobotState，不能拿diag的实物样本与status混成已融合车体状态。

运行期普通SDK日志已在协议启动前关闭并重定向至丢弃回调，避免I²C错误从应用任务同步写UART0。设备错误仍通过diag计数暴露；ROM/panic输出不在普通协议保证内。

valid是格式化时刻的判断，不是客户端收到时的实时保证；TX等待和线路延迟会增加年龄，客户端须结合时间戳与接收间隔处理。
