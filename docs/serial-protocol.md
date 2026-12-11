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
| emergency | 请求故障锁存并禁用输出；模拟命令，不是可靠物理急停 |
| reset | 故障条件解除且核心就绪时回到待机，不自动arm |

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
applied表示目标或状态已写入，不表示实际电机已经跟随。
入队失败直接返回 `result id=... rejected reason=busy`，不会先返回accepted。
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

物理急停的优先队列和硬件联锁在真实驱动接入前实现。
首版管理请求统一FIFO，emergency在队列满时也会返回busy，必须检查最终结果。
启动阶段ESP-IDF/ROM日志先于应用协议出现；程序应从event行之后解析。
