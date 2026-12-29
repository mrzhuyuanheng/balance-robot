# 开发与接入指南

## 阅读顺序

1. `main/app_main.cpp` → `components/robot_app/app.cpp`：唯一V4应用与硬件装配。
2. `robot_core/include/robot/types.hpp`：SI数据和状态；`imu.hpp`、`attitude_filter.hpp`、`controller.hpp`、`transport.hpp`是替换边界。
3. `robot_drivers/bmi160.cpp`、`as5600.cpp`：分别采集单设备；`i2c_register_io.cpp`做有界硬件传输。
4. `robot_core/loop_cadence.cpp`、`imu_conditioner.cpp`、`wheel_tracker.cpp`、`complementary_filter.cpp`与`state_estimator.cpp`：单所有者1kHz/200Hz分频节拍、右手正交IMU映射与静止零偏校准、单次读取编码器多圈展开/零速可归零轮速追踪与姿态/状态组合，与寄存器分离。
5. `robot_core/pid_controller.cpp`、`lqr_controller.cpp`、`control_math.cpp`、`foc_motor_adapter.cpp`：策略、转矩分配与非阻塞1kHz双轴FOC校准/力矩协调。
6. `robot_core/runtime.cpp`、`command_arbiter.cpp`、`output_permit.hpp`：状态、驾驶权与板级输出许可边界；`robot_drivers/v4_output_permit.cpp`与`v4_foc_stage.cpp`封装V4 GPIO12临界区锁存门控及零二次I²C的`esp_simplefoc`硬件级。
7. `robot_core/line_protocol.cpp`、`protocol.cpp`、`diagnostic_protocol.cpp`、`telemetry_protocol.cpp`：ASCII组行/解析/文本格式化与小端COBS+CRC16紧凑二进制遥测编解码/链路跟踪。
8. `robot_app/uart_console.cpp`负责RX/TX任务；`robot_drivers/uart_transport.cpp`只负责字节IO。
9. `pc/telemetry_codec.py`、`recorder.py`、`workbench.py`：PC侧零外部依赖COBS+CRC16解码、`.cobs`录制/CSV导出、串口实时SSE桥接与三维/多曲线调试台（回放模式强制只读，禁止命令出口）。

算法/协议头文件不含IDF。仅robot_drivers、BSP、app依赖硬件；驱动不反向依赖app。
具体实现直接在app装配，不用工厂/注册表。模拟装配在tools/support，不进生产公共头文件。

## 主机验证

```sh
cmake -S . -B build-host -DROBOT_HOST_BUILD=ON
cmake --build build-host
ctest --test-dir build-host --output-on-failure
python3 tools/format.py --check
./build-host/robot_demo
./build-host/robot_sitl
./build-host/robot_sitl --bin /tmp/v4_sitl_telemetry.cobs
python3 -m pc.workbench sitl --export-html /tmp/v4_sitl_workbench.html --export-csv /tmp/v4_sitl.csv
python3 -m pc.workbench replay -i /tmp/v4_sitl_telemetry.cobs --serve --port 8765
python3 -m pc.workbench live -p /dev/ttyUSB0 --record /tmp/v4_live.cobs --port 8765
# 远程 Tailscale RFC2217 或 Windows COM 口示例：
python3 -m pc.workbench live -p rfc2217://100.x.y.z:4000 --host 0.0.0.0 --port 8765
```

主机编译真实core和设备寄存器逻辑；IDF设备传输由替身隔离。模拟演示按输入事件推进，不是物理实时仿真。
不要通过删健康/时间检查来简化代码；测试关注行为，不测试搬文件或逐行复制算法。

## 固件验证

```sh
. /path/to/esp-idf/export.sh
idf.py -B build-esp32 menuconfig
idf.py -B build-esp32 build
```

当前仅V4＋BMI160/AS5600。传感器始终初始化，菜单诊断开关只控制约1Hz输出；可选PID/LQR均未配置实物参数。
固件不烧录即不宣称硬件验证；真实输出仍关闭。构建独立配置示例见v4-readonly-bringup.md。
共用或固件代码改变后运行主机CTest、格式检查和ESP32编译；选择相关的控制配置检查条件分支。

## 接口实现约定

- ImuReader：只采集SI样本并处理错误/成功时间，坐标和校准含义必须明确。现在仅Bmi160。
- AttitudeFilter：用样本时间，不能把重复查询当新采样。当前互补滤波是原生小角度诊断；后续Kalman实现复用同接口。
- StateEstimator：调用者先确认姿态/轮反馈是车体坐标、已校准且年龄/时序有效，再做组合。
- Controller：PID/LQR只计算，不读硬件/全局时钟或打印；配置有单位、有限性和显式ready。
- ByteTransport：read有超时，write在TX可阻塞，返回完整帧是否被传输接受；不等于远端确认。
- LineProtocol/RequestSink：通信不写控制器/电机；新增来源需独立会话、结果路由与授权，不能多个消费者争抢UART结果队列。
- RegisterIO：单设备端点，BSP拥有总线生命周期；不可同时另建原生AS5600读取者。

真实MotorIO后端须区分CalibrationState（Unavailable/Idle/Running/Ready/Failed）、start_calibration(permit_generation)、disable与ready，不能直接调用教学foc::run。
step_motor_lifecycle保证Standby与Fault始终调用disable关闭功率，calibrate可被disarm或emergency随时中止；Runtime要求正值max_tilt_rad并在超倾角时锁存Fault::Tilt。
共享GPIO12由唯一板级许可控制，急停只能撤销；旧代次检查必须在实际enable处原子实施。


## 2026-12-15结构收拢

IDF组件收拢为dengfoc_v4、robot_drivers、robot_core和robot_app。core内部仍按单职责拆文件，不按每个小接口拆组件。
通用IMU/滤波/控制/字节收发/行协议头位于robot_core/include/robot；当前实现分别为Bmi160、ComplementaryFilter、PID/LQR、UartTransport/LineProtocol。

LineProtocol遇到ByteTransport负读错误时调用reset_input，丢弃不完整帧；不能把中断前后的字节拼成命令。
只读诊断中的buses字段只表示两条总线初始化；m0_endpoint/m1_endpoint表示设备添加；imu_endpoint还包含芯片初始化结果，imu_init表示BMI160初始化及回读成功。
