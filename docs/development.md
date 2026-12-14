# 开发指南

## 核心阅读顺序

1. `robot_types/include/robot/types.hpp`：各层传什么。
2. `robot_app/include/robot/demo_robot.hpp`：如何把模块装配起来。
3. `robot_app/runtime.cpp`：状态、输出许可、tick和请求处理。
4. `robot_input/command_arbiter.cpp`：驾驶来源、有效期和序号。
5. `robot_control/controllers.cpp`：速度PI、姿态PD、LQR和转矩分配。
6. `robot_debug/protocol.cpp`：文本变成业务请求，结果变成应答。
7. `robot_comms/uart_console.cpp`与`robot_app/idf_runtime.cpp`：任务间如何交接。

上述模块路径均位于components下。main只启动，不处理控制算法。

## 两种构建

主机构建只编译纯C++核心、测试和robot_demo，不能包含FreeRTOS或ESP-IDF头文件。
ESP32构建使用同一核心，加上UART、队列和周期任务。SDK内部保留GNU C++扩展；
主机使用严格C++17，避免意外依赖SDK扩展。

```sh
cmake -S . -B build-host -DROBOT_HOST_BUILD=ON
cmake --build build-host
ctest --test-dir build-host --output-on-failure
```

```sh
. /path/to/esp-idf/export.sh
idf.py -B build-esp32 build
```

修改共用头文件必须同时验证主机和ESP32构建。

## 接入真实硬件

为ImuReader、StateEstimator、MotorIO新增独立实现，保留现有模拟实现供主机验证。
新增真实装配入口时，分开配置板级参数、控制参数和运行阈值；不修改NullMotors使其输出。
MotorIO的ready必须代表初始化、编码器/电流校准和驱动状态均符合运行条件。

先确定紧急禁用、故障锁存和输出授权，再连接真实驱动。
FOC接口封装周期服务，不能把整个应用交给教学例程里的无限循环。
传感器采集和电机反馈应明确采集时间、读失败行为和最大执行时间。

## 新增通信入口

协议适配先转换为Request或最新驾驶快照，再交给应用。
蓝牙回调中不要做控制计算或打印每个数据包。所有BLDCMotor和控制器状态由应用任务修改。
目前QueueRequestSink供UART使用，结果路由只有UART消费者。
接入多客户端时增加按来源/会话路由的结果出口，不能让多个接收者争抢同一结果队列。
手机蓝牙与Bluepad32共用BTstack；Wi-Fi/BLE写请求需实现授权后再开放。

## 测试和格式

行为测试检查来源仲裁、断线归零、计算结果、故障锁存和串口解析。
测试预期值手算，不重复实现算法；不为注释、目录或单纯字段复制编写测试。

```sh
python3 tools/format.py
python3 tools/format.py --check
```

需要系统可执行的clang-format，格式见`.clang-format`。
文件按职责拆分，公开接口说明单位和所有权，关键运行逻辑配注释。
修改后更新实现清单；改变架构同时更新设计主文档。

## V4第一批补充

BSP快照与组件依赖已接入，见third_party/README.md与docs/v4-readonly-bringup.md。
格式脚本覆盖维护的C++/头文件；排除原样保存的dengfoc_v4快照。BSP真实C源码通过主机外设替身测试，不等价于硬件验证。
UART RX只解析/入队或撤销安全许可，TX独占协议写出；应用独占Runtime。
只读采集采用SensorRegisters可测试传输边界，IDF适配每次事务5ms超时，不做无限重试。
后续不得把只读采集对象和原生AS5600对象并行读取同一编码器；应桥接为同一采集源。
