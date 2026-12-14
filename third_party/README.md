# 外部依赖与来源

## 已接入（第一批，只读阶段）

- `main/idf_component.yml` 固定 `espressif/esp_simplefoc ==1.4.2`；ESP-IDF `>=5.5.2,<5.6`。
- `dependencies.lock` 入库，记录解析后的版本和组件哈希。第三方组件由管理器下载至忽略的 managed_components；不复制本机下载目录。
- V4 BSP：`components/dengfoc_v4` 来自用户 foc 工程提交 `a9491a80b6cd3d9660916e8e648b3270ca66d4c9`。
  原始源码、构建文件与许可保持原样，新增 UPSTREAM.md 记录来源；Apache-2.0，见组件 LICENSE/NOTICE。
- 不链接 foc 的 examples/common 启动器、Commander 或控制常驻循环；不依赖任何本机绝对路径。

本轮解析（外部 SDK v5.5.4-1037-g1576525dac）：

| 组件 | 版本 |
|---|---|
| esp_simplefoc | 1.4.2 |
| arduino-foc | 2.4.0~1 |
| i2c_bus | 1.5.2 |
| iqmath | 1.11.0~1 |
| cmake_utilities | 1.4.1 |

固定并编译依赖不代表已创建/启用 FOC。本批无 BLDCMotor、PWM或电流环运行对象。

## 已跑通配置的保留边界

foc 的 08 示例 defaults 为 CPU240MHz、输出/对齐3V、电流P=5、I=200；磁盘现存 sdkconfig 与
build/config/sdkconfig.h 为 CPU160MHz、输出/对齐1V、电流P=0.5、I=10。两者 Iq限幅均为0.3A。
这些只是读取时的文件对比，不代表已确认板上固件。本批不选择其中一组、不把示例增益/限值迁成实物配置。
接第二批前需归档用户最新实际跑通固件对应的提交、有效配置、依赖锁与启动日志，并明确两轴验证范围。

## 后续

Bluepad32 固定上游提交和 BTstack，按官方 ESP32 初始化/CMake 接入；本批不接蓝牙或 Wi-Fi。
BMI160/AS5600 只读寄存器访问不依赖 Arduino 库；设备地址和 V4 接线来自平衡车资料/原理图。
未复制商家应用或手册进构建，不扩展第三方材料的再分发许可。
