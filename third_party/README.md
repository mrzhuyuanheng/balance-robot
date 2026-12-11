# 外部依赖接入计划

初始骨架不下载外部FOC或蓝牙组件。以ESP-IDF自带UART和FreeRTOS验证模块边界。

- FOC：后续通过ESP-IDF组件管理器固定esp_simplefoc版本，核对传递依赖与ADC实现。
- Bluepad32：固定上游提交，连同对应BTstack子模块按官方ESP32初始化/CMake方案集成。
- 必要BSP：只复用板级职责，保留来源和许可文件。

不能把本机`/home/yhzhu/esp/...`写成构建依赖。当前调研基线见软件设计文档。
当前没有submodule或可运行的蓝牙适配，不要把此目录说明理解为依赖已经接入。
