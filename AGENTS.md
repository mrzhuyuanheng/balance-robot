# Development instructions

- 当前阶段和已实现能力以docs/implementation-status.md为准，不能把模拟能力描述成实物支持。
- 软件设计在docs/plans/2026-12-11-software-framework-design.md维护；改变边界时同步修改。
- 不修改相邻的foc或bluepad32仓库，不引入本机绝对路径构建依赖。
- main保持装配入口；纯C++核心不能包含ESP-IDF头文件。
- 通信不直接写控制器和电机；应用任务是运行状态的唯一所有者。
- 不猜测实物增益/阈值，不把NullMotors改成真实输出。
- 接真实驱动前完成独立紧急禁用通道和板级输出许可设计。
- 完成代码变更后运行主机CTest、格式检查；共用或固件代码变化还需ESP32编译。
- 关键逻辑解释单位、时序和所有权，保持代码易读并按职责拆文件。
