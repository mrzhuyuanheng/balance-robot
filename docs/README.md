# 文档入口与维护约定

[软件设计主文档](plans/2026-12-11-software-framework-design.md) 是当前架构的维护位置。
设计职责变化直接更新此文档，注明日期，并与相关代码放在同一提交中。

| 文档 | 用途 |
|---|---|
| [设计](plans/2026-12-11-software-framework-design.md) | 当前目标、边界、状态、控制和并发约定 |
| [实现清单](implementation-status.md) | 真实交付情况与接入顺序 |
| [串口协议](serial-protocol.md) | 命令、单位、应答与有效期 |
| [开发指南](development.md) | 模块入口、测试与格式化 |
| [验证记录](validation.md) | 执行环境与验证范围 |
| [初期实施计划](superpowers/plans/2026-12-11-initial-framework.md) | 本轮任务与执行记录 |
| [历史讨论HTML](discussion/software-framework-discussion.html) | 设计背景和图示 |
| [历史讨论Markdown](discussion/software-framework-discussion.md) | HTML原稿，便于检索 |

历史讨论稿保持归档，不要求与每次代码变化同步；阅读当前行为请看设计、协议和实现清单。
涉及硬件的结论附测量条件，避免把模拟测试或编译通过写成实物验证。

- [V4只读接入](v4-readonly-bringup.md)：四组件结构下的传感器诊断、构建选项和未验证边界。
- [V4首次地面自平衡调试手册](v4-floor-balance-bringup.md)：断电阻尼与零点检查、12V 校准、手护分级试跑与 SITL 起始参数速查表。

## 后续方案讨论（不作为功能完成证明）

- [实时遥测与 PC 调试台](discussion/2026-12-17-telemetry-and-pc.md)：带宽预算、消息与时间约定、记录及控制边界。
- [数字孪生与闭环仿真](discussion/2026-12-17-digital-twin.md)：商家网格、实车与仿真模式、MuJoCo 试验及待验证参数。
- [Zephyr 适配初评](discussion/2026-12-17-zephyr-assessment.md)：交叉编译记录、复用范围、双轴 FOC 风险与迁移条件。
- [蓝牙手柄操控与多通道单一控制权](discussion/2026-12-28-gamepad-and-multi-link-authority.md)：八位堂/北通双模接入、单一控制源全动作仲裁、每通道独立遥测及 ESP32 避坑边界。
