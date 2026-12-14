# 来源快照

来源：用户维护的 foc 仓库 `components/dengfoc_v4`。
提交：`a9491a80b6cd3d9660916e8e648b3270ca66d4c9`（2026-12-14 只读提取）。
当前保留原始源码与 LICENSE/NOTICE；不包含教学应用、自动校准或启动器。
BSP 中的电流增益50仅为原始课程默认值，本项目第一批不初始化电流控制，不将其视为实物已确认值。

本组件有 enable API，但第一批应用只调用 init/emergency_stop，不调用 enable。
只读适配不等于功率桥硬件急停；GPIO12的启动电平和关断延迟仍需板级实测。
