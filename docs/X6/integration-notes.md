# Droneer X6 分支合并记录

本分支合并了 songtaoo/FMT-Firmware 默认分支截至 d2c7c9d8 的 13 个上游提交，保留 Droneer X6、CUAV V6X、自动 FMTIO 更新、使用手册和 PDF。

上游改动涉及多旋翼控制器、FMS、CF INS、动力学模型、通信及平台宏。新增控制参数 MC_RESPONSIVENESS 默认值为 0.5。因此本分支编译产物的算法版本已有变化，之前实板校准、姿态和舵机验证不能代替合并后的回归测试。

Droneer X6 和 CUAV V6X 构建入口已补充上游要求的 VEHICLE 与 SIM_MODE 宏。Droneer 默认互补滤波、ECL 以及 CUAV 固件均编译通过，封装镜像与板号校验通过，15 项 IO 模拟测试通过。尚未烧录合并后的版本或进行飞行验证。

当前 Markdown 和 PDF 手册随源码保存。历史压缩包、旧导出文件与本地构建产物未纳入本次提交。
