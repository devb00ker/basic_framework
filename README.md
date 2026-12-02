# 烧饼｜哨兵电控工程

基于湖南大学 RoboMaster 跃鹿战队的 `basic_framework`，使用 RoboMaster C 板控制全向底盘和摄像头云台。发布分支为 `sentry`，本地调试分支为 `check`。

## 当前状态

| 项目 | 2026-12-02 版本 |
| --- | --- |
| 底盘 | 小陀螺采用自适应降速，自旋指令以原值的 **70% 起步、90% 封顶**。云台跟随余量不足时回落至最低 45%，航向反馈不可用时自旋目标清零 |
| 云台 | **随动稳向已实现并通过实车测试**。底盘自旋时大 yaw 反向补偿，右杆回中时保持镜头朝向，右杆仍可调整朝向和俯仰 |
| Shoot | **失能**。主循环不初始化或调度发射任务，遥控器和键鼠均无发射命令 |
| 验证 | 固件构建、C 板烧录和读回校验通过。实车确认起步和持续自旋时画面均稳 |

[GitHub 工程与分支](https://github.com/devb00ker/basic_framework/tree/sentry)

## 操作速查

| 输入 | 当前固件行为 |
| --- | --- |
| C 挡、暂停键或遥控离线 | 整车进入急停处理 |
| N 挡 | 左摇杆控制底盘，右摇杆控制镜头朝向和俯仰 |
| S 挡 | WASD 控制底盘，鼠标控制镜头朝向和俯仰 |
| 拨轮或 Q | N 挡拨轮偏离中位超过阈值时启用小陀螺，S 挡按 Q 切换 |

遥控串口接 C 板丝印 `UART2`，固件使用 `USART1`（`huart1`，921600 baud）。底盘平移以前进杆对应镜头实际水平朝向，方向随大小 yaw 的合成角更新。

## 实车验证

70% 起步、90% 封顶的配置下，板载采样记录到的最高自旋指令为 **73.2%**，补偿余量不足时回落至 **45%**。最长的固定航向片段持续约 **9.04 秒、4.39 圈**，估算底盘平均转速约 **175°/秒**。该片段的板载航向误差绝对值 95 分位为 **8.38°**，采样最大值为 **11.54°**。

## 构建与版本

在 CLion 中选择 Arm GNU Toolchain、CMake Debug 和 Ninja，构建 `basic_framework.elf`。构建目录会生成 ELF、HEX 和 BIN。终端装有同一套工具链时，可在仓库根目录运行以下命令。

```sh
cmake -S . -B cmake-build-debug -G Ninja
cmake --build cmake-build-debug --target basic_framework.elf
```

CLion 使用仓库的 `openocd_dap.cfg`，通过 CMSIS-DAP 与 SWD 连接 C 板。首次切到哨兵分支时，先在 Git 中执行 Fetch，再从 `origin/sentry` 检出同名本地分支。

## Obsidian 导航

- [[烧饼/Project|项目说明]] · 版本、硬件映射与源码入口
- [[烧饼/Development Progress|开发进度]] · 构建结果、历史节点与实车验收
- [[烧饼/Decisions and Pitfalls|决策与踩坑]] · 电机 ID、遥控挡位与调试经验
- [[烧饼/关系图谱|关系图谱]] · 笔记导航与固件数据流

旧版 2026-11-17 的调试记录保存在“盐师老boo”样板及当时的仓库 README。[历史 README](https://github.com/devb00ker/basic_framework/blob/83a6e9c9eebe659f2a3af6f47e025dac1ef7c68c/README.md)
