# 烧饼｜哨兵电控工程

基于湖南大学 RoboMaster 跃鹿战队 `basic_framework` 开发，使用 RoboMaster C 板控制全向底盘和哨兵云台。

## 当前状态

| 项目 | 当前记录 |
| --- | --- |
| 远程分支 | `sentry`，固件基线 `f6cc7d5` |
| 本地调试 | `check`，含本轮 CAN2 电机 ID 映射调整 |
| 云台 | 大 yaw 单轴遥控测试。大 yaw 为 CAN1 GM6020 ID 3。小 yaw 与 pitch 暂停控制 |
| CAN2 电机 | 右摩擦轮 ID 5、左摩擦轮 ID 8、拨弹盘 ID 4 |
| 验证 | 基线从空目录构建通过。映射调整后重新编译和链接通过。新固件的写入和实车表现待记录 |

[GitHub 工程与分支](https://github.com/devb00ker/basic_framework/tree/sentry) · [固件基线提交](https://github.com/devb00ker/basic_framework/commit/f6cc7d5faa5904ba013682220d44ec2450119f59)

## 操作速查

| 输入 | 当前固件行为 |
| --- | --- |
| C 挡、暂停键或遥控离线 | 整车进入急停处理 |
| N 挡 | 左摇杆控制底盘，右摇杆横向控制大 yaw |
| S 挡 | WASD 控制底盘，鼠标横向控制大 yaw |
| 拨轮或 Q | N 挡拨轮偏离中位超过阈值时启用小陀螺，S 挡按 Q 切换 |

遥控串口接 C 板丝印 `UART2`，固件使用 `USART1`（`huart1`，921600 baud）。大 yaw 在控制模式有效且收到电机反馈时，从当前位置接管。急停或大 yaw 反馈掉线时停止该轴输出。

## 构建与版本

用 CLion 打开 `D:/1CLiongithub/basic_framework`，选择 Arm GNU Toolchain、CMake Debug 和 Ninja，构建 `basic_framework.elf`。构建目录会生成 ELF、HEX 和 BIN。终端装有同一套工具链时，可在仓库根目录运行以下命令。

```sh
cmake -S . -B cmake-build-debug -G Ninja
cmake --build cmake-build-debug --target basic_framework.elf
```

CLion 使用仓库的 `openocd_dap.cfg`，通过 CMSIS-DAP 与 SWD 连接 C 板。首次切到哨兵分支时，先在 Git 中执行 Fetch，再从 `origin/sentry` 检出同名本地分支。实车验证时记录分支、提交号、构建产物和测试工况。

## Obsidian 导航

- [[烧饼/Project|项目说明]] · 版本、硬件映射与源码入口
- [[烧饼/Development Progress|开发进度]] · 构建结果、历史节点与实车验收
- [[烧饼/Decisions and Pitfalls|决策与踩坑]] · 电机 ID、遥控挡位与调试经验
- [[烧饼/关系图谱|关系图谱]] · 笔记导航与固件数据流

旧版 2026-11-17 的调试记录保存在“盐师老boo”样板及当时的仓库 README。[历史 README](https://github.com/devb00ker/basic_framework/blob/83a6e9c9eebe659f2a3af6f47e025dac1ef7c68c/README.md)
