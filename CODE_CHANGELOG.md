# C板正式源码修改记录

本文件用于记录 `basic_framework` 的每次功能修改。以后修改源码时，应在本文件顶部追加日期、目的、涉及文件、行为变化和验证结果；不得只修改代码而不更新记录。

## 2026-12-26：遥控/导航最低非零平移 0.2、最高平移增加 50%、轮速上限 5500 rpm

- 按用户连续要求实现：两种模式非零平移合目标最低 0.2 m/s，最高从约 0.7275267 提高 50% 至约 1.0912901 m/s；四轮转子目标上限最终按用户明确指示设为 5500 rpm。小陀螺最高角速度、大 yaw 巡扫速度与普通加速度参数保持原值；“提高 0.5 倍”按平移乘 1.5 处理。
- `application/chassis/chassis_tuning.h` 新增遥控最大历史输入 198000（原 132000）、单位换算及 0.2 m/s 下限，导航 MIN/MAX 改为 0.2/1.0912901，统一轮速 5500；遥控原数值加速度 220000/s 保留，新满杆约 0.9 秒达到，修正相关注释。最低值是目标地板，停车/死区零/急停仍为零，真实起停或功率受限瞬时速度不保证大于 0.2。
- `application/chassis/chassis_math.h` 新增 `ChassisRemoteTranslation()`：遥控死区后按合向量等比例抬下限、限上限；`application/cmd/robot_cmd.c` 的 RemoteControlSet 使用新满杆比例及此函数。原遥控没有独立固定最低目标，本次为新增，非将遥控旧 0.4 下调；导航沿用已授权新目标的原向量限速函数读取新常量。
- 最大平移叠加原最高旋转的理论单轮需求约 2554.839+2069.213=4624.052 rpm；旧 4500 不足，初步核算 4800 可覆盖，随后用户指定 5500，最终采用 5500，理论余量约 875.948 rpm。保留原混控、功率/电流、反馈、急停和恢复保护，不宣称软件上限等于实车必达。
- `application/navigation/usb_navigation.c` 调试 revision 从 8 更新为 9，build_id 仍为 0x20261226。协议字段/坐标/轮式实际速度反馈修正保持。
- 扩展/同步 `test_command_refresh.c` 的实际遥控普通/小陀螺死区、微推、正负、斜向和满杆，`test_chassis_omni.c` 两种模式的全方向新上下界与 5500 余量，`test_chassis_navigation.c` 将遥控等效比较由 32 扩展为 96 组并覆盖新最高平移，`test_usb_scan.c` 同步最低 0.2、最高 1.0912901、合速超限与最高平移旋转混合、实际反馈；原停车/健康恢复用例保留。
- 同步协议 MD、测试 README；源码根目录新增并导出桌面《底盘遥控与导航速度调整及5500rpm说明_给Jetson端_2026-12-26.md》，给出新合速度、轮速计算、遥控最低值语义、Jetson 需同步的 MPPI/输出/碰撞/制动参数及最新哈希；此前持续小陀螺交接文档加后续参数提示，旧正文为历史快照。
- 最终配置九组 PC 回归通过，正式固件编译链接通过（CLion 2026.3.2），FLASH 120260 B、RAM 80584 B；原 newlib 裸机链接警告保留。模型混合轮速峰值 4624.052 rpm、96 组实际遥控/导航稳态等效通过。ELF SHA256 `24855162060CBD845BCFC284426EF5D3A3AEC497611A73752B72C00A8BFA389C`；BIN SHA256 `9DE90911AB7271F7AFDEA5A08AF8EC4A43B799CC44E5175280B64EAA7CB4D95E`。
- 未修改或执行 Jetson 源码/规划配置；未烧录、未授权、未实际驱动车辆，实测速度与功率受限时的方向/制动尚未验收。

## 2026-12-26：持续小陀螺导航配合核对、0x8001 实测 XY 修正与四轮控制交接

- 依据用户提供的《Jetson持续小陀螺导航改动与C板配合要求_2026-12-25.md》，核对现有纯转/混合速度、全向轮矩阵、4500 rpm 混控、真实反馈与原保护。用户补充明确：参考遥控小陀螺的四轮运动控制，但导航不需要保持或跟随云台正方向，只需执行 Jetson 到点导航。因此不增加 C 板 S 档强制自转、不把遥控枪口方向变换重复施加到导航；当前运动控制公共路径保持。
- 发现实际缺项：`application/navigation/navigation_adapter.c` 的 `NavigationAdapterGetChassisFeedback()` 旧 XY 逆解与当前正解不互逆，导致 USB 0x8001 平移反馈相当于 `(-vy_true,vx_true)`。以独立正解生成实际逻辑轮速回归复现失败后，修正为标准前/左车体系逆解，wz 不变；仍来自真实 CAN 轮速，不回显目标。帧长度、单位、命令坐标和原 flags 保留；Jetson 若有旧错误补偿须同步移除。
- `application/navigation/usb_navigation.c` 调试标识改为 build_id=0x20261226、diagnostic_revision=8，用于区分反馈修正版，不新增 USB 消息或改变 0x8003/0x8004/0x8006 的版本。
- 新增 `tests/gimbal_scan/test_chassis_navigation.c`，运行正式 ChassisTask：3240 组全方向混合轮速，12 秒固定地面方向平移+小陀螺且变化云台角，不重复变换；32 组实际遥控小陀螺与导航等效四轮稳态对比；反馈非目标来源、零输入/失能/故障清斜坡验证。当前参数测试峰值约 3772.376 rpm、低于 4500；不证明真实功率受限时速度必达。
- 扩展 `test_usb_scan.c`：3240 组测量逆解、真实 0x8001 字节与 CRC、轮反馈无效位，持续纯转/旋转平移/XY 改变/纯转保持与 0.8 rad/s² 请求斜坡、±3.016 拒绝。复用原心跳/命令超时、Pause/STOP、会话恢复与旧指令不重放用例。
- 新增最小 PC `stubs/FreeRTOS.h`，扩展主机 usart.h UART6 与 arm_math.h sin/cos；`run.ps1` 纳入新增第九组，更新 README。首次遥控对比遗漏模式切换的真实停车边界、把历史标度斜坡留给 SI 命令而失败，补充 ZERO_FORCE 前置后通过，未为测试修改正式底盘控制逻辑。
- 同步 `application/navigation/USB_NAVIGATION_PROTOCOL.md`，新增同目录《C板持续小陀螺导航配合实现说明_给Jetson端_2026-12-26.md》并复制新 MD 到桌面。说明包含 Jetson 想要地面移动时的底盘实际 odom 航向转换、0/90/180/270° 发包、八方向 XY、LF/RF/LB/RB 与 ID1/2/4/3、电机反向、四轮混控数值例、功率限制、反馈修正及恢复握手。旧桌面文档保留为历史快照。
- 验证：新版 CLion 2026.3.2 CMake/Ninja 正式增量编译链接通过，九组 PC 回归全部通过；FLASH 120240 B、RAM 80584 B，129 个 MCU 单元、tests 单元 0；保留原 newlib 裸机系统调用链接警告。ELF SHA256 `29262D04F83741071066BE8724A2BF8994415AF5510A90153376378F17066394`；BIN SHA256 `BFDC9FF5A1E90219038A688492138DAF0EB6B984207225839A87CD8928B6F90C`。
- 本轮未烧录、未授权、未发目标或驱动车辆；未修改/执行 Jetson ROS 软件。本机软件模型不代替实测供电、轮速跟随、机械方向、雷达安装外参或持续导航到点验收，用户输入文档关于对端测试和已烧录状态未视作本版实机证据。

## 2026-12-18：导航未锁敌大 yaw 地面巡扫改为 3 秒一圈

- 按用户要求将 `application/gimbal/gimbal_scan.h` 的 `GIMBAL_SEARCH_RATE_DPS` 从 90.0f 改为 120.0f（360°/3 s），仅改变未锁敌 SEARCH 地面巡扫目标。继续复用遥控小陀螺共享自稳逻辑，普通加减速度保持 90°/s²，静止起步约 1.33 秒达到目标；TRACK 上限仍为 90°/s，人工接管上限仍为 15°/s。3 秒一圈指稳定目标速度，不包含启动斜坡。
- 更新 `test_gimbal_scan.c` 的 SEARCH 速度预期与达到目标的时间窗口，更新 `test_gimbal_outputs.c` 正反底盘旋转下的地面速度预期。首次模型回归在最大反向底盘转速时因旧“小 yaw 始终小于 3°”预期失败；查明此时大 yaw 需约 292.78°/s，超过原 260°/s 前馈预算但仍低于 300°/s 总预算，小 yaw 会保留约 (292.78−260)/5=6.55° 偏角。本次不改变正式控制器限幅，测试按既有角度环预算验证该预期偏角、真实软限位内和地面航向误差小于 1°，其他工况仍要求小 yaw 小于 3°，地面速度误差仍要求小于 1°/s。
- 同步工程 `application/navigation/USB_NAVIGATION_PROTOCOL.md` 的巡扫速度/起步时间/正反底盘补偿示例及测试 README。本条为新参数当前记录，历史桌面文档中的 90°/s 和旧固件哈希为此前快照。
- 验证：CLion 2026.3.2 自带 CMake/Ninja 正式编译链接通过；该版本自带 MinGW 八组主机回归全部通过，测试 EXE 输出到工程构建目录。FLASH 120244 B、RAM 80584 B；原 newlib 裸机链接警告保留。ELF SHA256 `D817A77503253A505EFE6BC7F5E42BD511223495ECC3862E58CEF72EA95EB715`，BIN SHA256 `D4C3D467D6E8F02BB5F4A6CF8AE72B6BC1DA247CABC43D96B2F4930AE4119880`。未烧录、未验证实车转速/负载与瞬态跟随效果。

## 2026-12-18：大 yaw 电机重新安装后机械零位由 2005 更新为 3420

- 用户已对齐车头机械零位，并报告连续 5 次有效 CAN 采样为 3420、转速 0；据此修改 `application/robot_def.h` 的 `YAW_CHASSIS_ALIGN_ECD=3420` 和 `application/navigation/navigation_adapter.c` 的 `BIG_YAW_ZERO_ECD=3420u`，同步上电回零、回零健康误差、合成航向和 0x8003 相对角参考。
- 用户后续已明确确认本次重装仅改变零位，转向（编码器增量方向）与输出轴传动比均未改变；据此已将源码根目录零位说明及指定桌面 Jetson MD 的条件描述更新为用户确认的事实。已检查正式源码，只有上述两处大 yaw 零位参数需要更改。3420<4096，原相关标志仍为 0。原始单圈角约 150.293°，车头对齐后的相对底盘角是 0°；Jetson 使用 0x8003 相对角时不能再减一遍零位。本次确认补充仅改 MD，不改变源码或固件产物。
- 同步工程 `application/navigation/USB_NAVIGATION_PROTOCOL.md`；新增源码根目录 `大yaw重新安装零位更新说明_2026-12-18.md`，说明原因、调用链、重启参考窗口和外参边界；按用户要求更新桌面 `C板比赛会话与故障自动恢复实现说明_给Jetson端_2026-12-18.md` 的零位说明与当前固件哈希，旧哈希视为历史快照。
- `tests/gimbal_scan/test_usb_scan.c` 静态反馈零位改为 3420，新增实际适配器的 0°、±90°、−180° 和跨圈换算检查。八组主机回归全部通过，使用 CLion 2026.3.2 自带 CMake/Ninja 正式编译链接通过，FLASH 120240 B、RAM 80584 B；原 newlib 链接警告保留。首次 PATH 中另一套 MinGW 未能完成，最终使用新版 CLion 自带 MinGW 并获准写入临时回归 EXE 后通过。
- 当前 ELF SHA256 `DC257A597D2F3CAAA64417593B52981E061EE5A09C15F95F37F8BD9C8CDF9DF0`，BIN SHA256 `6358F375361916FB7B4EA10ACE936D81FFC02724796A8B798C03F79B0456E557`。硬件采样来自用户，本轮未重新采样、未烧录或验证实际回零运动。

## 2026-12-18：构建配置迁移到 CLion 2026.3.2，并完成 15 发/秒固件编译

- 按用户指定使用新安装 `E:\software.E\CLion 2026.3.2`。使用其 `plugins\cmake\bin\cmake\win\x64\bin\cmake.exe`（4.4.2）重新配置 `cmake-build-debug`，Ninja 指向其 `bin\ninja\win\x64\ninja.exe`；不再引用旧的 AppData/Roaming/JetBrains 下 CMake 模块。现有独立 ARM 工具链可用，无需安装额外组件。
- 已核对生成的 `CMakeCache.txt` 中 CMAKE_COMMAND、CMAKE_ROOT、CMAKE_MAKE_PROGRAM 均为新安装路径，当前 build.ninja / rules.ninja 无旧 CMake 路径引用；本次只更新本机构建缓存及修改记录，没有改动工程的交叉编译参数。
- 使用新版 CMake 构建 `basic_framework.elf` 成功，包含遥控器拨弹 15 发/秒的源码修改；FLASH 120240 B、RAM 80584 B。仍有原 newlib 裸机系统调用链接警告，配置时还有原 CMakeLists.txt COMMENT 参数的 CMP0175 警告，均未阻止生成与链接。未烧录或实测。
- 当前 ELF SHA256：`BD793EA85823BACDE169158708FF80D967B3B8753CDBDB02E125F63997F44072`；BIN SHA256：`40F8ECC8B95FC62627B361D66213F1DC759C8B175D8CB381C97C704376F169D4`。此前桌面自动恢复文档内的哈希属于拨弹参数修改前的固件快照。

## 2026-12-18：遥控器模式拨弹速度改为 15 发/秒

- 按要求将 `application/cmd/robot_cmd.c` 的 `RemoteControlSet()` 中 `shoot_cmd_send.shoot_rate` 从 25.0f 改为 15.0f（发/秒）。连续拨弹沿用正式 `ShootTask()` 的每圈 8 发、减速比换算，目标速度为原来的 60%。
- 核对单位及执行链路：`Shoot_Ctrl_Cmd_s.shoot_rate` 为发/秒，`LOAD_BURSTFIRE` 使用该值生成拨弹电机速度参考；保留原按键、摩擦轮使能、卡弹恢复及急停逻辑。
- 验证：已核对单位/正式执行换算，`git diff --check` 通过。首次构建因旧 CLion CMake 模块路径不可访问而未完成；随后按用户提供的 CLion 2026.3.2 安装位置重新生成配置，正式固件编译链接通过，产物已包含本次改动，详见上条记录。未烧录或实测出弹频率。

## 2026-12-18：比赛会话保留、真实健康自动恢复与 0x8006

- 按 Jetson 交接要求新增 `application/navigation/navigation_recovery.c/.h`：真实在线 S 建立会话，暂时故障/遥控离线保留会话，在线非 S 退出；Pause 独立禁止，明确 STOP 锁住停止。必要健康连续 1000 ms 后，必须收到新停用→启用心跳、零速握手及其后另一帧新导航命令才执行，禁止故障前速度自动复活；早到启用边沿不缓存。
- 修改 `usb_navigation.c/.h`、`navigation_adapter.c/.h`：普通角度/轮反馈恢复锁和 USB 链路重入锁改为真实反馈重新确认，无需离开 S；保留原指令 timeout 50～500 ms（Jetson 发 100 即 100）、心跳 200 ms、各反馈有效性与速度限制。USB deinit/未配置/已有心跳超时清目标/接收缓存/旧握手；实际 IMU、三轴 CAN、回零/轴状态与云台恢复均参与中央健康门控。
- 新增独立反馈 `0x8006 v1`，payload 20 字节 `<HIIBBBBBBI>`，flags=0，目标 20 Hz；独立反馈真实遥控在线、S/非 S/未知、Pause、会话、恢复状态和故障原因，不重定义旧帧。ACK detail bit2 实际为组合授权条件，不能当作真 S。旧 0x8003 真实相对底盘反馈、0x8004 地面速度请求保留。发送优先级调整为底盘>ACK>恢复>巡扫>动态角，调试 revision=7，build_id=0x20261218。
- 修改 `application/cmd/robot_cmd.c/.h`、`application/robot.c`、`application/robot_def.h`：在 USB 处理后、底盘消费前刷新当前导航发布消息，堵住同周期旧速度窗口；在线切出 S 同周期停车；离线保留扫描会话上下文但急停仍失能；增加明确 STOP 仲裁输入。
- 修改 `application/gimbal/gimbal.c/.h`、`gimbal_scan.c/.h`：普通故障连续真实健康 1000 ms 自动恢复，清 yaw PID/前馈/请求，从当前位置和零地面速度重新建立共享自稳；独立观察 IMU 连续性，停止时也不伪造健康。健康计时不依赖轴 ACTIVE，避免冷启动 CAN 延迟与回零相互等待；底盘依然要求真实完成回零。云台恢复后中央还确认全部条件 1000 ms，底盘可能等待约 2 秒或更久。
- 严重相邻角跳变仍推进 epoch 并锁大 yaw 参考无效，不靠等待/切档清除；原小 yaw/pitch 硬故障和回零超时也不强清。需要核验真实机械参考、维修/复位，不能用稳定 ECD 假冒重标定。普通 CAN/轮反馈恢复及跨圈不变更 epoch。
- 新增 `test_navigation_recovery.c`、`test_command_refresh.c` 及必要 usart/bmi088 桩；扩展 USB、巡扫、实际 GimbalTask 回归，更新 `run.ps1`、测试 README。覆盖多种故障 2000/2500 ms、995 ms 抖动、未知遥控/重连非 S、Pause、STOP、原超时、握手/零速/新命令及 0x8006 CRC/打包，测试不进入 MCU。
- 同步工程 `application/navigation/USB_NAVIGATION_PROTOCOL.md`；桌面新增独立 `C板比赛会话与故障自动恢复实现说明_给Jetson端_2026-12-18.md`，列明正式接口、线协议握手、逐项触发/持续/停止/恢复验证和固件哈希；桌面综合实现说明及上一份地面巡扫说明顶部补充被本次恢复规则取代的提示，不修改用户提供的 Jetson 输入文档。
- 验证：八组主机回归全部通过；正式固件构建通过，FLASH 120240 B、RAM 80584 B，129 个 MCU 编译单元，tests 单元 0；保留原 newlib 裸机链接警告。最终复核 `git diff --check` 通过。ELF SHA256 `591C9E640B617BD50AF31B7D55FED818EBDC68A76C13AD0A5F8FE91C0FE36F11`，BIN SHA256 `233C5237311048A9B78C90710D9FF1B23B8687824D533EC96F2A290125F65792`。
- 未烧录、未做实车运动/故障注入、未修改或验证 Jetson ROS 源码；Jetson 尚需实现 0x8006 解析和新的线协议握手，软件模型不能当作机械停车时间/整机恢复验收。本次没有新增底盘失能测试运行模式。

## 2026-12-18：导航巡扫复用遥控小陀螺自稳，改为地面速度目标

- 按要求解决底盘转速叠加导航大 yaw 巡扫的问题。`application/gimbal/gimbal.c` 直接让导航和遥控调用同一个 `CoordinateYaw()` / `CameraYawHoldStep()`，导航输入为仲裁后地面速度×周期；删除独立电机相对底盘定速分支。90°/s、90°/s² 改为地面速度/请求斜率，复用现有角度/速度 PID、前馈和小 yaw 残差补偿回中逻辑，`gimbal_tuning.h` 未改。HOLD 也共用遥控松杆制动和地面航向保持。
- `application/gimbal/gimbal_scan.c/.h` 明确请求为地面坐标；TRACK 改由 IMU 实际航向误差生成地面速度，移除仲裁层额外扣底盘角速度，避免重复补偿。自动巡扫从零地面速度请求起步，不以电机相对转速初始化；SEARCH/TRACK/HOLD/导航人工接管均要求 IMU 有效，超时或共享自稳拒绝异常跳变时停 yaw 并锁重入。
- `application/navigation/usb_navigation.c` 调试 build_id 改为 0x20261218，revision=6。0x8003 仍为真实相对底盘角/速度/采样时刻；0x8004 格式不变，速度参考语义改为地面请求，IMU 故障 bit3 扩展到所有导航自稳模式。底盘速度/授权/超时逻辑未改。
- 更新 `tests/gimbal_scan/test_gimbal_scan.c` 的输入字段，扩展 `test_gimbal_outputs.c` 为理想角度环/前馈模型：验证底盘 0/±172.7806/+80/-100/0°/s 切换的地面 90°/s 稳态目标、大小 yaw 协同、地面 HOLD、TRACK ±120°/s 补偿无重复，以及 IMU 超时/异常跳变停机。更新 README、工程协议 MD、桌面综合实现说明，并新增桌面 `C板导航云台地面巡扫自稳变更说明_给Jetson端_2026-12-18.md`。
- 验证：六组主机回归通过，正式固件编译链接通过，FLASH 118408 B、RAM 80448 B；既有 newlib 裸机链接警告仍在。主机模型不模拟真实速度 PI 和负载；原大 yaw 300°/s 预算等能力限制继续生效。本次未烧录、未实测实际地面速度，也未修改 Jetson 软件。

## 2026-12-18：单独导出导航底盘最高转速变更说明

- 按要求在桌面新建 `C板导航底盘最高转速变更说明_给Jetson端_2026-12-18.md`，列出 ±0.5 → 约 ±3.0155903 rad/s 的变更、遥控 31667×70% 的同轮速换算、Jetson 输入单位/边界示例、需同步的限速和检查、现有平移/停车语义及固件构建/回归状态。
- 已重新核对当前速度常量和 ELF/BIN SHA256。本次仅新增交接文档及修改记录，未再修改控制源码、构建或烧录。

## 2026-12-18：导航底盘最高旋转速度对齐遥控小陀螺

- 按要求在 `application/chassis/chassis_tuning.h` 增加 `CHASSIS_NAV_MAX_YAW_RATE_RADPS`，以遥控基础标度 31667 和现有 70% 最大系数按两条运动学的同轮速目标换算，约 3.0155903 rad/s（172.78°/s、28.80 rpm、2.08 秒/圈）。`application/navigation/usb_navigation.c` 使用该正负上限替代原 ±0.5 rad/s 校验，超限仍按原无效帧 ACK/截止处理。
- 导航依然执行 Jetson 提供的 rad/s，不因进入 S 档自动开启底盘自旋；本次未调整底盘角加速度/起停斜坡、平移范围、云台巡扫或导航授权/超时。遥控云台负载降速器没有移入导航；本次对齐的是最高目标，实际速度仍受功率/负载限制。
- 扩展 `tests/gimbal_scan/test_usb_scan.c` 验证正负角速度边界、带平移的执行、超限和非有限角速度拒绝；扩展 `tests/chassis_omni/test_chassis_omni.c` 对比遥控/导航四轮旋转目标，并检查 360 方向最大平移叠加最大角速度时的轮速余量。同步 README、协议 MD、桌面 Jetson 综合实现说明。
- 验证：六组主机回归通过，正式固件编译链接通过，FLASH 118856 B、RAM 80448 B；原有 newlib 裸机链接警告仍在。未烧录，实车转速尚未验证。

## 2026-12-18：大 yaw 巡扫速度与加减速度均设为 90

- 按要求将 `application/gimbal/gimbal_scan.h` 中 `GIMBAL_SEARCH_RATE_DPS` 设为 90°/s、`GIMBAL_SCAN_ACCEL_DPS2` 设为 90°/s²。未锁敌连续巡扫稳定约 4 秒一圈，静止起步约 1 秒达到目标；共享加减速限制同时适用于 TRACK/HOLD/人工接管的普通切换，人工速度上限仍为 ±15°/s，急停/反馈故障仍直接撤销使能。
- 同步 `tests/gimbal_scan/test_gimbal_scan.c` 与 `test_gimbal_outputs.c` 的 SEARCH 目标预期，5 ms 速度变化上限改为 0.45°/s；更新工程协议 MD 和桌面 Jetson 实现说明的当前参数、圈周期、构建资源与固件哈希。
- 验证：六组主机回归全部通过，正式固件编译链接通过，FLASH 118852 B、RAM 80448 B；既有 newlib 裸机链接警告仍在。本次未烧录，实际运动尚未验证。

## 2026-12-18：大 yaw 巡扫加减速度设为 60°/s²

- 按要求将 `application/gimbal/gimbal_scan.h` 的 `GIMBAL_SCAN_ACCEL_DPS2` 从 30 改为 60°/s²，巡扫目标仍为 60°/s，从静止约 1 秒达到目标。SEARCH/TRACK/HOLD 和人工接管共用此普通加减速限制；人工速度上限仍为 ±15°/s，急停/反馈故障仍直接撤销使能。
- 同步 `tests/gimbal_scan/test_gimbal_scan.c` 的起步时间窗口和 `test_gimbal_outputs.c` 的 5 ms 速度变化上限（0.3°/s），以及工程协议 MD、桌面 Jetson 实现说明的加速度、起步时间和最新固件哈希。
- 验证：六组主机回归全部通过，正式固件编译链接通过，FLASH 118856 B、RAM 80448 B；既有 newlib 裸机链接警告仍在。本次未烧录，真实加减速效果未实测。

## 2026-12-18：导航未锁敌大 yaw 巡扫速度设为 60°/s

- 按要求将 `application/gimbal/gimbal_scan.h` 的 `GIMBAL_SEARCH_RATE_DPS` 从 30°/s 改为 60°/s。稳定巡扫约 6 秒一圈；加速度仍为 30°/s²，从静止约 2 秒达到目标。人工接管仍为 ±15°/s，底盘速度和自瞄仲裁保持现有设置。
- 更新 `tests/gimbal_scan/test_gimbal_scan.c` 的起步等待与 SEARCH 速度预期，以及 `test_gimbal_outputs.c` 的实际电机参考预期；同步 `application/navigation/USB_NAVIGATION_PROTOCOL.md` 和桌面 `C板巡扫导航实现结果_给Jetson端_2026-12-16.md` 的当前速度、周期、起步时间、构建资源与固件哈希。旧速度变更专用 MD 保留其原构建快照。
- 验证：六组主机回归全部通过，正式 `basic_framework.elf` 编译链接通过，FLASH 118856 B、RAM 80448 B；既有 newlib 裸机链接警告仍在。本次未烧录，实际 60°/s 运动效果尚未验证。

## 2026-12-16：单独导出导航速度变更交接文档

- 按要求在桌面新建 `C板导航速度变更说明_给Jetson端_2026-12-16.md`，独立说明本次导航合速度最高 0.7275267 m/s、最低非零目标 0.4 m/s、方向保持、零/STOP/超时处理、输入超限 ACK 语义及 Jetson 端需要同步的规划/停车约定。
- 核对当前速度常量及 ELF/BIN SHA256，文档记录此前本轮实际通过的六组回归、构建资源和未烧录状态。本次未再修改源码、编译或执行硬件操作。

## 2026-12-16：导航平移最高速度对齐遥控，最低非零目标设为 0.4 m/s

- 按要求修改 `application/chassis/chassis_tuning.h`：导航平移合速度最高 0.7275267 m/s（当前遥控满杆理论值），最低非零目标 0.4 m/s；导航转子轮速上限由 800 rpm 改为遥控同值 4500 rpm，保证最高平移目标可通过轮速限制。遥控自身参数未改。
- `application/chassis/chassis_math.h` 新增方向保持的导航平移目标处理；`application/navigation/usb_navigation.c` 将原 vx/vy 各 0.3 m/s 的输入限制替换为合速度上限检查；仅在授权/心跳/时效/新指令门控全部通过后将非零低速等比例抬到 0.4 m/s。rx 保留原始指令，target 保存执行目标。零平移、原地旋转、STOP、急停和超时清零均不抬升。wz 上限仍为 0.5 rad/s。超过合速度上限沿用原无效指令 ACK/截止处理，没有改为逐轴限速。
- 更新 `tests/gimbal_scan/test_usb_scan.c`，覆盖真实 USB 解析的零/低速/边界/斜向/微小输入、非有限值及停车；扩展 `tests/chassis_omni/test_chassis_omni.c`，按 360 方向验证速度范围和 ±0.5 rad/s 叠加后的轮速余量；同步测试脚本 `run.ps1` 与 README。
- 更新工程协议 MD 与桌面 `C板巡扫导航实现结果_给Jetson端_2026-12-16.md` 的速度语义、示例和最新构建资源/SHA256。Jetson 端需按实际非零最小目标 0.4 m/s 估算执行速度，停车发零或 STOP；本次未修改 Jetson 源码。
- 验证：六组主机回归全部通过，正式固件编译链接通过，FLASH 118852 B、RAM 80448 B；既有 newlib 裸机链接警告仍在。本次未烧录，以上为目标限制，不代表实车已验证速度。

## 2026-12-16：导航未锁敌巡扫速度提高一倍

- 按要求将 `application/gimbal/gimbal_scan.h` 中 SEARCH 目标速度从 15°/s 改为 30°/s，稳定转动约 12 秒一圈；加速度限制仍为 30°/s²，静止起步约 1 秒达到目标。
- 新增独立 `GIMBAL_SCAN_MANUAL_RATE_DPS=15°/s`，`application/cmd/robot_cmd.c` 人工接管使用该参数，避免巡扫提速同时改变遥控接管速度。
- 更新 `test_gimbal_scan.c`、`test_gimbal_outputs.c` 的实际 SEARCH 速度预期及加速等待；协议说明 `application/navigation/USB_NAVIGATION_PROTOCOL.md`、桌面 `C板巡扫导航实现结果_给Jetson端_2026-12-16.md` 同步更新速度、圈周期、起步时间和最新固件 SHA256。下方首次实现记录保留当时 15°/s 的历史值。
- 验证：六组主机回归全部通过，正式固件编译链接通过，FLASH 118740 B、RAM 80448 B；本次未烧录，实际转速未实测。

## 2026-12-16：正式导航大 yaw 连续巡扫、自瞄仲裁和 0x8004

- 目的：按 Jetson 联调文档实现 C 板本地 SEARCH/TRACK/HOLD/MANUAL/FAULT 仲裁。用户已确认大 yaw 有滑环、允许连续同向转动；自瞄尚未实现，仅预留入口；按正式导航运行接入，不新增底盘失能测试模式。
- 新增 `application/gimbal/gimbal_scan.c/.h`：S 档完成已有上电回零后，无锁敌持续相对底盘 +15°/s 巡扫，速度参考斜率 30°/s²；新鲜有效目标 TRACK，100 ms 过期立即 HOLD，持续无目标 500 ms 后 SEARCH；人工优先，故障/失能优先于人工。
- 修改 `application/cmd/robot_cmd.c`、`application/robot_def.h`：传递本地 S 档巡扫授权、右水平摇杆人工接管、Pause 和链路禁止状态；S 档不再被原 `spin_in_progress` 间接开启的小陀螺地面航向自稳抵消巡扫。底盘仍只取原 Jetson vx/vy/wz。
- 修改 `application/gimbal/gimbal.c/.h`：单一任务写 yaw 电机目标；巡扫沿用正式大 yaw 速度 PI，小 yaw 回中、pitch 保持；TRACK 预留 `GimbalSubmitAimTarget()`，没有新增真实自瞄传输或射击。自动模式故障锁定停止 yaw，避免后续 Enable 覆盖停机。增加 30 ms CAN 新鲜度和角跳变检查；正常多圈不推进 epoch，只有参考异常推进；epoch 每次启动从 1 开始，重启识别仍依赖时钟/连接代数。
- 修改 `application/navigation/usb_navigation.c/.h`、`navigation_adapter.c`、`Src/usbd_cdc_if.c`：新增严格 22 字节 `<HIIBBHfI`、flags=0 的 0x8004，目标 20 Hz，独立发送缓冲区；更新调度保证诊断不饥饿，动态真实角反馈约 50～100 Hz 目标范围。USB deinit/枚举掉线/已有心跳超时锁住重新授权，需恢复链路后退出 S 再进入并发送新指令。0x8003 继续取真实 CAN 角/速度/采样时刻，恢复有效性用 bit5，轮反馈恢复不再改变参考 epoch。调试 build_id=0x20261216，revision=5。
- 原底盘协议、速度坐标、运动学、功率控制与 timeout payload 语义保持；原代码接受 50～500 ms，Jetson 发送 100 ms 时按 100 ms 截止。没有将巡扫速度施加到底盘 wz。
- 更新 `application/navigation/USB_NAVIGATION_PROTOCOL.md`；新增 `tests/gimbal_scan` 的三组 PC 生产代码回归、硬件桩、`run.ps1` 和 README。测试文件不进入 MCU 固件。桌面新增交接文件 `C板巡扫导航实现结果_给Jetson端_2026-12-16.md`，列出开关、仲裁、0x8004、故障位、自瞄接口、epoch 与恢复兼容性及验证边界。
- 验证：正式固件构建通过，FLASH 118740 B，RAM 80448 B；128 个编译单元均在 basic_framework，tests 单元为 0。新增三组及原小陀螺、速度 PI、全向轮三组回归全部通过。保留既有 newlib 裸机系统调用警告。
- 本次未烧录或执行实机导航/巡扫；实际包率、转速及定位/自瞄并行效果尚未用本版固件实测。

## 2026-12-10：解除导航模式持续三轴机械零位保持

- `NavigationControlSet()`不再将`navigation_hold_zero`置1，也不再把yaw/pitch累计目标覆盖为0；导航模式只接管底盘速度，正式云台闭环保持进入导航前的当前目标，并允许后续自瞄指令源更新目标。
- 保留每次上电后一次大 yaw、小 yaw、pitch机械回零。回零门控现在对遥控中档和导航下档都生效：三轴未到零位前底盘失能，到位后释放持续零位命令。
- 该改动没有新增自瞄数据接口；当前源码仍需后续接入自瞄目标源，不能把“解除零位保持”理解为自瞄已经实现。
- 动态大 yaw `0x8003`、底盘坐标解释、导航限速、反馈失效授权和人工恢复逻辑均保持不变。
- 正式目标`basic_framework.elf`重新编译链接通过：FLASH `114856 B / 1 MB`，RAM `80256 B / 128 KB`；本次未烧录。

## 2026-12-10：增加 Jetson 动态大 yaw 反馈和安全恢复门控

- 新增 `0x8003 v1` 动态大 yaw 反馈，100 Hz，30 字节 payload；包含实际采样时间、原始 ECD、相对底盘角度、角速度、三轴有效位和 `state_epoch`。
- 大 yaw 以 `ECD=2005` 为零位、暂按 1:1、俯视逆时针为正，角度归一化到 `[-180,180)`；实车 SWD 测得逆时针约 90°时 ECD 从 1391 增至 3651。
- `0x8001` 布局保持 26 字节不变；`0x8001`、`0x8003`、ACK 使用独立 USB 发送缓冲区，CDC BUSY 时保留截止时间重试。
- 正式云台诊断新增大 yaw CAN 采样时间与实际角速度；无效浮点反馈发送 0 并清除有效位。
- 导航授权新增大 yaw 实际角、四轮反馈、连续稳定 100 ms 和恢复重入锁条件。运行中反馈失效会撤销授权并清除旧目标；恢复后必须离开导航档再重新进入，并由 Jetson 发送新目标。
- 当前无独立动力电源检测，`valid_bits` bit6/bit7 固定为 0，不把 CAN 新鲜等同于动力已上电。
- 当时版本保持导航模式下三轴机械零位控制；随后已由上方“解除导航模式持续三轴机械零位保持”改动解除。原底盘运动学/限速不变；本次不单独验证 `0x8003` 链路，留待完整 Jetson 导航流程验证。
- 调试结构 `diagnostic_revision` 从 3 升级为 4，并增加 `0x8003` 调用、成功、BUSY、完成及时序计数。
- 协议细节记录在 `application/navigation/USB_NAVIGATION_PROTOCOL.md`。
- 正式目标 `basic_framework.elf` 编译和链接通过：FLASH `114868 B / 1 MB`，RAM `80256 B / 128 KB`；127 个编译单元全部位于 `basic_framework`，没有跨入测试工程。ELF 已确认包含动态反馈获取与发送符号。
- 本次未烧录；编译和静态核对不代表 `0x8003` 已在实车链路验证，按要求在后续完整 Jetson 导航流程中直接观察。

## 2026-12-10：拆分正式工程与测试工程的构建边界

- 根据项目边界要求，正式源码继续只位于并只从 `basic_framework` 编译。
- `test/small_yaw_encoder` 已恢复为自包含测试工程：HAL、CMSIS、USB Device中间件、USB生成文件、启动文件和链接脚本均使用测试目录内副本。
- 测试CMake已移除对正式工程的源码递归、头文件、DSP库和链接脚本引用。
- 使用全新构建目录验证独立测试固件通过：FLASH `29892 B`，RAM `50048 B`。
- 解析两边的 `compile_commands.json` 验证：正式目标127个编译单元全部位于 `basic_framework`，测试目标31个编译单元全部位于 `test/small_yaw_encoder`，跨项目编译单元均为0。
- 两个工程从此分别维护和验证；正式源码改动不会通过跨目录编译自动进入测试固件。

## 2026-12-10：将Jetson USB自主导航测试固件整合到正式源码

### 目的

将 `test/small_yaw_encoder` 已经实车验证的USB导航协议和适配逻辑迁入正式工程，同时继续使用正式底盘、云台、遥控器、电机PID和功率控制代码。测试目录中的独立 `main.c`、板级副本和旧电机测试控制代码不合入。

### 新增文件

- `application/navigation/usb_navigation.c`
  - 实现USB帧解析、CRC、心跳、导航速度命令、100 Hz底盘反馈、ACK、200 ms安全超时、CDC BUSY处理及运行诊断。
  - 线协议保持不变：`0x0101`心跳、`0x0201`导航命令、`0x8001`底盘反馈、`0x8101` ACK。
  - 固件标识保持 `0x20261210`，诊断版本保持 `3`。
- `application/navigation/usb_navigation.h`
  - 定义停车原因、授权/云台诊断位和 `g_usb_navigation` 调试状态。
- `application/navigation/navigation_adapter.c/.h`
  - 在USB协议与正式底盘/云台/遥控器代码之间转换命令和反馈。
  - 正式导航授权只依赖遥控在线、右开关真实下档和 Pause 未触发。
  - 云台CAN、位置和保持状态继续上报诊断，但不撤销底盘导航授权。

### 修改文件和行为

- `CMakeLists.txt`
  - 正式构建增加 `CBOARD_USB_NAVIGATION`，默认编译并启用正式导航模块。
- `application/robot.c`
  - 初始化导航适配器；在机器人主循环中处理USB协议并记录循环耗时。
- `application/cmd/robot_cmd.c`
  - 将原测试宏和测试命名替换为正式导航命名。
  - 右开关下档进入Jetson自主导航；中档保留正式遥控器控制；上档保持急停/失能。
  - 导航模式接收车体系 `vx/vy/wz`；导航模式云台继续调用正式云台控制器保持机械零位。
  - 上电回零过程继续使用正式云台闭环，未完成时底盘失能。
- `application/chassis/chassis.c`、`application/chassis/chassis_tuning.h`
  - 将导航底盘分支从测试宏切换为正式宏。
  - 导航使用底盘自身坐标：`+vx`向前、`+vy`向左、`+wz`俯视逆时针，不使用云台角度或C板IMU改变运动方向。
  - 遥控与导航共用正式全向轮运动学和电机控制；仅导航轮速限制为 `800 rpm`。
- `application/robot_task.h`
  - 正式导航构建停止视觉VCP周期发送，避免与导航协议争用USB CDC发送通道。
- `application/robot_def.h`
  - 正式导航构建不定义 `VISION_USE_VCP`；USB CDC端点由Jetson导航协议独占。
- `modules/master_machine/master_process.c`
  - 视觉VCP禁用时不再创建未使用的视觉接收和离线监控对象，保证 `-Werror` 构建通过。

### USB接口决策

当前C板只有一个USB CDC协议入口。正式导航构建中该端点专用于Jetson导航，不允许视觉VCP同时注册接收回调或共用发送缓冲区。以后如需恢复视觉通信，应使用独立UART或独立USB接口，并另行记录修改。

### 验证

- 重新执行CMake配置，确认新增导航源文件进入正式目标。
- `basic_framework.elf`完整编译和链接通过。
- 资源占用：FLASH `113608 B / 1 MB`，RAM `80128 B / 128 KB`。
- ELF符号核对通过：包含 `USBNavigation_Init`、`NavigationAdapterInit` 和 `g_usb_navigation`，不包含 `VisionInit/VisionSend`，确认导航协议独占USB CDC链路。
- 主机端全向轮符号回归通过：`chassis omni signs: PASS`。
- 原 `small_yaw_encoder` 测试目标仍可编译和链接；后续正式烧录应改用本目录生成的 `basic_framework.elf`。
- 链接器仍提示newlib `_close/_lseek/_read/_write`未实现；这是工程原有裸机系统调用警告，不是本次导航整合错误。
- 本次未烧录；编译成功不等于实车行为已经验证，仍需按遥控急停、遥控模式、导航模式和USB超时顺序进行台架验证。
