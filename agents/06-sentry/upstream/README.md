# 上游合并与接口适配

状态：本轮按用户选择完成上游 1cb6bbf 的代码整合，待用户审计与上车，尚未创建合并提交

## 合入上游 1cb6bbf（2026-11-28，当前工作区）

本轮基线为本地 `f3b6c31`，待合入 `origin/master@1cb6bbf`，共同祖先 `f654e96`。开始时已有 13 个冲突路径；按用户明确选择解决，当前行为以本节为准，下文保留两边历史记录。

| 项目 | 本轮结果 |
| --- | --- |
| yaw1/yaw2 | 采用上游世界系反馈与新接口；小轴为头部世界角/世界 Z 角速度闭环，大轴为头部航向减小轴编码器角/世界 Z 角速度减小轴电机速度闭环 |
| 视觉窗口 | 用户随后明确继续保留本地 ±50° 小 yaw 优先窗口；窗口内大轴保持，越界补足，退出窗口追头部并使小轴回中；过洞断联冻结原分配模式 |
| pitch2 | 保留本地编码器速度内环、PID 参数、限位时撤前馈与重力补偿跟踪；速度输出上限 5 N·m，不接入上游 pitch2 陀螺仪内环 |
| yaw 初值 | 按上游增益为零待整定；可选 yaw 加速度规划默认关闭；pitch1 固定失能，yaw 要求两轴同时在线 |
| IMU | 上游零偏 XYZ 为 (0.00412, 0.00166, 0.00212) rad/s，gravity=9.80907 m/s²，使用默认 45 ℃ 恒温 |
| 自主组织 | 行为统一到 sentry.cpp，接口统一上游 rc_fn/sentry_active 等命名，导航目标由单一状态机设置 |
| 底盘 | 本地 90→60 rpm 小陀螺；导航有效时雷达系换算后始终叠加 VT13 平移，正赛同样叠加 |
| 过洞与断联 | 过洞随头、停扫；普通导航断联零平移、90 rpm；过洞断联停车并保持云台目标；任一 yaw 丢失自主底盘停车 |
| 点位 | 保留 HP<100 回家、回满 maximum_HP 再出击，RFID bit23 判断到中心；实际源码中心 (6.0, -3.8) m、家 (0.15, -0.15) m |
| 云台与赛程 | 场下人工速度接管、自检/倒计时底盘待命与云台扫描保留本地；所有阶段在线 C 挡优先失能 |
| 供料 | 正常遥控/自主对辊采用上游，默认 18 m/s、10 Hz；自检停轮、5 s 倒计时预开和回家禁拨盘保留本地；删除双击强制供料，卡料默认 0.25/0.1 s |
| 其他 | 上游超电条件、随头模式叠加旋转输入、遥控 yaw/pitch 满量程 720°/s、UI 供料频率满量程 10 Hz、轮腿 R 键掉头与视觉连接 UI 等增量接入；本轮不修改生成代码 |

本轮已完成：

- 14 个真实 ARM 源文件对象编译通过，零警告，覆盖 jelly_sentry 的全部 7 个应用源文件、5 个公共库源文件及 leg_up 的云台/裁判源文件；日志为 `agents/tmp/upstream_sync/arm_summary.json`
- pitch2 与合并前 `f3b6c31` 的真实实现逐拍对照，12,000 周期、72,000 项通过，覆盖电流/力矩、世界/编码器目标、编码器反馈、周期抖动、限位、失能与掉线恢复；复现：`python -X utf8 agents/06-sentry/gimbal_imu/verify.py`
- 生产应用流程主机检查通过：底盘 173 项、云台/过洞/战术/供料 86 项；复现：`python -X utf8 agents/05-comm/nav/verify.py --apps-only`
- 本轮 24 个修改的手写工程源码通过项目 `tools/format_code.py` 格式检查，冲突标记与旧生产接口搜索无残留，`git diff --check` 通过
- 扩展 yaw 模型曾检查 ±50° 输出限位，未满足原模型附加的 55° 峰值约束：向外电流截断后仍有惯性越界。该阈值未作为生产代码要求，扩展用例已撤回，保留上游原仿真源码作为历史；不据此宣称本轮 yaw 动态仿真通过

用户要求停止扩展测试后，不再增加或运行测试。未完整构建/链接，未执行烧录、复位、halt 或上车测试；±50° 是软件输出与分配阈值，实际惯性越界和机械余量待用户审计后核对。

## Joushua233/master 二次同步（2026-11-27，对方 `f436253a`）

上次移植点为对方 `5ca6126`；其后对方新增 `f24a3b8e`（agents 记录）、`1ed92d50`（合入本机 `f654e96` 的合并提交，内容为本机代码）和 `f436253a`（赛程准入与战术点位状态机）。逐项核对后按用户决定保留本机行为，未改动代码。

| 项目 | 对方改动 | 本机处理 |
| --- | --- | --- |
| 赛程准入 | 新增 `sentry_official()`：自检、5s 倒计时、正赛都强制使能并忽略 C 挡，自检与倒计时底盘零速待命、云台扫描、超电只充电，5s 倒计时提前开对辊 | 未采纳，保留只正赛自主；自检阶段仍按遥控，云台由自检分支叠加 180°/s |
| 导航状态机 | `minipc_loop()` 维护 IDLE/GO_CENTER/AT_CENTER/GO_HOME，按 0x0209 bit23（RMUL 中心增益点 RFID）判到达 | 只采纳血量锁存思路：不高于 120 HP 回家、回满 400 HP 回中心；状态机与 RFID 判断未采纳 |
| 导航坐标 | 中心 (6.0, −3.2)、补给点 (−0.15, −0.15) | 待用户给本赛季场地数值；本机当前为测试点 (1.0, 0) 与 (0, 0) |
| 回家停火 | 回家期间强制退出视觉锁定并停拨盘 | 只保留云台不锁定，拨盘仍按视觉放行许可，按用户确认 |
| 正赛遥控平移 | 正赛不叠加 `vt13` 平移，仅场下 fn 测试叠加 | 未采纳，一律逐轴叠加 |
| `Referee::rfid_status` | 由 private 移到 public（lib 一行访问级） | 未采纳，不改 lib |
| 导航上行 | yaw1 离线或 yaw 非有限时不发导航帧 | 未采纳，离线时保留上次有效角，避免上位机误判断联 |
| 小 yaw 限位 | `GimbalFold` 配置 ±50° | 保留本机 ±40° |
| 拨盘卡料参数 | `block_time = 0.2`、`reverse_time = 0.1` | 保留本机现有参数 |
| 底盘速度 PID | 合并结果 `ki = MAX_F / 0.1` | 保留本机 `MAX_F / 0.01` |
| 过洞断联保持姿态 | 新增 `is_nav_through_hole` 保存最近过洞状态，断联时云台零速、底盘停车 | 未采纳，沿用本机导航断联后摇杆照常的写法 |

## Joushua233/master 增量同步（2026-11-27，对方 `5ca6126`）

上次合入点为对方 `0bdfd7b`，共同祖先 `781c78e`；本次核对 `09c5e35`、`8280d88`、`5db7789`、`5ca6126` 四个提交，按模块移植，本机已重构的部分保留。

| 项目 | 对方改动 | 本机处理 |
| --- | --- | --- |
| 导航速度坐标 | 底盘把大 yaw 雷达系速度按 `-gimbal.yaw2.measure` 转到云台头部系 | 采纳，与本机 `docs/minipc_protocol.md` 和 `steer_sentry` 一致 |
| 过洞小陀螺 | 过洞 0 旋转输入改为 0，删除 `WR_MIN` | 采纳，两种过洞状态都不自动旋转 |
| 云台自主扫描 | 恢复 yaw 180°/s、pitch 60°/s 往返，端点改用 pitch2 编码器角 | 采纳 |
| pitch 软限位 | `GimbalFold` 的 `pitch_min/max` 由 −22°/25° 改为 −0.1/0.314 rad | 采纳，`PITCH_MIN`/`PITCH_MAX` 移到 `gimbal.hpp` |
| 人工输入 | 有 yaw/pitch 速度时清除锁定，遥控优先 | 按用户要求改为扫描速度叠加遥控，锁定期间以视觉角为准 |
| 过洞停扫 | 过洞 1 时云台零速 | 未采纳，用户要求暂不适配 |
| 传送带发送 | VESC 速度帧每 10 拍（各 100 Hz） | 采纳 |
| 出口速度 | VT13 默认出口速度 20→25 m/s | 未采纳，保留 20 |
| 导航上行 | 200 Hz、8 字节 yaw 帧 | 未采纳，本机已有 250 Hz、15 字节 `0xA4` 帧 |
| Nav 断联分支与 vx/vy 限幅 | 对方保留 | 保留本机删除后的写法 |
| 生成文件、`.clangd`、`.settings` | 对方仓库新增 | 不合并 |

验证：`jelly_sentry` 预设 `rmpp_app`、`rmpp_lib` 对象编译通过，无警告；7 个改动文件通过 `tools/format_code.py --check`。未完整链接、未烧录、未上车。

## Joushua233/master 合入审阅（2026-11-24 至 11-25，外部工作区）

审阅 worktree 从本地 `45c743f` 建立；对方为 `0bdfd7b`，共同祖先为 `7e57d2b`。直接三方合并会报 30 个路径冲突。本地 `3d71eb8` 已按模块移植过对方 `65b91de` 和当时未提交的导航改动（见 `agents/06-sentry/jelly_merge/README.md`），因此按模块核对上次移植后的新行为，避免把旧接口和调试目录再次带回。

| 项目 | 两边的实际差异 | 本轮处理 |
| --- | --- | --- |
| mc02 探针与掉线记录 | 对方用 HID 恢复了 Horco 探针通信，并记录了两路电机同时掉线的观测 | 配置和证据收入 `agents/01-board/mc02_bsp/`；不更改本机调试设置 |
| 测试工具 | 对方在 `agents/.tools/` 安装主机工具 | 合入该目录的 Git 忽略规则，任务产物仍放本地约定的 `agents/tmp/` |
| CubeMX 生成文件 | `.ioc` 仅版本不同；对应生成代码是空行和 USER CODE 标签名称差异 | 保留本地生成文件 |
| 路径、驱动、预设 | `app/sentry` 在本地已改名为 `app/steer_sentry`；EL05 实现文件两端内容相同；本地已撤掉整车调试预设 | 保留本地结构，不恢复旧入口 |
| 导航报文与模式 | 外部工作区基线为 17 字节、flag 0 随头；本地主线 `5510c9c` 为 24 字节、过洞标志 1 随头。对方用 17 字节、flag 1 随头 | 合入时按主线 24 字节协议翻译：过洞标志 1 对应随头，测试用例与文档已对齐 |
| 导航速度的前方 | 主工作区对接文档以雷达朝向为前方，对方以云台头部为前方 | 用户确认"雷达朝前、云台朝左时往左走"。折叠哨兵直接采用头部系速度，导航和遥控逐轴相加；舵轮哨兵沿用雷达系 |
| 自主行驶时的人工输入与转速 | 本地自主平移只取导航；对方允许人工接管，自主旋转固定 60 rpm | 用户确认导航与 VT13 平移逐轴相加后限幅，小陀螺按合成平移指令线性减速。原地 120 rpm，2.5 m/s 时 90 rpm，5 m/s 时 60 rpm |
| 导航掉线，遥控和方向反馈正常 | 本地自主模式下整车底盘停车；对方撤销导航指令，仍响应摇杆 | 用户确认摇杆推右时车往右走。撤掉自动平移和旋转，保留 VT13 平移；收到新导航帧时恢复叠加，任一方向反馈丢失仍停车 |
| 姿态传感器加热 | 原折叠哨兵把目标温度设为 0 ℃，对方设为 50 ℃；本地 leg 上下板均使用 `Imu::Config` 的默认温控 | 参考 leg，折叠哨兵去掉目标温度覆盖，共用默认的 45 ℃ 和温控 PID |
| 机构参数和控制 | 对方还有云台识别和供料机构改动，其配置针对实测样机 | 保留本地实现 |

24 字节协议与坐标方向：`steer_sentry` 上位机按雷达系发速度，`jelly_sentry` 上位机按云台头部系发速度，两者均由上位机按各自约定填写 `vx`/`vy`；`docs/minipc_protocol.md` 已分别说明。

11 月 25 日验证：`gimbal.hpp` 通过格式检查。`chassis.cpp` 通过 ARM GCC `-Werror` 对象编译。145 项底盘主机测试覆盖断线时摇杆右移、松杆停车、方向反馈丢失停车、重连后速度重新叠加，以及方向与转速约定，均通过。实际升温曲线尚未上板测量。

## 合入上游7e57d2b（2026-11-20）

- 先提交当前工程成果、测试及记录为6815d85，再合入origin/master@7e57d2b；本机工具配置与out临时产物保持未跟踪
- 解决CMakePresets、任务索引和application文档3项冲突；用tools/update_presets.py生成24个有效应用预设，保留11个jelly_sentry入口，接纳leg/leg_down、leg/leg_up迁移及infantry删除，两侧模块文档与任务索引整合
- EL05按新Motor::Feedback传入torque/speed/angle，由基类完成电流换算、方向修正及在线检测；私有扩展帧收发、节点18/34和力矩输出保持原样
- GimbalFold继续为jelly_sentry独立类；角度读取和yaw零位校准迁移为angle。上游单圈angle离线归零，折叠云台在电机在线时刷新既有measure，离线保留最后测量，维持合并前的合成角与控制行为
- 两路云台调试同步angle命名；imu_calib需要温度稳定判定，Imu.temperature维持公开只读，保留其余上游最小权限布局，并修正校准观察量名称
- 已逐文件比对6815d85，feeder.hpp/feeder.cpp/chassis.cpp/app.hpp及CAN2的.ioc/fdcan.c与保存提交一致；云台参数与零点保持原值，实机方向按rub1=true、rub2默认false、feed=true保存。VT13三挡、扳机+左摇杆、5 m/s传送带目标、5 N·m阈值/0.2 s检测/0.25 s反转及CAN2自动重发ENABLE均保留
- ARM对象编译通过：整车rmpp_app/rmpp_lib/rmpp_bsp、10个jelly_sentry_debug的rmpp_app，以及leg-leg_up、leg-leg_down、sentry、dummy、examples-motor应用；未出现编译警告。未执行完整固件链接、烧录或硬件操作
- 回归通过：独立GimbalFold对比旧实现6000周期/168000项比较（增加四轴掉线保持断言，历史基线仅迁移字段名及旧Motor离线反馈约定）；EL05私有CAN协议；机构原生输出/目标力矩阈值/反转计时；超电750项模式检查。主机Zig编译有Eigen弃用与GCC pragma兼容警告，状态机副本略过Clang不支持的DM浮点模板实例，DM在ARM编译中验证
- 本次手写适配代码与测试完成格式和diff空白检查；完整日志/测试产物放在out，未入库。后续硬件核对新Motor的观察路径、EL05反馈连续性及启用CAN2自动重发后的负载

## 最新合并预检（2026-11-20，执行前基线）

- 已fetch origin；本地HEAD为c8a791fd67bbc44489e0b29c6cb2c881094df199，上游master为7e57d2b396af1b7fe72804dce86a7ba9795dc191，共同祖先09766fa。本地独有5提交、上游独有20提交
- 当前有20个已跟踪文件未提交；新增EL05协议测试需随成果保存，.agents/、.clangd、.settings/及out产物保留在本机。未跟踪文件与上游没有同路径覆盖
- 用独立裸仓库和索引模拟：只合并HEAD有CMakePresets.json及agents/02-conventions/application.md两项冲突；纳入当前已跟踪修改后，新增agents/README.md，共3项文本冲突。原工作区、分支和真实索引均未切入合并
- CMakePresets需保留jelly_sentry及其调试入口，接纳上游leg/leg_down、leg/leg_up路径和leg-leg_down、leg-leg_up名称，删除已被上游移除的infantry预设；两个文档冲突按本地调试成果及上游模块改动整合
- 上游Motor将position改为angle/angle_multi，超时清零单圈angle、保留angle_multi；移除raw_current/raw_torque/raw_speed/raw_position，改用can_callback(const Feedback&)的可选测量。EL05需按新接口传入反馈，保持私有扩展帧、节点18/34、力矩输出与方向不变
- GimbalFold保持jelly_sentry独立逻辑；4轴角度读取、yaw零位校准与gimbal_motor调试需迁移angle接口，并审计掉线角度归零后的恢复行为。imu_calib直接读取的Imu::temperature已被上游改为private，需要适配现有校准流程
- 类布局/最小权限调整同时覆盖SuperCap、Feeder17mm、遥控、裁判等，需更新依赖类内部布局的主机测试与Ember观察路径；本地EL05协议测试的Motor回调同样需迁移。VT13 C/N/S、扳机+左摇杆逻辑与超电控制保留
- 本地block_torque与block_time=0.2、reverse_time=0.25在候选树自动保留；本地CAN2 AutoRetransmission=ENABLE的.ioc与fdcan.c一致且未发生冲突。实机方向与其他参数按当前文件快照保留，包括rub1反向、rub2默认方向、shoot反向
- 新增check_candidate.py：在out内展开候选树，复用当前ARM编译参数做-fsyntax-only检查，不改工程源码。7个文件中EL05因旧raw字段/无参回调失败，gimbal_fold及gimbal.cpp因position接口失败；feeder_17mm.cpp、app.cpp、chassis.cpp、feeder.cpp通过。未运行完整构建或硬件操作
- 结果在agents/tmp/upstream/summary.json、working_merge.txt及candidate_compile.json，候选树16fdccba7c7b9931ea560cb3f2a7cb2446ec34a7。下一步先保存当前成果，再解决3项文本冲突、迁移接口并执行相关ARM对象编译和行为回归；当前结论为可合并、需要适配后验证

2026-11-15：按用户要求先提交当前成果，再合并上游、启用 CAN2 自动重发并迁移接口。以下预检基线保留用于复核，实施结果见末节

## 基线与复现

- 本地 master：`542dcc254abafc052467cb22bb2b1906a2aa10f8`
- 已执行 `git fetch origin`，上游 origin/master：`f3b8e14687308db0b2cbcb8b1057bd2c6c77dbce`
- 共同祖先：`564c678d5e6714a4c35aaf54d4033d68a7d8d378`
- 本地独有 1 个提交，上游独有 26 个提交；暂存区为空
- 原有未提交内容差异为 23 个已跟踪文件；大量 Drivers/CMake 文件虽显示 M，Git 规范化后的 diff 无内容差异，不认定为驱动升级
- 未跟踪文件与上游文件没有同路径覆盖；未纳入临时合并快照
- 运行 `node agents/06-sentry/upstream/review.cjs` 复现，先按需 fetch；结果保存在被忽略的 `agents/tmp/upstream/`
- 脚本使用独立裸仓库、索引与对象库，通过 alternates 只读引用工程对象；不移动工程分支或改写工程索引

## 文本冲突

只合并已提交 HEAD 时，只有 `CMakePresets.json` 冲突。将当前已跟踪文件的未提交改动一起纳入后，共 4 个冲突文件：

| 文件 | 内容与处理方向 |
| --- | --- |
| `CMakePresets.json` | 本地插入 jelly_sentry 与调试预设，上游把 leg 拆成 leg_down/leg_up；需要同时保留本地预设和上游拆分结果 |
| `agents/TODO.md` | 两侧新增任务记录，按现状整合 |
| `agents/01-board/motor.md` | 本地 EL05 MIT 说明与上游电机接口说明，需随接口迁移同步更新 |
| `boards/mc02/rmpp.ioc` | 本地 CAN2 AutoRetransmission=DISABLE，上游 ENABLE 并增加 FIFO 模式；由用户决定 CAN2 参数并操作 CubeMX |

`boards/mc02/Core/Src/fdcan.c` 可自动合并，但须核对其实际初始化与最终 .ioc 一致。其本地改动仅末尾空行，上游修改了 CAN 初始化行为

## 自动合并不能解决的接口不兼容

以下根据实际本地调用与上游声明逐项对照确认，尚未运行编译：

- `EL05`：本地使用 `Motor(config)`、`config.bus/drive/install`、`raw.*`、`is_enable_`；上游改为带型号默认参数的构造、平铺 Config、`raw_current/raw_torque/raw_speed/raw_position`、`is_enable`
- 上游 Feeder17mm 经 `Motor::set_output()` 输出。EL05 应像达妙驱动一样覆盖为力矩输出；否则继承的默认电流语义会改变原 PID 输出单位
- `GimbalFold`：本地依赖旧 Gimbal 构造、`PidOutput`、带尾随下划线的基类状态、旧虚函数签名及零点存取；上游 Gimbal 已移除相关接口，`backward(float dt)`、`update(imu_yaw, imu_pitch)` 需要迁移
- 本地 PID 调用没有 dt，上游 `calculate(dt, err, derr)` 要求持有方提供周期；折叠云台和单轴/拨盘调试入口均受影响
- `app/jelly_sentry` 和 `app/jelly_sentry_debug` 的电机初始化需迁移；上游移除了型号 `KT` 常量、重组底盘配置，不能只修云台和 EL05
- 本地实测安装方向、PID 参数、CAN ID、可写发送周期和临时注释的发送代码均是既有调试成果，迁移时逐项保留并单独审计

## 实施结果

- 保存提交：`4d59574`，包含既有工程改动、生成文件和任务脚本。本机未跟踪 `.agents/`、`.clangd`、`.settings/` 保留在工作区，不加入工程提交
- 合并上游 `f3b8e14`。提交预检记录后 `agents/README.md` 也发生任务索引冲突，实际共 5 个文件；两侧任务与索引均保留
- CMakePresets 同时保留 jelly_sentry 与 10 个调试入口、上游 leg_down/leg_up；移除已由上游淘汰的 leg 预设
- 用户明确指定采用上游 CAN2 配置，冲突段取上游 ENABLE 和 FIFO；保留本地 CubeMX 版本等其他改动。实际 `fdcan.c` 自动合并得到 ENABLE/FIFO，与 .ioc 一致，未调用 CubeMX 重新生成
- EL05 采用平铺配置、原始反馈标量与原生力矩输出，保留 MIT 帧、周期使能与清错逻辑；app 显式配置 5 Nm 和 `5/0.94` A，电流/力矩比例保持原值
- GimbalFold 通过 `backward(dt)` 统一传入 PID 周期；IMU 更新、yaw 零点与持久化移至 app，移除旧输出类型和旧基类接口依赖；保留独立轴 PID、重力补偿与电机限幅跟踪
- 底盘改由 app 更新超电并设置 power_chassis_ref；VESC 显式保留原参数 20 A、20 Nm、reduction=7
- 裁判数据中已有 hurt_data、hurt_sequence、shoot_data 恢复公开，继续支持本地受击方向 UI 与实测出口速度，其他字段权限保持上游状态
- 实机 PID、安装方向、零点、CAN ID、发送周期及被注释的发送代码保留；删除的接口职责已迁至 app 或电机原生输出

## 验证与复现

工具：Arm GCC 14.3.1、CMake 4.4、Ninja 1.13；Python 3.12 路径为 `C:/Users/joushua/.local/bin/python3.12.exe`

```powershell
& 'C:/Users/joushua/.local/bin/python3.12.exe' agents/06-sentry/upstream/verify_baseline.py
& 'C:/Users/joushua/.local/bin/python3.12.exe' agents/06-sentry/upstream/compile.py
```

- 29 项基线/配置检查：PID 数值、发送周期、IMU 安装和俯仰零点/限位、11 个入口的实际发送开关、预设与 CAN2 配置一致性
- 整车 rmpp_app、rmpp_lib、rmpp_bsp 及 FDCAN 初始化对象局部编译通过；10 个 jelly_sentry_debug 入口 rmpp_app 对象全部编译通过，零警告
- clang-format 22.1.0 格式化并检查本次 16 个手写源码文件，`git diff --check` 检查任务改动
- 编译命令与日志保存在 `agents/tmp/upstream/compile_summary.json`、`agents/tmp/upstream/*_compile.log`，工程对象产物仍使用默认 `build/`
- 本轮仅对象编译与静态基线核对；未完整链接、运行控制算法测试或操作硬件。CAN2 重发/FIFO 的实际负载、7025 干扰与 EL05/4310 反馈需用户审计后上板核对

## 合入上游 09766fa（2026-11-18）

- 本地基线 `a220339`。继续工作区已开始的合并，保留两侧 TODO 和上游单份裁判配置，并保留折叠哨兵读取的受击记录、计数及实测出口速度
- 上游删除云台基类后，将 `GimbalFold` 移入 `app/jelly_sentry`。四轴控制独立执行，整车和两种云台调试目标共用实现。保留实机调参、CAN 绑定与发送调度
- 迁移裁判在线字段 `is_connect`，移除与已删除示例对应的 `examples-gimbal` 预设
- `python agents/06-sentry/upstream/verify_gimbal_fold.py` 对比 `a220339`。本机用 Zig 0.15.2 的 `zig c++`，通过 `--cxx <zig.exe> c++` 指定。6,000 周期、144,000 项比较通过，覆盖模式切换、掉线恢复、限位、重力补偿和四轴电流与力矩输出。主机编译提示第三方 Eigen 和 GCC 专用 pragma 的兼容警告
- `python agents/07-power/super_cap/verify_jelly_sentry.py` 的 750 项超电策略检查通过
- Arm GCC 局部编译通过，覆盖公共库及 jelly_sentry、三个相关调试目标、sentry、infantry、leg_up、examples-motor、test。两个云台调试目标对象部分链接后无未解析的 GimbalFold 符号。格式与 diff 检查通过，未做完整固件链接或硬件验证

- 2026-11-20 按用户要求将 `GimbalFold` 从 `app/jelly_sentry` 移至 `lib/robot/gimbal/gimbal_fold.*`，代码未改，jelly_sentry 改为包含 `robot/gimbal/gimbal_fold.hpp`；本目录与 15 的测试改用新路径

## 合入上游 781c78e（2026-11-25）

- 合并前检查点为 8280d88，保存上一轮的目录迁移、导航 A3/A4 接口和小 yaw ±50° 配置。本地独有历史任务保留为 23-minipc_vision、24-yaw_window、25-yaw_pid、26-probe_connection，共享任务编号与上游一致
- 本次完成真正的分支合并。app、lib 接口采用上游：sentry 迁至 steer_sentry，GimbalFold 移入 lib/robot，裁判收发拆分，VT13 输出操控量，Vision/Nav 使用 A1–A4，供料机构使用上游 PID 输出饱和判卡滞。清理旧 misc、应用内 GimbalFold 与旧 minipc/protocol.hpp，避免重复定义和接口残留
- 相对上游的生产代码差异集中在 jelly_sentry 的两个文件：gimbal.hpp 保留小 yaw ±50°；minipc.cpp 在 200 Hz 的 minipc_send() 中调用 nav.send(gimbal.yaw1.measure)，要求大 yaw 在线且角度有限。目标 x/y 尚无来源，默认零
- .gitignore 与 AGENTS.md 按上游；测试产物均放 agents/out/<任务目录全名>/，任务目录下已无 out/。本地 2026-11-21 两路 pitch 同步断联诊断保留在任务 01；当前协议与发送调度说明已同步
- 局部编译：jelly_sentry 的 rmpp_app、rmpp_lib、rmpp_bsp 对象目标全部通过，steer_sentry 六个应用源码对象通过，零警告。仅构建对象目标，未链接固件
- 主机检查只运行现有 Nav/pitch1 和 Vision 协议用例。Nav/pitch1 90,968 项通过，Vision 协议通过，编译零警告；日志和 summary.json 位于 agents/out/14-upstream_merge_review/protocol/
- 本次两个手写配置/发送源文件的 clang-format 检查通过，Git diff 空白检查与未合并项检查通过。硬件联调由用户审计后进行

## 上游 75e831e 合并预检（2026-11-27）

结论为需要逐段适配。模拟合并得到 14 个冲突路径，其中 13 个为内容冲突，1 个为目录迁移后的新增文件位置冲突。折叠哨兵有 7 个应用文件冲突，同时存在自动合并带入的参数与行为变化。

### 比较基线与方法

- 已执行 `git fetch origin`，上游为 `njupt-robomasters/rmpp` 的 `origin/master`，提交 `75e831e912a3f42e02a2fc8d586e58b423eff841`，提交时间 2026-11-27 08:33:46 +0800
- 当前 HEAD 为 `5ca6126a8c30efba029a03299ff5a9e17db425c1`，共同祖先为 `781c78e63a29287ed4b1428029150b5eb9cb622d`。本地独有 16 个提交，上游独有 21 个
- 预检开始时工作区只有 `agents/tasks/01-mc02_bsp/README.md` 的 10 行 pitch 断联记录未提交，已纳入工作区模拟快照
- 复用 `review.cjs`，在独立裸仓库、索引及对象库中模拟 HEAD 和含未提交记录的工作区快照。两者冲突路径相同，工作区候选树为 `64823b249e933181a427e50520cd8a8f45d680b2`
- 临时候选目录与编译日志放在 `agents/out/14-upstream_merge_review/`。当前分支和工程索引保持预检开始时状态

### 冲突位置

| 路径 | 冲突内容及合并约束 |
| --- | --- |
| `app/jelly_sentry/app.cpp` | 本地对辊各 100 Hz 与上游发送整理冲突。候选树上方已自动加入对辊各 1000 Hz、拨盘 500 Hz，冲突区取本地会再加入一次对辊/拨盘发送。需要重组整段调度，保证每个设备只有一个发送入口；CDC 两侧分别为每 5 拍合发与每 4 拍错拍发送 |
| `app/jelly_sentry/app.hpp` | 本地出口速度 25 m/s、供料频率 20 Hz，上游为 20 m/s、10 Hz；上游同时将四个遥控加减速度参数设为 INFINITY |
| `app/jelly_sentry/chassis.cpp` | 本地雷达系速度经负小 yaw 转到云台系、叠加遥控后每轴限幅、导航离线仅遥控平移、旋转输入为零。上游直接叠加速度，取消此处平移限幅与导航在线分支，恢复 120→60 rpm 小陀螺；导航超时后零平移指令仍进入小陀螺分支 |
| `app/jelly_sentry/chassis.hpp` | 本地删除 WR_MIN 与上游整理常量冲突。底盘速度 PID 的 ki 在冲突区外自动从 MAX_F/0.1 改成 MAX_F/0.01，增大 10 倍，需要独立审计 |
| `app/jelly_sentry/gimbal.cpp` | 本地扫描 180°/s、60°/s、编码器端点；上游扫描速度为零并在 cpp 声明 IMU 扫描端点。hpp 自动保留本地全局 PITCH_MIN/MAX，cpp 冲突取上游会同名重定义。遥控接管与过洞停扫的本地逻辑会在其他位置自动合并 |
| `app/jelly_sentry/minipc.cpp` | 本地 `nav.send(yaw)` 与上游 `nav.set_yaw_ecd(yaw)` 冲突。Nav 已自动升级为无参 send，需统一为设置与发送分开，同时明确保留本地的大 yaw 在线及有限值检查 |
| `app/jelly_sentry/feeder.hpp` | 本地 block_time=0.2 s、reverse_time=0.1 s、heat_protect=100 与新热量 Config 冲突；feed_pid 已在冲突区外改名 feed_pid_config，需要一起迁移引用 |
| `agents/01-board/mc02_bsp/README.md` | 原任务 01 记录迁移后与上游更新冲突，需保留本地 pitch 断联实测及本次未提交记录 |
| `agents/02-conventions/application.md` | 两侧应用行为说明冲突，按最终采用的导航、扫描、热量策略整合 |
| `agents/05-comm/minipc.md` | 本地导航坐标与发送行为和上游接口整理冲突 |
| `agents/05-comm/nav/README.md` | 本地导航测试、遥控接管与上游目录和任务记录冲突 |
| `agents/README.md`、`agents/TODO.md` | 上游按主题重组目录，本地额外任务与待办需迁移并更新索引 |
| `agents/05-comm/nav/gimbal_test.cpp` | 本地新增文件位于上游已迁移的原任务目录，Git 提示迁往新目录；还需核对该测试与新无参 gimbal_loop 的接口 |

### 自动合并带入的主要变化

1. 热量管理变为连续降频。`Feeder17mm::set_heat_remain()` 删除，调用统一为 `update(剩余热量, 冷却速率)`；旧 `heat_protect` 字段删除。默认延迟 0.3 s、保留热量 10、增益 0.25。目标热量为 `(10 × 目标供料频率 − 冷却速率) × 延迟 + 保留热量`，允许供料频率为 `冷却速率/10 + 增益 × (剩余热量 − 目标热量)`，再限在零与目标供料频率之间。应用不再采用余量低于 100 直接停拨的旧策略
2. 供料频率调节移到 VT13 鼠标滚轮，上/下跳各调 5 Hz，默认范围 5～10 Hz；原 C/Z 调供料频率逻辑删除。RobotUi 供料频率条满量程从 20 改为 15 Hz。jelly_sentry 原有人工强制放行逻辑在上游仍保留，steer_sentry 删除了双击强制放行
3. 超电接口改为 `set_enable()` 与 `set_boost_enable()`，原 OFF/CHARGE/BOOST 枚举及 set_mode 删除。jelly_sentry 自动合并后的启用条件为遥控使能或哨兵比赛中，自检和倒计时充电分支删除，原裁判掉线和 C 挡优先关闭条件也被删除；比赛中即使 C 挡关闭整车，超电仍会按比赛条件启用
4. Vesc 增加零速释放阈值，默认 60 rpm；目标为零且实测低于阈值时发送零电流，让电机自由停转。折叠哨兵两路 VESC 的 max_torque 配置被删除，max_current 仍为 20 A，减速比仍为 7
5. jelly_sentry 的视觉和导航上行改为错拍各 250 Hz；导航 A3/A4 帧布局沿用已有格式。minipc_loop 每拍设置大 yaw，发送集中到 app；当前上游未包含本地发送前的在线/有限值检查
6. 舵轮哨兵增加下位机导航目标调度。已收到有效 maximum_HP 后，血量 ≤120 返回 HOME=(0,0)，血量 ≥400 再去 CENTER，当前启用的测试中心为 (1,0) m。两阈值间保持上次选择，退出自主复位为去中心。该调度实现位于 steer_sentry，jelly_sentry 的目标坐标仍未接入来源
7. 舵轮哨兵自主运动增加遥控平移与旋转叠加，导航掉线后继续支持遥控，小陀螺分支保持运行；轮电机/舵电机超时从应用显式 40 ms 回到 Motor 默认 100 ms。舵向 kp 从 0.84/(40°) 调为 3/(140°)
8. 轮腿上下板协议在原帧长内重排位域，新增 allow_rescue 与功率目标，wr 从 16 位缩为 15 位，下行移除 is_enable 并移动后续字段。上下板需要成套更新。下板自救改为 FALLEN/RECOVERING/BALANCING 状态，功率预算与轮端分配接入；腿长 PD 输出上限从 180 改为 350 N，跳跃收腿保持从 0.2 改为 0.25 s。上板接入视觉、横向主轴航向锁存与新的 IMU 标定，云台遥控角速度从 360 改为 720°/s
9. agents 按主题迁移到 01-board～09-guides，产物目录从 agents/out 改为 agents/tmp，.gitignore 删除 agents/out 忽略项。本地现有大批日志和工具仍在 agents/out，迁移时需要保留旧忽略项并更新本地额外任务索引、脚本和链接

### 编译证据与推荐合并顺序

- 在候选目录对 6 个 jelly_sentry 应用源码及 Nav、Feeder17mm、SuperCap、Vesc 共 10 个源文件执行 ARM GCC 语法编译，分别验证冲突区统一取本地和统一取上游。取本地有 5 个文件失败，涉及 feed_pid 改名、旧 Config、minipc_send 删除、nav 包含与旧 send 参数。取上游有 1 个文件失败，为 PITCH_MIN/MAX 重定义。结果为 `latest_choice_compile.json` 和各源文件日志
- 另对候选树的 `agents/05-comm/nav/nav_test.cpp` 做 ARM 语法编译，确认第 136、148 行仍调用 `nav.send(yaw)`，与新版接口冲突，日志为 `latest_nav_test_compile.log`
- 验证范围为临时候选树的 ARM 语法编译与静态行为审阅，尚未完成最终冲突解法的对象编译、主机行为回归或实车验证
- 推荐先接入上游 Nav/热量/SuperCap 接口，再逐段保留当前导航坐标转换、平移限幅、导航掉线处理、关闭底盘小陀螺、云台遥控接管、扫描及过洞停扫、小 yaw ±50°、pitch 编码器端点与发送前检查。保留当前已调参数和发送节拍，出口速度、供料频率、ki、卡料时间及超电启用条件作为明确的行为改动单独审计
- 接口验证至少覆盖两台哨兵应用、Nav 与 Feeder17mm 库及其现有测试；轮腿协议成套验证，文档与旧产物忽略项在目录迁移时同步处理

## 合入上游 f654e96（2026-11-27）

- 用户授权开始合并，合并前检查点为 `f24a3b8`，包含本地 pitch 断联诊断与本轮预检。fetch 后上游从75e831e更新为 `f654e96`，新增热量接口整理一项，已接入最新 `set_heat(剩余热量, 冷却速率)` 后 `update()` 的调用
- 14个冲突路径已逐项处理。应用使用上游模块入口与命名，Nav采用set_yaw_ecd/send分离接口，两路CDC错拍各250 Hz，大 yaw 在线且实测角有限时发送导航上行
- jelly_sentry 对辊各100 Hz、出口速度20 m/s、默认供料频率10 Hz；拨盘卡滞参数沿用本地0.2 s/0.1 s。热量策略采用上游连续降频，旧heat_protect配置移除
- 自主导航保留负小 yaw 速度转换，导航与遥控平移相加后保留结果。普通导航合速度0～5 m/s对应90～60 rpm，超量程只限制旋转插值输入。普通掉线后平移归零并原地90 rpm，云台继续原扫描或视觉流程
- minipc_loop 在Nav超时清零前保存最近有效过洞标志。过洞掉线后底盘平移和旋转归零，云台速度指令归零，暂停人工转动、视觉跟踪与扫描并清除旧锁定，维持目标姿态及原大小 yaw 分配模式；新有效导航帧更新状态后恢复控制。pitch1沿用固定失能
- 云台保留本地180°/s水平扫描、60°/s俯仰扫描、小 yaw ±50°、pitch编码器端点−0.1～0.314 rad。底盘ki沿用当前参数，表达式整理为MAX_F/0.1。超电保留裁判离线或C挡关闭、自检与倒计时只充电、遥控使能或比赛中放电补偿的规则，通过新使能接口实现
- agents按上游主题组织。额外历史任务迁至05-comm/minipc_vision、06-sentry/yaw_window、06-sentry/yaw_pid和01-board/probe_connection，更新主题索引及脚本输出路径。新增产物写agents/tmp，agents/out继续忽略，用于保留现有诊断原始数据与Ember当前依赖的OpenOCD工具
- 真实对象编译通过，覆盖jelly_sentry、steer_sentry、leg-leg_up、leg-leg_down的rmpp_app、rmpp_lib、rmpp_bsp，ARM编译零警告。Nav/pitch1协议90,968项、生产底盘流程163项、生产云台流程59项通过；上游原生输出/拨盘状态机/热量降频测试和Aim协议测试通过，热量测试显式启用assert
- 本轮修改的9个生产文件和4个导航测试文件已格式化并检查。用户要求控制检测范围，必要检查完成后收尾提交。验证范围为对象编译、主机回归和静态检查，整车链接和实车效果留待用户审计后验证
- 对象编译与主机测试产物位于build各预设目录、agents/tmp/nav和agents/tmp/upstream_merge。既有原始数据路径仍见01-board/mc02_bsp的诊断记录
