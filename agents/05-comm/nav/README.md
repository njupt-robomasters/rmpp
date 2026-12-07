# MiniPC 导航与 pitch1 失能

状态：已并入 master；协议已由 `21-minipc_protocol` 重构，本目录保留实施记录

2026-11-27合并后的当前验证入口为本目录verify.py，覆盖真实Nav、pitch1失能以及minipc_loop、chassis_loop、gimbal_loop生产流程。Nav/pitch1共90,968项、底盘163项、云台59项通过，包含负小 yaw转换、叠加速度超量程、90～60 rpm插值、普通断联原地旋转、过洞断联保持、重连、人工接管和超电启停。下文按日期保留历史行为与结果。

2026-11-20 用户授权在当前工作区实施。模块说明见 `agents/05-comm/minipc.md`。

## 实现范围

- `lib/minipc/Nav` 接入 17 字节小端 float32 下行协议，独立 MODBUS CRC16，任意分片与坏帧重同步；有效帧才刷新超时
- 中断保存待发布帧，主循环 `update()` 通过短临界区取得完整快照；默认 100 ms 离线清空指令
- jelly_sentry 使用 CDC1 视觉、CDC2 导航。flag=0 底盘随 IMU 头，flag=1 关闭随头并启用原有小陀螺；人工底盘输入接管，大小 yaw 离线停止自主运动
- 雷达系到云台系使用 `R(-q2)`，底盘内部再用 `R(q1+q2)` 转到底盘系，合成 `R(q1)`；雷达安装轴按大 yaw 对齐处理
- pitch1 全程失能，set_enable/update 均固定关闭，清空两级 PID、撤除该轴闭环输出计算并写零原生输出；4 ms 调度保留，实际 DmMotor::send() 发失能帧
- C 板 sentry 同步迁移 Nav 构造与速度读取，保留原有底盘控制策略；两处应用删除未发送到上位机的目标点/返航占位赋值
- 导航 yaw 字段解析并保存，具体控制用途待上位机约定。当前 Vision 收发接口见 `agents/05-comm/minipc.md`

## 复现

测试工具安装在 `agents/tmp/nav/tools`，缓存、可执行文件、编译日志和 ARM 对象均在 `agents/tmp/nav/`：

```powershell
python -m pip install --target agents/tmp/nav/tools ziglang==0.15.2 clang-format==22.1.0
python agents/05-comm/nav/verify.py --arm
```

格式化与检查使用 `tools/format_code.py --clang-format <agents/tmp/nav/tools/clang_format/data/bin/clang-format.exe>`，路径限定为本轮修改的 9 个手写源码文件。

## 验证结果

- Nav 与 pitch1：90,578 项检查通过。覆盖独立 CRC 查表/黄金帧、首帧逐字节、全部分片位置、粘包、每个位置插字节/丢字节、噪声恢复、CRC 错误、NaN/Inf/非法 flag、坏帧超时、重连、重复状态、CDC1/2/3 隔离
- pitch1 使用真实 GimbalFold、Motor、PID、DM4310/DmMotor，6000 周期覆盖总使能、模式切换、反馈超时/恢复、非零重力补偿配置和主动注入非零目标；每周期验证失能、current_ref=torque_ref=0，并检查真实驱动发出 `FF FF FF FF FF FF FF FD`
- 生产底盘流程：104 项检查通过。原样复制 chassis.cpp 到 out，仅替换 app.hpp 的设备依赖；覆盖随头/小陀螺、负小 yaw 角转换、21 组两级转换合成、超量程输入限幅、人工接管/释放、超时、yaw 离线、整车失能
- 19 个 ARM 对象真实编译通过，零警告；覆盖 jelly_sentry、sentry、jelly_sentry_debug-gimbal、jelly_sentry_debug-gimbal_motor 的应用源码及 Nav。命令来自各目标 compile_commands.json，输出重定向至`agents/tmp/nav/`，无完整固件链接
- 主机测试编译的兼容警告来自第三方 Eigen 对 libc++ 已弃用浮点元信息的引用，日志保存在 `agents/tmp/nav/*_compile.log`
- 本轮未烧录、复位、halt 或改写硬件；用户审计后更新固件，核对 CDC 枚举、雷达安装偏角、实际随头方向及 pitch1 失能状态

ARM 编译摘要见 `agents/tmp/nav/arm_summary.json`。任务脚本的 host 编译和 ARM 编译可在工具路径可访问的环境中重放。

## Vision 收发回归

在项目根目录用主机 GCC 编译测试，输出放到 `agents/tmp/aim_refactor/`。

```powershell
New-Item -ItemType Directory -Force agents/tmp/aim_refactor
g++ -std=c++23 -O2 -Wall -Wextra -Werror -DEIGEN_DONT_VECTORIZE -DEIGEN_MAX_ALIGN_BYTES=0 -Ilib -isystem lib/third_party/eigen-3.4.0 agents/05-comm/nav/vision_test.cpp lib/minipc/vision.cpp -o agents/tmp/aim_refactor/vision_test.exe
& agents/tmp/aim_refactor/vision_test.exe
```

固定字节帧验证上下行布局和 CRC。主机测试还覆盖全部拆分位置、粘包、重叠帧头、缺字节恢复、非法标志、非有限角度、超时清残帧和重连。两套哨兵的 app 与 Vision 共 12 个 ARM 对象，以及 leg_up 云台对象，均通过编译且零告警。

### Vision 工作区审查（2026-11-24）

审查时 `check_no_target(vision, true)` 失败。之后按用户要求改为字段原样映射（识别标志为 0 时放行标志仍按载荷发布），测试已随之更新并通过，见 `agents/05-comm/protocol_style/README.md`。

### Nav 帧解析整理

Nav 改用 `Config.cdc`、帧长 FIFO 和 `packed RxFrame`，Vision 与 Nav 共用一个 MODBUS CRC 函数。保留 Nav 的整帧快照、滑窗重同步、数值校验和 100 ms 超时。`nav_test.cpp` 新增生产 CRC 对标准向量 `123456789` 的检查，以及旧半帧的尾段先于 `update()` 到达的超时测试。主机 Nav/pitch1 测试 90,583 项通过，两块板各自的 Nav、Vision、app 和 chassis 共 8 个 ARM 对象编译通过。此前记录的 Vision 业务回归仍单独跟踪。

后续 `agents/05-comm/protocol_style/` 删除了 Nav 的数值检查、`has_command` 与回调内超时判断，`command` 展开为同名公开成员；`nav_test.cpp` 已同步。

`agents/05-comm/minipc_protocol/` 已把本目录记录的 17 字节协议替换为单字节帧头的四个帧，`vision_test.cpp`、`nav_test.cpp`、`support.hpp` 随之更新；本文档中的帧长与 flag 描述为当时版本。
