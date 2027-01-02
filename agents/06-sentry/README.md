# 06 哨兵

状态：jelly_sentry 已接入新版导航协议（`0xA3` 三态 `yaw_mode` + `wr`、`0xA4` 17 B 含 `goal_valid`/`fold_state`（含 `4=FAULT`）、200 Hz 上行、500 ms 超时）、顺序互锁折叠状态机（`pitch1` 串级无重力补偿 + `yaw2` 编码器相对环）、`pitch2` 展开/过渡态 IMU 双环与 `FOLDED` 独立编码器串级闭环（PID 暂 0、非展开期无限位）及 VT13 按键改造；待上车实测参数并整定 `pitch1` / `pitch2` PID

## 任务记录

- `fold_yaw_hold/`：折叠/超时回退/展开跨态大轴世界航向保持修复与主机 5 项回归测试（消除 `UNFOLD_YAW2 → PHASE_UNFOLDED` 锁存小轴制动踢偏导致的 `+0.021 rad/轮` 棘轮漂移）
- `fortress_climb/`：20° 堡垒坡顶卸荷、云台扫描旋转系滞后与 `90 rpm` 切 `NAV_WR` 刹停功率饿死修复（保留 `jelly_sentry` 纯力控 `ChassisMatrixTorque`，采用运动学零空间电子差速阻尼 `NULLSPACE_DAMPING = 200 N/(m/s)` + `15 Hz` 低通、底盘系速度环、额定电流等比预缩与 `is_spin` 判定修复，完成主机闭环测试与 MuJoCo+QEMU HIL 四向对比验证）
- `gimbal_imu/`：当前折叠云台 yaw1/yaw2 世界系反馈及 50 Hz IMU 速度低通、±50° 视觉窗口，以及 pitch2 编码器速度内环与 IMU 反馈试用撤回记录
- `yaw_gyro/`：历史小 yaw 关节轴 IMU 速度内环接入记录，已由当前世界 Z 反馈替代
- `steer_port/`：老哨兵操控还原（2026-11-26），自主时 VT13 叠加、导航目标点状态机、人工视觉优先、0xA4 上行
- `upstream/`：Joushua233 上游审阅与移植（2026-11-24 至 11-25），导航叠加、温控、24 字节协议与接口适配
- `jelly_merge/`：jelly_sentry 及依赖从 rmpp-czk 并入 master，VT13 与 Referee 拆分适配
- `app_unify/`：哨兵与 leg 统一 app 结构，`sentry` 改名 `steer_sentry`，自主/遥控控制拆分
- `yaw_window/`：识别后小 yaw 优先跟踪、超限大 yaw 追随及历史回归
- `yaw_pid/`：大小 yaw 实测、历史阶跃和正弦入口；2026-11-28 已从 Ember 保存当前四组 PID 参数

## 关键行为

- `steer_sentry` 保留蜂鸣器启动提示音，应用不驱动板载 RGB 灯
- `jelly_sentry` 使用 mc02，CDC1 视觉（250 Hz）、CDC2 导航（200 Hz）；`steer_sentry` 使用 C 板，Vision 与 Nav 共用 CDC1，错拍各200 Hz（本次未修改 `steer_sentry`）
- `jelly_sentry` 底盘保持纯力控 `ChassisMatrixTorque`（`app/jelly_sentry/chassis.hpp` 与上游零差异）：底盘系闭环消除云台扫描旋转系积分滞后，四轮在线时对运动学零空间轮速偏差 `v - backward_speed(v_measure)` 施加 `15 Hz` 低通与 `200 N/(m/s)` 电子差速阻尼（`Jᵀ f_null ≡ 0`，零矩阵求逆、全向轮/麦轮通用，直接将悬空轮反力转移到抓地轮且不侵蚀 `track()`），功率限制前按电机 `±20 A` 等比预缩，且 `is_spin` 仅在 `|wr.measure| > reserve_wr && |wr.ref| > reserve_wr` 时触发
- `jelly_sentry` 按雷达系接收导航速度，经负小 yaw 转到头部系后交由底盘；自主在线时 `FREE_SPIN` 默认 45 rpm（受击 5 s 内 90 rpm），`NAV_WR` / `TUNNEL_DUCK` 停小陀螺并严格按 `nav.wr` 旋转；过洞或处于 `FOLDED` / `FOLDING` / `UNFOLDING` 发生断联时统一切回折叠且 `wr = 0` 原地停转，其余常规断联原地小陀螺并照常扫描、自瞄与击打
- `jelly_sentry` 遥控模式调用 `nav.clear_target()`（`goal_valid = 0`），自主模式按血量在 `CENTER_X/Y` 与 `HOME_X/Y` 间切换并置 `goal_valid = 1`
- `jelly_sentry` VT13 按键：N/S 挡 `pause` 按下沿切换哨兵测试模式（失能/断联清除）；N/S 挡 `fn` 按下沿切换折叠/抬头（人工模式与导航断联生效，哨兵且导航在线时只听 `TUNNEL_DUCK`、断联前为过洞或非展开态时统一切回折叠）；C 挡 `fn + photo` 标定大 yaw 零点不变
- `jelly_sentry` 启用 `pitch1` 编码器位置-速度串级闭环（无重力补偿，PID 参数暂填 0 待整定）及顺序互锁折叠状态机：折叠先将 `yaw2` 转至最右收纳位再压 `pitch1`，展开先抬 `pitch1` 越过干涉区加迟滞再回 `yaw2`；到位判据为位置容差 + `100 ms`，取消跟踪误差堵转与 `pitch1` 实测越界故障，仅保留单阶段总超时（`fold_timeout`）：超时先回退至安全稳态并上报真实姿态（不停底盘），冷却 `1 s` 自动重试；回退仍超时或四云台电机任一离线报 `FAULT`（原位保持，仅自主导航模式停底盘，人工模式不锁死但仍上报 `FAULT`），重连或冷却 `1 s` 后仅按 `pitch1` 实测角自动重分类为 `UNFOLDED` / `FOLDED`；失能且四电机在线按 `pitch1` 上报 `UNFOLDED` / `FOLDED`，任一离线报 `FAULT`。`pitch2` 在展开与过渡态采用 IMU 世界角外环 + IMU 俯仰角速度内环（PID 暂填 0 待整定；仅战斗态保留编码器软限位，过渡态斜坡回世界俯仰 `0°`），进入 `FOLDED` 后直接以独立编码器串级 PID 闭 `pitch2_fold_ecd`（无斜坡、无限位、不受 IMU/坡道影响）；非展开态或折叠请求期间屏蔽云台扫描、自瞄追踪、小 yaw 窗口与自主拨盘；人工模式非展开态摇杆平移按 `-gimbal.yaw2.measure` 转至大 yaw 正前方
- jelly_sentry 整车使能取 `vt13.is_enable`（N、S 挡），C 挡和断联时不使能；正赛中断联由 VT13 保持挡位，链路抖动不改变使能
- jelly_sentry 自主云台不在回家途中且识别到目标时启用小 yaw ±50° 优先窗口。yaw1/yaw2 四组 PID 参数已从 Ember 保存到源码，待用户审计；pitch2 战斗编码器软限位为 −8°～18°
- 对辊正常遥控采用上游：默认 18 m/s，N 挡出口速度为零但供料机构保持使能；自主供料比赛中自动开轮，场下测试模式需手动 S 挡，S 挡同时作为放行批准。回家期间禁拨盘
- 自主云台：steer_sentry 的 photo/右键人工视觉优先于锁定状态机
- 超电、UI、裁判和视觉细节分别见 `../07-power/`、`../05-comm/`、`../02-conventions/application.md`

## 待办

双 CDC、坐标方向、随头方向、pitch1 失能、UI 显示，详见 `../TODO.md`
