# MiniPC 通信与导航

对外对接文档（发给上位机同学）见 `lib/minipc/protocol.md`。

## 通道与接口

- mc02 `app/jelly_sentry` 使用 `Vision({.cdc = Cdc(1)})` 视觉和 `Nav({.cdc = Cdc(2)})` 导航
- C 板 `app/leg/leg_up` 的 `minipc.cpp` 在 CDC1 复用 `Vision`，仅收发视觉协议
- C 板 `app/steer_sentry` 的 Vision 与 Nav 共用 CDC1，视觉与导航上行错拍各200 Hz（本次未修改 `steer_sentry`）；jelly_sentry 视觉 CDC1 250 Hz，导航 CDC2 200 Hz
- Nav 构造注册 USB 接收回调；对象在回调使用期间持续存活，现有应用均为全局实例
- 导航断联检查在 `chassis_loop()` 前完成；jelly_sentry 由 `minipc_loop()` 调用 `nav.update()` 并通过短 `IrqLock` 拷贝到 `nav_state`。公开只读输出为 `is_connect`、`yaw_mode`、`vx`、`vy`、`wr`、`x`、`y`
- `jelly_sentry` 在 `sentry.cpp` 用 `is_go_home` 维护战术状态，自主模式下写入中心/回家点（`goal_valid = 1`），非自主遥控模式调用 `nav.clear_target()`（`goal_valid = 0`）

## 视觉收发

- 下行 17 字节：`A1`、识别标志、放行标志、yaw、pitch、距离、CRC16。两个标志各占 1 字节，非 0 为真
- 上行 24 字节：`A2`、红方标志、裁判实测初速、四元数 x y z w、CRC16。红方为 1，蓝方为 0
- 浮点均为小端 IEEE 754 float32，角度用度，距离用 m，初速用 m/s。线上 yaw 俯视逆时针为正、pitch 向下为正，与内部 ZYX 右手系同号，收发都按载荷直接映射。四元数为最终 IMU 头姿态、机体到世界，取自 `attitude.q`
- 两向 CRC16 均用 MODBUS，覆盖帧头至 CRC 前的字节，低字节先传
- 帧结构用 `packed` 固定字段偏移，浮点和 CRC 成员按值访问。主机协议测试用固定字节帧检查布局和浮点表示
- 接收按“协议接收”统一写法（`agents/02-conventions/conventions.md`）解析：1 字节帧头不符或 CRC 不符各丢 1 字节重新对齐。CRC 通过后保存 `raw_rx`，直接更新 `is_connect`、`is_detect`、`yaw`、`pitch`、`is_feed`、`distance`；字段按载荷原样映射，识别标志为 0 时仍发布放行标志，上位机应在无目标时清零。两个哨兵应用使用短 `IrqLock` 获取同一帧供当轮控制使用
- `vision.update()` 只做断联检测，默认 100 ms 无有效帧后目标清零，`raw_rx` 保留
- 发送帧 raw_tx 为私有成员，set_attitude/set_referee 设置载荷，send 补 CRC 并交给 CDC。jelly_sentry 名义250 Hz，steer_sentry 和 leg_up 名义200 Hz
- `leg_up` 的 `minipc_loop()` 读取最近一次姿态、裁判机器人 ID 和实测出口速度以填充上行，并检查断联；`app.cpp` 每 5 拍调用 `vision.send()`。底盘、云台和供料模块各自直接读取 `vision`；接收中断若发生在多字段读取之间，可能读到相邻帧的字段。VT13 `is_vision` 且 `is_detect` 时云台使用视觉世界角，否则用摇杆与鼠标速度。视觉模式下有目标且 `is_feed` 为 1 才放行人工供料频率；松开人工供料输入即停拨盘

## 导航收发（新版 `yang_nav` v2 + 17 B 上行）

下行 24 字节、上行 17 字节，两向角度与角速度均用 rad / rad/s，浮点为小端 IEEE 754 float32：

| 偏移 | 字节数 | 字段 | 含义 |
| --- | --- | --- | --- |
| 0 | 1 | SOF | `A3` |
| 1 | 1 | yaw_mode | `0=FREE_SPIN`，`1=NAV_WR`，`2=TUNNEL_DUCK` |
| 2 | 4 | vx | 雷达所在大 yaw 系前向速度，m/s |
| 6 | 4 | vy | 大 yaw 系左向速度，m/s |
| 10 | 4 | wr | 底盘自身（base_link）期望旋转角速度，rad/s；俯视逆时针为正 |
| 14 | 4 | x | 上位机自定位的当前坐标 x，m |
| 18 | 4 | y | 当前坐标 y，m |
| 22 | 2 | CRC16 | MODBUS，低字节在前 |

上行 `A4`、目标有效标志 `goal_valid`（0/1）、折叠状态 `fold_state`（0=已展开、1=折叠中、2=已折叠、3=展开中、4=故障）、大 yaw 编码器角、目标 x、目标 y、CRC16：偏移依次为 0、1、2、3、7、11、15。`jelly_sentry` 用 `set_yaw_ecd(gimbal.yaw1.measure)` 写入大 yaw 相对底盘的已校准实测角，用 `set_fold_state()` 写入当前机构状态，用 `set_target(x, y)` / `clear_target()` 管理目标坐标和有效位，`send()` 以 200 Hz 补 CRC 并发送。

Vision 与 Nav 共用 `lib/minipc/crc16_modbus.hpp`。CRC 初值 0xFFFF，反射多项式 0xA001，无结果异或；两向均覆盖从帧头到 CRC 前的全部字节。独立于裁判系统的 CRC16。参考帧（`yaw_mode=0`、`vx=1`、其余 0）：

```text
A3 00 00 00 80 3F 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 8A 78
```

Nav 按“协议接收”统一写法解析：`rx_fifo` 容量为一帧，1 字节帧头不符或 CRC 不符时丢弃 1 字节重新对齐，CRC 通过后整帧出队、保存私有 `raw_rx` 并直接更新公开指令。浮点有限性和标志取值不检查，按载荷原样发布。

默认 **500 ms** 无有效帧后，`Nav::update()` 将公开指令清零（`yaw_mode` 复位 `FREE_SPIN`），保留原始帧与接收 FIFO。`jelly_sentry` 在 `app.hpp` 保存断联前最后一次在线的 `TUNNEL_DUCK` 与非展开状态，当发生洞内或折叠/折叠中/展开中态断联时统一切回折叠且 `wr = 0` 停转。

## 哨兵控制链路与坐标

自主行驶由哨兵正赛身份或 `is_sentry_test()`（N/S 挡 `pause` 按下沿切换，失能/断联清除）进入。`jelly_sentry` 先将雷达系速度按 `-gimbal.yaw2.measure` 转到头部系后交由底盘（`DETACH_MODE`）按总云台角转到车身系，合成只按大 yaw 角旋转；导航**永远不控制云台 yaw**。

| `yaw_mode` / 链路状态 | 旋转与高度策略（`jelly_sentry`） |
| --- | --- |
| 在线 `FREE_SPIN`（0） | 自由小陀螺（45 rpm，受击 5 s 内 90 rpm），机构展开 |
| 在线 `NAV_WR`（1） | 停小陀螺，底盘严格按 `nav.wr` 旋转，机构展开 |
| 在线 `TUNNEL_DUCK`（2） | 停小陀螺，底盘严格按 `nav.wr` 旋转，机构折叠 |
| 常规离线（非过洞且已展开 `UNFOLDED`） | 原地小陀螺（45 / 90 rpm），云台照常扫描、自瞄与击打，`fn` 恢复可用 |
| 过洞/非展开态离线（`TUNNEL_DUCK`、`FOLDING`/`FOLDED`/`UNFOLDING`） | 统一切回折叠，且 `wr = 0` 原地停转（直至导航重连非过洞帧或 `fn` 手动展开） |

## pitch1 折叠闭环与 pitch2 水平保持

- `GimbalFold::set_enable()` 与 `update()` 启用 `pitch1` 编码器位置-速度串级闭环（无重力补偿；`app/jelly_sentry/gimbal.hpp` 中 PID 参数暂填 0 待上车整定），并按顺序互锁状态机（折叠先 `yaw2` 最右收纳再压 `pitch1`，展开先抬 `pitch1` 越过干涉区再回 `yaw2`）与位置容差持续 `100 ms` 判定上报 `UNFOLDED / FOLDING / FOLDED / UNFOLDING / FAULT`
- 仅保留单阶段总超时保护（`fold_timeout`，默认 `5 s`）：任一过渡子阶段超时未到位先回退至安全稳态并上报真实姿态（不停底盘），冷却 `1 s` 后自动重试当前请求；回退仍超时或 `yaw1` / `yaw2` / `pitch1` / `pitch2` 任一离线时上报 `FAULT`（原位保持并停底盘）；重连或 `FAULT` 冷却 `1 s` 后仅按 `pitch1` 实测角自动重分类为 `UNFOLDED` / `FOLDED` 自恢复；失能且四电机在线按 `pitch1` 上报 `UNFOLDED` / `FOLDED`，任一离线报 `FAULT`
- `pitch2` 在展开态与过渡态采用与 `yaw2` 一致的 IMU 世界角外环 + IMU 俯仰角速度内环（PID 暂填 0 待整定；仅战斗态保留 `[pitch_min, pitch_max]` 编码器软限位，过渡态斜坡回世界俯仰 `0°` 并撤去俯仰速度前馈），进入 `FOLDED` 后直接以独立编码器串级 PID 闭 `pitch2_fold_ecd`（无斜坡、无限位、不受 IMU/坡道影响）；`yaw2` 非展开态切为编码器相对环；非展开态及折叠请求期间屏蔽云台扫描、自瞄追踪、小 yaw 窗口与自主拨盘；人工模式下非展开态遥控平移按 `-gimbal.yaw2.measure` 转至大 yaw 正前方
- N/S 挡按下 `fn` 沿可在人工模式或导航断联时切换折叠/抬头；哨兵模式导航在线时 `fn` 无效

协议验证入口见 `agents/05-comm/nav/README.md`；本轮合并结果见 `agents/06-sentry/upstream/README.md`。
