# GimbalFold 折叠/超时回退/展开世界航向保持修复

状态：已修复 `lib/robot/gimbal_fold.cpp` 中展开回战斗态与过渡回退锁存瞬态偏差导致的 `+0.021 rad/轮` 航向棘轮漂移，主机 5 项回归测试通过；待用户按需重新构建目标固件并上车核对。

## 现象与根因

- 仿真（`RMUC2027` 洞口）中 `pitch1` 受阻触发 5 s 超时回退（`FOLD_P1 → UNFOLD_P1 → UNFOLD_YAW2 → PHASE_UNFOLDED`）并每 1 s 重试时，每轮循环云台世界航向单向逆时针漂移 `+0.021 rad`（约 `1.2°`）。
- 根因在 `lib/robot/gimbal_fold.cpp` 三处参考角同步：
  1. `UNFOLD_YAW2 → PHASE_UNFOLDED`（`is_combat: false → true`）：直接执行 `yaw.ref = yaw.measure`。此时 `yaw2` 刚从 `+2.5 rad/s` 急刹回 `0`，反作用力矩将大轴踢偏约 `+0.012 rad` 且小轴超调约 `+0.011 rad`，`yaw.measure` 的瞬态误差被永久锁存为新世界目标。
  2. `PHASE_UNFOLDED → FOLD_YAW2`（`is_combat: true → false`）：直接用 `yaw1.world_measure` 重写大轴世界目标，同样吞掉大轴未收敛的瞬态偏差。
  3. `UNFOLD_YAW2 → UNFOLD_P1` 干涉退回与首次 `fold_timeout` 回退：重置 `yaw2.ref = yaw2.measure` 时改用 `yaw1.world_measure + yaw2.ref`，丢失折叠期间原本维持的 `yaw1.ref`。

## 修改方案

- 保持折叠/过渡期间的不变量 `yaw1.ref == Angle(yaw.ref - yaw2.ref)`：
  - `UNFOLD_YAW2 → PHASE_UNFOLDED`（`is_combat: false → true`）：改用 `yaw.ref = Angle(yaw.ref - yaw2.ref)` 继承折叠期间维持的大轴世界目标。
  - 正常由战斗态切入折叠（`!is_combat && fold_phase != PHASE_FAULT && !is_fold_reclassified`）：以 `yaw1_target = is_yaw_window_ready ? yaw1_world_ref : yaw.ref` 对齐 `yaw.ref = yaw1_target + yaw2.ref`；上电重分类或掉线进 `PHASE_FAULT` 沿用对应分支已按实测同步的目标，避免重复叠加 `yaw2.measure`。
  - `UNFOLD_YAW2 → UNFOLD_P1` 退回与首次超时回退（`!is_retreat`）：改为 `yaw.ref += Angle(yaw2.measure - yaw2.ref); yaw2.ref = yaw2.measure;`，仅二次超时进入 `PHASE_FAULT` 时按 `yaw1.world_measure` 原位保持。

## 复现与主机验证

```bash
mkdir -p agents/tmp/fold_yaw_hold
g++ -std=c++23 -O2 -Wall -Wextra -Werror \
  -DEIGEN_DONT_VECTORIZE -DEIGEN_MAX_ALIGN_BYTES=0 \
  -Ilib -Ilib/third_party/eigen-3.4.0 \
  agents/06-sentry/fold_yaw_hold/gimbal_fold_yaw_hold_test.cpp \
  lib/robot/gimbal_fold.cpp lib/motor/motor.cpp lib/pid/pid.cpp \
  -o agents/tmp/fold_yaw_hold/gimbal_fold_yaw_hold_test
./agents/tmp/fold_yaw_hold/gimbal_fold_yaw_hold_test
```

覆盖 5 项场景：连续 10 轮受阻折叠超时回退+双 yaw 反作用力矩耦合零漂移、`UNFOLD_YAW2 → UNFOLD_P1` 退回保持、识别窗口切入折叠保持 `yaw1_world_ref`、折叠态上电重分类及掉线 `FAULT`/冷却恢复防重复叠加、折叠期间 `turn_yaw(pi)` 展开后保持。
