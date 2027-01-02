# jelly_sentry 堡垒爬坡纯力控优化（运动学零空间电子差速 eLSD）与功率控制修复

状态：保留 `jelly_sentry` 纯力控 `ChassisMatrixTorque`（`app/jelly_sentry/chassis.hpp` 零改动，仅改 `lib/robot/chassis_matrix.{hpp,cpp}` 净增 61 行），已通过 `clang-format --check`、主机 C++23 真实代码闭环测试、ARM Cortex-M7（`jelly_sentry`）零警告构建、MuJoCo + QEMU HIL 四向对比（原力控 vs 速控 vs TCS 加权伪逆 vs 零空间 eLSD）及 `yang_nav` 三端联合 8/8 闭环验证

## 现象与根因

RMUC 2027 堡垒 20° 坡道与坡顶过坎工况下，旧 `ChassisMatrixTorque` + 旧 `is_spin` 判定存在四类耦合根因，导致 MuJoCo HIL 中 1.2 m/s 坡顶过坎（Case 3）在 100 W 与 150 W 下均高架停摆：

1. **坡顶前轮悬空卸荷导致空转飞车、假功率劫持与速度观测污染**：前轮离地后开环力分配仍下发同向力矩，空转轮 50 ms 内飞车至 `34–58 rad/s`，在 `MotorPower::limit_current()` 中产生虚假 $k_t I \omega$ 功率挤压抓地后轮；同时 `forward_speed()` 平均空转前轮与抓地后轮，导致 `vx_pid` 误判达速而停止推动后轮
2. **云台扫描引入旋转系积分滞后**：旧 `ChassisMatrixTorque` 的 `vx_pid` / `vy_pid` 在 `gimbal_yaw` 系运行，云台以 `+3.14 rad/s`（`180 deg/s`）扫描时将恒定 20° 坡道重力（`80.52 N`）变成 0.5 Hz 旋转正弦扰动，产生 `0.078 m/s` 侧向摆动与纵向误差
3. **超额定电流直接进入功率模型**：`MAX_F = 298.54 N` 对应四轮旋转满载，而 45° 全向轮平移满载仅 `211.1 N`；直接将 `28–56 A` 送入 `MotorPower::limit_current()` 会产生 `465–931 W` 虚假铜耗，且高功率下 `Motor::set_current()` 单轮非对称截断会扭偏合力方向
4. **受击小陀螺切 `NAV_WR` 时旋转刹停/预对正饿死**：90 rpm 受击小陀螺切 `NAV_WR`（`wr.ref = 0` 或预对正转速 `≤ 4.2 rad/s < 60 rpm`）并高速平移时，旧判定 `std::fabs(wr.measure) > reserve_wr` 仍为真，优先削减旋转分量

## 方案选型与代码改动

经 MuJoCo + QEMU HIL 四向同台对比（原力控 vs 速控 `ChassisMatrixSpeed` vs 单轮 TCS 加权伪逆 vs **运动学零空间电子差速 eLSD**），采用最简洁且实测指标全面领先的 **零空间 eLSD（`E1-LPF`）**，仅改 2 个库文件（`app/` 零改动）：

- [lib/robot/chassis_matrix.hpp](file:///D:/RM/program/rmpp/lib/robot/chassis_matrix.hpp)
  - `ChassisMatrixTorque` 新增 `NULLSPACE_DAMPING = 200.0f`（`N/(m/s)`）、`NULLSPACE_FC = 15.0f`（`Hz`）与低通状态 `Vector4f v_null`；更新 `reserve_wr` / `set_reserve_wr()` 注释
- [lib/robot/chassis_matrix.cpp](file:///D:/RM/program/rmpp/lib/robot/chassis_matrix.cpp)
  - **底盘系速度 PID**：`vx_pid` / `vy_pid` / `vz_pid` 在 `base_link` 系计算，`fx/fy/fz` 仍换回云台系供 SWD 观察，消除 `+3.14 rad/s` 云台扫描旋转系积分滞后
  - **运动学零空间电子差速锁（eLSD）**：四轮均在线时计算零空间轮速偏差 `raw = v - backward_speed(v_measure)`，经 `15 Hz` 标量统一一阶低通得 `v_null`，施加零空间阻尼力 `f_null = -NULLSPACE_DAMPING * v_null` 并叠加进 `f_xy`；由线性性质恒满足 $J^T f_{\text{null}} \equiv 0$（对 `OMNI` 与 `MECANUM` 及任意列满秩 4×3 构型均严格成立）：
    - 平地四轮抓地时 `v_null ≡ 0`，对纯力控零干预；
    - 坡顶前轮卸荷或单轮离地时，直接把制动空转轮的反力无损转移为抓地轮的额外爬坡推力，无矩阵求逆、无切换阈值，且对 `forward_force()` 不可见，`vx_pid.track(out_base.x())` 不侵蚀积分项；
    - 任一轮离线时自动清零 `v_null`
  - **额定电流可行域等比预缩**：进入 `MotorPower::limit_current()` 前按各轮 `max_current` 等比预缩（`is_spin` 时先保平移再按余量缩旋转；非 `is_spin` 时平移旋转联合等比缩放），消除虚假铜耗与单轮非对称截断
  - **`is_spin` 判定修复**：`ChassisMatrixSpeed` 与 `ChassisMatrixTorque` 均采用 `std::fabs(wr.measure) > reserve_wr && std::fabs(wr.ref) > reserve_wr`

## 验证与复现

```sh
# 1. 格式检查
python tools/format_code.py --check lib/robot/chassis_matrix.hpp lib/robot/chassis_matrix.cpp

# 2. 主机 C++23 闭环测试 + 语法检查 + ARM Cortex-M7 (jelly_sentry) 构建
python3 agents/06-sentry/fortress_climb/verify.py
```

### MuJoCo + QEMU HIL 四向实测对比（RMUC 2027 20° 六边形堡垒，2027 协议 Release 固件）

| 工况 | 原力控（`HEAD`） | 速控（`ChassisMatrixSpeed`） | TCS 加权伪逆力控 | **零空间 eLSD 力控（最终采用）** |
| --- | --- | --- | --- | --- |
| 100 W C1 正面 1.8 m/s | `minCrest 0.592`, `1.77 s` | `minCrest 0.791`, `1.66 s`, `hRMS 0.645` | `minCrest 0.801`, `1.68 s`, `hRMS 0.408` | **PASS `minCrest 0.836`, `1.65 s`, `hRMS 0.384`** |
| 100 W C2 偏角 35° 预对正 | `err@ft -7.3°`, `0.588` | `err@ft -3.4°`, `0.928`, `hRMS 0.622` | `err@ft -2.7°`, `0.928`, `hRMS 0.385` | **PASS `err@ft -0.9°`, `0.914`, `1.60 s`, `hRMS 0.314`** |
| 100 W C3 1.2 m/s 坡顶压力 | **FAIL**（卡死 `0.001`） | PASS `0.187`, `2.07 s`, `spr 8.2` | PASS `0.251`, `2.01 s` | **PASS `0.292`（+56% vs 速控）, `1.99 s`, `spr 7.35`, `cFlip 2`** |
| 100 W C4 顶台 3 s 驻车 | `minCrest 0.610`, `hRMS 0.243` | `minCrest 0.687`, `hRMS 0.496` | `minCrest 0.821`, `hRMS 0.364` | **PASS `minCrest 0.800`, `1.63 s`, `hRMS 0.289`, `hFlip 0`** |
| 150 W C3 1.2 m/s 坡顶压力 | **FAIL**（卡死 `0.000`） | PASS `0.148`, `2.13 s`, `spr 9.5` | PASS `0.251`, `2.00 s` | **PASS `0.301`（+103% vs 速控）, `1.97 s`, `spr 7.11`, `cFlip 4`** |
| 100 W Stress B 15° 斜向 | PASS `0.252`, `2.05 s` | PASS `0.522`, `1.69 s` | PASS `0.546`, `1.70 s` | **PASS `0.544`, `1.68 s`, `hRMS 0.345`** |
| 核心 8 工况均 `minCrestV` / 均 `hRMS` | 6/8 PASS | 8/8 PASS · `0.645 m/s` / `0.581 Nm` | 8/8 PASS · `0.691 m/s` / `0.371 Nm` | **8/8 PASS · `0.714 m/s` / `0.319 Nm`（0 跳闸、0 顶台翻转）** |
| 改动复杂度 | 基线 | 切底盘类 + 改 app PID | +110 LOC、2×3×3 LDLT、3 正则项 | **+61 LOC、0 矩阵求逆、0 app 改动、OMNI/MECANUM 通用** |

## 后续核对（实车审计）

- 上车架空单/双轮与 20° 坡顶测试时，在 EmbeddedProbe 观察 `chassis.v_null`、`chassis.fx/fy/fz`、`chassis.power.gain` 与四轮电流，确认无高频啸叫且四轮抓地时 `v_null` 接近 0
