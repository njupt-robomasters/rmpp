// 主机验证：真实编译 ChassisMatrixTorque / ChassisMatrixSpeed / MotorPower / Pid / Motor，
// 并直接引用 app/jelly_sentry/chassis.hpp 中的力控 PID 与电机参数，定量验证：
// 1. 20° 坡顶前两轮悬空卸荷（180 W 与 120 W 双工况：抗飞车、无假功率劫持、抓地后轮满出力）
// 2. 20° 坡顶单轮悬空卸荷（加权最小范数重分配保持零偏航与零侧滑）
// 3. 20° 坡道 +3.14 rad/s 云台扫描（底盘系 PID 消除旋转系积分滞后与侧向漂移）
// 4. 90 rpm 受击小陀螺切 NAV_WR 边走边刹停/预对齐（is_spin 修复 + 额定电流预缩 + 刹停无误触发 TCS）
// 5. 平地四轮抓地零退化、四轮架空 500 Hz CAN ZOH 稳定、单/双轮掉线与失能安全
#include "app/jelly_sentry/chassis.hpp"
#include "bsp/irq_lock.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <type_traits>

// 最小主机 BSP 桩
static uint64_t now_us = 1000000;
static int checks = 0;

void Timer::delay(const float seconds) {
    if (seconds > 0)
        now_us += static_cast<uint64_t>(seconds * 1e6f);
}

float Timer::elapsed() const {
    return static_cast<float>(now_us - last_cycles) * 1e-6f;
}

float Timer::restart() {
    dt = elapsed();
    last_cycles = now_us;
    return dt;
}

IrqLock::IrqLock()
    : primask(0) {}

IrqLock::~IrqLock() = default;

bool Can::can_send() const {
    return true;
}

void Can::send(const CanFrame&) const {}

void Can::add_rx_callback(RxCallback) const {}

#define CHECK(expr)                                                                                  \
    do {                                                                                             \
        if (!(expr)) {                                                                               \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr);                     \
            std::abort();                                                                            \
        }                                                                                            \
        checks++;                                                                                    \
    } while (0)

// 测试用 M3508（直接沿用 jelly_sentry 的 WHEEL_REDUCTION 与 WHEEL_MAX_TORQUE）
class TestWheel : public Motor {
  public:
    TestWheel()
        : Motor({.can = Can(1),
                 .timeout = 0.1f,
                 .max_current = M3508::MAX_CURRENT,
                 .max_torque = WHEEL_MAX_TORQUE,
                 .reduction = WHEEL_REDUCTION,
                 .is_invert = false},
                M3508::MAX_CURRENT, WHEEL_MAX_TORQUE, WHEEL_REDUCTION) {}

    void set_feedback(const float wheel_speed, const float wheel_current) {
        can_callback({.current = wheel_current, .speed = wheel_speed * config.reduction});
    }
};

// 暴露 protected 观测字段供测试读取，不改动生产类访问权限
class InspectSpeed : public ChassisMatrixSpeed {
  public:
    using ChassisMatrixSpeed::ChassisMatrixSpeed;

    MotorPower::Gain gain() const {
        return power.gain;
    }

    float power_estimate() const {
        return power.estimate;
    }

    float vx_measure() const {
        return vx.measure;
    }

    float vy_measure() const {
        return vy.measure;
    }
};

class InspectTorque : public ChassisMatrixTorque {
  public:
    using ChassisMatrixTorque::ChassisMatrixTorque;

    MotorPower::Gain gain() const {
        return power.gain;
    }

    float power_estimate() const {
        return power.estimate;
    }

    float vx_measure() const {
        return vx.measure;
    }

    float vy_measure() const {
        return vy.measure;
    }
};

// 哨兵物理参数（对应 jelly_sentry / RMUC 2027 20° 堡垒坡）
static constexpr float ROBOT_MASS = 24.0f;                                          // 整车质量，kg
static constexpr float ROBOT_IZZ = 0.85f;                                           // 偏航转动惯量，kg·m²
static constexpr float CHASSIS_RADIUS = 0.3125f;                                    // 底盘半径，m
static constexpr float WHEEL_RADIUS = 0.066f;                                       // 轮半径，m
static constexpr float WHEEL_RESISTANCE = 0.194f;                                   // 轮电机线间电阻，Ω
static constexpr float KT_WHEEL = WHEEL_MAX_TORQUE / M3508::MAX_CURRENT;            // 轮端转矩常数，N·m/A
static constexpr float RAMP_GRAVITY = ROBOT_MASS * 9.81f * std::sin(20.0f * deg);   // 20° 坡道重力分量，N（≈ 80.52 N）
static constexpr float WHEEL_J_AIR = 0.0053f;                                       // 悬空轮折算到输出轴的转动惯量，kg·m²
static constexpr float WHEEL_B_AIR = 0.005f;                                        // 悬空轮黏性阻尼，N·m·s/rad
static constexpr float WHEEL_OMEGA_MAX = 58.0f;                                     // 24 V 空载转速上限，rad/s

static Pid::Config wheel_pid_ref = {
    .kp = 2.2f,
    .ki = 16.0f,
    .max_i = M3508::MAX_CURRENT,
    .max_out = M3508::MAX_CURRENT,
    .err_fc = 20.0f,
};

static ChassisMatrix::Config make_torque_config() {
    return {
        .kinematics = ChassisMatrix::OMNI,
        .chassis_radius = CHASSIS_RADIUS,
        .wheel_radius = WHEEL_RADIUS,
        .wheel_resistance = WHEEL_RESISTANCE,
        .speed_pid_config = &vxyz_pid_config,
        .follow_pid_config = &follow_pid_config,
    };
}

static ChassisMatrix::Config make_speed_config() {
    return {
        .kinematics = ChassisMatrix::OMNI,
        .chassis_radius = CHASSIS_RADIUS,
        .wheel_radius = WHEEL_RADIUS,
        .wheel_resistance = WHEEL_RESISTANCE,
        .speed_pid_config = &wheel_pid_ref,
        .follow_pid_config = &follow_pid_config,
    };
}

struct CrestMetrics {
    float max_front_omega = 0;      // 悬空前轮峰值角速度，rad/s
    float steady_front_current = 0; // 悬空前轮稳态电流幅值，A
    float steady_front_power = 0;   // 悬空前轮稳态虚假功率，W
    float steady_rear_current = 0;  // 抓地后轮稳态电流幅值，A
    float min_gain_xy = 1;          // 坡顶期最小平移衰减系数
    float steady_gain_xy = 0;       // 坡顶期稳态平移衰减系数
    float steady_vx = 0;            // 坡顶期稳态真实爬坡速度，m/s
    float min_vx_crest = 10;        // 坡顶期最低真实爬坡速度，m/s
    float steady_vx_measure = 0;    // 坡顶期速度正解观测值，m/s
    float max_abs_vy = 0;           // 坡顶期最大侧滑速度，m/s
    float max_abs_wr = 0;           // 坡顶期最大偏航角速度，rad/s
    int front_torque_flips = 0;     // 悬空前轮符号翻转次数（检查抖振）
};

template <typename ChassisT>
static CrestMetrics simulate_crest_unloading(const ChassisMatrix::Config& cfg, const float power_ref, const bool single_wheel = false) {
    TestWheel w[4];
    ChassisT ctrl({&w[0], &w[1], &w[2], &w[3]}, cfg);
    ctrl.set_enable(true);
    ctrl.set_mode(ChassisMatrix::DETACH_MODE);
    ctrl.set_gimbal_yaw(0);
    ctrl.set_power_ref(power_ref);
    ctrl.set_speed(1.2f, 0.0f, 0.0f);

    float vx_true = 0, vy_true = 0, wr_true = 0;
    std::array<float, 4> omega = {0, 0, 0, 0};
    std::array<float, 4> cmd_i = {0, 0, 0, 0};
    std::array<float, 4> prev_i = {0, 0, 0, 0};

    CrestMetrics m;
    constexpr float dt = 0.001f;
    for (int step = 0; step < 1800; step++) {
        now_us += 1000;
        const bool unloaded = step >= 500;

        for (int i = 0; i < 4; i++)
            w[i].set_feedback(omega[i], cmd_i[i]);
        ctrl.update();

        // 模拟 app.cpp 500 Hz CAN 下发节拍
        if (step % 2 == 0) {
            for (int i = 0; i < 4; i++) {
                if (unloaded && (i == 0 || (!single_wheel && i == 3)) && step >= 1000) {
                    if (prev_i[i] * w[i].current_ref < 0 && std::fabs(prev_i[i]) > 0.5f && std::fabs(w[i].current_ref) > 0.5f)
                        m.front_torque_flips++;
                }
                prev_i[i] = cmd_i[i];
                cmd_i[i] = w[i].current_ref;
            }
        }

        Vector4f f_ground = Vector4f::Zero();
        for (int i = 0; i < 4; i++) {
            const bool is_unloaded_wheel = single_wheel ? (i == 0) : (i == 0 || i == 3);
            if (unloaded && is_unloaded_wheel) {
                const float tau = cmd_i[i] * KT_WHEEL - WHEEL_B_AIR * omega[i];
                omega[i] = std::clamp(omega[i] + (tau / WHEEL_J_AIR) * dt, -WHEEL_OMEGA_MAX, WHEEL_OMEGA_MAX);
            } else {
                f_ground[i] = cmd_i[i] * KT_WHEEL / WHEEL_RADIUS;
            }
        }

        const Vector3f f_body = ctrl.forward_force(f_ground);
        vx_true += ((f_body.x() - RAMP_GRAVITY) / ROBOT_MASS) * dt;
        vy_true += (f_body.y() / ROBOT_MASS) * dt;
        wr_true += ((f_body.z() * CHASSIS_RADIUS) / ROBOT_IZZ) * dt;

        const Vector4f v_wheel = ctrl.backward_speed({vx_true, vy_true, wr_true * CHASSIS_RADIUS});
        for (int i = 0; i < 4; i++) {
            const bool is_unloaded_wheel = single_wheel ? (i == 0) : (i == 0 || i == 3);
            if (!(unloaded && is_unloaded_wheel))
                omega[i] = v_wheel[i] / WHEEL_RADIUS;
        }

        if (unloaded) {
            const float front_w = single_wheel ? std::fabs(omega[0]) : std::max(std::fabs(omega[0]), std::fabs(omega[3]));
            m.max_front_omega = std::max(m.max_front_omega, front_w);
            m.min_vx_crest = std::min(m.min_vx_crest, vx_true);
            m.max_abs_vy = std::max(m.max_abs_vy, std::fabs(vy_true));
            m.max_abs_wr = std::max(m.max_abs_wr, std::fabs(wr_true));
            if (step >= 550)
                m.min_gain_xy = std::min(m.min_gain_xy, ctrl.gain().xy);
        }
        if (step >= 1300) {
            const float inv = 1.0f / 500.0f;
            const float i_front = single_wheel ? std::fabs(cmd_i[0]) : 0.5f * (std::fabs(cmd_i[0]) + std::fabs(cmd_i[3]));
            const float i_rear = 0.5f * (std::fabs(cmd_i[1]) + std::fabs(cmd_i[2]));
            const float p0 = KT_WHEEL * cmd_i[0] * omega[0] + 0.75f * WHEEL_RESISTANCE * cmd_i[0] * cmd_i[0];
            const float p3 = KT_WHEEL * cmd_i[3] * omega[3] + 0.75f * WHEEL_RESISTANCE * cmd_i[3] * cmd_i[3];
            m.steady_front_current += i_front * inv;
            m.steady_rear_current += i_rear * inv;
            m.steady_front_power += (single_wheel ? p0 : (p0 + p3)) * inv;
            m.steady_gain_xy += ctrl.gain().xy * inv;
            m.steady_vx += vx_true * inv;
            m.steady_vx_measure += ctrl.vx_measure() * inv;
        }
    }
    return m;
}

static void test_crest_unloading() {
    const auto torque_cfg = make_torque_config();
    const auto speed_cfg = make_speed_config();

    const auto t180 = simulate_crest_unloading<InspectTorque>(torque_cfg, 180.0f);
    const auto s180 = simulate_crest_unloading<InspectSpeed>(speed_cfg, 180.0f);
    const auto t120 = simulate_crest_unloading<InspectTorque>(torque_cfg, 120.0f);
    const auto s120 = simulate_crest_unloading<InspectSpeed>(speed_cfg, 120.0f);
    const auto t1w = simulate_crest_unloading<InspectTorque>(torque_cfg, 180.0f, true);
    const auto s1w = simulate_crest_unloading<InspectSpeed>(speed_cfg, 180.0f, true);

    std::printf("[Test 1: 20 deg crest 2-wheel & 1-wheel unloading]\n");
    std::printf("  180W OptTorque(2w): max_front_w=%.2f rad/s, I_front=%.3f A, P_front=%.2f W, I_rear=%.2f A, gain_xy=%.3f, vx=%.3f m/s (meas=%.3f), flips=%d\n",
                t180.max_front_omega, t180.steady_front_current, t180.steady_front_power,
                t180.steady_rear_current, t180.steady_gain_xy, t180.steady_vx, t180.steady_vx_measure, t180.front_torque_flips);
    std::printf("  180W Speed    (2w): max_front_w=%.2f rad/s, I_front=%.3f A, P_front=%.2f W, I_rear=%.2f A, gain_xy=%.3f, vx=%.3f m/s\n",
                s180.max_front_omega, s180.steady_front_current, s180.steady_front_power,
                s180.steady_rear_current, s180.steady_gain_xy, s180.steady_vx);
    std::printf("  120W OptTorque(2w): max_front_w=%.2f rad/s, I_front=%.3f A, P_front=%.2f W, I_rear=%.2f A, gain_xy=%.3f, vx=%.3f m/s (meas=%.3f), flips=%d\n",
                t120.max_front_omega, t120.steady_front_current, t120.steady_front_power,
                t120.steady_rear_current, t120.steady_gain_xy, t120.steady_vx, t120.steady_vx_measure, t120.front_torque_flips);
    std::printf("  120W Speed    (2w): max_front_w=%.2f rad/s, I_front=%.3f A, P_front=%.2f W, I_rear=%.2f A, gain_xy=%.3f, vx=%.3f m/s\n",
                s120.max_front_omega, s120.steady_front_current, s120.steady_front_power,
                s120.steady_rear_current, s120.steady_gain_xy, s120.steady_vx);
    std::printf("  180W OptTorque(1w): max_front_w=%.2f rad/s, vx=%.3f m/s, max|vy|=%.4f m/s, max|wr|=%.4f rad/s\n",
                t1w.max_front_omega, t1w.steady_vx, t1w.max_abs_vy, t1w.max_abs_wr);
    std::printf("  180W Speed    (1w): max_front_w=%.2f rad/s, vx=%.3f m/s, max|vy|=%.4f m/s, max|wr|=%.4f rad/s\n",
                s1w.max_front_omega, s1w.steady_vx, s1w.max_abs_vy, s1w.max_abs_wr);

    // 180 W 双轮悬空：零空间 eLSD 将前轮空转压至接近后轮、悬空电流近零、无抖振，稳态后轮承担全部爬坡力（理论稳态滑差 Fg/(2*k_n) ≈ 0.20 m/s → vx ≈ 1.00 m/s）
    CHECK(t180.max_front_omega < 18.0f);
    CHECK(t180.steady_front_current < 0.5f);
    CHECK(t180.steady_front_power < 2.5f);
    CHECK(t180.steady_vx > 0.98f);
    CHECK(t180.min_vx_crest > 0.90f);
    CHECK(t180.front_torque_flips == 0);

    // 120 W 功率受限双轮悬空：理论上限 0.648 m/s，零空间 eLSD 达到物理极限且优于速控
    CHECK(t120.max_front_omega < 18.0f);
    CHECK(t120.steady_front_current < 0.5f);
    CHECK(t120.steady_front_power < 2.5f);
    CHECK(t120.steady_vx > 0.63f);
    CHECK(t120.front_torque_flips == 0);

    // 单轮悬空：零空间阻尼锁住空转轮，持续高速攀爬且侧滑/偏航受控
    CHECK(t1w.steady_vx > 0.98f);
    CHECK(t1w.max_abs_vy < 0.25f);
    CHECK(t1w.max_abs_wr < 0.50f);
}

struct ScanMetrics {
    float max_abs_vy = 0;     // 稳态最大侧向漂移速度，m/s
    float max_vx_err = 0;     // 稳态最大纵向跟踪误差，m/s
    float steady_mean_vx = 0; // 稳态平均纵向速度，m/s
};

template <typename ChassisT>
static ScanMetrics simulate_gimbal_scan_slope(const ChassisMatrix::Config& cfg) {
    TestWheel w[4];
    ChassisT ctrl({&w[0], &w[1], &w[2], &w[3]}, cfg);
    ctrl.set_enable(true);
    ctrl.set_mode(ChassisMatrix::DETACH_MODE);
    ctrl.set_power_ref(220.0f);

    float vx_true = 0, vy_true = 0, wr_true = 0;
    Angle gimbal_yaw = 0;
    std::array<float, 4> cmd_i = {0, 0, 0, 0};

    ScanMetrics m;
    constexpr float dt = 0.001f;
    constexpr float target_vx = 1.0f;
    constexpr float scan_rate = pi;

    for (int step = 0; step < 4000; step++) {
        now_us += 1000;
        gimbal_yaw += scan_rate * dt;

        const auto [vx_gimbal, vy_gimbal] = rotate(target_vx, 0.0f, -float(gimbal_yaw));
        ctrl.set_gimbal_yaw(gimbal_yaw);
        ctrl.set_speed(vx_gimbal, vy_gimbal, 0.0f);

        const Vector4f v_wheel = ctrl.backward_speed({vx_true, vy_true, wr_true * CHASSIS_RADIUS});
        for (int i = 0; i < 4; i++)
            w[i].set_feedback(v_wheel[i] / WHEEL_RADIUS, cmd_i[i]);
        ctrl.update();

        if (step % 2 == 0) {
            for (int i = 0; i < 4; i++)
                cmd_i[i] = w[i].current_ref;
        }

        Vector4f f_wheel;
        for (int i = 0; i < 4; i++)
            f_wheel[i] = cmd_i[i] * KT_WHEEL / WHEEL_RADIUS;
        const Vector3f f_body = ctrl.forward_force(f_wheel);
        vx_true += ((f_body.x() - RAMP_GRAVITY) / ROBOT_MASS) * dt;
        vy_true += (f_body.y() / ROBOT_MASS) * dt;
        wr_true += ((f_body.z() * CHASSIS_RADIUS) / ROBOT_IZZ) * dt;

        if (step >= 1500) {
            m.max_abs_vy = std::max(m.max_abs_vy, std::fabs(vy_true));
            m.max_vx_err = std::max(m.max_vx_err, std::fabs(vx_true - target_vx));
            m.steady_mean_vx += vx_true / 2500.0f;
        }
    }
    return m;
}

static void test_gimbal_scan_slope() {
    const auto t = simulate_gimbal_scan_slope<InspectTorque>(make_torque_config());

    std::printf("[Test 2: +3.14 rad/s gimbal scan on 20 deg slope]\n");
    std::printf("  OptTorque: mean_vx=%.4f m/s, max_vx_err=%.5f m/s, max_abs_vy=%.6f m/s\n",
                t.steady_mean_vx, t.max_vx_err, t.max_abs_vy);

    // 底盘系 PID 彻底消除云台高速旋转引起的重力旋转系积分相位滞后
    CHECK(t.max_abs_vy < 1e-4f);
    CHECK(t.max_vx_err < 5e-3f);
    CHECK(std::fabs(t.steady_mean_vx - 1.0f) < 1e-3f);
}

static void test_hit_spin_to_nav_wr() {
    const auto torque_cfg = make_torque_config();
    const auto speed_cfg = make_speed_config();

    std::printf("[Test 3: 90 rpm hit-spin -> NAV_WR spin-down & current feasibility]\n");

    auto run_single_shot = [](auto& ctrl, TestWheel w[4], const float wr_meas, const float vx_meas,
                              const float vx_ref, const float wr_ref, const float power_ref) {
        ctrl.set_enable(true);
        ctrl.set_mode(ChassisMatrix::DETACH_MODE);
        ctrl.set_gimbal_yaw(0);
        ctrl.set_power_ref(power_ref);
        ctrl.set_speed(vx_ref, 0.0f, wr_ref);
        const Vector4f v = ctrl.backward_speed({vx_meas, 0.0f, wr_meas * CHASSIS_RADIUS});
        for (int i = 0; i < 4; i++)
            w[i].set_feedback(v[i] / WHEEL_RADIUS, 0.0f);
        now_us += 1000;
        ctrl.update();
        return ctrl.gain();
    };

    // 3a. 单拍 is_spin 与电流预缩验证（ChassisMatrixTorque + ChassisMatrixSpeed）
    {
        TestWheel w1[4], w2[4], w3[4];
        InspectTorque c_keep({&w1[0], &w1[1], &w1[2], &w1[3]}, torque_cfg);
        InspectTorque c_brake({&w2[0], &w2[1], &w2[2], &w2[3]}, torque_cfg);
        InspectSpeed c_spd({&w3[0], &w3[1], &w3[2], &w3[3]}, speed_cfg);
        const auto g_keep = run_single_shot(c_keep, w1, 90.0f * rpm, 1.0f, 1.8f, 90.0f * rpm, 80.0f);
        const auto g_brake = run_single_shot(c_brake, w2, 90.0f * rpm, 1.0f, 1.8f, 0.0f, 80.0f);
        const auto g_spd = run_single_shot(c_spd, w3, 90.0f * rpm, 1.0f, 1.8f, 0.0f, 80.0f);
        std::printf("  OptTorque hit-spin keep (90->90 rpm, 80W): gain.xy=%.3f, gain.z=%.3f\n", g_keep.xy, g_keep.z);
        std::printf("  OptTorque NAV_WR brake  (90->0  rpm, 80W): gain.xy=%.3f, gain.z=%.3f\n", g_brake.xy, g_brake.z);
        std::printf("  Speed     NAV_WR brake  (90->0  rpm, 80W): gain.xy=%.3f, gain.z=%.3f\n", g_spd.xy, g_spd.z);
        CHECK(g_keep.z < g_keep.xy);
        CHECK(std::fabs(g_brake.xy - g_brake.z) < 1e-6f);
        CHECK(g_brake.z > 0.3f);
        CHECK(std::fabs(g_spd.xy - g_spd.z) < 1e-6f);
        CHECK(g_spd.z > 0.3f);

        // 核对高功率下额定电流预缩保持输出力方向无单轮非对称截断
        TestWheel w4[4];
        InspectTorque c_sat({&w4[0], &w4[1], &w4[2], &w4[3]}, torque_cfg);
        run_single_shot(c_sat, w4, 0.0f, 0.0f, 2.0f, 0.0f, 1000.0f);
        for (int i = 0; i < 4; i++)
            CHECK(std::fabs(w4[i].current_ref) <= M3508::MAX_CURRENT + 1e-4f);
        Vector4f f_out;
        for (int i = 0; i < 4; i++)
            f_out[i] = w4[i].torque_ref / WHEEL_RADIUS;
        const Vector3f f_body = c_sat.forward_force(f_out);
        CHECK(f_body.x() > 210.0f && std::fabs(f_body.y()) < 1e-3f && std::fabs(f_body.z()) < 1e-3f);
    }

    // 3b. 闭环动态验证：90 rpm 受击小陀螺 → NAV_WR (wr=0, vx=1.8 m/s, 100 W)，不停车平滑刹停且不误触发 TCS
    {
        TestWheel w[4];
        InspectTorque ctrl({&w[0], &w[1], &w[2], &w[3]}, torque_cfg);
        ctrl.set_enable(true);
        ctrl.set_mode(ChassisMatrix::DETACH_MODE);
        ctrl.set_gimbal_yaw(0);
        ctrl.set_power_ref(100.0f);
        ctrl.set_speed(1.8f, 0.0f, 0.0f);

        float vx_true = 1.0f;
        float vy_true = 0.0f;
        float wr_true = 90.0f * rpm;
        std::array<float, 4> cmd_i = {0, 0, 0, 0};
        float min_gain_z = 1.0f;
        float max_abs_vy = 0.0f;
        float t_below_05 = -1.0f;
        int starved_steps = 0;

        constexpr float dt = 0.001f;
        for (int step = 0; step < 600; step++) {
            now_us += 1000;
            const Vector4f v = ctrl.backward_speed({vx_true, vy_true, wr_true * CHASSIS_RADIUS});
            for (int i = 0; i < 4; i++)
                w[i].set_feedback(v[i] / WHEEL_RADIUS, cmd_i[i]);
            ctrl.update();

            if (step % 2 == 0) {
                for (int i = 0; i < 4; i++)
                    cmd_i[i] = w[i].current_ref;
            }

            min_gain_z = std::min(min_gain_z, ctrl.gain().z);
            if (ctrl.gain().z < 0.05f)
                starved_steps++;
            CHECK(std::fabs(ctrl.gain().xy - ctrl.gain().z) < 1e-6f);

            Vector4f f_wheel;
            for (int i = 0; i < 4; i++)
                f_wheel[i] = cmd_i[i] * KT_WHEEL / WHEEL_RADIUS;
            const Vector3f f_body = ctrl.forward_force(f_wheel);
            vx_true += (f_body.x() / ROBOT_MASS) * dt;
            vy_true += (f_body.y() / ROBOT_MASS) * dt;
            wr_true += ((f_body.z() * CHASSIS_RADIUS) / ROBOT_IZZ) * dt;
            max_abs_vy = std::max(max_abs_vy, std::fabs(vy_true));

            if (t_below_05 < 0 && std::fabs(wr_true) < 0.5f)
                t_below_05 = step * dt;
        }
        std::printf("  Closed-loop OptTorque spin-down (90rpm->0 @ vx=1.8m/s, 100W): t(<0.5)=%.3fs, min_gain_z=%.3f, max|vy|=%.5f, final_vx=%.3f, final_wr=%.3f\n",
                    t_below_05, min_gain_z, max_abs_vy, vx_true, wr_true);
        CHECK(starved_steps == 0);
        CHECK(min_gain_z > 0.25f);
        CHECK(max_abs_vy < 1e-3f);
        CHECK(t_below_05 > 0 && t_below_05 < 0.35f);
        CHECK(vx_true > 1.5f);
        CHECK(std::fabs(wr_true) < 0.1f);
    }
}

static void test_flat_airborne_and_faults() {
    // 核对 app/jelly_sentry/chassis.hpp 实际导出的配置与类型
    CHECK((std::is_same_v<decltype(chassis), ChassisMatrixTorque>));
    CHECK(std::fabs(MAX_F - WHEEL_MAX_TORQUE / 0.066f * 4.0f) < 1e-3f);
    CHECK(std::fabs(vxyz_pid_config.kp - MAX_F) < 1e-3f);

    const auto torque_cfg = make_torque_config();

    // 4a. 平地四轮抓地零退化（斜向平移 + 旋转，无打滑时与纯力控一致）
    {
        TestWheel w[4];
        InspectTorque ctrl({&w[0], &w[1], &w[2], &w[3]}, torque_cfg);
        ctrl.set_enable(true);
        ctrl.set_mode(ChassisMatrix::DETACH_MODE);
        ctrl.set_gimbal_yaw(0.4f);
        ctrl.set_power_ref(180.0f);
        ctrl.set_speed(1.2f, -0.6f, 2.0f);

        float vx_b = 0, vy_b = 0, wr = 0;
        std::array<float, 4> cmd_i = {0, 0, 0, 0};
        constexpr float dt = 0.001f;
        for (int step = 0; step < 1000; step++) {
            now_us += 1000;
            const Vector4f v = ctrl.backward_speed({vx_b, vy_b, wr * CHASSIS_RADIUS});
            for (int i = 0; i < 4; i++)
                w[i].set_feedback(v[i] / WHEEL_RADIUS, cmd_i[i]);
            ctrl.update();
            if (step % 2 == 0) {
                for (int i = 0; i < 4; i++)
                    cmd_i[i] = w[i].current_ref;
            }
            Vector4f f_w;
            for (int i = 0; i < 4; i++)
                f_w[i] = cmd_i[i] * KT_WHEEL / WHEEL_RADIUS;
            const Vector3f fb = ctrl.forward_force(f_w);
            vx_b += (fb.x() / ROBOT_MASS) * dt;
            vy_b += (fb.y() / ROBOT_MASS) * dt;
            wr += ((fb.z() * CHASSIS_RADIUS) / ROBOT_IZZ) * dt;
        }
        const Vector3f v_g = rotate({vx_b, vy_b, wr * CHASSIS_RADIUS}, -0.4f);
        CHECK(std::fabs(v_g.x() - 1.2f) < 0.02f);
        CHECK(std::fabs(v_g.y() - (-0.6f)) < 0.02f);
        CHECK(std::fabs(wr - 2.0f) < 0.05f);
    }

    // 4b. 四轮架空空转（500 Hz CAN ZOH，无振荡啸叫）
    {
        TestWheel w[4];
        InspectTorque ctrl({&w[0], &w[1], &w[2], &w[3]}, torque_cfg);
        ctrl.set_enable(true);
        ctrl.set_mode(ChassisMatrix::DETACH_MODE);
        ctrl.set_gimbal_yaw(0);
        ctrl.set_power_ref(120.0f);
        ctrl.set_speed(1.0f, 0.0f, 0.0f);

        std::array<float, 4> omega = {0, 0, 0, 0};
        std::array<float, 4> cmd_i = {0, 0, 0, 0};
        int steady_flips = 0;
        constexpr float dt = 0.001f;
        for (int step = 0; step < 1000; step++) {
            now_us += 1000;
            for (int i = 0; i < 4; i++)
                w[i].set_feedback(omega[i], cmd_i[i]);
            ctrl.update();
            if (step % 2 == 0) {
                for (int i = 0; i < 4; i++) {
                    if (step >= 400 && cmd_i[i] * w[i].current_ref < 0 && std::fabs(w[i].current_ref) > 0.5f)
                        steady_flips++;
                    cmd_i[i] = w[i].current_ref;
                }
            }
            for (int i = 0; i < 4; i++) {
                const float tau = cmd_i[i] * KT_WHEEL - WHEEL_B_AIR * omega[i];
                omega[i] = std::clamp(omega[i] + (tau / WHEEL_J_AIR) * dt, -WHEEL_OMEGA_MAX, WHEEL_OMEGA_MAX);
            }
        }
        CHECK(steady_flips == 0);
        CHECK(std::fabs(ctrl.vx_measure() - 1.0f) < 0.05f);
    }

    // 4c. 单轮掉线重分配（零偏航、零侧滑）+ 双轮掉线安全停机 + 失能清零
    {
        TestWheel w[4];
        InspectTorque ctrl({&w[0], &w[1], &w[2], &w[3]}, torque_cfg);
        ctrl.set_enable(true);
        ctrl.set_power_ref(150.0f);
        ctrl.set_speed(1.0f, 0.0f, 0.0f);

        for (int i = 0; i < 4; i++)
            w[i].set_feedback(0.0f, 0.0f);
        now_us += 1000;
        ctrl.update();
        CHECK(std::fabs(w[0].current_ref) > 1.0f);

        // 单轮 (w0) 超时掉线：其余三轮保持有限输出，闭环稳定前进且无显著侧滑/偏航耦合
        now_us += 150000;
        float vx_3w = 0, vy_3w = 0, wr_3w = 0;
        std::array<float, 4> cmd_3w = {0, 0, 0, 0};
        for (int step = 0; step < 1000; step++) {
            now_us += 1000;
            const Vector4f v_3w = ctrl.backward_speed({vx_3w, vy_3w, wr_3w * CHASSIS_RADIUS});
            for (int i = 1; i < 4; i++)
                w[i].set_feedback(v_3w[i] / WHEEL_RADIUS, cmd_3w[i]);
            ctrl.update();
            CHECK(!w[0].is_connect);
            CHECK(w[0].current_ref == 0.0f);
            if (step % 2 == 0) {
                for (int i = 0; i < 4; i++)
                    cmd_3w[i] = w[i].current_ref;
            }
            Vector4f f_3w;
            for (int i = 0; i < 4; i++)
                f_3w[i] = cmd_3w[i] * KT_WHEEL / WHEEL_RADIUS;
            const Vector3f fb_3w = ctrl.forward_force(f_3w);
            vx_3w += (fb_3w.x() / ROBOT_MASS) * 0.001f;
            vy_3w += (fb_3w.y() / ROBOT_MASS) * 0.001f;
            wr_3w += ((fb_3w.z() * CHASSIS_RADIUS) / ROBOT_IZZ) * 0.001f;
        }
        std::printf("  1-wheel offline closed-loop (1.0s): vx=%.4f m/s, vy=%.5f m/s, wr=%.5f rad/s\n", vx_3w, vy_3w, wr_3w);
        CHECK(std::fabs(vx_3w - 1.0f) < 0.03f);
        CHECK(std::fabs(vy_3w) < 0.02f);
        CHECK(std::fabs(wr_3w) < 0.05f);

        // 双轮 (w0, w3) 超时掉线：速度约束不足 → 观测为 NaN，四轮全部清零停机
        now_us += 150000;
        w[1].set_feedback(0.0f, 0.0f);
        w[2].set_feedback(0.0f, 0.0f);
        ctrl.update();
        CHECK(!w[0].is_connect && !w[3].is_connect);
        CHECK(std::isnan(ctrl.wr.measure));
        for (int i = 0; i < 4; i++)
            CHECK(w[i].current_ref == 0.0f);

        // 失能清空 PID 与输出
        ctrl.set_enable(false);
        now_us += 1000;
        for (int i = 0; i < 4; i++)
            w[i].set_feedback(0.0f, 0.0f);
        ctrl.update();
        CHECK(ctrl.wr.ref == 0.0f);
        for (int i = 0; i < 4; i++)
            CHECK(w[i].current_ref == 0.0f);
    }

    std::printf("[Test 4: Flat transparency, airborne stability & fault safety] OK\n");
}

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    test_crest_unloading();
    test_gimbal_scan_slope();
    test_hit_spin_to_nav_wr();
    test_flat_airborne_and_faults();
    std::printf("ALL PASSED (%d checks)\n", checks);
    return 0;
}
