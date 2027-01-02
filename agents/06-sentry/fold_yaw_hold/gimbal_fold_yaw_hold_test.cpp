// GimbalFold 折叠/超时回退/展开世界航向保持主机回归测试
// 编译真实 lib/robot/gimbal_fold.cpp + lib/motor/motor.cpp + lib/pid/pid.cpp，使用桩替代硬件时钟与中断锁
#include "bsp/irq_lock.hpp"
#include "robot/gimbal_fold.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>

static uint64_t now_us = 1000000;

IrqLock::IrqLock()
    : primask(0) {}

IrqLock::~IrqLock() {}

float Timer::elapsed() const {
    return static_cast<float>(now_us - last_cycles) * 1e-6f;
}

float Timer::restart() {
    const float dt = elapsed();
    last_cycles = now_us;
    return dt;
}

static void check(const bool cond, const char* msg) {
    if (!cond) {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        std::abort();
    }
}

static void check_angle_near(const Angle actual, const Angle expected, const float tol, const char* msg) {
    const float err = std::fabs(float(Angle(actual - expected)));
    if (!std::isfinite(err) || err > tol) {
        std::fprintf(stderr, "FAIL %s: actual=%.6f expected=%.6f err=%.6f tol=%.6f\n",
                     msg, float(actual), float(expected), err, tol);
        std::abort();
    }
}

class TestMotor : public Motor {
  private:
    const bool is_torque;

  public:
    explicit TestMotor(const bool is_torque, const float max_current, const float max_torque)
        : Motor({.can = Can(1), .timeout = 0.05f}, max_current, max_torque, 1), is_torque(is_torque) {}

    void set_output(const float output) override {
        if (is_torque)
            set_torque(output);
        else
            set_current(output);
    }

    void feedback(const float position, const float speed) {
        can_callback({.speed = speed, .angle = position});
    }
};

// 对齐 app/jelly_sentry/gimbal.hpp 实车参数
static const Pid::Config YAW1_ANGLE = {.kp = 7.0f, .max_out = 720 * deg_s};
static const Pid::Config YAW1_SPEED = {.kp = 5.0f, .ki = 0.3f, .max_i = 1.0f, .max_out = 7.0f};
static const Pid::Config YAW2_ANGLE = {.kp = 20.0f, .max_out = 720 * deg_s};
static const Pid::Config YAW2_SPEED = {.kp = 5.0f, .ki = 0.3f, .max_i = 1.0f, .max_out = 8.5f};
static const Pid::Config PITCH2_ANGLE = {.kp = 18.0f, .max_out = 720 * deg_s};
static const Pid::Config PITCH2_SPEED = {.kp = 1.2f, .ki = 8.0f, .max_i = 3.0f, .max_out = 7.0f};
static const Pid::Config PITCH2_FOLD_ANGLE = {.kp = 15.0f, .max_out = 360 * deg_s};
static const Pid::Config PITCH2_FOLD_SPEED = {.kp = 1.2f, .ki = 10.0f, .max_i = 3.5f, .max_out = 7.0f};
static const Pid::Config PITCH1_ANGLE = {.kp = 10.0f, .max_out = 6.0f};
static const Pid::Config PITCH1_SPEED = {.kp = 2.0f, .ki = 15.0f, .max_i = 5.5f, .max_out = 7.0f};

static GimbalFold::Config make_config() {
    return {
        .yaw1_angle_pid_config = &YAW1_ANGLE,
        .yaw1_speed_pid_config = &YAW1_SPEED,
        .yaw2_angle_pid_config = &YAW2_ANGLE,
        .yaw2_speed_pid_config = &YAW2_SPEED,
        .yaw2_min = -50 * deg,
        .yaw2_max = 50 * deg,
        .yaw2_tuck = -90 * deg,
        .yaw2_soft_min = -100 * deg,
        .yaw2_soft_max = 100 * deg,
        .yaw2_tol = 3 * deg,
        .yaw2_speed = 2.5f,
        .yaw_gyro_fc = 50.0f,
        .pitch_angle_pid_config = &PITCH2_ANGLE,
        .pitch_speed_pid_config = &PITCH2_SPEED,
        .pitch_min = -8 * deg,
        .pitch_max = 18 * deg,
        .pitch2_fold_angle_pid_config = &PITCH2_FOLD_ANGLE,
        .pitch2_fold_speed_pid_config = &PITCH2_FOLD_SPEED,
        .pitch2_fold_ecd = 60 * deg,
        .pitch_gyro_fc = 50.0f,
        .pitch_level_speed = 2.5f,
        .pitch1_position_pid_config = &PITCH1_ANGLE,
        .pitch1_speed_pid_config = &PITCH1_SPEED,
        .pitch1_min = -66 * deg,
        .pitch1_max = 0 * deg,
        .pitch1_fold = -60 * deg,
        .pitch1_unfold = 0 * deg,
        .pitch1_clear = -30 * deg,
        .pitch1_clear_hyst = 3 * deg,
        .pitch1_tol = 3 * deg,
        .pitch1_speed = 1.8f,
        .fold_stable_time = 100 * ms,
        .fold_timeout = 5.0f,
        .fold_fault_cooldown = 1.0f,
        .pitch2_gravity = {.torque = -0.94f, .phase = 0 * deg},
    };
}

struct Rig {
    TestMotor yaw1{true, 20.0f, 7.0f};
    TestMotor yaw2{false, 8.5f, 4.1f};
    TestMotor pitch1{true, 20.0f, 7.0f};
    TestMotor pitch2{true, 20.0f, 7.0f};
    GimbalFold fold;

    float y1 = 0.0f, y2 = 0.0f, p1 = 0.0f, p2 = 0.0f;
    float w1 = 0.0f, w2 = 0.0f, wp1 = 0.0f, wp2 = 0.0f;
    float chassis_yaw = 0.0f;

    Rig()
        : fold({yaw1, yaw2, pitch1, pitch2}, make_config()) {}

    void step(const float dt_s, const bool online_y1 = true, const bool online_y2 = true,
              const bool online_p1 = true, const bool online_p2 = true) {
        now_us += static_cast<uint64_t>(std::llround(dt_s * 1e6f));
        if (online_y1)
            yaw1.feedback(y1, w1);
        if (online_y2)
            yaw2.feedback(y2, w2);
        if (online_p1)
            pitch1.feedback(p1, wp1);
        if (online_p2)
            pitch2.feedback(p2, wp2);
        const float world_yaw = chassis_yaw + y1 + y2;
        const float world_pitch = p2;
        const Quaternionf q = euler_to_quaternion({.yaw = Angle(world_yaw), .pitch = Angle(world_pitch), .roll = Angle(0.0f)});
        const Vector3f gyro(0.0f, wp2, w1 + w2);
        fold.update(q, gyro);
    }
};

// 1. 复现洞口路沿阻挡导致连续 10 轮 FOLD_P1 超时回退 + 小 yaw 制动反作用力矩耦合，验证 yaw.ref / yaw1.ref 零棘轮漂移
static void test_repeated_blocked_fold_zero_ratchet() {
    Rig rig;
    rig.chassis_yaw = -1.586f;
    rig.y1 = 2.931f; // 初始大轴世界角 ≈ +1.345 rad
    rig.y2 = 0.0f;
    rig.p1 = 0.0f;
    rig.p2 = 0.0f;

    const Angle yaw0(rig.chassis_yaw + rig.y1);
    rig.fold.set_enable(true);
    rig.fold.set_speed(0.0f, 0.0f);
    for (int i = 0; i < 20; i++)
        rig.step(0.001f);
    check(rig.fold.fold_state == GimbalFold::UNFOLDED, "init UNFOLDED");
    check_angle_near(rig.fold.yaw.ref, yaw0, 1e-5f, "init yaw.ref");

    rig.fold.set_fold(true);
    int retreat_cycles = 0;
    GimbalFold::FoldState prev_state = rig.fold.fold_state;

    // 简化的双 yaw 反作用力矩动力学 + pitch1 在 -0.989 rad（差 0.32° 未达 -1.0472+0.0524）被路沿卡住
    constexpr float dt = 0.001f;
    constexpr float J1 = 0.055f, J2 = 0.012f;
    constexpr float b1 = 0.08f, b2 = 0.02f;
    constexpr float p1_block = -0.9893f;

    for (int tick = 0; tick < 85000 && retreat_cycles < 10; tick++) {
        rig.step(dt);

        // 双 yaw 耦合反作用：小 yaw 力矩同时反向作用在大 yaw 上（重现 UNFOLD_YAW2 急刹把 yaw1 踢偏 +0.012 rad）
        const float tau1 = rig.yaw1.torque_ref;
        const float tau2 = rig.yaw2.torque_ref;
        const float alpha2 = (tau2 - b2 * rig.w2) / J2;
        const float alpha1 = (tau1 - tau2 - b1 * rig.w1) / J1;
        rig.w2 += alpha2 * dt;
        rig.y2 += rig.w2 * dt;
        rig.w1 += alpha1 * dt;
        rig.y1 += rig.w1 * dt;

        // pitch1 跟随力矩，但在 p1_block 被路沿挡住无法继续下压
        const float p1_acc = (rig.pitch1.torque_ref - 0.15f * rig.wp1) / 0.015f;
        rig.wp1 += p1_acc * dt;
        rig.p1 += rig.wp1 * dt;
        if (rig.p1 < p1_block) {
            rig.p1 = p1_block;
            if (rig.wp1 < 0.0f)
                rig.wp1 = 0.0f;
        }
        if (rig.p1 > 0.0f) {
            rig.p1 = 0.0f;
            if (rig.wp1 > 0.0f)
                rig.wp1 = 0.0f;
        }

        if (prev_state == GimbalFold::UNFOLDING && rig.fold.fold_state == GimbalFold::UNFOLDED) {
            retreat_cycles++;
            // 核心断言：刚切回 PHASE_UNFOLDED 瞬间，yaw.ref 不得锁存小轴制动踢偏与超调，必须严格等于 yaw0
            check_angle_near(rig.fold.yaw.ref, yaw0, 1e-4f, "UNFOLD_YAW2->UNFOLDED yaw.ref invariant");
        }
        if (rig.fold.fold_state == GimbalFold::UNFOLDED)
            check_angle_near(rig.fold.yaw1.ref, yaw0, 1e-4f, "UNFOLDED yaw1.ref invariant");
        else
            check_angle_near(rig.fold.yaw1.ref, yaw0, 1e-4f, "FOLDING/UNFOLDING yaw1.ref invariant");

        prev_state = rig.fold.fold_state;
    }

    check(retreat_cycles == 10, "completed 10 blocked fold->retreat->unfold cycles");
    check_angle_near(rig.fold.yaw.ref, yaw0, 1e-4f, "final yaw.ref after 10 cycles");
    check_angle_near(rig.fold.yaw1.world_measure, yaw0, 0.03f, "yaw1 world_measure stays centered on yaw0");
}

// 2. UNFOLD_YAW2 期间 pitch1 跌回干涉区以下退回 UNFOLD_P1 时，大轴世界目标 yaw1.ref 保持不变
static void test_unfold_yaw2_fallback_preserves_yaw1_ref() {
    Rig rig;
    rig.y1 = 1.2f;
    rig.y2 = 0.0f;
    rig.p1 = 0.0f;
    const Angle yaw0(rig.y1);
    rig.fold.set_enable(true);
    for (int i = 0; i < 10; i++)
        rig.step(0.001f);

    // 进入 FOLD_YAW2 -> FOLD_P1 -> PHASE_FOLDED
    rig.fold.set_fold(true);
    rig.step(0.001f);
    rig.y2 = -90 * deg;
    for (int i = 0; i < 120; i++)
        rig.step(0.001f);
    rig.p1 = -60 * deg;
    for (int i = 0; i < 120; i++)
        rig.step(0.001f);
    check(rig.fold.fold_state == GimbalFold::FOLDED, "reached FOLDED");

    // 展开：抬过 pitch1_clear + hyst 进入 UNFOLD_YAW2
    rig.fold.set_fold(false);
    rig.step(0.001f);
    rig.p1 = -20 * deg;
    rig.step(0.001f);
    check(rig.fold.fold_state == GimbalFold::UNFOLDING, "entered UNFOLD_YAW2");

    // 注入大轴瞬态扰动 +0.08 rad，同时让 pitch1 掉回 -35° 触发退回 UNFOLD_P1
    rig.y1 = 1.2f + 0.08f;
    rig.y2 = -45 * deg;
    rig.p1 = -35 * deg;
    rig.step(0.001f);
    check_angle_near(rig.fold.yaw1.ref, yaw0, 1e-5f, "UNFOLD_YAW2->UNFOLD_P1 preserves yaw1.ref");
}

// 3. 识别窗口激活时切入折叠，大轴保持 yaw1_world_ref 而非跳向头部世界角
static void test_yaw_window_enter_fold_preserves_yaw1_world_ref() {
    Rig rig;
    rig.y1 = 0.5f;
    rig.y2 = 0.0f;
    rig.fold.set_enable(true);
    for (int i = 0; i < 10; i++)
        rig.step(0.001f);

    rig.fold.set_yaw_window(true);
    rig.fold.set_angle(Angle(0.5f + 30 * deg), Angle(0.0f));
    rig.y2 = 30 * deg;
    for (int i = 0; i < 10; i++)
        rig.step(0.001f);
    check_angle_near(rig.fold.yaw1.ref, Angle(0.5f), 1e-5f, "window holds yaw1.ref=0.5");

    // 切入折叠时注入大轴微扰 +0.02 rad，仍应保持原大轴目标 0.5 rad
    rig.y1 = 0.52f;
    rig.fold.set_fold(true);
    rig.step(0.001f);
    check(rig.fold.fold_state == GimbalFold::FOLDING, "entered FOLDING from window");
    check_angle_near(rig.fold.yaw1.ref, Angle(0.5f), 1e-5f, "fold from window keeps yaw1_world_ref=0.5");
}

// 4. 折叠态上电重分类与战斗态电机掉线进 FAULT 均不得重复叠加 yaw2.measure
static void test_reclassify_and_fault_no_double_add() {
    // 4a. 上电即处于折叠态（pitch1 < clear，yaw2 = -90°）
    {
        Rig rig;
        rig.y1 = 1.0f;
        rig.y2 = -90 * deg;
        rig.p1 = -60 * deg;
        rig.fold.set_enable(true);
        rig.fold.set_fold(true);
        rig.step(0.001f);
        rig.step(0.001f);
        check(rig.fold.fold_state == GimbalFold::FOLDED, "boot folded -> FOLDED");
        check_angle_near(rig.fold.yaw1.ref, Angle(1.0f), 1e-5f, "boot folded no double-add on yaw1.ref");
    }

    // 4b. 战斗态中 pitch1 掉线进 PHASE_FAULT（此时 yaw2 = +35°）
    {
        Rig rig;
        rig.y1 = 0.8f;
        rig.y2 = 35 * deg;
        rig.fold.set_enable(true);
        for (int i = 0; i < 10; i++)
            rig.step(0.001f);
        // 超过电机 50 ms 超时使 pitch1 离线
        for (int i = 0; i < 60; i++)
            rig.step(0.001f, true, true, false, true);
        check(rig.fold.fold_state == GimbalFold::FAULT, "pitch1 offline -> FAULT");
        check_angle_near(rig.fold.yaw1.ref, Angle(0.8f), 1e-5f, "FAULT no double-add on yaw1.ref");

        // 4c. 重连后冷却 1 s 重分类回 UNFOLDED（假设此时小 yaw 停在 -90°），大轴仍保持 0.8 rad
        rig.y2 = -90 * deg;
        for (int i = 0; i < 1050; i++)
            rig.step(0.001f, true, true, true, true);
        check(rig.fold.fold_state == GimbalFold::UNFOLDED, "FAULT cooldown -> UNFOLDED");
        check_angle_near(rig.fold.yaw.ref, Angle(0.8f), 1e-5f, "FAULT->UNFOLDED preserves yaw1 world angle");
    }
}

// 5. 折叠期间执行 turn_yaw(pi)，展开回战斗态后保留新航向而非退回实测值
static void test_turn_yaw_while_folded_preserved_on_unfold() {
    Rig rig;
    rig.y1 = 0.4f;
    rig.y2 = 0.0f;
    rig.p1 = 0.0f;
    rig.fold.set_enable(true);
    for (int i = 0; i < 10; i++)
        rig.step(0.001f);

    rig.fold.set_fold(true);
    rig.step(0.001f);
    rig.y2 = -90 * deg;
    for (int i = 0; i < 120; i++)
        rig.step(0.001f);
    rig.p1 = -60 * deg;
    for (int i = 0; i < 120; i++)
        rig.step(0.001f);
    check(rig.fold.fold_state == GimbalFold::FOLDED, "folded before turn_yaw");

    rig.fold.turn_yaw(pi);
    const Angle expected_yaw(0.4f + pi);
    rig.step(0.001f);
    check_angle_near(rig.fold.yaw1.ref, expected_yaw, 1e-5f, "turn_yaw in FOLDED shifts yaw1.ref");

    // 展开完成时即使大轴仍滞后 0.15 rad，切回 UNFOLDED 仍保持 expected_yaw
    rig.fold.set_fold(false);
    rig.step(0.001f);
    rig.p1 = 0.0f;
    rig.step(0.001f);
    rig.y1 = float(Angle(expected_yaw - 0.15f));
    rig.y2 = 0.0f;
    for (int i = 0; i < 120; i++)
        rig.step(0.001f);
    check(rig.fold.fold_state == GimbalFold::UNFOLDED, "unfolded after turn_yaw");
    check_angle_near(rig.fold.yaw.ref, expected_yaw, 1e-5f, "unfold preserves turn_yaw target");
}

int main() {
    test_repeated_blocked_fold_zero_ratchet();
    test_unfold_yaw2_fallback_preserves_yaw1_ref();
    test_yaw_window_enter_fold_preserves_yaw1_world_ref();
    test_reclassify_and_fault_no_double_add();
    test_turn_yaw_while_folded_preserved_on_unfold();
    std::printf("PASS: GimbalFold yaw-hold regression (5/5 scenarios)\n");
    return 0;
}
