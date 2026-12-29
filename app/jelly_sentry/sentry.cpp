#include "sentry.hpp"
#include "app.hpp"
#include "chassis.hpp"
#include "feeder.hpp"
#include "gimbal.hpp"
#include "minipc.hpp"
#include <random>

// 回家途中，sentry_chassis() 维护
static bool is_go_home = false;

void sentry_chassis() {
    // 战术点位：按血量锁存回家，回满 maximum_HP 再出击；未收到最大血量时保持锁存
    const uint16_t max_hp = referee.robot_status.maximum_HP;
    const uint16_t hp = referee.robot_status.current_HP;
    if (max_hp != 0) {
        if (hp < GO_HOME_HP)
            is_go_home = true;
        else if (is_go_home && hp >= max_hp)
            is_go_home = false;
    }

    // 导航目标：回家途中去回家点，否则去中心增益点
    if (is_go_home)
        nav.set_target(HOME_X, HOME_Y);
    else
        nav.set_target(CENTER_X, CENTER_Y);

    // 折叠故障：自主导航模式下强制停底盘，待电机重连或故障冷却后自恢复
    if (gimbal.fold_state == GimbalFold::FAULT) {
        chassis.set_speed(0, 0, 0);
        return;
    }

    // 平移：雷达系按负小 yaw 角转到云台头部系
    const auto [nav_vx, nav_vy] = rotate(nav_state.vx, nav_state.vy, -gimbal.yaw2.measure);

    // 旋转：在线按 yaw_mode（FREE_SPIN 自由小陀螺，NAV_WR / TUNNEL_DUCK 服从 nav.wr）；离线时过洞或非展开态（含 FAULT）停转，其余原地小陀螺
    const float spin_wr = time_since_hit() < SPIN_HIT_TIME ? SPIN_SPEED_HIT : SPIN_SPEED;
    float wr = 0;
    if (nav_state.is_connect) {
        if (nav_state.yaw_mode == Nav::NAV_WR || nav_state.yaw_mode == Nav::TUNNEL_DUCK)
            wr = nav_state.wr;
        else
            wr = spin_wr;
    } else {
        const bool keep_fold_stop = is_tunnel_offline() || gimbal.fold_state != GimbalFold::UNFOLDED;
        if (!keep_fold_stop)
            wr = spin_wr;
    }

    chassis.set_speed(nav_vx, nav_vy, wr);
}

// pitch 扫描速度倍率：标准库 LCG 取 0.5～1，只放慢不超过额定值；换值让 pitch 与 yaw 的周期不成固定比例，避免每圈同一朝向的死区
static float next_pitch_scale() {
    static std::minstd_rand rng;
    return std::uniform_real_distribution<float>(0.5f, 1.0f)(rng);
}

void sentry_gimbal() {
    // 视觉状态：锁定标志、锁定角、脱锁计时、扫描方向与速度倍率
    static bool is_lock = false, scan_up = false;
    static Angle lock_yaw, lock_pitch;
    static Timer lock_lost_timer;
    static float scan_scale = 1;

    // 非展开或折叠请求期间：退出视觉锁定、关闭扫描与小 yaw 窗口，云台保持当前朝向
    if (gimbal.fold_state != GimbalFold::UNFOLDED || is_fold_request()) {
        is_lock = false;
        gimbal.set_yaw_window(false);
        gimbal.set_speed(0, 0);
        return;
    }

    // 视觉：允许交战且 LOCK_DISTANCE 内识别到目标时更新锁定，丢识别后保持最多 LOCK_TIMEOUT
    if (vision.is_detect && vision.distance <= LOCK_DISTANCE && !is_go_home) {
        is_lock = true;
        lock_yaw = vision.yaw;
        lock_pitch = vision.pitch;
        lock_lost_timer.restart();
    } else if (lock_lost_timer.elapsed() > LOCK_TIMEOUT || is_go_home) {
        is_lock = false;
    }

    // 锁定：小 yaw 优先跟随，大 yaw 保持世界朝向；解锁扫描由大 yaw 承担转速，此处写回每周期状态
    gimbal.set_yaw_window(is_lock);
    if (is_lock) {
        gimbal.set_angle(lock_yaw, lock_pitch);
        return;
    }

    // 扫描：yaw 匀速，pitch 在自主扫描端点间往返，每到端点换一次速度倍率
    if (gimbal.pitch.ecd_ref >= SCAN_PITCH_MAX) {
        scan_up = false;
        scan_scale = next_pitch_scale();
    } else if (gimbal.pitch.ecd_ref <= SCAN_PITCH_MIN) {
        scan_up = true;
        scan_scale = next_pitch_scale();
    }
    if (scan_up)
        gimbal.set_speed(SCAN_YAW_SPEED, SCAN_PITCH_SPEED * scan_scale);
    else
        gimbal.set_speed(SCAN_YAW_SPEED, -SCAN_PITCH_SPEED * scan_scale);
}

void sentry_feeder() {
    const bool is_unfolded = gimbal.fold_state == GimbalFold::UNFOLDED && !is_fold_request();

    // 场下测试：S 挡手动开对辊，S 挡同时作为放行批准；非展开态禁拨盘
    if (is_sentry_test()) {
        feeder.set_exit_speed(vt13.exit_speed);
        if (is_unfolded && vision.is_feed)
            feeder.set_feed_rate(vt13.feed_rate);
        else
            feeder.set_feed_rate(0);
    } else {
        // 比赛：自动开对辊，处于展开态、未在回家途中且视觉许可时拨盘
        feeder.set_exit_speed(vt13.config.exit_speed);
        if (is_unfolded && !is_go_home && vision.is_feed)
            feeder.set_feed_rate(vt13.config.feed_rate);
        else
            feeder.set_feed_rate(0);
    }
}
