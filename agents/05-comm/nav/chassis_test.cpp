#include "chassis.cpp"
#include "gimbal.cpp"
#include "minipc.cpp"
#include "sentry.cpp"

static void run() {
    now_us += 1000;
    minipc_loop();
    update_sentry_mode(gimbal.fold_state);
    chassis_loop();
    gimbal_loop();
}

static void press_pause() {
    vt13.rc.pause = true;
    run();
    vt13.rc.pause = false;
    run();
}

static void press_fn() {
    vt13.rc.fn = true;
    run();
    vt13.rc.fn = false;
    run();
}

static void command(const float vx, const float vy, const float wr = 0.0f, const Nav::YawMode mode = Nav::FREE_SPIN) {
    const auto bytes = make_frame(vx, vy, wr, 0, 0, mode);
    feed(2, bytes.data(), bytes.size());
    run();
}

int main() {
    // 初始在人工模式；pause 按下沿进入测试模式，同一拍多次读取不变，再按退出
    run();
    CHECK(!is_sentry_test() && !is_sentry_active());
    nav.send();
    CHECK(cdc_tx[2].size() == 17 && cdc_tx[2][1] == 0); // 人工模式 goal_valid = 0

    press_pause();
    CHECK(is_sentry_test() && is_sentry_test() && is_sentry_active());
    CHECK(chassis.enabled && chassis.mode == ChassisMatrix::DETACH_MODE);
    near(chassis.vx, 0);
    near(chassis.vy, 0);
    near(chassis.wr_input, SPIN_SPEED); // 常规展开态离线：原地小陀螺

    // 雷达朝前（yaw1 = 0）、云台朝左（yaw2 = +90°）：导航向前 1 m/s 在头部系为向右 1 m/s，落到车身系为向前 1 m/s
    gimbal.yaw2.measure = 90 * deg;
    gimbal.yaw.ecd_measure = 90 * deg;
    command(1, 0, 2.5f, Nav::FREE_SPIN);
    near(chassis.vy, -1);
    const auto [body_vx, body_vy] = rotate(chassis.vx, chassis.vy, chassis.gimbal_yaw);
    near(body_vx, 1);
    near(body_vy, 0);
    near(chassis.wr_input, SPIN_SPEED); // FREE_SPIN 忽略 wr，按默认小陀螺
    near(chassis.gimbal_yaw, 90 * deg);
    mock_time_since_hit = 1.0f;
    run();
    near(chassis.wr_input, SPIN_SPEED_HIT); // 受击 5 s 内提速
    mock_time_since_hit = INFINITY;
    nav.send();
    CHECK(cdc_tx[2][1] == 1); // 自主模式 goal_valid = 1

    // 任意小 yaw 偏转下，纯导航速度经两级旋转后始终等于仅按大 yaw 转到车身系的结果
    for (int i = -10; i <= 10; i++) {
        const float large_yaw = i * 0.2f;
        gimbal.yaw2.measure = i * 0.06f;
        gimbal.yaw.ecd_measure = large_yaw + float(gimbal.yaw2.measure);
        command(1.2f, -0.8f, 0, Nav::FREE_SPIN);
        const auto [actual_bx, actual_by] = rotate(chassis.vx, chassis.vy, chassis.gimbal_yaw);
        const auto [expect_bx, expect_by] = rotate(1.2f, -0.8f, large_yaw);
        near(actual_bx, expect_bx);
        near(actual_by, expect_by);
        near(chassis.gimbal_yaw, gimbal.yaw.ecd_measure);
    }

    // NAV_WR 模式：停自由小陀螺，严格按 nav.wr 旋转（含 wr == 0）
    gimbal.yaw2.measure = 0;
    gimbal.yaw.ecd_measure = 0;
    command(1.5f, -0.5f, -1.8f, Nav::NAV_WR);
    near(chassis.vx, 1.5f);
    near(chassis.vy, -0.5f);
    near(chassis.wr_input, -1.8f);
    CHECK(!gimbal.is_fold);
    command(1.5f, -0.5f, 0.0f, Nav::NAV_WR);
    near(chassis.wr_input, 0.0f);

    // TUNNEL_DUCK 模式：触发折叠请求且严格按 nav.wr 旋转；哨兵在线时 fn 无效
    command(0.8f, 0.0f, 1.2f, Nav::TUNNEL_DUCK);
    near(chassis.wr_input, 1.2f);
    CHECK(is_fold_request() && gimbal.is_fold);
    press_fn();
    CHECK(is_fold_request() && gimbal.is_fold);

    // 导航断联：过洞断联保持折叠且 wr = 0 停转；断联后 fn 恢复有效，手动展开后恢复原地小陀螺
    now_us += 501000;
    run();
    CHECK(!nav.is_connect);
    near(chassis.vx, 0);
    near(chassis.vy, 0);
    near(chassis.wr_input, 0);
    CHECK(is_fold_request() && gimbal.is_fold && is_tunnel_offline()); // 断联保持前值不自动展开
    press_fn();
    CHECK(!is_fold_request() && !gimbal.is_fold && !is_tunnel_offline()); // 断联时 fn 可手动切换回抬头
    near(chassis.wr_input, SPIN_SPEED);

    // 退出测试模式进入人工模式：fn 按下沿切换折叠，clear_target 生效，遥控速度直接下发
    press_pause();
    CHECK(!is_sentry_test() && !is_sentry_active());
    vt13.vx = 1;
    vt13.wr = 30 * rpm;
    command(3, 2, 0.5f, Nav::FREE_SPIN);
    near(chassis.vx, 1);
    near(chassis.vy, 0);
    near(chassis.wr_input, 30 * rpm);
    nav.send();
    CHECK(cdc_tx[2][1] == 0);
    press_fn();
    CHECK(gimbal.is_fold);
    press_fn();
    CHECK(!gimbal.is_fold);
    vt13.vx = 0;
    vt13.wr = 0;

    // 回到测试模式；VT13 失能/断联时清除测试模式，C 挡下 fn 不触发折叠（留给 fn+photo 标定）
    press_pause();
    CHECK(is_sentry_test());
    vt13.rc.mode = VT13::C;
    vt13.is_enable = false;
    press_fn();
    CHECK(!is_sentry_test() && !gimbal.is_fold);
    vt13.rc.mode = VT13::N;
    vt13.is_enable = true;

    // 正赛场景：常规离线保持小陀螺；处于 FOLDED / FOLDING / UNFOLDING 或过洞断联均统一切回折叠且 wr = 0
    referee.game_status.game_progress = Referee::GAMING;
    referee.robot_status.robot_id = 7;
    command(0, 0, 0, Nav::FREE_SPIN);
    near(chassis.wr_input, SPIN_SPEED);
    now_us += 501000;
    run();
    CHECK(!nav.is_connect);
    near(chassis.wr_input, SPIN_SPEED); // 正赛普通离线：保持原地小陀螺

    // 刚从在线变为离线时若处于 UNFOLDING（正展开出洞途中断联），必须强制切回折叠并原地停转
    command(0, 0, 0, Nav::FREE_SPIN);
    gimbal.fold_state = GimbalFold::UNFOLDING;
    CHECK(!is_fold_request());
    now_us += 501000;
    run();
    CHECK(!nav.is_connect && is_fold_request() && gimbal.is_fold && is_tunnel_offline());
    near(chassis.wr_input, 0);
    gimbal.fold_state = GimbalFold::UNFOLDED;

    // 正赛过洞离线：保持折叠与 wr = 0，重连非过洞帧后退出折叠
    command(0.5f, 0, 0.9f, Nav::TUNNEL_DUCK);
    CHECK(is_fold_request());
    now_us += 501000;
    run();
    CHECK(!nav.is_connect && is_fold_request());
    near(chassis.wr_input, 0);
    command(0.5f, 0, 0.0f, Nav::FREE_SPIN);
    CHECK(!is_fold_request());
    near(chassis.wr_input, SPIN_SPEED);

    // 上行 fold_state 写入偏移 2
    gimbal.fold_state = GimbalFold::FOLDED;
    minipc_loop();
    nav.send();
    CHECK(cdc_tx[2].size() == 17 && cdc_tx[2][1] == 1 && cdc_tx[2][2] == Nav::FOLDED);

    // 故障停底盘仅作用于自主导航模式：自主模式强制停底盘，人工模式不锁死，两种模式均上报 FAULT
    gimbal.fold_state = GimbalFold::FAULT;
    command(1.2f, -0.6f, 1.5f, Nav::NAV_WR);
    CHECK(is_sentry_active());
    near(chassis.vx, 0);
    near(chassis.vy, 0);
    near(chassis.wr_input, 0);
    nav.send();
    CHECK(cdc_tx[2].size() == 17 && cdc_tx[2][2] == Nav::FAULT);

    referee.game_status.game_progress = Referee::NOT_STARTED;
    vt13.vx = 1;
    vt13.vy = 0;
    vt13.wr = 30 * rpm;
    run();
    CHECK(!is_sentry_active());
    near(chassis.vx, 1);
    near(chassis.vy, 0);
    near(chassis.wr_input, 30 * rpm);
    nav.send();
    CHECK(cdc_tx[2].size() == 17 && cdc_tx[2][2] == Nav::FAULT);
    vt13.vx = 0;
    vt13.wr = 0;
    gimbal.fold_state = GimbalFold::UNFOLDED;
    referee.game_status.game_progress = Referee::GAMING;

    // 全部比赛阶段 C 挡优先失能，N 挡使能
    for (const int progress : {Referee::NOT_STARTED, Referee::REFEREE_SELF_CHECK, Referee::COUNTDOWN_5SEC, Referee::GAMING}) {
        referee.game_status.game_progress = progress;
        vt13.rc.mode = VT13::C;
        vt13.is_enable = false;
        run();
        CHECK(!chassis.enabled);
        vt13.rc.mode = VT13::N;
        vt13.is_enable = true;
        run();
        CHECK(chassis.enabled);
    }

    // 超电随遥控使能
    vt13.is_enable = false;
    run();
    CHECK(!super_cap.is_enable && !super_cap.is_boost_enable);
    vt13.is_enable = true;
    run();
    CHECK(super_cap.is_enable && super_cap.is_boost_enable);
    CHECK(irq_depth == 0);
    std::printf("Production chassis flow: %d checks passed\n", checks);
}