#include "chassis.cpp"
#include "gimbal.cpp"
#include "minipc.cpp"
#include "sentry.cpp"
#include "feeder.cpp"

static void run(const bool is_detect = false, const Angle target_yaw = 0, const Angle target_pitch = 0, const float distance = 10) {
    now_us += 1000;
    vision.is_detect = is_detect;
    vision.yaw = target_yaw;
    vision.pitch = target_pitch;
    vision.distance = distance;
    minipc_loop();
    update_sentry_mode(gimbal.fold_state);
    chassis_loop();
    gimbal_loop();
    feeder_loop();
}

static void nav_cmd(const Nav::YawMode mode = Nav::FREE_SPIN) {
    const auto bytes = make_frame(0, 0, 0, 0, 0, mode);
    feed(2, bytes.data(), bytes.size());
}

static void press_pause() {
    vt13.rc.pause = true;
    run();
    vt13.rc.pause = false;
    run();
}

int main() {
    // pause 进入测试模式
    press_pause();
    CHECK(is_sentry_test());

    // 无目标：云台正常扫描并在 pitch 编码器软限位间往返
    nav_cmd();
    gimbal.pitch.ecd_ref = 0;
    run();
    CHECK(!gimbal.is_angle_cmd);
    near(gimbal.yaw_speed, 180 * deg_s);
    near(gimbal.pitch_speed, -60 * deg_s);

    // 到端点换倍率：pitch 反向且速度不超过 60°/s
    gimbal.pitch.ecd_ref = SCAN_PITCH_MIN;
    run();
    CHECK(gimbal.pitch_speed > 0 && gimbal.pitch_speed <= 60 * deg_s && gimbal.pitch_speed >= 30 * deg_s);

    // LOCK_DISTANCE 内识别到目标：锁定视觉角度并启用小 yaw 优先窗口
    run(true, 0.4f, -0.1f, 3.0f);
    CHECK(gimbal.is_angle_cmd && gimbal.yaw_window);
    near(gimbal.angle_yaw, 0.4f);
    near(gimbal.angle_pitch, -0.1f);

    // 目标短暂消失未超时仍保持锁定，窗口跟随锁定一起保持；超过 500 ms 后退回扫描并关闭窗口
    now_us += 200000;
    nav_cmd();
    run(false);
    CHECK(gimbal.is_angle_cmd && gimbal.yaw_window);
    for (int i = 0; i < 6; i++) {
        now_us += 90000;
        nav_cmd();
        run(false);
    }
    CHECK(!gimbal.is_angle_cmd && !gimbal.yaw_window);
    near(gimbal.yaw_speed, 180 * deg_s);

    // 超出 LOCK_DISTANCE (10 m) 不锁定，扫描由大 yaw 承担，不进入小 yaw 优先窗口
    run(true, 0.3f, 0, 12.0f);
    CHECK(!gimbal.is_angle_cmd && !gimbal.yaw_window);

    // 常规断联：原地小陀螺同时云台继续扫描，且识别到目标可正常自瞄与击打
    now_us += 501000;
    run();
    CHECK(!nav.is_connect);
    near(chassis.wr_input, SPIN_SPEED);
    near(gimbal.yaw_speed, 180 * deg_s);
    vt13.rc.mode = VT13::S;
    vt13.exit_speed = 18;
    vt13.feed_rate = 10;
    vision.is_feed = true;
    run(true, 0.35f, 0.05f, 3.0f);
    CHECK(gimbal.is_angle_cmd && gimbal.yaw_window);
    near(feeder.feed_rate, 10);
    vt13.rc.mode = VT13::N;
    vt13.exit_speed = 0;
    vt13.feed_rate = 0;
    vision.is_feed = false;

    // 战术点位：100 HP 可交战，99 HP 回家并屏蔽拨盘，回满 maximum_HP 再出击；上行 17 字节目标偏移为 7
    press_pause();
    CHECK(!is_sentry_test());
    referee.game_status.game_progress = Referee::GAMING;
    referee.robot_status.robot_id = 7;
    referee.robot_status.current_HP = 100;
    vision.is_feed = true;
    nav_cmd();
    run(true, 0.5f, 0, 2);
    CHECK(!is_go_home && gimbal.is_angle_cmd && gimbal.yaw_window);
    near(feeder.exit_speed, 18);
    near(feeder.feed_rate, 10);
    nav.send();
    CHECK(cdc_tx[2].size() == 17 && cdc_tx[2][1] == 1);
    float target[2];
    std::memcpy(target, cdc_tx[2].data() + 7, sizeof(target));
    near(target[0], CENTER_X);
    near(target[1], CENTER_Y);

    // 回家点
    referee.robot_status.current_HP = 99;
    nav_cmd();
    run(true, 0.7f, 0, 2);
    CHECK(is_go_home && !gimbal.is_angle_cmd && !gimbal.yaw_window);
    near(feeder.exit_speed, 18);
    near(feeder.feed_rate, 0);
    nav.send();
    std::memcpy(target, cdc_tx[2].data() + 7, sizeof(target));
    near(target[0], HOME_X);
    near(target[1], HOME_Y);

    // 未收到最大血量：锁存保持，不再逐周期翻转
    referee.robot_status.maximum_HP = 0;
    nav_cmd();
    run();
    CHECK(is_go_home);
    nav_cmd();
    run();
    CHECK(is_go_home);

    // 回满 maximum_HP 再出击
    referee.robot_status.maximum_HP = 400;
    referee.robot_status.current_HP = 399;
    nav_cmd();
    run();
    CHECK(is_go_home);
    referee.robot_status.current_HP = 400;
    nav_cmd();
    run();
    CHECK(!is_go_home);
    nav.send();
    std::memcpy(target, cdc_tx[2].data() + 7, sizeof(target));
    near(target[0], CENTER_X);
    near(target[1], CENTER_Y);

    // 测试模式：对辊与放行都要手动 S 挡
    referee.game_status.game_progress = Referee::NOT_STARTED;
    press_pause();
    CHECK(is_sentry_test());
    vision.is_feed = true;
    nav_cmd();
    run(true, 0.2f, 0, 2);
    near(feeder.exit_speed, 0);
    near(feeder.feed_rate, 0);
    vt13.rc.mode = VT13::S;
    vt13.exit_speed = 18;
    vt13.feed_rate = 10;
    run(true, 0.2f, 0, 2);
    near(feeder.exit_speed, 18);
    near(feeder.feed_rate, 10);

    // C 挡失能
    vt13.rc.mode = VT13::C;
    vt13.is_enable = false;
    run(true, 0.2f, 0, 2);
    CHECK(!gimbal.enabled && !feeder.enabled && !chassis.enabled);

    CHECK(irq_depth == 0);
    std::printf("Production gimbal flow: %d checks passed\n", checks);
}