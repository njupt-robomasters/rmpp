#include "feeder_42mm.hpp"
#include <algorithm>
#include <cmath>

Feeder42mm::Feeder42mm(const Motors& motor, const Config& config)
    : motor(motor),
      config(config),
      feed_pid(config.feed_pid_config) {}

void Feeder42mm::set_enable(const bool is_enable) {
    this->is_enable = is_enable;
    motor.roll1.set_enable(is_enable);
    motor.roll2.set_enable(is_enable);
    motor.roll3.set_enable(is_enable);
    motor.roll4.set_enable(is_enable);
    motor.feed.set_enable(is_enable);
}

void Feeder42mm::set_exit_speed(const float exit_speed) {
    this->exit_speed.ref = exit_speed;
}

void Feeder42mm::set_feed(const bool is_feed) {
    this->is_feed = is_feed;
}

void Feeder42mm::set_heat_remain(const int32_t heat_remain) {
    is_heat_protect = heat_remain < config.heat_protect;
}

void Feeder42mm::update() {
    const float dt = std::clamp(update_timer.restart(), 0.0001f, 0.01f);

    // 离线检测
    motor.roll1.update();
    motor.roll2.update();
    motor.roll3.update();
    motor.roll4.update();
    motor.feed.update();

    // 正解：电机速度 -> 出口速度
    roll_speed[0] = motor.roll1.speed * config.roll_radius;
    roll_speed[1] = motor.roll2.speed * config.roll_radius;
    roll_speed[2] = motor.roll3.speed * config.roll_radius;
    roll_speed[3] = motor.roll4.speed * config.roll_radius;
    exit_speed.measure = (roll_speed[2] + roll_speed[3]) / 2.0f;

    // 对辊：VESC 速度模式，关闭时目标为零制动；低速释放由 app 处理
    const bool is_roll = is_enable && exit_speed.ref > 0;
    const float roll_speed_ref = is_roll ? exit_speed.ref / config.roll_radius : 0.0f;
    motor.roll1.set_speed(roll_speed_ref * ROLL12_RATIO);
    motor.roll2.set_speed(roll_speed_ref * ROLL12_RATIO);
    motor.roll3.set_speed(roll_speed_ref);
    motor.roll4.set_speed(roll_speed_ref);

    // 拨盘电机：关对辊或离线时回到空闲，重连后从当前角度重新开始抖动
    if (!is_roll || !motor.feed.is_connect) {
        state = FREE;
        feed_pid.clear();
    }

    const Angle angle_per_piece = 1 / config.piece_per_angle;
    switch (state) {
    case FREE: {
        motor.feed.set_output(0);

        if (is_roll && motor.feed.is_connect) { // 开对辊
            state = SHAKE;
            shake_timer.restart();
            shake_upper = motor.feed.angle;
        }
    } break;

    case SHAKE: {
        const float a = angle_per_piece * SHAKE_AMP / 2;
        const float offset = shake_upper - a;
        const float t = shake_timer.elapsed();
        const Angle angle = a * std::cos(2 * pi * SHAKE_FREQ * t) + offset;
        motor.feed.set_output(feed_pid.calculate(dt, angle - motor.feed.angle));

        // 防止计时器溢出
        if (SHAKE_FREQ * t > 1)
            shake_timer.restart();

        // 供料信号上升沿且未热量保护时拨一件，目标对齐到整发相位
        if (is_feed && !last_feed && !is_heat_protect) {
            const float index = std::round((shake_upper + angle_per_piece) / angle_per_piece);
            shake_upper = index * angle_per_piece - angle_per_piece;
            state = INDEX;
            block_timer.restart();
        }
    } break;

    case INDEX: {
        const Angle target_angle = shake_upper + angle_per_piece;
        motor.feed.set_output(feed_pid.calculate(dt, target_angle - motor.feed.angle));

        // 到位后回到抖动
        if (std::fabs(target_angle - motor.feed.angle) < (1.0f - INDEX_FINISH_RATIO) * angle_per_piece) {
            state = SHAKE;
            shake_timer.restart();
            shake_upper = target_angle;
        }

        // 达到力矩限幅并持续 block_time 判为卡料，从当前角度重新抖动
        if (std::fabs(motor.feed.torque_ref) < motor.feed.config.max_torque) {
            block_timer.restart();
        } else if (block_timer.elapsed() > config.block_time) {
            block_timer.restart();
            state = SHAKE;
            shake_timer.restart();
            shake_upper = motor.feed.angle;
        }
    } break;
    }
    last_feed = is_feed;
}
