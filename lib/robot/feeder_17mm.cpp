#include "feeder_17mm.hpp"
#include <algorithm>
#include <cmath>

Feeder17mm::Feeder17mm(const Motors& motor, const Config& config)
    : motor(motor), config(config),
      feed_pid(config.feed_pid_config) {}

void Feeder17mm::set_enable(const bool is_enable) {
    this->is_enable = is_enable;
    motor.roll1.set_enable(is_enable);
    motor.roll2.set_enable(is_enable);
    motor.feed.set_enable(is_enable);
}

void Feeder17mm::set_exit_speed(const float exit_speed) {
    this->exit_speed.ref = exit_speed;
}

void Feeder17mm::set_feed_rate(const float feed_rate) {
    this->feed_rate.ref = feed_rate;
}

void Feeder17mm::set_heat(const int32_t heat_remain, const float cooling_rate) {
    heat.remain = heat_remain;
    heat.cooling = cooling_rate;
}

void Feeder17mm::update() {
    const float dt = std::clamp(update_timer.restart(), DT_MIN, DT_MAX);

    // 离线检测
    motor.roll1.update();
    motor.roll2.update();
    motor.feed.update();

    // 出口速度与供料频率反馈
    roll_speed[0] = motor.roll1.speed * config.roll_radius;
    roll_speed[1] = motor.roll2.speed * config.roll_radius;
    exit_speed.measure = (roll_speed[0] + roll_speed[1]) / 2.0f;
    feed_rate.measure = motor.feed.speed * config.piece_per_angle;

    // 热量限制：延迟内按目标供料频率净耗的热量作为降频目标，低于目标时按热量的偏差线性降频，供料频率不低于 0
    const float heat_ref = std::max(feed_rate.ref, 0.0f);

    heat.target = (HEAT_PER_PIECE * heat_ref - heat.cooling) * config.heat_delay + config.heat_reserve;
    const float heat_freq = heat.cooling / HEAT_PER_PIECE + config.heat_gain * (heat.remain - heat.target);
    feed_rate.effective = std::min(feed_rate.ref, std::max(heat_freq, 0.0f));

    // 对辊速度控制
    const float roll_speed_ref = is_enable ? exit_speed.ref / config.roll_radius : 0.0f;
    motor.roll1.set_speed(roll_speed_ref);
    motor.roll2.set_speed(roll_speed_ref);

    // 拨盘启停判断
    if (!is_enable || feed_rate.effective == 0 || !motor.feed.is_connect) {
        state = STOP;
    } else if (state == STOP) {
        state = FEED;
    }

    // 拨盘与卡料倒料状态机
    float feed_speed = feed_rate.effective / config.piece_per_angle;
    switch (state) {
    case STOP:
        feed_speed = 0;
        block_elapsed = reverse_elapsed = 0;
        break;

    case FEED:
        // 上一周期 PID 输出未饱和时清零计时，饱和持续 block_time 后反转
        if (std::fabs(feed_output) < config.feed_pid_config->max_out) {
            block_elapsed = 0;
        } else {
            block_elapsed += dt;
            if (block_elapsed >= config.block_time) {
                state = REVERSE;
                reverse_elapsed = 0;
            }
        }
        break;

    case REVERSE:
        feed_speed = -feed_speed;
        reverse_elapsed += dt;
        if (reverse_elapsed >= config.reverse_time) {
            state = FEED;
            block_elapsed = 0;
        }
        break;
    }

    // 拨盘速度闭环与失能处理
    if (is_enable) {
        feed_output = feed_pid.calculate(dt, feed_speed - motor.feed.speed);
    } else {
        feed_output = 0;
        feed_pid.clear();
    }
    motor.feed.set_output(feed_output);
}
