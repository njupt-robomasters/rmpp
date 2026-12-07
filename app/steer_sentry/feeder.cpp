#include "feeder.hpp"
#include "app.hpp"

// VT13：S 挡开对辊；trigger 按 pitch 摇杆倍率、鼠标左键按设定供料频率，负供料频率反转拨盘
// 人工视觉需视觉放行许可
static void control_by_vt13(const bool is_feed) {
    const bool can_feed = !vt13.is_vision || is_feed;
    feeder.set_exit_speed(vt13.exit_speed);
    feeder.set_feed_rate(can_feed ? vt13.feed_rate : 0);
}

// 自主：对辊常开，视觉放行许可时按设定供料频率
static void control_by_auto(const bool is_feed) {
    feeder.set_exit_speed(vt13.config.exit_speed);
    feeder.set_feed_rate(is_feed ? vt13.config.feed_rate : 0);
}

void feeder_loop(const bool is_feed) {
    // VT13 N 挡只允许底盘和云台使能，供料机构失能
    feeder.set_enable(vt13.is_enable && vt13.rc.mode != VT13::N);
    if (is_sentry_active())
        control_by_auto(is_feed);
    else
        control_by_vt13(is_feed);

    feeder.set_heat(referee.robot_status.shooter_barrel_heat_limit - referee.power_heat_data.shooter_17mm_barrel_heat,
                    referee.robot_status.shooter_barrel_cooling_value);
    feeder.update();
}
