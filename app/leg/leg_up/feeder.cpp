#include "feeder.hpp"
#include "app.hpp"
#include "minipc.hpp"
#include "referee.hpp"

void feeder_loop() {
    // N、S 挡使能，S 挡开对辊；视觉时需视觉批准，供料频率始终由 VT13 操作给出
    feeder.set_enable(vt13.is_enable);
    feeder.set_exit_speed(vt13.exit_speed);
    if (vt13.is_vision) {
        if (vision.is_detect && vision.is_feed)
            feeder.set_feed_rate(vt13.feed_rate);
        else
            feeder.set_feed_rate(0.0f);
    } else {
        feeder.set_feed_rate(vt13.feed_rate);
    }
    feeder.set_heat(referee.robot_status.shooter_barrel_heat_limit - referee.power_heat_data.shooter_17mm_barrel_heat,
                    referee.robot_status.shooter_barrel_cooling_value);
    feeder.update();
}
