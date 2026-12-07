#include "feeder.hpp"
#include "app.hpp"
#include "minipc.hpp"
#include "sentry.hpp"

void feeder_loop() {
    feeder.set_enable(vt13.is_enable);

    if (is_sentry_active()) {
        sentry_feeder();
    } else {
        feeder.set_exit_speed(vt13.exit_speed);
        if (vt13.is_vision && !vision.is_feed)
            feeder.set_feed_rate(0);
        else
            feeder.set_feed_rate(vt13.feed_rate);
    }

    feeder.set_heat(referee.robot_status.shooter_barrel_heat_limit - referee.power_heat_data.shooter_17mm_barrel_heat,
                    referee.robot_status.shooter_barrel_cooling_value);
    feeder.update();
}
