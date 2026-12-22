#include "minipc.hpp"
#include "app.hpp"
#include "bsp/irq_lock.hpp"
#include "gimbal.hpp"

static Nav::FoldState to_nav_fold_state(const GimbalFold::FoldState state) {
    switch (state) {
    case GimbalFold::UNFOLDED:
        return Nav::UNFOLDED;
    case GimbalFold::FOLDING:
        return Nav::FOLDING;
    case GimbalFold::FOLDED:
        return Nav::FOLDED;
    case GimbalFold::UNFOLDING:
        return Nav::UNFOLDING;
    case GimbalFold::FAULT:
        return Nav::FAULT;
    }
    return Nav::UNFOLDED;
}

void minipc_loop() {
    vision.set_attitude(attitude.q);
    vision.set_referee(referee.robot_status.robot_id < 100, referee.feed_data.initial_speed);
    vision.update();

    nav.set_yaw_ecd(gimbal.yaw1.measure);
    nav.set_fold_state(to_nav_fold_state(gimbal.fold_state));
    nav.update();

    const IrqLock lock;
    nav_state = {
        .is_connect = nav.is_connect,
        .yaw_mode = nav.yaw_mode,
        .vx = nav.vx,
        .vy = nav.vy,
        .wr = nav.wr,
    };
}
