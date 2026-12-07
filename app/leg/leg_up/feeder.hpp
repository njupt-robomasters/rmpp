#pragma once

#include "motor/m3508.hpp"
#include "motor/vesc.hpp"
#include "robot/feeder_17mm.hpp"

// 对辊
inline Vesc roll1({
    .can = Can(2),
    .tx_id = 0x30,
    .rx_id = 0x30,
    .max_current = M3508::MAX_CURRENT,
    .reduction = 7,
    .is_invert = false,
});
inline Vesc roll2({
    .can = Can(2),
    .tx_id = 0x31,
    .rx_id = 0x31,
    .max_current = M3508::MAX_CURRENT,
    .reduction = 7,
    .is_invert = false,
});

// 拨盘电机
inline Pid::Config feed_pid_config = {
    .kp = 4.0f,
    .max_out = M3508::MAX_CURRENT,
};
inline M3508 feed({
    .can = Can(2),
    .rx_id = 0x201,
    .is_invert = false,
});

// 供料机构：piece_per_angle 按拨盘结构标定
inline Feeder17mm feeder({roll1, roll2, feed},
                         {
                             .feed_pid_config = &feed_pid_config,
                             .piece_per_angle = 10.0f / 56.0f * 22.0f / rev,
                         });

void feeder_loop();
