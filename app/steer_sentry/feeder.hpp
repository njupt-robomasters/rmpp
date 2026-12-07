#pragma once

#include "motor/m3508.hpp"
#include "motor/vesc.hpp"
#include "robot/feeder_17mm.hpp"

// 对辊，释放转速取 Vesc 默认 60 rpm
inline Vesc roll1({
    .can = Can(2),
    .tx_id = 0x21,
    .rx_id = 0x21,
    .max_current = M3508::MAX_CURRENT,
    .max_torque = M3508::MAX_TORQUE,
    .reduction = M3508::REDUCTION,
});

inline Vesc roll2({
    .can = Can(2),
    .tx_id = 0x22,
    .rx_id = 0x22,
    .max_current = M3508::MAX_CURRENT,
    .max_torque = M3508::MAX_TORQUE,
    .reduction = M3508::REDUCTION,
});

// 拨盘电机
inline Pid::Config feed_pid_config = {
    .kp = (20) / (40 * rpm),
    .max_out = 20,
};
inline M3508 feed({
    .can = Can(1),
    .rx_id = 0x206,
    .max_torque = M3508::MAX_TORQUE / M3508::REDUCTION * (268.0f / 17.0f),
    .reduction = 268.0f / 17.0f,
    .is_invert = false,
});

// 供料机构
inline Feeder17mm feeder({roll1, roll2, feed}, {
                                                   .feed_pid_config = &feed_pid_config,
                                                   .piece_per_angle = 9.0f * (41.0f / 50.0f) * (1.0f / rev),
                                               });

void feeder_loop(bool is_feed);
