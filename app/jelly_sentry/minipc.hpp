#pragma once

#include "minipc/nav.hpp"
#include "minipc/vision.hpp"

// 本周期导航快照，minipc_loop() 加锁拷贝，供主循环各模块同拍一致读取
struct NavState {
    bool is_connect = false;
    Nav::YawMode yaw_mode = Nav::FREE_SPIN;
    float vx = 0, vy = 0;
    float wr = 0;
};

// 上位机独立通道：CDC1 视觉，CDC2 导航（单字节帧头 + 载荷 + MODBUS CRC）
inline Vision vision({.cdc = Cdc(1)});
inline Nav nav({.cdc = Cdc(2)});
inline NavState nav_state;

void minipc_loop();
