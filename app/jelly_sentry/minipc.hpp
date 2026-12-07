#pragma once

#include "minipc/nav.hpp"
#include "minipc/vision.hpp"

// 上位机独立通道：CDC1 视觉，CDC2 导航（单字节帧头 + 载荷 + MODBUS CRC）
inline Vision vision({.cdc = Cdc(1)});
inline Nav nav({.cdc = Cdc(2)});

void minipc_loop();
