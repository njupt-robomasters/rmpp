#pragma once

#include "minipc/nav.hpp"
#include "minipc/vision.hpp"

// 上位机：C 板只有一路 CDC，视觉与导航共用；send() 由 app.cpp 以 200 Hz 轮流调用
inline Vision vision({.cdc = Cdc(1)});
inline Nav nav({.cdc = Cdc(1)});

void minipc_loop();
