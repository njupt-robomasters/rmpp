#pragma once

#include "minipc/vision.hpp"

// 视觉：send() 由 app.cpp 以 200 Hz 调用
inline Vision vision({.cdc = Cdc(1)});

void minipc_loop();
