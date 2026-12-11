#include "bsp/monitor.hpp"
#include "math/unit.hpp"
#include "rc/fsi6x.hpp"
#include "rc/vt13.hpp"
#include <cmath>

static VT13 vt13({
    .uart = Uart(6),
    .vxy_max = 3.0f,
    .axy = INFINITY,
    .dxy = INFINITY,
    .wr_max = 120 * rpm,
    .ar = INFINITY,
    .dr = INFINITY,
    .yaw_speed_max = 720 * deg_s,
    .pitch_speed_max = 720 * deg_s,
    .exit_speed = 20.0f,
    .feed_rate = 10.0f,
});
static FSi6X fsi6x({.uart = Uart(3)});

static void setup() {}

static void loop() {
    vt13.update();
    fsi6x.update();
}

extern "C" void app_main() {
    setup();
    while (true) {
        // 1 kHz 更新
        static Timer app_timer;
        if (app_timer.elapsed() < 0.001f)
            continue;
        app_timer.restart();

        // 负载监控
        static Monitor app_monitor;
        app_monitor.begin();
        loop();
        app_monitor.end();
    }
}
