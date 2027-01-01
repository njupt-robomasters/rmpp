#pragma once

#include "bsp/kv_store.hpp"
#include "melody/melody.hpp"
#include "minipc.hpp"
#include "rc/vt13.hpp"
#include "referee.hpp"
#include "robot/gimbal_fold.hpp"

// 板载蜂鸣器
inline Melody melody({});

// 持久化参数（W25Q64），当前只保存大 yaw 零位 yaw_offset
inline KvStore kv_store("jelly_sentry");

// 遥控器：VT13 图传接 USART1（921600）
// 平移 100W 下 2.3m/s、不限功率 3.2m/s，旋转 100W 下 107rpm、不限功率 155rpm；鼠标滚轮调节供料频率
inline VT13 vt13({
    .uart = Uart(1),
    .vxy_max = 3.0f,
    .axy = INFINITY,
    .dxy = INFINITY,
    .wr_max = 90 * rpm,
    .ar = INFINITY,
    .dr = INFINITY,
    .yaw_speed_max = 720 * deg_s,
    .pitch_speed_max = 720 * deg_s,
    .exit_speed = 18.0f,
    .feed_rate = 10.0f,
});

// 测试与折叠模式状态，每拍由 update_sentry_mode() 更新，各模块只读查询
// 必须使用具名结构体，避免匿名结构体导致各编译单元产生独立的内部链接副本
struct SentryMode {
    bool is_test = false;           // 哨兵测试模式：N/S 挡 pause 按下沿切换，失能或断联清除
    bool is_fold = false;           // 折叠请求：哨兵且导航在线听 TUNNEL_DUCK，其余由 N/S 挡 fn 按下沿切换
    bool is_tunnel_offline = false; // 洞内/折叠态发生导航断联时锁存，保持折叠且原地停转
    bool last_nav_connect = false;
    bool last_nav_duck = false;
    bool last_pause = false;
    bool last_fn = false;
};

inline SentryMode sentry_mode;

// 执行哨兵策略：场下测试模式，或裁判识别为哨兵（红 7、蓝 107）的正赛；比赛断联由 VT13 保持挡位
inline bool is_sentry_active() {
    const auto id = referee.robot_status.robot_id;
    return sentry_mode.is_test || (referee.game_status.game_progress == Referee::GAMING && (id == 7 || id == 107));
}

// 每拍在 minipc_loop() 后调用一次：更新测试锁存、折叠请求与断联回折保护状态
inline void update_sentry_mode(const GimbalFold::FoldState fold_state) {
    if (!vt13.is_enable || !vt13.is_connect)
        sentry_mode.is_test = false;
    else if (vt13.rc.pause && !sentry_mode.last_pause)
        sentry_mode.is_test = !sentry_mode.is_test;
    sentry_mode.last_pause = vt13.rc.pause;

    // 哨兵且导航在线：完全服从导航 TUNNEL_DUCK，fn 无效
    // 刚发生导航断联且前序处于 TUNNEL_DUCK / 非展开态（折叠中、已折叠、展开中、故障）时，强制回折并锁存原地停转
    // 其余断联或人工模式：允许 N/S 挡 fn 按下沿切换折叠/抬头
    if (is_sentry_active() && nav_state.is_connect) {
        sentry_mode.is_fold = nav_state.yaw_mode == Nav::TUNNEL_DUCK;
        sentry_mode.last_nav_duck = sentry_mode.is_fold;
        sentry_mode.is_tunnel_offline = false;
    } else {
        if (is_sentry_active() && sentry_mode.last_nav_connect &&
            (sentry_mode.last_nav_duck || fold_state != GimbalFold::UNFOLDED)) {
            sentry_mode.is_fold = true;
            sentry_mode.is_tunnel_offline = true;
        }
        if (!is_sentry_active()) {
            sentry_mode.last_nav_duck = false;
            sentry_mode.is_tunnel_offline = false;
        }
        if (vt13.is_enable && vt13.rc.fn && !sentry_mode.last_fn) {
            sentry_mode.is_fold = !sentry_mode.is_fold;
            if (!sentry_mode.is_fold)
                sentry_mode.is_tunnel_offline = false;
        }
    }
    sentry_mode.last_nav_connect = nav_state.is_connect;
    sentry_mode.last_fn = vt13.rc.fn;
}

inline bool is_sentry_test() {
    return sentry_mode.is_test;
}

inline bool is_fold_request() {
    return sentry_mode.is_fold;
}

inline bool is_tunnel_offline() {
    return sentry_mode.is_tunnel_offline;
}
