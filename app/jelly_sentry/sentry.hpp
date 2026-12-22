#pragma once

#include "math/unit.hpp"
#include <cstdint>

// 导航目标点，上位机坐标系，m；中心增益点与回家点红蓝通用
inline constexpr float CENTER_X = 1.0f, CENTER_Y = 1.0f;
inline constexpr float HOME_X = 0.0f, HOME_Y = 0.0f;

// 返航血量：低于 100 HP 回家，回满 maximum_HP 后再出击
inline constexpr uint16_t GO_HOME_HP = 100;

// 底盘转速：默认转速与受击后转速，rpm；受击后持续 SPIN_HIT_TIME
inline constexpr float SPIN_SPEED = 45 * rpm, SPIN_SPEED_HIT = 90 * rpm;

// 受击提速持续时间，s；按最后一次料件受击刷新
inline constexpr float SPIN_HIT_TIME = 5;

// 扫描：yaw 连续旋转，pitch 目标在编码器软限位间往返，rad/s
inline constexpr float SCAN_YAW_SPEED = 180 * deg_s, SCAN_PITCH_SPEED = 60 * deg_s;

// 锁定：视觉有效距离，m；脱锁时间，s
inline constexpr float LOCK_DISTANCE = 10, LOCK_TIMEOUT = 500 * ms;

// 底盘：按血量更新导航目标，雷达系速度转换到云台系；在线按 yaw_mode 控制小陀螺或跟随 nav.wr，洞内/非展开态（含 FAULT）断联停转，其余断联原地小陀螺
void sentry_chassis();

// 云台：非展开或折叠请求期间屏蔽锁定与扫描并保持朝向；展开态下不在回家途中时锁定目标，否则扫描
void sentry_gimbal();

// 供料机构：比赛自动开对辊并放行，场下测试需手动 S 挡开轮并作为放行批准；非展开或回家期间禁拨盘
void sentry_feeder();
