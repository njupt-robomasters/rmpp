#pragma once

#include "attitude/quaternion_ekf.hpp"
#include "motor/dm4310.hpp"
#include "motor/rmdl7025.hpp"
#include "robot/gimbal_fold.hpp"

// imu 倒装在 pitch2 头部
inline Imu imu({.orientation = euler_to_quaternion({.yaw = -90 * deg, .pitch = 0 * deg, .roll = 180 * deg}),
                .gyro_offset = Vector3f(0.00412f, 0.00166f, 0.00212f),
                .gravity = 9.80907f});
inline QuaternionEkf attitude(imu, {});

// 大 yaw：DM4310，CAN1
inline Pid::Config yaw1_speed_pid_config = {
    .kp = 5.0f,
    .ki = 0.3f,
    .max_i = 1.0f,
    .max_out = 7.0f,
};
inline Pid::Config yaw1_angle_pid_config = {
    .kp = 7.0f,
    .max_out = 720 * deg_s,
};
inline DM4310 yaw1({
    .can = Can(1),
    .tx_id = 0x11,
    .rx_id = 0x10,
    .is_invert = true,
});

// 小 yaw：脉塔 RMD-L-7025，CAN2
inline Pid::Config yaw2_speed_pid_config = {
    .kp = 5.0f,
    .ki = 0.3f,
    .max_i = 1.0f,
    .max_out = 8.5f,
};
inline Pid::Config yaw2_angle_pid_config = {
    .kp = 20.0f,
    .max_out = 720 * deg_s,
};
inline RMDL7025 yaw2({
    .can = Can(2),
    .tx_id = 0x141,
    .rx_id = 0x241,
    .is_invert = false,
    .offset = 3.20f,
});

// pitch1：折叠关节，DM4310，CAN2；编码器位置外环 + 电机速度内环（克服气弹簧 1.8~4.4 N·m）
inline Pid::Config pitch1_speed_pid_config = {
    .kp = 2.0f,
    .ki = 15.0f,
    .kd = 0.0f,
    .max_i = 5.5f,
    .max_out = 7.0f,
};
inline Pid::Config pitch1_angle_pid_config = {
    .kp = 10.0f,
    .max_out = 6.0f,
};
inline DM4310 pitch1({
    .can = Can(2),
    .tx_id = 0x0A,
    .rx_id = 0x02,
    .is_invert = false,
    .offset = -2.681f,
});

// pitch2：俯仰轴，DM4310，CAN2；展开与过渡态 IMU 双环 + 重力前馈
inline Pid::Config pitch2_speed_pid_config = {
    .kp = 1.2f,
    .ki = 8.0f,
    .kd = 0.0f,
    .ff = 0.0f,
    .max_i = 3.0f,
    .max_out = 7.0f,
    .err_fc = 0.0f,
};
inline Pid::Config pitch2_angle_pid_config = {
    .kp = 18.0f,
    .max_out = 720 * deg_s,
};
// pitch2 折叠到位态：编码器位置外环 + 电机速度内环（与展开/过渡态 IMU 环独立，无重力前馈，积分覆盖重力与摩擦）
inline Pid::Config pitch2_fold_speed_pid_config = {
    .kp = 1.2f,
    .ki = 10.0f,
    .kd = 0.0f,
    .max_i = 3.5f,
    .max_out = 7.0f,
};
inline Pid::Config pitch2_fold_angle_pid_config = {
    .kp = 15.0f,
    .max_out = 360 * deg_s,
};
inline DM4310 pitch2({
    .can = Can(2),
    .tx_id = 0x0B,
    .rx_id = 0x03,
    .is_invert = false,
    .offset = -61.3f * deg,
});

// pitch2 展开态编码器软限位与自主扫描端点（两者解耦），rad；下限为枪口最高点，上限为最低点
inline constexpr Angle PITCH_MIN = -8 * deg, PITCH_MAX = 18 * deg;           // 展开态编码器机械软限位，rad
inline constexpr Angle SCAN_PITCH_MIN = -8 * deg, SCAN_PITCH_MAX = 18 * deg; // 自主扫描往返端点，rad；须位于 [PITCH_MIN, PITCH_MAX] 内

// 云台：yaw 全程与 pitch2 展开/过渡态采用 IMU 双环，pitch2 折叠到位态切为编码器位置闭环
inline GimbalFold gimbal({yaw1, yaw2, pitch1, pitch2}, {
                                                           .yaw1_angle_pid_config = &yaw1_angle_pid_config,
                                                           .yaw1_speed_pid_config = &yaw1_speed_pid_config,
                                                           .yaw2_angle_pid_config = &yaw2_angle_pid_config,
                                                           .yaw2_speed_pid_config = &yaw2_speed_pid_config,
                                                           .yaw2_min = -50 * deg,
                                                           .yaw2_max = 50 * deg,
                                                           .yaw2_tuck = -90 * deg,      // 最右收纳位（yaw2_joint = 0 rad）
                                                           .yaw2_soft_min = -100 * deg, // 走线软限位
                                                           .yaw2_soft_max = 100 * deg,  // 走线软限位
                                                           .yaw2_tol = 3 * deg,
                                                           .yaw2_speed = 2.5f,   // 折叠小 yaw 斜坡速度，rad/s（最坏 140° 约 1.0 s，远小于 5 s 超时）
                                                           .yaw_gyro_fc = 50.0f, // IMU yaw 速度一阶低通，Hz；0 直通
                                                           .pitch_angle_pid_config = &pitch2_angle_pid_config,
                                                           .pitch_speed_pid_config = &pitch2_speed_pid_config,
                                                           .pitch_min = PITCH_MIN,
                                                           .pitch_max = PITCH_MAX,
                                                           .pitch2_fold_angle_pid_config = &pitch2_fold_angle_pid_config,
                                                           .pitch2_fold_speed_pid_config = &pitch2_fold_speed_pid_config,
                                                           .pitch2_fold_ecd = 60 * deg, // 折叠到位态水平编码器角（与 pitch1_fold=-60° 互补，保持枪口水平）
                                                           .pitch_gyro_fc = 50.0f,      // IMU pitch 速度一阶低通，Hz；0 直通
                                                           .pitch_level_speed = 2.5f,   // 过渡态回世界 0° 斜坡速度，rad/s
                                                           .pitch1_position_pid_config = &pitch1_angle_pid_config,
                                                           .pitch1_speed_pid_config = &pitch1_speed_pid_config,
                                                           .pitch1_min = -66 * deg,   // 折叠行程下限（机械硬限位约 -68.5°）
                                                           .pitch1_max = 0 * deg,     // 展开行程上限（站立位 pitch1_joint = 1.145 rad）
                                                           .pitch1_fold = -60 * deg,  // 折叠目标（pitch1_joint ≈ 0.10 rad，整车高度 ≤ 0.24 m）
                                                           .pitch1_unfold = 0 * deg,  // 展开目标
                                                           .pitch1_clear = -30 * deg, // 干涉临界角（抬升越过此角后再回转小 yaw）
                                                           .pitch1_clear_hyst = 3 * deg,
                                                           .pitch1_tol = 3 * deg,
                                                           .pitch1_speed = 1.8f, // 折叠关节斜坡速度，rad/s
                                                           .fold_stable_time = 100 * ms,
                                                           .fold_timeout = 5.0f,        // 单阶段总超时，s；超此时间先回退，回退仍超时进 FAULT
                                                           .fold_fault_cooldown = 1.0f, // 回退稳态/故障冷却重试时间，s
                                                           .pitch2_gravity = {.torque = -0.94f, .phase = 0 * deg},
                                                       });

void gimbal_loop();
