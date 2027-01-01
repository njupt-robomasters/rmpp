#include "referee.hpp"
#include "app.hpp"
#include "bsp/irq_lock.hpp"
#include "chassis.hpp"
#include "feeder.hpp"
#include "gimbal.hpp"
#include "minipc.hpp"
#include <algorithm>
#include <cmath>

// 受击方向，收到新的 0x0206 时按装甲 ID 换算到 IMU 参考系并锁存
static uint32_t last_hurt_sequence = 0;
static bool has_hurt = false;
static Angle hurt_dir;
static Timer hurt_timer; // 上次受击后重新开始
static Timer ui_timer;   // 动态图形生成和交互组帧独立计时

// 视觉状态：未使能白色，在线绿色，断联粉色
static RobotUi::Color connect_color(const bool is_enable, const bool is_connect) {
    if (!is_enable)
        return RobotUi::WHITE;
    return is_connect ? RobotUi::GREEN : RobotUi::PINK;
}

static RobotUi::Color motor_color(const Motor::Status status) {
    switch (status) {
    case Motor::Status::OFFLINE:
        return RobotUi::PINK;
    case Motor::Status::DISABLED:
        return RobotUi::WHITE;
    case Motor::Status::OVERHEAT:
        return RobotUi::ORANGE;
    case Motor::Status::NORMAL:
        return RobotUi::GREEN;
    }
    return RobotUi::WHITE;
}

void referee_loop() {
    referee.update();
    referee_sender.set_robot_id(referee.robot_status.robot_id);

    // F 键按下时刷新 UI
    static bool last_f = false;
    if (vt13.key.f && !last_f)
        ui.init(referee_sender);
    last_f = vt13.key.f;

    // 受击方向：仅统计装甲受弹丸攻击；装甲 ID 0~3 依次位于底盘前方逆时针 0°、90°、180°、270°
    uint32_t hurt_seq = 0;
    uint8_t armor_id = 0, hp_reason = 0;
    {
        const IrqLock lock;
        hurt_seq = referee.hurt_sequence;
        armor_id = referee.hurt_data.armor_id;
        hp_reason = referee.hurt_data.HP_deduction_reason;
    }
    if (hurt_seq != last_hurt_sequence) {
        last_hurt_sequence = hurt_seq;
        if (hp_reason == 0 && armor_id <= 3) {
            hurt_dir = armor_id * 90 * deg + gimbal.yaw.imu_minus_ecd;
            hurt_timer.restart();
            has_hurt = true;
        }
    }

    if (ui_timer.elapsed() < RefereeSender::INTERACTION_PERIOD)
        return;
    ui_timer.restart();

    // 哨兵无舵轮，s1~s4 保持白色；UI 只有一个 pitch 状态位，任一 pitch 电机断联都显示为断联
    ui.yaw_ecd = gimbal.yaw.ecd_measure; // 云台相对底盘角度
    ui.yaw_angle = gimbal.yaw.measure;
    ui.pitch_angle = gimbal.pitch.measure;
    ui.is_hurt = has_hurt && hurt_timer.elapsed() < HURT_TIMEOUT;
    ui.hurt_dir = hurt_dir - gimbal.yaw.measure; // 相对云台
    {
        const IrqLock lock;
        ui.is_vision_detect = vision.is_detect;
        ui.vision = connect_color(vt13.is_enable, vision.is_connect); // 视觉
    }
    ui.super_cap = super_cap.energy_ratio();
    if (!super_cap.is_connect)
        ui.cap = RobotUi::PINK;
    else if (!super_cap.is_enable)
        ui.cap = RobotUi::WHITE;
    else if (!super_cap.is_boost_enable)
        ui.cap = RobotUi::CYAN;
    else
        ui.cap = super_cap.is_cap_voltage_low() ? RobotUi::CYAN : RobotUi::GREEN;
    ui.chassis_wr = std::isfinite(chassis.wr.measure) ? chassis.wr.measure : 0; // 反馈未知时显示 0
    ui.feed_rate = vt13.config.feed_rate;                                       // 供料频率，滚轮调节
    ui.feed_output = feed.torque;                                               // 拨盘电机力矩
    ui.w1 = motor_color(w1.status(MOTOR_OVERHEAT));                             // 底盘
    ui.w2 = motor_color(w2.status(MOTOR_OVERHEAT));
    ui.w3 = motor_color(w3.status(MOTOR_OVERHEAT));
    ui.w4 = motor_color(w4.status(MOTOR_OVERHEAT));
    ui.yaw1 = motor_color(yaw1.status(MOTOR_OVERHEAT)); // 云台
    ui.yaw2 = motor_color(yaw2.status(MOTOR_OVERHEAT));
    ui.pitch1 = motor_color(pitch1.status(MOTOR_OVERHEAT));
    ui.pitch2 = motor_color(pitch2.status(MOTOR_OVERHEAT));
    ui.roll_left_stage1 = ui.roll_left_stage2 = motor_color(roll1.status(MOTOR_OVERHEAT, feeder.exit_speed.ref != 0)); // 供料机构
    ui.roll_right_stage1 = ui.roll_right_stage2 = motor_color(roll2.status(MOTOR_OVERHEAT, feeder.exit_speed.ref != 0));
    ui.feed = motor_color(feed.status(MOTOR_OVERHEAT));
    ui.update(referee_sender);
}

float time_since_hit() {
    return has_hurt ? hurt_timer.elapsed() : INFINITY;
}
