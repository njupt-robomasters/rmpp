#pragma once

#include "bsp/timer.hpp"
#include "math/angle.hpp"
#include "math/unit.hpp"
#include "motor/vesc.hpp"
#include "pid/pid.hpp"
#include <cstdint>

// 42mm 供料机构：四 VESC 对辊速度模式，拨盘电机位置闭环，供料信号上升沿拨一件，空闲时抖动下弹
class Feeder42mm {
  private:
    static constexpr float ROLL12_RATIO = 0.5f;        // 对辊 1、2 相对出口速度的速度比
    static constexpr float INDEX_FINISH_RATIO = 0.95f; // 用于检查拨盘完成
    static constexpr float SHAKE_FREQ = 1;             // 抖动频率
    static constexpr float SHAKE_AMP = 1;              // 抖动幅度（一个弹 = 1）

    // 设备绑定
    struct Motors {
        Vesc &roll1, &roll2, &roll3, &roll4; // 对辊
        Motor& feed;                         // 拨盘电机
    } motor;

  public:
    // 供料机构配置
    struct Config {
        const Pid::Config* feed_pid_config;
        float piece_per_angle = 1.0f / rev; // 每弧度料件数，默认每转一件
        float block_time = 500 * ms;        // 卡料检测时间
        float roll_radius = 3.0f * cm;      // 对辊半径
        uint16_t heat_protect = 0;          // 剩余热量保护阈值
    };

  private:
    const Config config;

    // 指令
    bool is_enable = false;
    bool is_feed = false;

    // 出口速度 (m/s)
    struct {
        float ref = 0, measure = 0;
    } exit_speed;

    // 对辊线速度，m/s
    float roll_speed[4]{};

    bool is_heat_protect = false; // 热量保护状态

    // 拨盘状态机
    enum {
        FREE,
        INDEX,
        SHAKE,
    } state = FREE;

    // 拨盘闭环
    Pid feed_pid;

    // 跨周期状态
    Angle shake_upper; // 抖动上沿角度
    bool last_feed = false;

    Timer shake_timer;
    Timer block_timer; // 卡料计时器
    Timer update_timer;

  public:
    Feeder42mm(const Motors& motor, const Config& config);

    // 设置供料机构使能/失能
    void set_enable(bool is_enable);

    // 设置出口速度参考值，m/s；0 关闭对辊，保持到下次设置
    void set_exit_speed(float exit_speed);

    // 设置供料信号，上升沿拨一件
    void set_feed(bool is_feed);

    // 设置裁判剩余热量，允许过热时的负值；未设置时不限制
    void set_heat_remain(int32_t heat_remain);

    // 每个控制周期调用
    void update();
};
