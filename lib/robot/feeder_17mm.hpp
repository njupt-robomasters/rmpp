#pragma once

#include "bsp/timer.hpp"
#include "math/unit.hpp"
#include "motor/vesc.hpp"
#include "pid/pid.hpp"

// 17mm 供料机构：双 VESC 对辊速度模式，拨盘电机速度闭环；对辊与拨盘电机各自处理掉线
class Feeder17mm {
  private:
    static constexpr float DT_MIN = 0.0001f, DT_MAX = 0.01f; // 控制周期限幅，s
    static constexpr float HEAT_PER_PIECE = 10;              // 17mm 单件消耗热量，heat/piece

    // 设备绑定
    struct Motors {
        Vesc &roll1, &roll2; // 对辊
        Motor& feed;         // 拨盘电机
    } motor;

  public:
    // 供料机构配置
    struct Config {
        const Pid::Config* feed_pid_config;
        float piece_per_angle = 1.0f / rev; // 每弧度料件数，默认每转一件
        float roll_radius = 0.03f;          // 对辊半径
        float block_time = 0.25f;           // 卡料检测时间，s；拨盘 PID 输出持续饱和达到该时间判定卡料
        float reverse_time = 0.25f;         // 卡料倒转时间

        // 热量：链路延迟，s；保留热量，heat；降频增益，件/秒/heat
        float heat_delay = 0.3f;
        float heat_reserve = 10;
        float heat_gain = 0.25f;
    };

  private:
    const Config config;

    // 指令
    bool is_enable = false;

  public:
    // 出口速度 (m/s)
    struct {
        float ref = 0, measure = 0;
    } exit_speed;

  private:
    // 供料频率，件/秒
    struct {
        float ref = 0;       // 目标供料频率
        float effective = 0; // 热量限制后的供料频率
        float measure = 0;   // 拨盘反馈
    } feed_rate;

    // 热量，set_heat() 输入，update() 计算
    struct {
        int32_t remain = 0; // 剩余热量，heat；可为负
        float cooling = 0;  // 冷却速率，heat/s
        float target = 0;   // 降频目标热量，heat；降到该值时供料频率等于冷却速率对应值
    } heat;

  public:
    // 对辊线速度，m/s
    float roll_speed[2]{};

  private:
    // 拨盘状态机
    enum {
        STOP,
        FEED,
        REVERSE,
    } state = STOP;

    float feed_output = 0;

    // 拨盘闭环
    Pid feed_pid;

    // 跨周期状态
    float block_elapsed = 0;
    float reverse_elapsed = 0;

    Timer update_timer;

  public:
    Feeder17mm(const Motors& motor, const Config& config);

    // 设置供料机构使能/失能
    void set_enable(bool is_enable);

    // 设置出口速度参考值，m/s；0 关闭对辊，保持到下次设置
    void set_exit_speed(float exit_speed);

    // 设置供料频率参考值，件/秒；0 停止拨盘，负值反转，保持到下次设置
    void set_feed_rate(float feed_rate);

    // 设置热量状态；剩余热量 heat 过热时为负，冷却速率 heat/s
    void set_heat(int32_t heat_remain, float cooling_rate);

    // 每个控制周期调用
    void update();
};
