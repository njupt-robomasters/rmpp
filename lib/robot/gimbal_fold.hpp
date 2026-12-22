#pragma once

#include "math/angle.hpp"
#include "motor/motor.hpp"
#include "pid/pid.hpp"

// 折叠哨兵云台：大小 yaw + 折叠关节 pitch1 + 俯仰轴 pitch2
// yaw 目标为头部世界航向，pitch 目标为头部世界俯仰；编码器提供关节角、限位和底盘前进方向
// - 战斗态：小 yaw 与 pitch2 均采用 IMU 世界角外环 → IMU 世界/俯仰角速度内环；大 yaw 为辅助轴，把小 yaw 拉回中位
// - 过渡态：顺序互锁控制（折叠先小 yaw 收纳再压 pitch1，展开先抬 pitch1 越过干涉区再回小 yaw）；小 yaw 切为编码器相对环，pitch2 保持 IMU 双环并斜坡回世界 0°（无限位）
// - 折叠到位态（FOLDED）：小 yaw 锁在收纳位编码器相对环，pitch2 直接以独立编码器串级 PID 闭 pitch2_fold_ecd（无斜坡、无限位、不受 IMU 影响）
// - pitch1：编码器位置外环 → 电机编码器速度内环 → 力矩，无重力补偿；支持位置+时间判据、单阶段超时回退与故障自恢复
// yaw 需要大小 yaw 同时在线，yaw 与 pitch2 恢复首周期输出零
// 国际单位制：角度 rad，角速度 rad/s，力矩 Nm，电流 A
class GimbalFold {
  public:
    enum FoldState : uint8_t {
        UNFOLDED = 0,  // 已展开
        FOLDING = 1,   // 折叠中
        FOLDED = 2,    // 已折叠
        UNFOLDING = 3, // 展开中
        FAULT = 4,     // 故障：四云台电机任一离线或单阶段超时回退失败
    };

    // 重力补偿：力矩 = torque·cos(angle + phase)，只在该电机可控时叠加；torque 为零不补偿
    struct Gravity {
        float torque = 0; // 质心位于水平时的重力力矩，Nm，符号与电机正方向一致
        float phase = 0;  // 质心连线与该轴零位的夹角，rad
    };

    // 云台电机
    struct Motors {
        Motor &yaw1, &yaw2;     // 大 yaw、小 yaw
        Motor &pitch1, &pitch2; // 折叠关节、俯仰
    };

    struct Config {
        // 大 yaw：世界角度 → 世界角速度 → 力矩
        const Pid::Config* yaw1_angle_pid_config;
        const Pid::Config* yaw1_speed_pid_config;

        // 小 yaw：战斗态为头部世界角度 → IMU 世界角速度 → 电流；yaw2_min/max 同时作为战斗软限位与识别窗口，rad
        const Pid::Config* yaw2_angle_pid_config;
        const Pid::Config* yaw2_speed_pid_config;
        float yaw2_min = 0;
        float yaw2_max = 0;

        // 小 yaw 折叠：编码器收纳位、机械软限位、到位容差，rad；斜坡速度，rad/s
        float yaw2_tuck = 0;
        float yaw2_soft_min = 0;
        float yaw2_soft_max = 0;
        float yaw2_tol = 3 * deg;
        float yaw2_speed = 0;

        // yaw 速度反馈：世界 Z 轴 IMU 角速度的一阶低通截止频率，Hz；0 直通
        float yaw_gyro_fc = 0;

        // 俯仰：展开与过渡态为 IMU 世界角 → IMU 俯仰角速度 → 力矩；pitch_min/max 为战斗编码器软限位，rad
        const Pid::Config* pitch_angle_pid_config;
        const Pid::Config* pitch_speed_pid_config;
        float pitch_min = 0;
        float pitch_max = 0;

        // 俯仰折叠与滤波：折叠到位态独立编码器串级 PID 与目标角，rad；IMU 角速度低通，Hz；过渡态回世界 0° 斜坡速度，rad/s
        const Pid::Config* pitch2_fold_angle_pid_config;
        const Pid::Config* pitch2_fold_speed_pid_config;
        float pitch2_fold_ecd = 0; // 折叠到位态直接闭环的目标编码器角，rad；无斜坡、无限位、不受 IMU 影响
        float pitch_gyro_fc = 0;
        float pitch_level_speed = 0;

        // 折叠关节：编码器角度 → 电机速度 → 力矩；目标、干涉角、迟滞与容差，rad；斜坡速度，rad/s
        const Pid::Config* pitch1_position_pid_config;
        const Pid::Config* pitch1_speed_pid_config;
        float pitch1_min = 0;
        float pitch1_max = 0;
        float pitch1_fold = 0;
        float pitch1_unfold = 0;
        float pitch1_clear = 0;
        float pitch1_clear_hyst = 3 * deg;
        float pitch1_tol = 3 * deg;
        float pitch1_speed = 0;

        // 折叠时序保护：到位稳定时间、单阶段总超时、回退稳态/故障冷却重试时间，s
        float fold_stable_time = 100 * ms;
        float fold_timeout = 5.0f;        // 单阶段总超时，s；折叠或展开任一子阶段超此时间未到位先回退，回退仍超时进故障
        float fold_fault_cooldown = 1.0f; // 回退稳态/故障冷却重试时间，s；冷却后自动重试当前请求

        Gravity pitch2_gravity; // angle 取 IMU pitch，仅展开与过渡态叠加；折叠到位态纯编码器闭环不叠加

        // 角度外环最大角加速度，rad/s²；无穷大时禁用加速度规划
        float yaw_max_accel = INFINITY;
        float pitch_max_accel = INFINITY;
    };

  private:
    enum FoldPhase : uint8_t {
        PHASE_UNFOLDED = 0, // 战斗展开态
        FOLD_YAW2 = 1,      // 折叠步骤一：小 yaw 转往收纳位
        FOLD_P1 = 2,        // 折叠步骤二：pitch1 压往折叠位
        PHASE_FOLDED = 3,   // 折叠到位态
        UNFOLD_P1 = 4,      // 展开步骤一：pitch1 抬过干涉区
        UNFOLD_YAW2 = 5,    // 展开步骤二：小 yaw 回中位，pitch1 继续到展开位
        PHASE_FAULT = 6,    // 故障保持态，重连或冷却后按 pitch1 重分类自恢复
    };

    // 构造参数
    const Motors motor;
    const Config config;

    // 指令输入，set_*() 写入
    bool is_enable = false;
    bool is_yaw_window = false;           // 识别窗口：大轴保持世界朝向，小轴优先追踪，超出限位时大轴补足
    bool is_fold = false;                 // 折叠请求，true 时顺序收起至折叠态
    float yaw_speed = 0, pitch_speed = 0; // 云台目标转速，rad/s，世界系

  public:
    // 云台总 yaw：世界系目标与实测；编码器总角供底盘前进方向
    struct {
        Angle ref, measure;                     // 头部世界 yaw，rad
        float speed_ref = 0, speed_measure = 0; // 世界角速度，rad/s；ref 含角度外环修正，measure 为滤波后的 IMU 反馈
        Angle ecd_measure;                      // yaw1 + yaw2 编码器角，rad
        Angle imu_minus_ecd;                    // 世界角与编码器总角之差，rad
    } yaw;

    // 云台 pitch：世界系目标与实测；编码器角供限位、扫描端点与折叠到位闭环
    struct {
        Angle ref, measure;                     // 头部世界 pitch，rad
        float speed_ref = 0, speed_measure = 0; // 展开与过渡态为低通后的 IMU 俯仰角速度，折叠到位态为电机编码器角速度，rad/s
        Angle ecd_ref, ecd_measure;             // 编码器角，rad；战斗态为限位后的世界目标换算值，折叠到位态为 pitch2_fold_ecd
        Angle imu_minus_ecd;                    // 世界角与编码器角之差，rad
    } pitch;

    // 大 yaw：ref、world_measure 为自身世界角，measure 为编码器角
    struct {
        Angle ref;                              // 自身世界 yaw 目标，rad；小 yaw 中位为 0 时等于头部目标
        Angle measure;                          // 编码器角，rad
        Angle world_measure;                    // 世界 yaw = 头部世界角 − 小 yaw 编码器角，rad
        float speed_ref = 0, speed_measure = 0; // 世界角速度，rad/s
    } yaw1;

    // 小 yaw 编码器角度
    struct {
        Angle ref, measure; // 折叠阶段斜坡编码器目标与实测角，rad
    } yaw2;

    // 折叠关节编码器角度与速度
    struct {
        Angle ref, measure;                     // 编码器角，rad
        float speed_ref = 0, speed_measure = 0; // 编码器角速度，rad/s
    } pitch1;

    FoldState fold_state = UNFOLDED; // 对外上报折叠状态，update() 计算

  private:
    FoldPhase fold_phase = PHASE_UNFOLDED; // 折叠内部顺序互锁阶段，供 SWD 观察

    // PID 组件
    Pid yaw1_angle_pid, yaw1_speed_pid;
    Pid yaw2_angle_pid, yaw2_speed_pid;
    Pid pitch_angle_pid, pitch_speed_pid;
    Pid pitch2_fold_angle_pid, pitch2_fold_speed_pid;
    Pid pitch1_position_pid, pitch1_speed_pid;

    // 跨周期状态
    bool is_yaw_ready = false, is_pitch_ready = false;
    bool is_yaw_window_ready = false;
    bool is_fold_ready = false;
    bool is_retreat = false, retreat_fold = false;
    bool is_combat_ready = true, is_pitch_fold_ready = false;
    Angle yaw1_world_ref; // 窗口模式下大轴保持的世界朝向，rad

    // 计时器
    Timer fold_stable_timer;
    Timer phase_timer;
    Timer update_timer;

  public:
    GimbalFold(const Motors& motor, const Config& config);

    void set_enable(bool is_enable);

    void set_speed(float yaw_speed, float pitch_speed);

    // 设置头部世界 yaw/pitch 目标并清零速度指令，rad
    void set_angle(Angle yaw, Angle pitch);

    // 仅战斗模式生效：视觉识别到目标时启用小 yaw 优先窗口，范围共用 yaw2_min/max
    void set_yaw_window(bool is_yaw_window);

    // 世界 yaw 目标相对转动 delta，rad；pitch 不变
    void turn_yaw(float delta);

    // 设置折叠请求；true 顺序收起，false 顺序展开
    void set_fold(bool is_fold);

    // 每个控制周期调用；q 为云台到世界的单位四元数，gyro 为安装修正后的云台系角速度，rad/s
    void update(const Quaternionf& q, const Vector3f& gyro);

  private:
    // 恒速斜坡插值，步长限制为 max_step
    static float ramp(float current, float target, float max_step);

    // 按最大角加速度折算外环等效角度误差，大误差下走平方根制动曲线；无穷大时原样返回
    static float plan_angle_error(float err, const Pid::Config* pid_config, float max_accel);

    // 俯仰重力补偿力矩，Nm
    static float gravity_output(const Gravity& gravity, float angle);
};
