#pragma once

#include "bsp/timer.hpp"
#include "bsp/uart.hpp"
#include "container/fifo.hpp"
#include <vector>

class VT13 {
  private:
    static constexpr size_t COMMAND_MAX = 60;  // 0x0311 自定义指令最大长度，B
    static constexpr size_t RX_CAPACITY = 128; // 接收缓冲，B；最长帧为 0x0311 的 69 B，加帧头前乱码余量

  public:
    // 0x0311 回调在串口接收中断内执行，数据仅在回调期间有效；启动前注册
    using RxCallback = std::function<void(const uint8_t*, size_t)>;

    // 运行时可由 app 修改，下次 update() 生效
    struct Config {
        Uart uart;
        float timeout = 0.5f;     // 断联超时，s
        float dead_zone = 0.05f;  // 摇杆死区，归一化值；绝对值小于此值时为 0
        uint16_t mouse_max = 540; // 鼠标 x/y 满量程，原始计数；对应归一化值 ±1

        // 平移：摇杆满量程与合成速度上限，m/s；键盘加速度、松手减速度，m/s^2，INFINITY 为无斜坡
        float vxy_max = 0;
        float axy = 0, dxy = 0;

        // 旋转：拨轮满量程与合成角速度上限，rad/s；键盘角加速度、松手角减速度，rad/s^2，INFINITY 为无斜坡
        float wr_max = 0;
        float ar = 0, dr = 0;

        // 云台：摇杆满量程与合成角速度上限，rad/s
        float yaw_speed_max = 0, pitch_speed_max = 0;

        // 供料：S 挡出口速度，m/s；供料频率默认值与滚轮调节范围、步进，件/秒
        float exit_speed = 0;
        float feed_rate = 0;      // 供料频率，件/秒；滚轮在 [min, max] 内按 step 调节
        float feed_rate_min = 5;  // 最低供料频率，件/秒
        float feed_rate_max = 10; // 最高供料频率，件/秒
        float feed_rate_step = 5; // 每格滚轮调整量，件/秒
    } config;

    enum Mode {
        C,
        N,
        S,
        ERR,
    };

    bool is_in_game = false; // 比赛模式，set_in_game() 设置；断联时保持挡位
    bool is_connect = false;

    // 操控量，update() 计算，断联时为 0
    bool is_enable = false;               // N、S 挡使能
    float vx = 0, vy = 0;                 // 平移速度，m/s；x 前、y 左
    float wr = 0;                         // 旋转角速度，rad/s；逆时针为正
    float yaw_speed = 0, pitch_speed = 0; // 云台角速度，rad/s；yaw 逆时针为正，pitch 抬头为负
    float exit_speed = 0;                 // 出口速度，m/s；S 挡开对辊
    float feed_rate = 0;                  // 供料频率，件/秒；负值反转拨盘
    bool is_vision = false;               // 视觉

    // 原始输入，接收回调解析，断联时复位
    struct Rc {
        float x = 0, y = 0, pitch = 0, yaw = 0;                         // 摇杆，±1
        float wheel = 0;                                                // 左上角拨轮，±1
        Mode mode = ERR;                                                // 模式切换开关
        bool pause = false, trigger = false, fn = false, photo = false; // 按钮
    } rc;

    struct Mouse {
        float yaw = 0, pitch = 0;                         // 移动速度，按 mouse_max 归一化
        int16_t wheel = 0;                                // 滚轮，原始计数
        bool left = false, right = false, middle = false; // 按键
    } mouse;

    struct Key {
        bool w = false, s = false, a = false, d = false;
        bool shift = false, ctrl = false;
        bool q = false, e = false, r = false, f = false, g = false;
        bool z = false, x = false, c = false, v = false, b = false;
    } key;

  private:
    // 遥控帧原始值，最近一帧有效数据；断联后保留供 SWD 查看
    struct __attribute__((packed)) {
        uint8_t sof_1 : 8;   // 0xA9
        uint8_t sof_2 : 8;   // 0x53
        uint16_t ch_0 : 11;  // 右手水平
        uint16_t ch_1 : 11;  // 右手竖直
        uint16_t ch_2 : 11;  // 左手竖直
        uint16_t ch_3 : 11;  // 左手水平
        uint8_t mode_sw : 2; // 挡位切换开关，c - 0，n - 1，s - 2
        bool pause : 1;      // 暂停按键
        bool fn_1 : 1;       // 自定义按键（左）
        bool fn_2 : 1;       // 自定义按键（右）
        uint16_t wheel : 11; // 拨轮
        bool trigger : 1;    // 扳机键

        uint8_t reserved_3bit : 3;

        int16_t mouse_x : 16;     // 鼠标X轴
        int16_t mouse_y : 16;     // 鼠标Y轴
        int16_t mouse_z : 16;     // 鼠标Z轴
        uint8_t mouse_left : 2;   // 鼠标左键
        uint8_t mouse_right : 2;  // 鼠标右键
        uint8_t mouse_middle : 2; // 鼠标中键

        uint8_t reserved_2bit : 2;

        uint16_t key : 16;   // 键盘按键
        uint16_t crc16 : 16; // crc16_referee，覆盖 crc16 前的全部字节
    } raw{};

    float key_vx = 0, key_vy = 0, key_wr = 0; // 键盘斜坡速度，m/s、rad/s
    int16_t last_mouse_wheel = 0;             // 上周期滚轮值，用于跳变判断
    std::vector<RxCallback> callbacks_0311;   // 0x0311 载荷回调，接收中断内调用
    Fifo<uint8_t, RX_CAPACITY> rx_fifo;       // 未解析字节，串口接收中断写入
    Timer callback_timer;                     // 用于断联检测
    Timer update_timer;

  public:
    explicit VT13(const Config& config);

    // 比赛模式：断联时保持挡位，收到新的有效帧后按实测更新；false 时断联挡位复位为 ERR
    void set_in_game(bool is_in_game);

    void add_0311_callback(RxCallback callback);

    // 每周期调用：断联检测并计算操控量；断联时输入复位，比赛中保留挡位
    void update();

  private:
    // 串口接收回调：遥控帧与图传链路裁判帧混合在同一串口
    void callback(const uint8_t* data, size_t size);

    void parse_raw();

    // 摇杆原始值 364~1024~1684 归一化到 ±1，死区内为 0
    float get_joystick(uint16_t value) const;

    // 按住正向键时负速度清零后加速，反向键同理，松开时减速到 0
    static float get_key_speed(float speed, bool positive, bool negative, float max, float acceleration, float deceleration, float dt);
};
