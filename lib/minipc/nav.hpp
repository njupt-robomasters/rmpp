#pragma once

#include "bsp/cdc.hpp"
#include "bsp/timer.hpp"
#include "container/fifo.hpp"

class Nav {
  public:
    struct Config {
        Cdc cdc;
        float timeout = 0.5f; // 断联超时，s
    } const config;

    enum YawMode : uint8_t {
        FREE_SPIN = 0,   // 常规高度，下位机自由小陀螺
        NAV_WR = 1,      // 常规高度，停小陀螺并按 wr 旋转
        TUNNEL_DUCK = 2, // 压低机身，停小陀螺并按 wr 旋转
    };

    enum FoldState : uint8_t {
        UNFOLDED = 0,  // 已展开
        FOLDING = 1,   // 折叠中
        FOLDED = 2,    // 已折叠
        UNFOLDING = 3, // 展开中
        FAULT = 4,     // 故障：折叠关节或小 yaw 离线、堵转回退失败
    };

    bool is_connect = false;

    // 导航指令，接收回调解析，断联时为 0
    YawMode yaw_mode = FREE_SPIN; // 运动与变形控制模式
    float vx = 0, vy = 0;         // 大 yaw 雷达系前向、左向速度，m/s
    float wr = 0;                 // 底盘期望旋转角速度，rad/s；俯视逆时针为正
    float x = 0, y = 0;           // 上位机自定位的当前坐标，m

  private:
    static constexpr uint8_t SOF_RX = 0xA3; // 下行帧头
    static constexpr uint8_t SOF_TX = 0xA4; // 上行帧头

    // 下行原始帧，最近一帧有效数据；断联后保留供 SWD 查看
    struct __attribute__((packed)) RxFrame {
        uint8_t sof;      // A3
        uint8_t yaw_mode; // 0=FREE_SPIN，1=NAV_WR，2=TUNNEL_DUCK
        float vx, vy;     // 大 yaw 系速度，m/s
        float wr;         // 底盘旋转角速度，rad/s；俯视逆时针为正
        float x, y;       // 当前坐标，m
        uint16_t crc;     // CRC16/MODBUS，覆盖帧头至 y，低字节在前
    } raw_rx{};

    // 上行原始帧，set_*() 写入载荷，send() 补 CRC 后发出；供 SWD 查看
    struct __attribute__((packed)) TxFrame {
        uint8_t sof = SOF_TX;          // A4
        uint8_t goal_valid = 0;        // 目标有效标志，有效为 1，无效为 0
        uint8_t fold_state = UNFOLDED; // 折叠状态：0=已展开，1=折叠中，2=已折叠，3=展开中，4=故障
        float yaw = 0;                 // 大 yaw 相对底盘的编码器角，rad；俯视逆时针为正
        float x = 0, y = 0;            // 目标坐标，m
        uint16_t crc = 0;              // CRC16/MODBUS，覆盖帧头至 y，低字节在前
    } raw_tx;

    Fifo<uint8_t, sizeof(RxFrame)> rx_fifo; // 未解析字节，USB 接收中断写入
    Timer callback_timer;                   // 用于断联检测

  public:
    explicit Nav(const Config& config);

    void set_target(float x, float y);

    void clear_target();

    void set_yaw_ecd(float yaw_ecd); // 上行大 yaw 相对底盘的编码器角，rad；send() 写入

    void set_fold_state(FoldState fold_state);

    void send();

    // 每周期调用：断联检测，断联时指令复位为 0
    void update();

  private:
    void callback(const uint8_t* data, size_t size);
};
