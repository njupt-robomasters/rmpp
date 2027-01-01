#pragma once

// 仅替换设备与调度依赖，chassis.cpp 与 gimbal.cpp 的完整生产控制流程原样编译
#include "math/angle.hpp"
#include "robot/gimbal_fold.hpp"
#include "support.hpp"

// 本周期导航快照，与 app/jelly_sentry/minipc.hpp 保持一致
struct NavState {
    bool is_connect = false;
    Nav::YawMode yaw_mode = Nav::FREE_SPIN;
    float vx = 0, vy = 0;
    float wr = 0;
};

inline constexpr float PITCH_MIN = -8 * deg, PITCH_MAX = 18 * deg;
inline constexpr float SCAN_PITCH_MIN = -8 * deg, SCAN_PITCH_MAX = 18 * deg;

struct ChassisMatrix {
    enum Mode { DETACH_MODE,
                FOLLOW_MODE };

    bool enabled = false;
    Mode mode = DETACH_MODE;
    float vx = 0, vy = 0, wr_input = 0;

    struct {
        float measure = 0;
    } wr;

    Angle gimbal_yaw;

    void set_enable(const bool value) {
        enabled = value;
    }

    void set_mode(const Mode value) {
        mode = value;
    }

    void set_speed(const float x, const float y, const float w) {
        vx = x;
        vy = y;
        wr_input = w;
    }

    void set_gimbal_yaw(const Angle value) {
        gimbal_yaw = value;
    }

    void set_power_ref(float) {}

    void update() {}
};

struct SuperCap {
    bool is_enable = false, is_boost_enable = false;
    float power_chassis_ref = 120;

    void set_enable(const bool value) {
        is_enable = value;
    }

    void set_boost_enable(const bool value) {
        is_boost_enable = value;
    }

    void set_referee_limit(float) {}

    void set_referee_energy(float) {}

    void update() {}
};

struct Referee {
    enum { NOT_STARTED,
           REFEREE_SELF_CHECK,
           COUNTDOWN_5SEC,
           GAMING };

    bool is_connect = false;

    struct {
        int game_progress = NOT_STARTED;
    } game_status;

    struct {
        float chassis_power_limit = 120;
        int current_HP = 400, maximum_HP = 400, robot_id = 7;
        float feeder_barrel_heat_limit = 200, feeder_barrel_cooling = 20;
    } robot_status;

    struct {
        float buffer_energy = 60, feeder_17mm_barrel_heat = 0;
    } power_heat_data;

    struct {
        float initial_speed = 20;
    } feed_data;

    struct {
        uint32_t rfid_status = 0;
    } rfid_status;
};

struct VT13 {
    enum Mode { C,
                N,
                S,
                ERR };

    struct {
        Mode mode = N;
        bool fn = false, photo = false, pause = false;
    } rc;

    struct {
        bool r = false;
    } key;

    struct {
        float vxy_max = 5, wr_max = 120 * rpm, yaw_speed_max = 720 * deg_s;
        float exit_speed = 18, feed_rate = 10;
    } config;

    bool is_enable = true, is_connect = true, is_vision = false;
    float vx = 0, vy = 0, wr = 0, yaw_speed = 0, pitch_speed = 0;
    float exit_speed = 0, feed_rate = 0;
};

inline ChassisMatrix chassis;
inline SuperCap super_cap;
inline Referee referee;
inline VT13 vt13;

inline struct {
    bool is_connect = true;
    float angle = 0;
    float angle_multi = 0;

    struct {
        float offset = 0, reduction = 1;
        bool is_invert = true;
    } config;
} yaw1;

inline struct {
    bool is_connect = true;
} yaw2;

inline struct {
    bool enabled = false, is_angle_cmd = false, yaw_window = false, is_fold = false;
    float yaw_speed = 0, pitch_speed = 0, chassis_wr = 0, turned = 0;
    Angle angle_yaw, angle_pitch, updated_yaw, updated_pitch;
    GimbalFold::FoldState fold_state = GimbalFold::UNFOLDED;

    struct {
        Angle ref, measure, ecd_measure;
    } yaw;

    struct {
        Angle ref, measure, ecd_ref, ecd_measure;
    } pitch;

    struct {
        Angle measure;
    } yaw1, yaw2;

    void set_enable(const bool value) {
        enabled = value;
    }

    void set_speed(const float y, const float p) {
        is_angle_cmd = false;
        yaw_speed = y;
        pitch_speed = p;
    }

    void set_angle(const Angle y, const Angle p) {
        is_angle_cmd = true;
        angle_yaw = y;
        angle_pitch = p;
        yaw_speed = pitch_speed = 0;
    }

    void turn_yaw(const float delta) {
        turned += delta;
    }

    void set_yaw_window(const bool value) {
        yaw_window = value;
    }

    void set_fold(const bool value) {
        is_fold = value;
    }

    void update(const Quaternionf&, const Vector3f&) {}

} gimbal;

inline struct {
    Angle yaw, pitch;
    Quaternionf q = Quaternionf::Identity();

    void update() {}
} attitude;

inline struct {
    Vector3f gyro = Vector3f::Zero();
} imu;

inline struct {
    bool is_detect = false, is_feed = false;
    Angle yaw, pitch;
    float distance = 10;

    void update() {}

    void set_attitude(const Quaternionf&) {}

    void set_referee(bool, float) {}
} vision;

inline struct {
    void write(const char*, float) {}
} kv_store;

inline struct {
    template <typename T>
    void play(const T&) {}
} melody;

inline Nav nav({.cdc = Cdc(2)});
inline NavState nav_state;
inline float mock_time_since_hit = INFINITY;

inline float time_since_hit() {
    return mock_time_since_hit;
}

inline struct {
    bool enabled = false;
    float exit_speed = 0, feed_rate = 0;

    void set_enable(const bool value) {
        enabled = value;
    }

    void set_exit_speed(const float value) {
        exit_speed = value;
    }

    void set_feed_rate(const float value) {
        feed_rate = value;
    }

    void set_heat(float, float) {}

    void update() {}
} feeder;

void chassis_loop();
void minipc_loop();
void gimbal_loop();
void feeder_loop();
