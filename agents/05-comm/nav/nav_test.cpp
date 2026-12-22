#include "minipc/crc16_modbus.hpp"
#include "motor/dm4310.hpp"
#include "robot/gimbal_fold.hpp"
#include "support.hpp"
#include <algorithm>
#include <limits>

static void protocol_test() {
    const uint8_t check_text[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(reference_crc(check_text, 9) == 0x4B37);
    CHECK(crc16_modbus(check_text, sizeof(check_text)) == 0x4B37u);
    const std::array<uint8_t, 24> golden{0xA3, 0x00, 0, 0, 0x80, 0x3F, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x8A, 0x78};
    CHECK(make_frame(1, 0, 0, 0, 0, Nav::FREE_SPIN) == golden);
    int aim_packets = 0;
    Cdc(1).add_rx_callback([&](const uint8_t*, std::size_t) { aim_packets++; });
    Nav nav({.cdc = Cdc(2)});
    nav.update();
    CHECK(!nav.is_connect);
    feed(1, golden.data(), golden.size());
    nav.update();
    CHECK(!nav.is_connect && aim_packets == 1);

    // 首帧可跨主循环逐字节到达；最后一字节到达时接收回调直接发布指令
    for (std::size_t i = 0; i < golden.size(); i++) {
        feed(2, golden.data() + i, 1);
        CHECK(nav.is_connect == (i == golden.size() - 1));
        nav.update();
        CHECK(nav.is_connect == (i == golden.size() - 1));
    }
    near(nav.vx, 1);
    near(nav.wr, 0);
    CHECK(nav.yaw_mode == Nav::FREE_SPIN);

    // yaw_mode = NAV_WR 与 TUNNEL_DUCK 分片到达
    const auto nav_wr_frame = make_frame(-1.25f, 2.5f, -0.75f, 1.5f, -2.5f, Nav::NAV_WR);
    const auto duck_frame = make_frame(0.8f, -0.4f, 1.25f, -2.0f, 3.0f, Nav::TUNNEL_DUCK);
    for (std::size_t split = 0; split <= nav_wr_frame.size(); split++) {
        feed(2, nav_wr_frame.data(), split);
        nav.update();
        feed(2, nav_wr_frame.data() + split, nav_wr_frame.size() - split);
        nav.update();
        near(nav.vx, -1.25f);
        near(nav.vy, 2.5f);
        near(nav.wr, -0.75f);
        near(nav.x, 1.5f);
        near(nav.y, -2.5f);
        CHECK(nav.yaw_mode == Nav::NAV_WR);
    }
    feed(2, duck_frame.data(), duck_frame.size());
    nav.update();
    CHECK(nav.yaw_mode == Nav::TUNNEL_DUCK);
    near(nav.vx, 0.8f);
    near(nav.vy, -0.4f);
    near(nav.wr, 1.25f);

    // 连续完整帧、重叠帧头、每个位置插入或丢失一个字节，随后均恢复到黄金帧
    for (int position = 0; position < 24; position++) {
        for (const bool insert : {false, true}) {
            std::vector<uint8_t> stream{0x55, 0xA3, 0xA3};
            std::vector<uint8_t> damaged(duck_frame.begin(), duck_frame.end());
            if (insert)
                damaged.insert(damaged.begin() + position, 0x33);
            else
                damaged.erase(damaged.begin() + position);
            stream.insert(stream.end(), damaged.begin(), damaged.end());
            stream.insert(stream.end(), golden.begin(), golden.end());
            feed(2, stream.data(), stream.size());
            nav.update();
            near(nav.vx, 1);
            near(nav.vy, 0);
            near(nav.wr, 0);
            near(nav.x, 0);
            near(nav.y, 0);
            CHECK(nav.yaw_mode == Nav::FREE_SPIN);
        }
    }
    std::vector<uint8_t> joined;
    for (int i = 0; i < 100; i++) {
        const auto frame = make_frame(
            static_cast<float>(i), -static_cast<float>(i), i * 0.01f, i * 0.1f, -i * 0.2f, i % 3);
        joined.insert(joined.end(), frame.begin(), frame.end());
    }
    for (std::size_t offset = 0; offset < joined.size(); offset += 7)
        feed(2, joined.data() + offset, std::min<std::size_t>(7, joined.size() - offset));
    nav.update();
    near(nav.vx, 99);
    near(nav.vy, -99);
    near(nav.wr, 0.99f);
    near(nav.x, 9.9f);
    near(nav.y, -19.8f);
    CHECK(nav.yaw_mode == Nav::FREE_SPIN); // 99 % 3 == 0

    // 500 ms 超时：499 ms 内保持在线，坏帧不刷新超时，超过 500 ms 复位
    feed(2, duck_frame.data(), duck_frame.size());
    now_us += 490000;
    auto corrupted = nav_wr_frame;
    corrupted[5] ^= 0x40;
    feed(2, corrupted.data(), corrupted.size());
    nav.update();
    CHECK(nav.is_connect && nav.yaw_mode == Nav::TUNNEL_DUCK);
    near(nav.vx, 0.8f);
    now_us += 11000;
    nav.update();
    CHECK(!nav.is_connect);
    near(nav.vx, 0);
    near(nav.vy, 0);
    near(nav.wr, 0);
    near(nav.x, 0);
    near(nav.y, 0);
    CHECK(nav.yaw_mode == Nav::FREE_SPIN);

    // 超时后首帧可分片恢复
    for (int i = 0; i < 5; i++) {
        feed(2, duck_frame.data(), 8);
        nav.update();
        feed(2, duck_frame.data() + 8, duck_frame.size() - 8);
        nav.update();
        CHECK(nav.is_connect && nav.yaw_mode == Nav::TUNNEL_DUCK);
        near(nav.x, -2.0f);
    }

    // 校验通过即原样接收，不检查浮点有限性
    const auto unchecked = make_frame(NAN, INFINITY, -INFINITY, 3, -4, 2);
    feed(2, unchecked.data(), unchecked.size());
    nav.update();
    CHECK(nav.is_connect && std::isnan(nav.vx) && std::isinf(nav.vy) && std::isinf(nav.wr) && nav.yaw_mode == Nav::TUNNEL_DUCK);

    // 断联只在 update 检查：超时前的半帧与超时后的尾段拼成完整帧时照常接收
    feed(2, golden.data(), 8);
    now_us += 501000;
    nav.update();
    CHECK(!nav.is_connect);
    feed(2, golden.data() + 8, golden.size() - 8);
    nav.update();
    CHECK(nav.is_connect);
    near(nav.vx, 1);
    feed(2, nav_wr_frame.data(), nav_wr_frame.size());

    // 第二实例及通道隔离
    Nav second({.cdc = Cdc(3)});
    feed(3, golden.data(), golden.size());
    second.update();
    nav.update();
    near(second.vx, 1);
    near(nav.vx, -1.25f);
    CHECK(aim_packets == 1);

    // 上行 17 字节：初始 goal_valid=0、fold_state=UNFOLDED
    nav.set_yaw_ecd(pi / 4);
    nav.send();
    CHECK(cdc_tx[2].size() == 17);
    CHECK(cdc_tx[2][0] == 0xA4 && cdc_tx[2][1] == 0 && cdc_tx[2][2] == Nav::UNFOLDED);
    CHECK(reference_crc(cdc_tx[2].data(), 15) == (static_cast<uint16_t>(cdc_tx[2][15]) | (static_cast<uint16_t>(cdc_tx[2][16]) << 8)));

    // set_target 置 goal_valid=1，黄金帧精确比对
    nav.set_target(1.5f, -2.5f);
    nav.set_fold_state(Nav::FOLDED);
    nav.set_yaw_ecd(pi / 4);
    nav.send();
    const std::array<uint8_t, 17> target_golden{0xA4, 0x01, 0x02, 0xDB, 0x0F, 0x49, 0x3F, 0x00, 0x00, 0xC0, 0x3F, 0x00, 0x00, 0x20, 0xC0, 0x2F, 0xA9};
    CHECK(cdc_tx[2].size() == target_golden.size());
    CHECK(std::equal(cdc_tx[2].begin(), cdc_tx[2].end(), target_golden.begin()));

    // (0, 0) 同样置 goal_valid=1；clear_target 置 goal_valid=0；四态分别写入偏移 2
    nav.set_target(0, 0);
    nav.set_fold_state(Nav::FOLDING);
    nav.send();
    CHECK(cdc_tx[2][1] == 1 && cdc_tx[2][2] == Nav::FOLDING);
    nav.clear_target();
    nav.set_fold_state(Nav::UNFOLDING);
    nav.send();
    CHECK(cdc_tx[2][1] == 0 && cdc_tx[2][2] == Nav::UNFOLDING);
    nav.set_fold_state(Nav::FAULT);
    nav.send();
    CHECK(cdc_tx[2][2] == Nav::FAULT);

    // 黄金下行 TUNNEL_DUCK 帧解析比对
    const std::array<uint8_t, 24> duck_golden{0xA3, 0x02, 0, 0, 0x80, 0x3F, 0, 0, 0, 0, 0xDB, 0x0F, 0xC9, 0x3F, 0, 0, 0, 0, 0, 0, 0, 0, 0x7E, 0x09};
    for (int repeat = 0; repeat < 2; repeat++) {
        feed(2, duck_golden.data(), duck_golden.size());
        CHECK(nav.yaw_mode == Nav::TUNNEL_DUCK);
        near(nav.vx, 1);
        near(nav.wr, pi / 2);
    }

    // 噪声流与恢复：固定随机种子便于复现
    uint32_t random = 7;
    for (int trial = 0; trial < 2000; trial++) {
        std::vector<uint8_t> noise;
        for (int i = 0; i < trial % 91; i++) {
            random = random * 1664525u + 1013904223u;
            noise.push_back(static_cast<uint8_t>(random >> 24));
        }
        noise.insert(noise.end(), golden.begin(), golden.end());
        feed(2, noise.data(), noise.size());
        nav.update();
        near(nav.vx, 1);
        CHECK(nav.yaw_mode == Nav::FREE_SPIN);
    }
    cdc_callbacks[1].clear();
    cdc_callbacks[2].clear();
    cdc_callbacks[3].clear();
}

class TestMotor : public Motor {
  public:
    TestMotor() : Motor({.can = Can(1)}, 20, 6, 1) {}

    bool enabled() const {
        return is_enable;
    }

    void feedback(const float value, const float spd = 0.0f) {
        can_callback({.speed = spd, .angle = value});
    }
};

static void fold_sequence_test() {
    const Pid::Config speed{.kp = 2, .ki = 0.4f, .max_i = 1, .max_out = 5};
    const Pid::Config position{.kp = 6, .max_out = 8};
    TestMotor yaw1, yaw2, pitch1, pitch2;
    GimbalFold gimbal({yaw1, yaw2, pitch1, pitch2}, {
                                                        .yaw1_angle_pid_config = &position,
                                                        .yaw1_speed_pid_config = &speed,
                                                        .yaw2_angle_pid_config = &position,
                                                        .yaw2_speed_pid_config = &speed,
                                                        .yaw2_min = -50 * deg,
                                                        .yaw2_max = 50 * deg,
                                                        .yaw2_tuck = -90 * deg,
                                                        .yaw2_soft_min = -100 * deg,
                                                        .yaw2_soft_max = 100 * deg,
                                                        .yaw2_tol = 3 * deg,
                                                        .yaw2_speed = 20.0f,
                                                        .yaw_gyro_fc = 0,
                                                        .pitch_angle_pid_config = &position,
                                                        .pitch_speed_pid_config = &speed,
                                                        .pitch_min = -8 * deg,
                                                        .pitch_max = 18 * deg,
                                                        .pitch2_fold_angle_pid_config = &position,
                                                        .pitch2_fold_speed_pid_config = &speed,
                                                        .pitch2_fold_ecd = -75 * deg,
                                                        .pitch_gyro_fc = 0,
                                                        .pitch_level_speed = 20.0f,
                                                        .pitch1_position_pid_config = &position,
                                                        .pitch1_speed_pid_config = &speed,
                                                        .pitch1_min = -90 * deg,
                                                        .pitch1_max = 0 * deg,
                                                        .pitch1_fold = -90 * deg,
                                                        .pitch1_unfold = 0 * deg,
                                                        .pitch1_clear = -58 * deg,
                                                        .pitch1_clear_hyst = 3 * deg,
                                                        .pitch1_tol = 3 * deg,
                                                        .pitch1_speed = 20.0f,
                                                        .fold_stable_time = 100 * ms,
                                                        .fold_timeout = 0.5f,
                                                        .fold_fault_cooldown = 1.0f,
                                                        .pitch2_gravity = {},
                                                    });

    auto step = [&](const float y2, const float p1, const float p2 = 0.0f, const float imu_pitch = 0.0f) {
        now_us += 1000;
        yaw1.feedback(0);
        yaw2.feedback(y2);
        pitch1.feedback(p1);
        pitch2.feedback(p2);
        gimbal.update(euler_to_quaternion({.pitch = imu_pitch}), Vector3f::Zero());
    };

    // 1. 使能，pitch1=0、yaw2=0 → UNFOLDED
    gimbal.set_enable(true);
    step(0, 0);
    step(0, 0);
    CHECK(gimbal.fold_state == GimbalFold::UNFOLDED);

    // 2. set_fold(true) → FOLDING，pitch1 目标不动，yaw2 向负方向输出
    gimbal.set_fold(true);
    step(0, 0);
    step(0, 0);
    CHECK(gimbal.fold_state == GimbalFold::FOLDING);
    near(gimbal.pitch1.ref, 0);
    CHECK(yaw2.current_ref < -0.1f);

    // 3. yaw2 喂 -90° 超过 100 ms → 进入 FOLD_P1（仍报 FOLDING），pitch1 向 fold 方向输出
    for (int i = 0; i < 105; i++)
        step(-90 * deg, 0);
    CHECK(gimbal.fold_state == GimbalFold::FOLDING);
    CHECK(pitch1.torque_ref < -0.1f);

    // 4. pitch1 喂 -90° 超过 100 ms → FOLDED，pitch2 直接以独立编码器 PID 闭 -75°（无斜坡、不受 IMU 负倾角影响）
    for (int i = 0; i < 105; i++)
        step(-90 * deg, -90 * deg);
    CHECK(gimbal.fold_state == GimbalFold::FOLDED);
    near(gimbal.pitch.ecd_ref, -75 * deg);
    step(-90 * deg, -90 * deg, -30 * deg, -0.25f);
    CHECK(pitch2.torque_ref < -0.1f);

    // 5. set_fold(false) → UNFOLDING，pitch1 向 unfold 输出、yaw2 仍锁在收纳位，pitch2 切回 IMU 世界 0° 闭环
    gimbal.set_fold(false);
    for (int i = 0; i < 15; i++)
        step(-90 * deg, -90 * deg, -75 * deg, 0.25f);
    CHECK(gimbal.fold_state == GimbalFold::UNFOLDING);
    CHECK(pitch1.torque_ref > 0.1f);
    near(gimbal.yaw2.ref, -90 * deg);
    CHECK(pitch2.torque_ref < -0.1f);

    // 6. pitch1 喂 -50° → yaw2 开始向 0 输出
    step(-90 * deg, -50 * deg);
    step(-90 * deg, -50 * deg);
    CHECK(yaw2.current_ref > 0.1f);

    // 7. pitch1=0、yaw2=0 超过 100 ms → UNFOLDED
    for (int i = 0; i < 105; i++)
        step(0, 0);
    CHECK(gimbal.fold_state == GimbalFold::UNFOLDED);

    // 8. 失能且四电机在线时仅按 pitch1 实测角上报 UNFOLDED / FOLDED，输出为 0
    gimbal.set_fold(true);
    step(0, 0);
    CHECK(gimbal.fold_state == GimbalFold::FOLDING);
    gimbal.set_enable(false);
    step(0, 0);
    CHECK(gimbal.fold_state == GimbalFold::UNFOLDED);
    step(-90 * deg, -90 * deg);
    CHECK(gimbal.fold_state == GimbalFold::FOLDED);
    near(pitch1.torque_ref, 0);

    // 9. 使能后任一电机离线进 FAULT，恢复四电机在线后无需失能即按 pitch1 自动恢复为 UNFOLDED
    gimbal.set_fold(false);
    gimbal.set_enable(true);
    step(0, 0);
    CHECK(gimbal.fold_state == GimbalFold::UNFOLDED);
    for (int i = 0; i < 110; i++) {
        now_us += 1000;
        yaw1.feedback(0);
        yaw2.feedback(0);
        pitch1.feedback(0);
        gimbal.update(Quaternionf::Identity(), Vector3f::Zero());
    }
    CHECK(gimbal.fold_state == GimbalFold::FAULT);
    step(0, 0);
    CHECK(gimbal.fold_state == GimbalFold::UNFOLDED);

    // 10. 单阶段超时回退：FOLDED 展开超 fold_timeout → 回退稳态 FOLDED → 冷却 fold_fault_cooldown 后自动重试
    gimbal.set_fold(true);
    for (int i = 0; i < 105; i++)
        step(-90 * deg, 0);
    for (int i = 0; i < 105; i++)
        step(-90 * deg, -90 * deg);
    CHECK(gimbal.fold_state == GimbalFold::FOLDED);
    gimbal.set_fold(false);
    step(-90 * deg, -90 * deg);
    CHECK(gimbal.fold_state == GimbalFold::UNFOLDING);
    for (int i = 0; i < 500; i++)
        step(-90 * deg, -90 * deg);
    CHECK(gimbal.fold_state == GimbalFold::FOLDING);
    for (int i = 0; i < 105; i++)
        step(-90 * deg, -90 * deg);
    CHECK(gimbal.fold_state == GimbalFold::FOLDED);
    // 冷却期间翻转外部请求再切回：未满冷却时间不得提前解除锁存
    for (int i = 0; i < 200; i++)
        step(-90 * deg, -90 * deg);
    gimbal.set_fold(true);
    step(-90 * deg, -90 * deg);
    gimbal.set_fold(false);
    step(-90 * deg, -90 * deg);
    CHECK(gimbal.fold_state == GimbalFold::FOLDED);
    for (int i = 0; i < 805; i++)
        step(-90 * deg, -90 * deg);
    CHECK(gimbal.fold_state == GimbalFold::UNFOLDING);

    can_callbacks.clear();
}

int main() {
    protocol_test();
    fold_sequence_test();
    CHECK(irq_depth == 0);
    std::printf("Nav and fold: %d checks passed\n", checks);
}