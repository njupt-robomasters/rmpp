#include "gimbal_fold.hpp"
#include "math/filter.hpp"
#include <algorithm>
#include <cmath>

GimbalFold::GimbalFold(const Motors& motor, const Config& config)
    : motor(motor), config(config),
      yaw1_angle_pid(config.yaw1_angle_pid_config), yaw1_speed_pid(config.yaw1_speed_pid_config),
      yaw2_angle_pid(config.yaw2_angle_pid_config), yaw2_speed_pid(config.yaw2_speed_pid_config),
      pitch_angle_pid(config.pitch_angle_pid_config), pitch_speed_pid(config.pitch_speed_pid_config),
      pitch2_fold_angle_pid(config.pitch2_fold_angle_pid_config), pitch2_fold_speed_pid(config.pitch2_fold_speed_pid_config),
      pitch1_position_pid(config.pitch1_position_pid_config), pitch1_speed_pid(config.pitch1_speed_pid_config) {}

void GimbalFold::set_enable(const bool is_enable) {
    this->is_enable = is_enable;
    motor.yaw1.set_enable(is_enable);
    motor.yaw2.set_enable(is_enable);
    motor.pitch1.set_enable(is_enable);
    motor.pitch2.set_enable(is_enable);
}

void GimbalFold::set_speed(const float yaw_speed, const float pitch_speed) {
    this->yaw_speed = yaw_speed;
    this->pitch_speed = pitch_speed;
}

void GimbalFold::set_angle(const Angle yaw, const Angle pitch) {
    this->yaw.ref = yaw;
    this->pitch.ref = pitch;
    yaw_speed = pitch_speed = 0;
}

void GimbalFold::set_yaw_window(const bool is_yaw_window) {
    this->is_yaw_window = is_yaw_window;
}

void GimbalFold::turn_yaw(const float delta) {
    if (!is_enable || fold_phase == PHASE_FAULT)
        return;
    yaw.ref += delta;
}

void GimbalFold::set_fold(const bool is_fold) {
    this->is_fold = is_fold;
}

void GimbalFold::update(const Quaternionf& q, const Vector3f& gyro) {
    const float dt = std::clamp(update_timer.restart(), 0.0001f, 0.01f);

    // 反馈：yaw 与非折叠态 pitch2 取 IMU，关节角和限位取电机；离线电机保持最后一次角度
    motor.yaw1.update();
    motor.yaw2.update();
    motor.pitch1.update();
    motor.pitch2.update();
    const auto euler = quaternion_to_euler(q);
    yaw.measure = euler.yaw;
    pitch.measure = euler.pitch;
    const float yaw_gyro = (q * gyro).z();
    const float pitch_gyro = std::cos(euler.roll) * gyro.y() - std::sin(euler.roll) * gyro.z();
    pitch1.speed_measure = motor.pitch1.speed;
    if (motor.yaw1.is_connect)
        yaw1.measure = motor.yaw1.angle;
    if (motor.yaw2.is_connect)
        yaw2.measure = motor.yaw2.angle;
    if (motor.pitch1.is_connect)
        pitch1.measure = motor.pitch1.angle;
    if (motor.pitch2.is_connect)
        pitch.ecd_measure = motor.pitch2.angle;

    // 编码器总角、参考系偏差与大 yaw 世界角；底盘前进方向、限位和重力补偿使用
    yaw.ecd_measure = yaw1.measure + yaw2.measure;
    yaw.imu_minus_ecd = Angle(yaw.measure - yaw.ecd_measure);
    pitch.imu_minus_ecd = Angle(pitch.measure - pitch.ecd_measure);
    yaw1.world_measure = Angle(yaw.measure - yaw2.measure);

    // 折叠状态机：顺序互锁（折叠先小 yaw 收纳再压 pitch1，展开先抬 pitch1 过干涉区再回小 yaw）
    const bool all_online = motor.yaw1.is_connect && motor.yaw2.is_connect &&
                            motor.pitch1.is_connect && motor.pitch2.is_connect;
    const bool can_fold = is_enable && all_online;
    const float p1_dir = config.pitch1_unfold > config.pitch1_fold ? 1.0f : -1.0f;
    const float p1_meas = float(pitch1.measure);
    const bool above_clear = p1_dir * (p1_meas - config.pitch1_clear) > 0;

    const float pitch1_fold_clamped = std::clamp(config.pitch1_fold, config.pitch1_min, config.pitch1_max);
    const float pitch1_unfold_clamped = std::clamp(config.pitch1_unfold, config.pitch1_min, config.pitch1_max);
    bool is_fold_reclassified = false;

    if (!is_enable) {
        // 失能重置首周期分类标志；同步内部阶段避免残留 FOLDED 状态覆盖 pitch.ecd_ref
        fold_phase = !all_online ? PHASE_FAULT : (above_clear ? PHASE_UNFOLDED : PHASE_FOLDED);
        is_fold_ready = false;
        is_retreat = false;
        fold_stable_timer.restart();
        phase_timer.restart();
        fold_state = !all_online ? FAULT : (above_clear ? UNFOLDED : FOLDED);
    } else if (!can_fold) {
        // 使能后四云台电机任一离线进入故障保持：仅在进入瞬间锁存参考角，避免在线轴每拍跟随下垂
        if (fold_phase != PHASE_FAULT) {
            pitch1.ref = pitch1.measure;
            yaw2.ref = yaw2.measure;
            yaw.ref = yaw1.world_measure + yaw2.ref;
        }
        fold_phase = PHASE_FAULT;
        is_fold_ready = false;
        is_retreat = false;
        fold_stable_timer.restart();
        phase_timer.restart();
        fold_state = FAULT;
    } else {
        if (!is_fold_ready || (fold_phase == PHASE_FAULT && phase_timer.elapsed() >= config.fold_fault_cooldown)) {
            // 上电、失能恢复、重连或故障冷却结束：仅按 pitch1 实测角重分类为已展开或已折叠
            fold_phase = above_clear ? PHASE_UNFOLDED : PHASE_FOLDED;
            pitch1.ref = pitch1.measure;
            yaw2.ref = yaw2.measure;
            yaw.ref = yaw1.world_measure + yaw2.ref;
            is_retreat = false;
            fold_stable_timer.restart();
            phase_timer.restart();
            is_fold_ready = true;
            is_fold_reclassified = true;
        } else {
            // 回退至安全稳态并冷却满 fold_fault_cooldown 后才解除锁存，期间忽略外部请求
            const bool is_steady = fold_phase == PHASE_UNFOLDED || fold_phase == PHASE_FOLDED;
            if (is_retreat && is_steady && phase_timer.elapsed() >= config.fold_fault_cooldown)
                is_retreat = false;
            const bool fold_request = is_retreat ? !retreat_fold : is_fold;

            FoldPhase next_phase = fold_phase;
            if (fold_phase == PHASE_UNFOLDED) {
                if (fold_request)
                    next_phase = FOLD_YAW2;
            } else if (fold_phase == FOLD_YAW2) {
                if (!fold_request) {
                    next_phase = UNFOLD_YAW2;
                } else if (std::fabs(float(Angle(yaw2.measure - config.yaw2_tuck))) <= config.yaw2_tol) {
                    if (fold_stable_timer.elapsed() >= config.fold_stable_time)
                        next_phase = FOLD_P1;
                } else {
                    fold_stable_timer.restart();
                }
            } else if (fold_phase == FOLD_P1) {
                if (!fold_request) {
                    next_phase = UNFOLD_P1;
                } else if (std::fabs(float(Angle(pitch1.measure - pitch1_fold_clamped))) <= config.pitch1_tol) {
                    if (fold_stable_timer.elapsed() >= config.fold_stable_time)
                        next_phase = PHASE_FOLDED;
                } else {
                    fold_stable_timer.restart();
                }
            } else if (fold_phase == PHASE_FOLDED) {
                if (!fold_request)
                    next_phase = UNFOLD_P1;
            } else if (fold_phase == UNFOLD_P1) {
                if (fold_request)
                    next_phase = FOLD_P1;
                else if (p1_dir * (p1_meas - config.pitch1_clear) > config.pitch1_clear_hyst)
                    next_phase = UNFOLD_YAW2;
            } else if (fold_phase == UNFOLD_YAW2) {
                if (fold_request) {
                    next_phase = FOLD_YAW2;
                } else if (p1_dir * (p1_meas - config.pitch1_clear) < 0) {
                    next_phase = UNFOLD_P1;
                    yaw.ref += Angle(yaw2.measure - yaw2.ref);
                    yaw2.ref = yaw2.measure;
                } else if (std::fabs(float(Angle(pitch1.measure - pitch1_unfold_clamped))) <= config.pitch1_tol &&
                           std::fabs(float(yaw2.measure)) <= config.yaw2_tol) {
                    if (fold_stable_timer.elapsed() >= config.fold_stable_time)
                        next_phase = PHASE_UNFOLDED;
                } else {
                    fold_stable_timer.restart();
                }
            }

            if (next_phase != fold_phase) {
                fold_phase = next_phase;
                fold_stable_timer.restart();
                phase_timer.restart();
            } else if (fold_phase == FOLD_YAW2 || fold_phase == FOLD_P1 ||
                       fold_phase == UNFOLD_P1 || fold_phase == UNFOLD_YAW2) {
                // 过渡阶段单阶段总超时保护：先回退配对反向阶段至安全稳态，回退仍超时则进故障
                if (phase_timer.elapsed() >= config.fold_timeout) {
                    if (!is_retreat) {
                        is_retreat = true;
                        retreat_fold = is_fold;
                        if (fold_phase == FOLD_YAW2)
                            fold_phase = UNFOLD_YAW2;
                        else if (fold_phase == UNFOLD_YAW2)
                            fold_phase = FOLD_YAW2;
                        else if (fold_phase == FOLD_P1)
                            fold_phase = UNFOLD_P1;
                        else
                            fold_phase = FOLD_P1;
                        yaw.ref += Angle(yaw2.measure - yaw2.ref);
                        yaw2.ref = yaw2.measure;
                    } else {
                        fold_phase = PHASE_FAULT;
                        is_retreat = false;
                        yaw2.ref = yaw2.measure;
                        yaw.ref = yaw1.world_measure + yaw2.ref;
                    }
                    pitch1.ref = pitch1.measure;
                    fold_stable_timer.restart();
                    phase_timer.restart();
                }
            }
        }

        if (fold_phase == PHASE_UNFOLDED)
            fold_state = UNFOLDED;
        else if (fold_phase == FOLD_YAW2 || fold_phase == FOLD_P1)
            fold_state = FOLDING;
        else if (fold_phase == PHASE_FOLDED)
            fold_state = FOLDED;
        else if (fold_phase == UNFOLD_P1 || fold_phase == UNFOLD_YAW2)
            fold_state = UNFOLDING;
        else
            fold_state = FAULT;
    }

    // pitch1：编码器位置外环 + 电机速度内环，无重力补偿；故障保持当前参考角
    const bool can_pitch1 = is_enable && motor.pitch1.is_connect;
    if (can_pitch1) {
        float target = float(pitch1.ref);
        if (fold_phase == FOLD_P1 || fold_phase == PHASE_FOLDED)
            target = config.pitch1_fold;
        else if (fold_phase != PHASE_FAULT)
            target = config.pitch1_unfold;
        target = std::clamp(target, config.pitch1_min, config.pitch1_max);
        pitch1.ref = ramp(pitch1.ref, target, config.pitch1_speed * dt);
        pitch1.speed_ref = pitch1_position_pid.calculate(dt, Angle(pitch1.ref - pitch1.measure));
        motor.pitch1.set_output(pitch1_speed_pid.calculate(dt, pitch1.speed_ref - pitch1.speed_measure));
        pitch1_speed_pid.track(motor.pitch1.torque_ref);
    } else {
        pitch1_position_pid.clear();
        pitch1_speed_pid.clear();
        pitch1.ref = pitch1.measure;
        pitch1.speed_ref = 0;
        motor.pitch1.set_output(0);
    }

    // yaw 战斗/折叠切换：仅清零 yaw2 共用 PID 并同步对应参考系目标；pitch2 在战斗与过渡态同为 IMU 环无需清 PID
    const bool is_combat = fold_phase == PHASE_UNFOLDED;
    const bool is_folded = fold_phase == PHASE_FOLDED;
    if (is_combat != is_combat_ready) {
        yaw2_angle_pid.clear();
        yaw2_speed_pid.clear();
        if (!is_combat) {
            // 故障或重分类分支已按实测角同步；正常切入折叠时沿用大轴原世界目标，避免锁存瞬态偏差
            if (fold_phase != PHASE_FAULT && !is_fold_reclassified) {
                const Angle yaw1_target = is_yaw_window_ready ? yaw1_world_ref : yaw.ref;
                yaw2.ref = yaw2.measure;
                yaw.ref = yaw1_target + yaw2.ref;
            }
        } else {
            // 展开回战斗态保留折叠期间维持的大轴世界目标，避免把小轴制动踢偏与超调永久锁进 yaw.ref
            yaw.ref = Angle(yaw.ref - yaw2.ref);
            pitch.ref = pitch.measure;
        }
        is_combat_ready = is_combat;
    }

    // pitch2 折叠到位切换：离开 FOLDED 时同步世界系目标；未使用的 PID 在对应分支内清零
    const bool is_pitch_fold_changed = is_folded != is_pitch_fold_ready;
    if (is_pitch_fold_changed) {
        if (!is_folded)
            pitch.ref = pitch.measure;
        is_pitch_fold_ready = is_folded;
    }

    // 按世界系目标转速积分角度；故障保持 yaw1，非展开态忽略 pitch_speed
    if (is_enable) {
        if (fold_phase != PHASE_FAULT)
            yaw.ref += yaw_speed * dt;
        if (is_combat)
            pitch.ref += pitch_speed * dt;
    }

    // 轴可控：yaw 需要大小 yaw 同时在线，pitch 只要求 pitch2；恢复首周期均输出零
    const bool can_yaw = is_enable && motor.yaw1.is_connect && motor.yaw2.is_connect;
    const bool can_pitch = is_enable && motor.pitch2.is_connect;
    const bool is_yaw_loop = can_yaw && is_yaw_ready;
    is_yaw_ready = can_yaw;
    const bool is_pitch_loop = can_pitch && is_pitch_ready;
    is_pitch_ready = can_pitch;

    // 速度反馈：yaw 连续闭环低通 IMU 世界角速度；pitch2 在 FOLDED 取电机速度，其余连续闭环低通 IMU 俯仰角速度
    yaw.speed_measure = is_yaw_loop ? lowpass(yaw.speed_measure, yaw_gyro, config.yaw_gyro_fc, dt) : yaw_gyro;
    if (is_folded)
        pitch.speed_measure = motor.pitch2.speed;
    else
        pitch.speed_measure = is_pitch_loop && !is_pitch_fold_changed
                                  ? lowpass(pitch.speed_measure, pitch_gyro, config.pitch_gyro_fc, dt)
                                  : pitch_gyro;

    // 不可控或恢复首帧：目标跟随实测、清空 PID，恢复后从当前姿态开始
    if (!is_yaw_loop) {
        yaw.ref = yaw.measure;
        yaw.speed_ref = 0;
        yaw1.speed_ref = yaw1.speed_measure = 0;
        yaw2.ref = yaw2.measure;
        yaw1_angle_pid.clear();
        yaw1_speed_pid.clear();
        yaw2_angle_pid.clear();
        yaw2_speed_pid.clear();
    }
    if (!is_pitch_loop) {
        pitch.ecd_ref = pitch.ecd_measure;
        pitch.ref = pitch.measure;
        pitch.speed_ref = 0;
        pitch_angle_pid.clear();
        pitch_speed_pid.clear();
        pitch2_fold_angle_pid.clear();
        pitch2_fold_speed_pid.clear();
    }

    // 小 yaw：战斗态为头部世界角 IMU 主执行器并维护识别窗口，折叠态为编码器相对环
    float yaw1_speed_ff = 0;
    if (is_combat) {
        const bool can_yaw_window = is_yaw_window && is_yaw_loop;
        if (can_yaw_window) {
            if (!is_yaw_window_ready)
                yaw1_world_ref = yaw1.world_measure;
            const float offset = Angle(yaw.ref - yaw1_world_ref);
            const float limited_offset = std::clamp(offset, config.yaw2_min, config.yaw2_max);
            yaw1_world_ref += offset - limited_offset;
            yaw1.ref = yaw1_world_ref;
        } else {
            yaw1.ref = yaw.ref;
        }
        is_yaw_window_ready = can_yaw_window;
        yaw1_speed_ff = can_yaw_window ? 0 : yaw_speed;

        if (is_yaw_loop) {
            const float err = plan_angle_error(Angle(yaw.ref - yaw.measure), config.yaw2_angle_pid_config, config.yaw_max_accel);
            yaw.speed_ref = yaw2_angle_pid.calculate(dt, err) + yaw_speed;
            float output = yaw2_speed_pid.calculate(dt, yaw.speed_ref - yaw.speed_measure);
            if ((yaw2.measure <= config.yaw2_min && output < 0) || (yaw2.measure >= config.yaw2_max && output > 0)) {
                output = 0;
                yaw2_speed_pid.track(output);
            }
            motor.yaw2.set_output(output);
        } else {
            motor.yaw2.set_output(0);
        }
    } else {
        is_yaw_window_ready = false;
        yaw1_speed_ff = fold_phase == PHASE_FAULT ? 0 : yaw_speed;

        if (is_yaw_loop) {
            float yaw2_target = float(yaw2.ref);
            // UNFOLD_P1 保持当前 yaw2.ref（正常展开为 yaw2_tuck，从 UNFOLD_YAW2 退回时原位锁住，避免在干涉区内转动小 yaw）
            if (fold_phase == FOLD_YAW2 || fold_phase == FOLD_P1 || fold_phase == PHASE_FOLDED)
                yaw2_target = config.yaw2_tuck;
            else if (fold_phase == UNFOLD_YAW2)
                yaw2_target = 0.0f;

            const float new_yaw2_ref = std::clamp(ramp(yaw2.ref, yaw2_target, config.yaw2_speed * dt),
                                                  config.yaw2_soft_min, config.yaw2_soft_max);
            // 同步平移头部世界目标，使大轴世界目标 yaw1.ref 不随 yaw2 斜坡漂移
            yaw.ref += new_yaw2_ref - float(yaw2.ref);
            yaw2.ref = new_yaw2_ref;
            yaw1.ref = yaw.ref - yaw2.ref;

            const float rel_speed_ref = yaw2_angle_pid.calculate(dt, Angle(yaw2.ref - yaw2.measure));
            float output = yaw2_speed_pid.calculate(dt, rel_speed_ref - motor.yaw2.speed);
            if ((yaw2.measure <= config.yaw2_soft_min && output < 0) ||
                (yaw2.measure >= config.yaw2_soft_max && output > 0)) {
                output = 0;
                yaw2_speed_pid.track(output);
            }
            motor.yaw2.set_output(output);
        } else {
            motor.yaw2.set_output(0);
        }
    }

    // 大 yaw：自身世界角外环 + 自身世界角速度内环，将小 yaw 拉回目标位；底盘转动直接反映在反馈中
    if (is_yaw_loop) {
        const float yaw1_err = plan_angle_error(Angle(yaw1.ref - yaw1.world_measure), config.yaw1_angle_pid_config, config.yaw_max_accel);
        yaw1.speed_ref = yaw1_angle_pid.calculate(dt, yaw1_err) + yaw1_speed_ff;
        yaw1.speed_measure = yaw.speed_measure - motor.yaw2.speed;
        motor.yaw1.set_output(yaw1_speed_pid.calculate(dt, yaw1.speed_ref - yaw1.speed_measure));
        yaw1_speed_pid.track(motor.yaw1.torque_ref);
    } else {
        motor.yaw1.set_output(0);
    }

    // pitch2：折叠到位态直接以独立编码器串级 PID 闭 pitch2_fold_ecd（无斜坡、无限位、不受 IMU 影响）；
    // 战斗态保留 [pitch_min, pitch_max] 编码器软限位；过渡态走 IMU 双环斜坡回世界 0°，故障态保持当前俯仰
    if (is_folded) {
        pitch_angle_pid.clear();
        pitch_speed_pid.clear();
        pitch.ecd_ref = config.pitch2_fold_ecd;
        if (is_pitch_loop) {
            pitch.speed_ref = pitch2_fold_angle_pid.calculate(dt, Angle(pitch.ecd_ref - pitch.ecd_measure));
            motor.pitch2.set_output(pitch2_fold_speed_pid.calculate(dt, pitch.speed_ref - pitch.speed_measure));
            pitch2_fold_speed_pid.track(motor.pitch2.torque_ref);
        } else {
            motor.pitch2.set_output(0);
        }
        pitch.ref = pitch.ecd_ref + pitch.imu_minus_ecd;
    } else {
        pitch2_fold_angle_pid.clear();
        pitch2_fold_speed_pid.clear();
        bool is_pitch2_outward_limit = false;
        if (is_combat) {
            pitch.ecd_ref = pitch.ref - pitch.imu_minus_ecd;
            const float raw_ecd_ref = float(pitch.ecd_ref);
            const float clamped_ecd = std::clamp(raw_ecd_ref, config.pitch_min, config.pitch_max);
            is_pitch2_outward_limit = (raw_ecd_ref <= config.pitch_min && pitch_speed < 0) ||
                                      (raw_ecd_ref >= config.pitch_max && pitch_speed > 0);
            pitch.ecd_ref = clamped_ecd;
            // 先回写限位后的世界目标，确保外环误差与下一周期扫描端点均已限幅
            pitch.ref = pitch.ecd_ref + pitch.imu_minus_ecd;
        } else if (fold_phase != PHASE_FAULT) {
            pitch.ref = ramp(pitch.ref, 0.0f, config.pitch_level_speed * dt);
            pitch.ecd_ref = pitch.ref - pitch.imu_minus_ecd;
        } else {
            pitch.ecd_ref = pitch.ref - pitch.imu_minus_ecd;
        }

        if (is_pitch_loop) {
            const float err = plan_angle_error(Angle(pitch.ref - pitch.measure), config.pitch_angle_pid_config, config.pitch_max_accel);
            const float speed_ff = (is_combat && !is_pitch2_outward_limit) ? pitch_speed : 0;
            pitch.speed_ref = pitch_angle_pid.calculate(dt, err) + speed_ff;
            float output = pitch_speed_pid.calculate(dt, pitch.speed_ref - pitch.speed_measure);
            if (is_combat &&
                ((pitch.ecd_measure <= config.pitch_min && output < 0) ||
                 (pitch.ecd_measure >= config.pitch_max && output > 0))) {
                output = 0;
                pitch_speed_pid.track(output);
            }
            const float gravity = gravity_output(config.pitch2_gravity, pitch.measure);
            motor.pitch2.set_output(output + gravity);
            pitch_speed_pid.track(motor.pitch2.torque_ref - gravity);
        } else {
            motor.pitch2.set_output(0);
        }
    }
}

float GimbalFold::ramp(const float current, const float target, const float max_step) {
    if (max_step <= 0)
        return current;
    return current + std::clamp(target - current, -max_step, max_step);
}

float GimbalFold::plan_angle_error(const float err, const Pid::Config* const pid_config, const float max_accel) {
    if (!std::isfinite(max_accel) || pid_config == nullptr || pid_config->kp <= 0)
        return err;
    if (max_accel <= 0)
        return 0;

    // 超过线性区阈值 e0 = a_max / kp² 后切换为恒减速度平方根曲线，使 kp·e_eq = ±√(2·a_max·(|e| − e0/2))
    const float e0 = max_accel / (pid_config->kp * pid_config->kp);
    const float abs_err = std::fabs(err);
    if (abs_err <= e0)
        return err;
    return std::copysign(std::sqrt(e0 * (2 * abs_err - e0)), err);
}

float GimbalFold::gravity_output(const Gravity& gravity, const float angle) {
    return gravity.torque * std::cos(angle + gravity.phase);
}
