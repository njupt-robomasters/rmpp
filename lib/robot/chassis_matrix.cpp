#include "chassis_matrix.hpp"
#include "math/filter.hpp"
#include <algorithm>
#include <cmath>

ChassisMatrix::ChassisMatrix(const std::array<Motor*, 4>& wheel, const Config& config)
    : wheel{wheel[0], wheel[1], wheel[2], wheel[3]},
      config(config),
      j(Eigen::Map<const Eigen::Matrix<float, 4, 3, Eigen::RowMajor>>(config.kinematics[0])),
      j_pinv((j.transpose() * j).inverse() * j.transpose()),
      // 列满秩，左伪逆 (JᵀJ)⁻¹Jᵀ
      follow_pid(config.follow_pid_config) {}

void ChassisMatrix::set_enable(const bool is_enable) {
    this->is_enable = is_enable;
    for (Motor* wheel : this->wheel)
        wheel->set_enable(is_enable);
}

void ChassisMatrix::set_mode(const Mode mode) {
    this->mode = mode;
}

void ChassisMatrix::set_speed(const float vx, const float vy, const float wr) {
    this->vx.ref = vx;
    this->vy.ref = vy;
    this->wr.input = wr;
}

void ChassisMatrix::set_reserve_wr(const float reserve_wr) {
    this->reserve_wr = reserve_wr;
}

void ChassisMatrix::set_gimbal_yaw(const Angle gimbal_yaw) {
    this->gimbal_yaw = gimbal_yaw;
}

void ChassisMatrix::set_power_ref(const float power_ref) {
    this->power_ref = power_ref;
}

Vector3f ChassisMatrix::forward_speed(const Vector4f& v) const {
    // 离线轮不提供约束，仅用在线轮最小二乘求解三自由度速度
    Matrix3f normal = Matrix3f::Zero();
    Vector3f rhs = Vector3f::Zero();
    for (int i = 0; i < 4; i++) {
        if (!wheel[i]->is_connect)
            continue;
        const Vector3f row = j.row(i);
        normal += row * row.transpose();
        rhs += row * v[i];
    }
    const Eigen::LDLT<Matrix3f> solver(normal);
    if (solver.info() != Eigen::Success || solver.vectorD().minCoeff() <= 1e-5f * std::max(1.0f, normal.trace()))
        return Vector3f::Constant(NAN);
    return solver.solve(rhs);
}

Vector4f ChassisMatrix::backward_speed(const Vector3f& v) const {
    return j * v;
}

Vector3f ChassisMatrix::forward_force(const Vector4f& f) const {
    return j.transpose() * f;
}

Vector4f ChassisMatrix::backward_force(const Vector3f& f) const {
    return j_pinv.transpose() * f;
}

void ChassisMatrix::update() {
    const float dt = std::clamp(update_timer.restart(), 0.0001f, 0.01f);

    // 离线检测与速度正解，缺失轮不参与解算；约束不足时反馈为 NaN
    Vector4f v;
    for (int i = 0; i < 4; i++) {
        wheel[i]->update();
        v[i] = wheel[i]->speed * config.wheel_radius;
    }
    const Vector3f measure = rotate(forward_speed(v), -gimbal_yaw);
    vx.measure = measure.x();
    vy.measure = measure.y();
    vz.measure = measure.z();
    wr.measure = vz.measure / config.chassis_radius;

    // 轮电机功率估计供 SWD 与超电实测对照
    power.estimate = MotorPower::estimate(wheel, config.wheel_resistance);

    // 旋转：跟随模式按云台偏角闭环并叠加用户旋转输入，其余模式只取用户输入；不跟随时清空跟随 PID
    if (is_enable && mode == FOLLOW_MODE) {
        wr.ref = follow_pid.calculate(dt, gimbal_yaw) + wr.input;
    } else {
        follow_pid.clear();
        wr.ref = is_enable ? wr.input : 0;
    }
    vz.ref = wr.ref * config.chassis_radius;

    control(dt);
}

ChassisMatrixSpeed::ChassisMatrixSpeed(const std::array<Motor*, 4>& wheel, const Config& config)
    : ChassisMatrix(wheel, config),
      wheel_pid{Pid(config.speed_pid_config), Pid(config.speed_pid_config), Pid(config.speed_pid_config), Pid(config.speed_pid_config)} {}

void ChassisMatrixSpeed::control(const float dt) {
    // 失能时清空 PID，电机已失能
    if (!is_enable) {
        for (Pid& pid : wheel_pid)
            pid.clear();
        return;
    }

    // 速度逆解与轮速 PID，离线轮清空 PID 并输出零
    const Vector4f v = backward_speed(rotate({vx.ref, vy.ref, vz.ref}, gimbal_yaw));
    Vector4f current;
    for (int i = 0; i < 4; i++) {
        if (wheel[i]->is_connect) {
            current[i] = wheel_pid[i].calculate(dt, v[i] / config.wheel_radius - wheel[i]->speed);
        } else {
            wheel_pid[i].clear();
            current[i] = 0;
        }
    }

    // 旋转分量：电流按力正解取 z，再单独力逆解；互相对抗的内力归平移
    Vector4f current_z = backward_force({0, 0, forward_force(current).z()});
    for (int i = 0; i < 4; i++) {
        if (!wheel[i]->is_connect)
            current_z[i] = 0;
    }
    const bool is_spin = std::fabs(wr.measure) > reserve_wr && std::fabs(wr.ref) > reserve_wr;
    power.gain = MotorPower::limit_current(wheel, config.wheel_resistance, current - current_z, current_z, is_spin, power_ref);

    // 轮速 PID 跟踪功率衰减与电机限幅后的实际电流
    for (int i = 0; i < 4; i++) {
        if (wheel[i]->is_connect)
            wheel_pid[i].track(wheel[i]->current_ref);
    }
}

ChassisMatrixTorque::ChassisMatrixTorque(const std::array<Motor*, 4>& wheel, const Config& config)
    : ChassisMatrix(wheel, config),
      vx_pid(config.speed_pid_config),
      vy_pid(config.speed_pid_config),
      vz_pid(config.speed_pid_config) {}

void ChassisMatrixTorque::control(const float dt) {
    // 总牵引力需要全部轮的反馈，缺失时标为未知
    Vector4f f;
    for (int i = 0; i < 4; i++)
        f[i] = wheel[i]->is_connect ? wheel[i]->torque / config.wheel_radius : NAN;
    const Vector3f measure = rotate(forward_force(f), -gimbal_yaw);
    fx.measure = measure.x();
    fy.measure = measure.y();
    fz.measure = measure.z();

    // 失能或速度未知时清空 PID 与零空间滤波状态，并关闭轮输出
    if (!is_enable || !std::isfinite(vx.measure) || !std::isfinite(vy.measure) || !std::isfinite(vz.measure)) {
        vx_pid.clear();
        vy_pid.clear();
        vz_pid.clear();
        v_null.setZero();
        fx.ref = fy.ref = fz.ref = 0;
        for (Motor* drive : wheel)
            drive->set_current(0);
        return;
    }

    // 底盘系速度 PID，避免云台扫描旋转系引入积分相位滞后
    const Vector3f v_ref = rotate({vx.ref, vy.ref, vz.ref}, gimbal_yaw);
    const Vector3f v_measure = rotate({vx.measure, vy.measure, vz.measure}, gimbal_yaw);
    const Vector3f f_cmd(
        vx_pid.calculate(dt, v_ref.x() - v_measure.x()),
        vy_pid.calculate(dt, v_ref.y() - v_measure.y()),
        vz_pid.calculate(dt, v_ref.z() - v_measure.z()));

    // 运动学零空间电子差速锁：四轮在线时对空转偏差低通阻尼，零净合力向抓地轮转移牵引力
    Vector4f v;
    bool all_connect = true;
    for (int i = 0; i < 4; i++) {
        v[i] = wheel[i]->speed * config.wheel_radius;
        all_connect &= wheel[i]->is_connect;
    }
    if (all_connect) {
        const Vector4f raw = v - backward_speed(v_measure);
        for (int i = 0; i < 4; i++)
            v_null[i] = lowpass(v_null[i], raw[i], NULLSPACE_FC, dt);
    } else {
        v_null.setZero();
    }
    const Vector4f f_null = -NULLSPACE_DAMPING * v_null;

    // 平移（含零空间内力）与旋转分别换算轮电流；离线轮输出零
    const Vector4f f_xy = backward_force({f_cmd.x(), f_cmd.y(), 0}) + f_null;
    const Vector4f f_z = backward_force({0, 0, f_cmd.z()});
    Vector4f current_xy, current_z;
    for (int i = 0; i < 4; i++) {
        const auto& drive = *wheel[i];
        const float k = wheel[i]->is_connect ? config.wheel_radius * drive.config.max_current / drive.config.max_torque : 0.0f;
        current_xy[i] = f_xy[i] * k;
        current_z[i] = f_z[i] * k;
    }

    // 功率限制前按电机额定电流等比预缩，消除超限虚假铜耗与单轮非对称截断
    const bool is_spin = std::fabs(wr.measure) > reserve_wr && std::fabs(wr.ref) > reserve_wr;
    if (is_spin) {
        float xy_peak = 1;
        for (int i = 0; i < 4; i++) {
            if (wheel[i]->is_connect && wheel[i]->config.max_current > 0)
                xy_peak = std::max(xy_peak, std::fabs(current_xy[i]) / wheel[i]->config.max_current);
        }
        current_xy /= xy_peak;

        float z_scale = 1;
        for (int i = 0; i < 4; i++) {
            const float iz = std::fabs(current_z[i]);
            if (!wheel[i]->is_connect || !(iz > 0))
                continue;
            const float headroom = std::max(0.0f, wheel[i]->config.max_current - (current_z[i] > 0 ? current_xy[i] : -current_xy[i]));
            z_scale = std::min(z_scale, headroom / iz);
        }
        current_z *= z_scale;
    } else {
        float peak = 1;
        for (int i = 0; i < 4; i++) {
            if (wheel[i]->is_connect && wheel[i]->config.max_current > 0)
                peak = std::max(peak, std::fabs(current_xy[i] + current_z[i]) / wheel[i]->config.max_current);
        }
        current_xy /= peak;
        current_z /= peak;
    }
    power.gain = MotorPower::limit_current(wheel, config.wheel_resistance, current_xy, current_z, is_spin, power_ref);

    // 实际输出力在底盘系供速度 PID 跟踪，并换回云台系供观察
    Vector4f f_out;
    for (int i = 0; i < 4; i++)
        f_out[i] = wheel[i]->torque_ref / config.wheel_radius;
    const Vector3f out_base = forward_force(f_out);
    vx_pid.track(out_base.x());
    vy_pid.track(out_base.y());
    vz_pid.track(out_base.z());
    const Vector3f out = rotate(out_base, -gimbal_yaw);
    fx.ref = out.x();
    fy.ref = out.y();
    fz.ref = out.z();
}
