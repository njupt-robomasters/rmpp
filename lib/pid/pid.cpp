#include "pid.hpp"
#include "math/filter.hpp"
#include <algorithm>
#include <cmath>

Pid::Pid(const Config* config)
    : config(config) {}

float Pid::calculate(const float dt, const float err, const std::optional<float> derr) {
    if (config == nullptr || !(dt > 0) || !std::isfinite(dt) || !std::isfinite(err))
        return 0;

    const auto& [kp, ki, kd, ff, max_i, max_out, err_fc, d_fc] = *config;
    const float safe_max_i = std::max(0.0f, max_i);
    const float safe_max_out = std::max(0.0f, max_out);

    // 输入低通
    this->err = lowpass(this->err, err, err_fc, dt);

    // P、I、D，微分项单独低通；首帧没有上次误差，不差分
    p_out = kp * this->err;
    i_out = std::clamp(i_out + ki * this->err * dt, -safe_max_i, safe_max_i);
    float d = 0;
    if (derr.has_value() && std::isfinite(derr.value()))
        d = kd * derr.value();
    else if (has_last_err)
        d = kd * (this->err - last_err) / dt;
    d_out = lowpass(d_out, d, d_fc, dt);
    last_err = this->err;
    has_last_err = true;

    // 输出限幅与外部限幅同样回算积分
    out = p_out + i_out + d_out + ff;
    if (std::fabs(out) > safe_max_out)
        track(std::clamp(out, -safe_max_out, safe_max_out));

    return out;
}

void Pid::track(const float actual) {
    if (config == nullptr || !std::isfinite(actual))
        return;

    // 积分回算为 actual - P - D - ff；只向零收缩，避免大误差时反向累积拖慢响应
    const float i = actual - (p_out + d_out + config->ff);
    i_out = std::clamp(i, std::min(0.0f, i_out), std::max(0.0f, i_out));
    out = actual;
}

void Pid::clear() {
    err = last_err = 0;
    has_last_err = false;
    out = p_out = i_out = d_out = 0;
}
