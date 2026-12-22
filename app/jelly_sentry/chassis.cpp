#include "chassis.hpp"
#include "app.hpp"
#include "gimbal.hpp"
#include "sentry.hpp"

void chassis_loop() {
    chassis.set_enable(vt13.is_enable);
    chassis.set_mode(ChassisMatrix::DETACH_MODE);
    chassis.set_gimbal_yaw(gimbal.yaw.ecd_measure);

    // 平移与旋转：自主模式走导航策略；人工模式清空目标，非展开态按 -yaw2 将遥控平移转至大 yaw 正前方
    if (is_sentry_active()) {
        sentry_chassis();
    } else {
        nav.clear_target();
        if (gimbal.fold_state != GimbalFold::UNFOLDED) {
            const auto [vx, vy] = rotate(vt13.vx, vt13.vy, -gimbal.yaw2.measure);
            chassis.set_speed(vx, vy, vt13.wr);
        } else {
            chassis.set_speed(vt13.vx, vt13.vy, vt13.wr);
        }
    }

    // 折叠故障：强制停底盘，待电机重连或故障冷却后自恢复
    if (gimbal.fold_state == GimbalFold::FAULT)
        chassis.set_speed(0, 0, 0);

    // 超级电容
    super_cap.set_enable(vt13.is_enable);
    super_cap.set_boost_enable(vt13.is_enable);
    super_cap.set_referee_limit(referee.robot_status.chassis_power_limit);
    super_cap.set_referee_energy(referee.power_heat_data.buffer_energy);
    super_cap.update();

    chassis.set_power_ref(super_cap.power_chassis_ref);
    chassis.update();
}
