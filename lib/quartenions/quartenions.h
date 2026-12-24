#pragma once

#include <Arduino.h>
#include <cmath>
#include <cstdint>
#include "rotation_types.h"

inline Quat euler_to_quat(const Euler& e) {
    double cr = std::cos(0.5 * e.roll),  sr = std::sin(0.5 * e.roll);
    double cp = std::cos(0.5 * e.pitch), sp = std::sin(0.5 * e.pitch);
    double cy = std::cos(0.5 * e.yaw),   sy = std::sin(0.5 * e.yaw);

    return Quat(
        cy * cp * cr + sy * sp * sr,
        cy * cp * sr - sy * sp * cr,
        cy * sp * cr + sy * cp * sr,
        sy * cp * cr - cy * sp * sr
    ).normalized();
}

inline Euler quat_to_euler(const Quat& q_in) {
    Quat q = q_in.normalized();

    double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
    double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
    double roll = std::atan2(sinr_cosp, cosr_cosp);

    double sinp = 2.0 * (q.w * q.y - q.z * q.x);
    double pitch = (std::abs(sinp) >= 1.0)
        ? std::copysign(1.5707963267948966, sinp)
        : std::asin(sinp);

    double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    double yaw = std::atan2(siny_cosp, cosy_cosp);

    return Euler(roll, pitch, yaw);
}

inline Quat integrate_quat(const Quat& q_in, const Vec3& omega_body, double dt) {
    Quat q = q_in.normalized();
    Quat omega_q(0.0, omega_body.x, omega_body.y, omega_body.z);

    auto mul = [](const Quat& a, const Quat& b) -> Quat {
        return Quat(
            a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
        );
    };

    Quat q_dot = mul(q, omega_q);
    return Quat(
        q.w + 0.5 * dt * q_dot.w,
        q.x + 0.5 * dt * q_dot.x,
        q.y + 0.5 * dt * q_dot.y,
        q.z + 0.5 * dt * q_dot.z
    ).normalized();
}

inline Euler accel_to_rp(const Vec3& a) {
    return Euler(
        std::atan2(a.y, a.z),
        std::atan2(-a.x, std::sqrt(a.y * a.y + a.z * a.z)),
        0.0
    );
}

inline Quat complementary_update(const Quat& q_prev, const ImuSample& imu, double dt, double alpha = 0.98) {
    Quat q_gyro = integrate_quat(q_prev, imu.gyro_rad_s, dt);
    Euler e_gyro = quat_to_euler(q_gyro);
    Euler e_acc  = accel_to_rp(imu.accel_m_s2);

    Euler e_fused(
        alpha * e_gyro.roll  + (1.0 - alpha) * e_acc.roll,
        alpha * e_gyro.pitch + (1.0 - alpha) * e_acc.pitch,
        e_gyro.yaw
    );
    return euler_to_quat(e_fused);
}

bool read_imu(ImuSample& out);
void calibrate_gyro(int samples = 500);

extern Quat q_est;
extern Vec3 gyro_bias;
extern uint32_t last_us;
extern const uint32_t DT_US;