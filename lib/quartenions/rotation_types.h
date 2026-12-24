#pragma once

#include <array>
#include <cmath>
#include <cstdint>

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    Vec3() = default;
    Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
};

struct Euler {
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;

    Euler() = default;
    Euler(double r_, double p_, double y_) : roll(r_), pitch(p_), yaw(y_) {}
};

struct Quat {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    Quat() = default;
    Quat(double w_, double x_, double y_, double z_) : w(w_), x(x_), y(y_), z(z_) {}

    Quat normalized() const {
        double n = std::sqrt(w * w + x * x + y * y + z * z);
        if (n < 1e-12) return Quat(1.0, 0.0, 0.0, 0.0);
        return Quat(w / n, x / n, y / n, z / n);
    }
};

struct Mat3 {
    std::array<std::array<double, 3>, 3> m{{
        {{1.0, 0.0, 0.0}},
        {{0.0, 1.0, 0.0}},
        {{0.0, 0.0, 1.0}},
    }};
};

struct ImuSample {
    Vec3 gyro_rad_s;
    Vec3 accel_m_s2;
};