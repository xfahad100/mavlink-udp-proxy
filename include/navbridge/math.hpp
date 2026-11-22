#pragma once
#include "wire.hpp"

namespace navbridge {
constexpr double pi = 3.14159265358979323846;
inline double wrap(double x) { return std::atan2(std::sin(x), std::cos(x)); }
inline Vec add(const Vec &a, const Vec &b) { return {{a[0] + b[0], a[1] + b[1], a[2] + b[2]}}; }
inline Vec sub(const Vec &a, const Vec &b) { return {{a[0] - b[0], a[1] - b[1], a[2] - b[2]}}; }
inline Vec scale(const Vec &a, double s) { return {{a[0] * s, a[1] * s, a[2] * s}}; }
inline double norm(const Vec &a) { return std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }
inline Vec cross(const Vec &a, const Vec &b) {
    return {{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}};
}
inline Quat conjugate(const Quat &q) { return {{q[0], -q[1], -q[2], -q[3]}}; }
inline Quat multiply(const Quat &a, const Quat &b) {
    return {{a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
             a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
             a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
             a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]}};
}
inline Quat normalize(Quat q) {
    double s = 0;
    for (double x : q)
        s += x * x;
    if (!std::isfinite(s) || s < 1e-12)
        throw std::runtime_error("invalid quaternion");
    for (double &x : q)
        x /= std::sqrt(s);
    return q;
}
inline Vec rotate(const Quat &q, const Vec &v) {
    const Quat r = multiply(multiply(q, {{0, v[0], v[1], v[2]}}), conjugate(q));
    return {{r[1], r[2], r[3]}};
}
inline Quat yaw_quat(double a) { return {{std::cos(a / 2), 0, 0, std::sin(a / 2)}}; }
inline double yaw(const Quat &q) {
    return std::atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
}
inline double angle(const Quat &a, const Quat &b) {
    auto q = multiply(conjugate(a), b);
    return 2 * std::acos(std::min(1.0, std::abs(q[0])));
}
inline Quat slerp(Quat a, Quat b, double u) {
    double d = 0;
    for (int i = 0; i < 4; ++i)
        d += a[i] * b[i];
    if (d < 0) {
        d = -d;
        for (double &x : b)
            x = -x;
    }
    Quat q;
    if (d > 0.9995) {
        for (int i = 0; i < 4; ++i)
            q[i] = a[i] + u * (b[i] - a[i]);
        return normalize(q);
    }
    double t = std::acos(std::min(1.0, d));
    for (int i = 0; i < 4; ++i)
        q[i] = (std::sin((1 - u) * t) * a[i] + std::sin(u * t) * b[i]) / std::sin(t);
    return normalize(q);
}
inline Cov rotate_cov(const Quat &q, const Cov &c) {
    if (std::isnan(c[0]))
        return unknown_cov();
    double r[3][3];
    for (int j = 0; j < 3; ++j) {
        Vec e{{0, 0, 0}};
        e[j] = 1;
        auto col = rotate(q, e);
        for (int i = 0; i < 3; ++i)
            r[i][j] = col[i];
    }
    Cov out{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k)
                for (int l = 0; l < 3; ++l)
                    out[i * 3 + j] += r[i][k] * c[k * 3 + l] * r[j][l];
    return out;
}
struct Transform {
    Quat nav_from_world{{0, 1, 0, 0}}; // proper 180-degree X rotation: W z-up -> N z-down
    Quat body_from_imu{{1, 0, 0, 0}};  // MUST be measured; never inferred from the camera name
    Vec translation{{0, 0, 0}}, imu_in_body{{0, 0, 0}};
    Pose apply(const Pose &in) const {
        Pose out = in;
        out.q = normalize(multiply(multiply(nav_from_world, in.q), conjugate(body_from_imu)));
        out.omega = rotate(body_from_imu, in.omega); // MAVLink child/body rates
        out.p = sub(add(rotate(nav_from_world, in.p), translation), rotate(out.q, imu_in_body));
        const Vec v_nav =
            sub(rotate(nav_from_world, in.v), rotate(out.q, cross(out.omega, imu_in_body)));
        out.v = rotate(conjugate(out.q), v_nav); // ODOMETRY velocity is BODY_FRD
        // No estimator covariance is invented. A nonzero lever arm requires joint
        // cross-covariances not supplied by VINS: mark the corresponding blocks
        // unknown.
        out.position_cov =
            norm(imu_in_body) > 1e-12 ? unknown_cov() : rotate_cov(nav_from_world, in.position_cov);
        out.attitude_cov = rotate_cov(nav_from_world, in.attitude_cov);
        out.velocity_cov =
            norm(imu_in_body) > 1e-12
                ? unknown_cov()
                : rotate_cov(conjugate(out.q), rotate_cov(nav_from_world, in.velocity_cov));
        return out;
    }
};
inline double median(std::vector<double> v) {
    if (v.empty())
        throw std::runtime_error("empty median");
    std::sort(v.begin(), v.end());
    size_t n = v.size();
    return n % 2 ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2;
}
inline double circular_mean(const std::vector<double> &v) {
    double x = 0, y = 0;
    for (double a : v) {
        x += std::cos(a);
        y += std::sin(a);
    }
    if (std::hypot(x, y) < 1e-9)
        throw std::runtime_error("ambiguous circular mean");
    return std::atan2(y, x);
}
} // namespace navbridge
