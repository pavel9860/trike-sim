// Vector, quaternion and matrix maths (double precision) shared by every simulation layer.
// Frames: NED = North, East, Down. Body = x forward, y right, z down. Quat q_nb rotates body vectors into NED.
#pragma once
#include <cmath>

namespace trike {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;    // [rad/deg]
constexpr double kG0 = 9.80665;         // standard gravity [m/s^2]
constexpr double kFt = 0.3048;          // [m/ft]
constexpr double kKt = 1852.0 / 3600.0; // [m/s per knot]

constexpr double sq(double x) { return x * x; }
constexpr double clamp(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }
constexpr double lerp(double a, double b, double t) { return a + (b - a) * t; }
constexpr double smoothstep(double e0, double e1, double x) {
    const double t = clamp((x - e0) / (e1 - e0), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}
// Wraps an angle to (-pi, pi].
inline double wrapPi(double a) {
    a = std::fmod(a, 2.0 * kPi);
    if (a > kPi) a -= 2.0 * kPi;
    else if (a <= -kPi) a += 2.0 * kPi;
    return a;
}

struct Vec3 {
    double x{0.0}, y{0.0}, z{0.0};
    constexpr Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    constexpr Vec3& operator-=(const Vec3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    constexpr Vec3& operator*=(double s) { x *= s; y *= s; z *= s; return *this; }
};
constexpr Vec3 operator+(const Vec3& a, const Vec3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
constexpr Vec3 operator-(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
constexpr Vec3 operator-(const Vec3& a) { return {-a.x, -a.y, -a.z}; }
constexpr Vec3 operator*(const Vec3& a, double s) { return {a.x * s, a.y * s, a.z * s}; }
constexpr Vec3 operator*(double s, const Vec3& a) { return a * s; }
constexpr Vec3 operator/(const Vec3& a, double s) { return {a.x / s, a.y / s, a.z / s}; }
constexpr double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
constexpr Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double norm(const Vec3& a) { return std::sqrt(dot(a, a)); }
// Unit vector; returns the zero vector unchanged.
inline Vec3 normalize(const Vec3& a) {
    const double n = norm(a);
    return n > 0.0 ? a / n : a;
}

// Row-major 3x3 matrix.
struct Mat3 {
    double m[9]{1, 0, 0, 0, 1, 0, 0, 0, 1};
    constexpr double operator()(int r, int c) const { return m[3 * r + c]; }
    constexpr double& operator()(int r, int c) { return m[3 * r + c]; }
    constexpr Mat3 transpose() const { return {{m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]}}; }
    constexpr double det() const {
        return m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6]) +
               m[2] * (m[3] * m[7] - m[4] * m[6]);
    }
    // Inverse by the adjugate; the caller guarantees a non-singular matrix.
    constexpr Mat3 inverse() const {
        const double d = 1.0 / det();
        return {{(m[4] * m[8] - m[5] * m[7]) * d, (m[2] * m[7] - m[1] * m[8]) * d, (m[1] * m[5] - m[2] * m[4]) * d,
                 (m[5] * m[6] - m[3] * m[8]) * d, (m[0] * m[8] - m[2] * m[6]) * d, (m[2] * m[3] - m[0] * m[5]) * d,
                 (m[3] * m[7] - m[4] * m[6]) * d, (m[1] * m[6] - m[0] * m[7]) * d, (m[0] * m[4] - m[1] * m[3]) * d}};
    }
};
constexpr Vec3 operator*(const Mat3& a, const Vec3& v) {
    return {a.m[0] * v.x + a.m[1] * v.y + a.m[2] * v.z, a.m[3] * v.x + a.m[4] * v.y + a.m[5] * v.z,
            a.m[6] * v.x + a.m[7] * v.y + a.m[8] * v.z};
}
constexpr Mat3 operator*(const Mat3& a, const Mat3& b) {
    Mat3 r{{0, 0, 0, 0, 0, 0, 0, 0, 0}};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k) r(i, j) += a(i, k) * b(k, j);
    return r;
}
constexpr Mat3 operator+(const Mat3& a, const Mat3& b) {
    Mat3 r{};
    for (int i = 0; i < 9; ++i) r.m[i] = a.m[i] + b.m[i];
    return r;
}
constexpr Mat3 operator*(const Mat3& a, double s) {
    Mat3 r{};
    for (int i = 0; i < 9; ++i) r.m[i] = a.m[i] * s;
    return r;
}

// Hamilton unit quaternion (w scalar). (a * b).rotate(v) == a.rotate(b.rotate(v)).
struct Quat {
    double w{1.0}, x{0.0}, y{0.0}, z{0.0};
    constexpr Quat conj() const { return {w, -x, -y, -z}; }
    Quat normalized() const {
        const double n = 1.0 / std::sqrt(w * w + x * x + y * y + z * z);
        return {w * n, x * n, y * n, z * n};
    }
    constexpr Vec3 rotate(const Vec3& v) const {
        const Vec3 u{x, y, z};
        const Vec3 t = cross(u, v) * 2.0;
        return v + t * w + cross(u, t);
    }
    constexpr Vec3 rotateInv(const Vec3& v) const { return conj().rotate(v); }
    constexpr Mat3 toMat3() const {
        return {{1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
                 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
                 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}};
    }
    // Aerospace yaw-pitch-roll (3-2-1): roll phi, pitch theta, yaw psi [rad].
    static Quat fromEuler(double phi, double theta, double psi) {
        const double cr = std::cos(0.5 * phi), sr = std::sin(0.5 * phi);
        const double cp = std::cos(0.5 * theta), sp = std::sin(0.5 * theta);
        const double cy = std::cos(0.5 * psi), sy = std::sin(0.5 * psi);
        return {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy};
    }
    // Returns {roll, pitch, yaw} [rad].
    Vec3 toEuler() const {
        return {std::atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
                std::asin(clamp(2 * (w * y - z * x), -1.0, 1.0)),
                std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))};
    }
    // Right-handed rotation by `angle` [rad] about `axis` (normalised here; a zero axis gives identity).
    static Quat fromAxisAngle(const Vec3& axis, double angle) {
        const Vec3 u = normalize(axis);
        if (dot(u, u) == 0.0) return {};
        const double s = std::sin(0.5 * angle);
        return {std::cos(0.5 * angle), u.x * s, u.y * s, u.z * s};
    }
};
constexpr Quat operator*(const Quat& a, const Quat& b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

}  // namespace trike
