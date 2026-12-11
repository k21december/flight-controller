#pragma once

#include <cmath>
#include <cstdint>

namespace fc {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kGravity = 9.80665f;

struct Vec3 {
    float x;
    float y;
    float z;

    Vec3() : x(0.f), y(0.f), z(0.f) {}
    Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

    float operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
    float& operator[](int i) { return i == 0 ? x : (i == 1 ? y : z); }
};

inline Vec3 operator+(const Vec3& a, const Vec3& b) { return Vec3(a.x + b.x, a.y + b.y, a.z + b.z); }
inline Vec3 operator-(const Vec3& a, const Vec3& b) { return Vec3(a.x - b.x, a.y - b.y, a.z - b.z); }
inline Vec3 operator-(const Vec3& a) { return Vec3(-a.x, -a.y, -a.z); }
inline Vec3 operator*(const Vec3& a, float s) { return Vec3(a.x * s, a.y * s, a.z * s); }
inline Vec3 operator*(float s, const Vec3& a) { return a * s; }
inline float dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return Vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
inline float norm(const Vec3& a) { return std::sqrt(dot(a, a)); }
inline Vec3 normalized(const Vec3& a) {
    float n = norm(a);
    if (n < 1e-8f) {
        return Vec3(0.f, 0.f, 0.f);
    }
    return a * (1.f / n);
}

struct Quat {
    float w;
    float x;
    float y;
    float z;

    Quat() : w(1.f), x(0.f), y(0.f), z(0.f) {}
    Quat(float w_, float x_, float y_, float z_) : w(w_), x(x_), y(y_), z(z_) {}

    Quat conjugate() const { return Quat(w, -x, -y, -z); }

    void normalize() {
        float n = std::sqrt(w * w + x * x + y * y + z * z);
        if (n < 1e-12f) {
            w = 1.f;
            x = y = z = 0.f;
            return;
        }
        float inv = 1.f / n;
        w *= inv;
        x *= inv;
        y *= inv;
        z *= inv;
        if (w < 0.f) {
            w = -w;
            x = -x;
            y = -y;
            z = -z;
        }
    }

    // Body-to-NED active rotation of a body-frame vector.
    Vec3 rotate(const Vec3& v) const;
    Vec3 rotateInverse(const Vec3& v) const { return conjugate().rotate(v); }

    // Body angular rate, rad/s. q_new = q ⊗ dq(ω dt).
    void integrateRate(const Vec3& omega_rad_s, float dt);
};

Quat operator*(const Quat& a, const Quat& b);

Quat quatFromEuler(float roll, float pitch, float yaw);
void eulerFromQuat(const Quat& q, float& roll, float& pitch, float& yaw);

inline float clampf(float v, float lo, float hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

inline float wrapPi(float a) {
    const float two = 2.f * kPi;
    a = std::fmod(a + kPi, two);
    if (a < 0.f) {
        a += two;
    }
    return a - kPi;
}

struct Lla {
    double lat_deg;
    double lon_deg;
    float alt_m;
    Lla() : lat_deg(0.0), lon_deg(0.0), alt_m(0.f) {}
    Lla(double lat, double lon, float alt) : lat_deg(lat), lon_deg(lon), alt_m(alt) {}
};

struct Ned {
    float n;
    float e;
    float d;
    Ned() : n(0.f), e(0.f), d(0.f) {}
    Ned(float n_, float e_, float d_) : n(n_), e(e_), d(d_) {}
    Vec3 vec() const { return Vec3(n, e, d); }
};

}  // namespace fc
