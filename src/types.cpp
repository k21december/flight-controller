#include "fc/types.hpp"

namespace fc {

Quat operator*(const Quat& a, const Quat& b) {
    Quat r;
    r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
    r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
    r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
    return r;
}

Vec3 Quat::rotate(const Vec3& v) const {
    Quat p(0.f, v.x, v.y, v.z);
    Quat r = (*this) * p * conjugate();
    return Vec3(r.x, r.y, r.z);
}

void Quat::integrateRate(const Vec3& omega_rad_s, float dt) {
    float wnorm = norm(omega_rad_s);
    float half = 0.5f * wnorm * dt;
    Quat dq;
    if (wnorm < 1e-8f) {
        dq = Quat(1.f, omega_rad_s.x * dt * 0.5f, omega_rad_s.y * dt * 0.5f, omega_rad_s.z * dt * 0.5f);
    } else {
        float s = std::sin(half) / wnorm;
        dq = Quat(std::cos(half), omega_rad_s.x * s, omega_rad_s.y * s, omega_rad_s.z * s);
    }
    *this = (*this) * dq;
    normalize();
}

Quat quatFromEuler(float roll, float pitch, float yaw) {
    float cr = std::cos(roll * 0.5f);
    float sr = std::sin(roll * 0.5f);
    float cp = std::cos(pitch * 0.5f);
    float sp = std::sin(pitch * 0.5f);
    float cy = std::cos(yaw * 0.5f);
    float sy = std::sin(yaw * 0.5f);
    Quat q;
    q.w = cr * cp * cy + sr * sp * sy;
    q.x = sr * cp * cy - cr * sp * sy;
    q.y = cr * sp * cy + sr * cp * sy;
    q.z = cr * cp * sy - sr * sp * cy;
    q.normalize();
    return q;
}

void eulerFromQuat(const Quat& q, float& roll, float& pitch, float& yaw) {
    float sinr = 2.f * (q.w * q.x + q.y * q.z);
    float cosr = 1.f - 2.f * (q.x * q.x + q.y * q.y);
    roll = std::atan2(sinr, cosr);

    float sinp = 2.f * (q.w * q.y - q.z * q.x);
    if (sinp > 1.f) {
        sinp = 1.f;
    } else if (sinp < -1.f) {
        sinp = -1.f;
    }
    pitch = std::asin(sinp);

    float siny = 2.f * (q.w * q.z + q.x * q.y);
    float cosy = 1.f - 2.f * (q.y * q.y + q.z * q.z);
    yaw = std::atan2(siny, cosy);
}

}  // namespace fc
