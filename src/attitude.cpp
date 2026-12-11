#include "fc/attitude.hpp"

namespace fc {

AttitudeEstimator::AttitudeEstimator() : aligned_(false) {}

void AttitudeEstimator::reset() {
    q_ = Quat();
    aligned_ = false;
}

void AttitudeEstimator::alignFromAccel(const Vec3& accel_frd) {
    float n = norm(accel_frd);
    if (n < 1.f) {
        q_ = Quat();
        aligned_ = true;
        return;
    }
    // Specific force at rest is -g in body FRD when level: (0, 0, -g).
    Vec3 a = accel_frd * (1.f / n);
    float roll = std::atan2(-a.y, -a.z);
    float pitch = std::atan2(a.x, std::sqrt(a.y * a.y + a.z * a.z));
    q_ = quatFromEuler(roll, pitch, 0.f);
    aligned_ = true;
}

void AttitudeEstimator::update(const Vec3& gyro_frd, const Vec3& accel_frd, float dt,
                               const AttitudeConfig& cfg) {
    if (!(dt > 0.f)) {
        return;
    }
    if (!aligned_) {
        alignFromAccel(accel_frd);
    }
    Vec3 omega = gyro_frd;
    float n = norm(accel_frd);
    if (n > 2.f && std::fabs(n - kGravity) < cfg.accel_gate) {
        Vec3 meas = accel_frd * (1.f / n);
        Vec3 expected = q_.rotateInverse(Vec3(0.f, 0.f, -kGravity));
        float en = norm(expected);
        if (en > 1e-6f) {
            expected = expected * (1.f / en);
            Vec3 err = cross(meas, expected);
            omega = omega + err * cfg.accel_gain;
        }
    }
    q_.integrateRate(omega, dt);
}

Vec3 attitudeError(const Quat& q_est, const Quat& q_des) {
    Quat err = q_est.conjugate() * q_des;
    err.normalize();
    float sign = err.w < 0.f ? -1.f : 1.f;
    return Vec3(2.f * err.x * sign, 2.f * err.y * sign, 2.f * err.z * sign);
}

Quat desiredAttitude(const Vec3& a_cmd_ned, float yaw, float gravity) {
    Vec3 f(a_cmd_ned.x, a_cmd_ned.y, a_cmd_ned.z - gravity);
    if (norm(f) < 1e-3f) {
        f = Vec3(0.f, 0.f, -gravity);
    }
    Vec3 up = normalized(f);
    Vec3 z_b = -up;
    Vec3 x_h(std::cos(yaw), std::sin(yaw), 0.f);
    Vec3 x_b = x_h - z_b * dot(x_h, z_b);
    if (norm(x_b) < 1e-4f) {
        Vec3 fallback = cross(z_b, Vec3(0.f, 1.f, 0.f));
        if (norm(fallback) < 1e-4f) {
            fallback = cross(z_b, Vec3(1.f, 0.f, 0.f));
        }
        x_b = normalized(fallback);
    } else {
        x_b = normalized(x_b);
    }
    Vec3 y_b = cross(z_b, x_b);

    // Columns of R_nb are the body axes expressed in NED.
    float R[3][3] = {
        {x_b.x, y_b.x, z_b.x},
        {x_b.y, y_b.y, z_b.y},
        {x_b.z, y_b.z, z_b.z},
    };
    float trace = R[0][0] + R[1][1] + R[2][2];
    Quat q;
    if (trace > 0.f) {
        float s = std::sqrt(trace + 1.f) * 2.f;
        q.w = 0.25f * s;
        q.x = (R[2][1] - R[1][2]) / s;
        q.y = (R[0][2] - R[2][0]) / s;
        q.z = (R[1][0] - R[0][1]) / s;
    } else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) {
        float s = std::sqrt(1.f + R[0][0] - R[1][1] - R[2][2]) * 2.f;
        q.w = (R[2][1] - R[1][2]) / s;
        q.x = 0.25f * s;
        q.y = (R[0][1] + R[1][0]) / s;
        q.z = (R[0][2] + R[2][0]) / s;
    } else if (R[1][1] > R[2][2]) {
        float s = std::sqrt(1.f + R[1][1] - R[0][0] - R[2][2]) * 2.f;
        q.w = (R[0][2] - R[2][0]) / s;
        q.x = (R[0][1] + R[1][0]) / s;
        q.y = 0.25f * s;
        q.z = (R[1][2] + R[2][1]) / s;
    } else {
        float s = std::sqrt(1.f + R[2][2] - R[0][0] - R[1][1]) * 2.f;
        q.w = (R[1][0] - R[0][1]) / s;
        q.x = (R[0][2] + R[2][0]) / s;
        q.y = (R[1][2] + R[2][1]) / s;
        q.z = 0.25f * s;
    }
    q.normalize();
    return q;
}

}  // namespace fc
