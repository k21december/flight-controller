#include "fc/kalman.hpp"

namespace fc {

PositionKalman::PositionKalman() : init_(false), rejected_(0) {
    for (int i = 0; i < 6; ++i) {
        x_[i] = 0.f;
    }
}

void PositionKalman::reset() {
    init_ = false;
    rejected_ = 0;
    for (int i = 0; i < 6; ++i) {
        x_[i] = 0.f;
    }
    P_ = Mat<6, 6>();
}

void PositionKalman::initialize(const Vec3& position_ned, const KalmanConfig& cfg) {
    for (int i = 0; i < 6; ++i) {
        x_[i] = 0.f;
    }
    x_[0] = position_ned.x;
    x_[1] = position_ned.y;
    x_[2] = position_ned.z;
    P_ = Mat<6, 6>();
    P_(0, 0) = cfg.r_horiz;
    P_(1, 1) = cfg.r_horiz;
    P_(2, 2) = cfg.r_vert;
    P_(3, 3) = cfg.p0_vel;
    P_(4, 4) = cfg.p0_vel;
    P_(5, 5) = cfg.p0_vel;
    init_ = true;
}

void PositionKalman::setState(const Vec3& position, const Vec3& velocity) {
    x_[0] = position.x;
    x_[1] = position.y;
    x_[2] = position.z;
    x_[3] = velocity.x;
    x_[4] = velocity.y;
    x_[5] = velocity.z;
    init_ = true;
}

void PositionKalman::setCovarianceDiag(float position_var, float velocity_var) {
    P_ = Mat<6, 6>();
    for (int i = 0; i < 3; ++i) {
        P_(i, i) = position_var;
        P_(i + 3, i + 3) = velocity_var;
    }
}

Vec3 PositionKalman::position() const { return Vec3(x_[0], x_[1], x_[2]); }

Vec3 PositionKalman::velocity() const { return Vec3(x_[3], x_[4], x_[5]); }

float PositionKalman::trace() const {
    float t = 0.f;
    for (int i = 0; i < 6; ++i) {
        t += P_(i, i);
    }
    return t;
}

bool PositionKalman::symmetric(float eps) const {
    for (int i = 0; i < 6; ++i) {
        for (int j = i + 1; j < 6; ++j) {
            if (std::fabs(P_(i, j) - P_(j, i)) > eps) {
                return false;
            }
        }
    }
    return true;
}

void PositionKalman::predict(const Vec3& specific_force_ned, float dt, const KalmanConfig& cfg) {
    if (!init_ || !(dt > 0.f) || dt > 1.0f) {
        return;
    }
    Vec3 a = specific_force_ned + Vec3(0.f, 0.f, kGravity);
    float dt2 = dt * dt;
    x_[0] += x_[3] * dt + 0.5f * a.x * dt2;
    x_[1] += x_[4] * dt + 0.5f * a.y * dt2;
    x_[2] += x_[5] * dt + 0.5f * a.z * dt2;
    x_[3] += a.x * dt;
    x_[4] += a.y * dt;
    x_[5] += a.z * dt;

    Mat<6, 6> F = identity<6>();
    F(0, 3) = dt;
    F(1, 4) = dt;
    F(2, 5) = dt;
    Mat<6, 6> FP = mul(F, P_);
    P_ = mul(FP, transpose(F));

    // Discrete white-noise-on-acceleration model. q_accel is a PSD (m^2/s^3).
    float q = cfg.q_accel;
    float qpp = q * dt2 * dt / 3.f;
    float qpv = q * dt2 / 2.f;
    float qvv = q * dt;
    for (int i = 0; i < 3; ++i) {
        P_(i, i) += qpp;
        P_(i, i + 3) += qpv;
        P_(i + 3, i) += qpv;
        P_(i + 3, i + 3) += qvv;
    }
}

bool PositionKalman::updateGps(const Vec3& position_ned, const KalmanConfig& cfg) {
    if (!init_) {
        return false;
    }
    float y[3] = {position_ned.x - x_[0], position_ned.y - x_[1], position_ned.z - x_[2]};

    Mat<3, 6> H;
    H(0, 0) = 1.f;
    H(1, 1) = 1.f;
    H(2, 2) = 1.f;
    Mat<6, 3> Ht = transpose(H);

    Mat<3, 3> R;
    R(0, 0) = cfg.r_horiz;
    R(1, 1) = cfg.r_horiz;
    R(2, 2) = cfg.r_vert;

    Mat<3, 3> S = add(mul(mul(H, P_), Ht), R);
    Mat<3, 3> Sinv;
    if (!invert3(S, Sinv)) {
        ++rejected_;
        return false;
    }
    float sy[3] = {0.f, 0.f, 0.f};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            sy[i] += Sinv(i, j) * y[j];
        }
    }
    float maha = y[0] * sy[0] + y[1] * sy[1] + y[2] * sy[2];
    if (maha > cfg.gate) {
        ++rejected_;
        return false;
    }

    Mat<6, 3> PHt = mul(P_, Ht);
    Mat<6, 3> K = mul(PHt, Sinv);
    for (int i = 0; i < 6; ++i) {
        for (int j = 0; j < 3; ++j) {
            x_[i] += K(i, j) * y[j];
        }
    }

    Mat<6, 6> KH = mul(K, H);
    Mat<6, 6> IKH = sub(identity<6>(), KH);
    Mat<6, 6> Pold = P_;
    Mat<6, 6> term1 = mul(mul(IKH, Pold), transpose(IKH));
    Mat<6, 6> term2 = mul(mul(K, R), transpose(K));
    P_ = add(term1, term2);
    for (int i = 0; i < 6; ++i) {
        for (int j = i + 1; j < 6; ++j) {
            float s = 0.5f * (P_(i, j) + P_(j, i));
            P_(i, j) = s;
            P_(j, i) = s;
        }
    }
    return true;
}

}  // namespace fc
