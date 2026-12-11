#include "fc/ekf.hpp"

namespace fc {

namespace {

// Body-to-NED rotation matrix of a unit quaternion.
Mat<3, 3> rotationMatrix(const Quat& q) {
    Mat<3, 3> R;
    R(0, 0) = 1.f - 2.f * (q.y * q.y + q.z * q.z);
    R(0, 1) = 2.f * (q.x * q.y - q.w * q.z);
    R(0, 2) = 2.f * (q.x * q.z + q.w * q.y);
    R(1, 0) = 2.f * (q.x * q.y + q.w * q.z);
    R(1, 1) = 1.f - 2.f * (q.x * q.x + q.z * q.z);
    R(1, 2) = 2.f * (q.y * q.z - q.w * q.x);
    R(2, 0) = 2.f * (q.x * q.z - q.w * q.y);
    R(2, 1) = 2.f * (q.y * q.z + q.w * q.x);
    R(2, 2) = 1.f - 2.f * (q.x * q.x + q.y * q.y);
    return R;
}

// [v]x such that [v]x * u = v x u.
Mat<3, 3> skew(const Vec3& v) {
    Mat<3, 3> S;
    S(0, 1) = -v.z;
    S(0, 2) = v.y;
    S(1, 0) = v.z;
    S(1, 2) = -v.x;
    S(2, 0) = -v.y;
    S(2, 1) = v.x;
    return S;
}

void setBlock(Mat<kEkfN, kEkfN>& M, int r0, int c0, const Mat<3, 3>& B, float scale) {
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            M(r0 + i, c0 + j) += scale * B(i, j);
        }
    }
}

}  // namespace

void ekfPropagateNominal(EkfNominal& x, const Vec3& accel_frd, const Vec3& gyro_frd, float dt) {
    Vec3 a_ned = x.q.rotate(accel_frd - x.accel_bias) + Vec3(0.f, 0.f, kGravity);
    x.p = x.p + x.v * dt + a_ned * (0.5f * dt * dt);
    x.v = x.v + a_ned * dt;
    x.q.integrateRate(gyro_frd - x.gyro_bias, dt);
    // Biases are random walks: the nominal value is held.
}

void ekfTransition(const EkfNominal& x, const Vec3& accel_frd, const Vec3& gyro_frd, float dt,
                   Mat<kEkfN, kEkfN>& F) {
    const Vec3 a = accel_frd - x.accel_bias;
    const Vec3 w = gyro_frd - x.gyro_bias;
    const Mat<3, 3> R = rotationMatrix(x.q);
    const Mat<3, 3> RaX = mul(R, skew(a));
    const Mat<3, 3> I3 = identity<3>();

    F = identity<kEkfN>();
    setBlock(F, kIdxP, kIdxV, I3, dt);             // dp' = dv
    setBlock(F, kIdxV, kIdxTheta, RaX, -dt);       // dv' = -R[a]x dtheta ...
    setBlock(F, kIdxV, kIdxBa, R, -dt);            //       - R dba
    setBlock(F, kIdxTheta, kIdxTheta, skew(w), -dt);  // dtheta' = -[w]x dtheta ...
    setBlock(F, kIdxTheta, kIdxBg, I3, -dt);       //           - dbg
}

void ekfInject(EkfNominal& x, const float dx[kEkfN]) {
    x.p = x.p + Vec3(dx[kIdxP], dx[kIdxP + 1], dx[kIdxP + 2]);
    x.v = x.v + Vec3(dx[kIdxV], dx[kIdxV + 1], dx[kIdxV + 2]);
    // Small-angle quaternion; normalize() absorbs the second-order term.
    Quat dq(1.f, 0.5f * dx[kIdxTheta], 0.5f * dx[kIdxTheta + 1], 0.5f * dx[kIdxTheta + 2]);
    x.q = x.q * dq;
    x.q.normalize();
    x.accel_bias = x.accel_bias + Vec3(dx[kIdxBa], dx[kIdxBa + 1], dx[kIdxBa + 2]);
    x.gyro_bias = x.gyro_bias + Vec3(dx[kIdxBg], dx[kIdxBg + 1], dx[kIdxBg + 2]);
}

Quat tiltFromAccel(const Vec3& accel_frd) {
    float n = norm(accel_frd);
    if (n < 1.f) {
        return Quat();
    }
    // Specific force at rest, level, is (0, 0, -g) in body FRD.
    Vec3 a = accel_frd * (1.f / n);
    float roll = std::atan2(-a.y, -a.z);
    float pitch = std::atan2(a.x, std::sqrt(a.y * a.y + a.z * a.z));
    return quatFromEuler(roll, pitch, 0.f);
}

ErrorStateEkf::ErrorStateEkf() { reset(); }

void ErrorStateEkf::reset() {
    init_ = false;
    x_ = EkfNominal();
    rejected_ = 0;
    last_maha2_ = 0.f;
    P_ = Mat<kEkfN, kEkfN>();
}

void ErrorStateEkf::initialize(const Vec3& p, const Quat& q) {
    x_ = EkfNominal();
    x_.p = p;
    x_.q = q;
    x_.q.normalize();
    P_ = Mat<kEkfN, kEkfN>();
    const float sig[5] = {cfg_.sigma0_pos, cfg_.sigma0_vel, cfg_.sigma0_att, cfg_.sigma0_accel_bias,
                          cfg_.sigma0_gyro_bias};
    for (int b = 0; b < 5; ++b) {
        for (int i = 0; i < 3; ++i) {
            P_(3 * b + i, 3 * b + i) = sig[b] * sig[b];
        }
    }
    init_ = true;
}

void ErrorStateEkf::predict(const Vec3& accel_frd, const Vec3& gyro_frd, float dt) {
    if (!init_ || !(dt > 0.f) || dt > 0.1f) {
        return;
    }
    // F is linearized about the pre-step state, so build it before propagating.
    ekfTransition(x_, accel_frd, gyro_frd, dt, F_);
    ekfPropagateNominal(x_, accel_frd, gyro_frd, dt);

    // shortcut: dense 15x15 products (~6.8k MACs per step) ignore F's sparsity;
    // exploit the block structure if the ESP32 profile shows predict is the bottleneck.
    mulInto(tmp_, F_, P_);
    mulABtInto(P_, tmp_, F_);

    // Discrete Q: white noise density^2 * dt on dv, dtheta, and the bias random walks.
    // The accel noise is isotropic, so R*Qa*R^T = Qa.
    const float q_blocks[5] = {0.f, cfg_.accel_noise * cfg_.accel_noise * dt, cfg_.gyro_noise * cfg_.gyro_noise * dt,
                               cfg_.accel_bias_rw * cfg_.accel_bias_rw * dt,
                               cfg_.gyro_bias_rw * cfg_.gyro_bias_rw * dt};
    for (int b = 1; b < 5; ++b) {
        for (int i = 0; i < 3; ++i) {
            P_(3 * b + i, 3 * b + i) += q_blocks[b];
        }
    }
}

bool ErrorStateEkf::updatePosition(const Vec3& z_ned, float sigma_ne, float sigma_d) {
    if (!init_) {
        return false;
    }
    const float r[3] = {sigma_ne * sigma_ne, sigma_ne * sigma_ne, sigma_d * sigma_d};
    const float y[3] = {z_ned.x - x_.p.x, z_ned.y - x_.p.y, z_ned.z - x_.p.z};

    // H = [I3 0 ...], so H P H^T is the top-left block and P H^T the first three columns.
    Mat<3, 3> S;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            S(i, j) = P_(i, j);
        }
        S(i, i) += r[i];
    }
    Mat<3, 3> Sinv;
    if (!invert3(S, Sinv)) {
        ++rejected_;
        return false;
    }
    float maha2 = 0.f;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            maha2 += y[i] * Sinv(i, j) * y[j];
        }
    }
    last_maha2_ = maha2;
    if (maha2 > cfg_.gate_chi2) {
        ++rejected_;
        return false;
    }

    // K = P H^T S^-1
    for (int i = 0; i < kEkfN; ++i) {
        for (int j = 0; j < 3; ++j) {
            float s = 0.f;
            for (int k = 0; k < 3; ++k) {
                s += P_(i, k) * Sinv(k, j);
            }
            K_(i, j) = s;
        }
    }
    float dx[kEkfN];
    for (int i = 0; i < kEkfN; ++i) {
        dx[i] = K_(i, 0) * y[0] + K_(i, 1) * y[1] + K_(i, 2) * y[2];
    }

    // Joseph form: P = (I-KH) P (I-KH)^T + K R K^T. Stays PSD in float.
    F_ = identity<kEkfN>();
    for (int i = 0; i < kEkfN; ++i) {
        for (int j = 0; j < 3; ++j) {
            F_(i, j) -= K_(i, j);
        }
    }
    mulInto(tmp_, F_, P_);
    mulABtInto(P_, tmp_, F_);
    for (int i = 0; i < kEkfN; ++i) {
        for (int j = 0; j < kEkfN; ++j) {
            P_(i, j) += K_(i, 0) * r[0] * K_(j, 0) + K_(i, 1) * r[1] * K_(j, 1) + K_(i, 2) * r[2] * K_(j, 2);
        }
    }
    for (int i = 0; i < kEkfN; ++i) {
        for (int j = i + 1; j < kEkfN; ++j) {
            float s = 0.5f * (P_(i, j) + P_(j, i));
            P_(i, j) = s;
            P_(j, i) = s;
        }
    }

    // Inject and reset. The reset Jacobian G = I - [dtheta/2]x is taken as I:
    // dtheta is a few mrad per fix, so G P G^T differs from P at second order.
    ekfInject(x_, dx);
    return true;
}

}  // namespace fc
