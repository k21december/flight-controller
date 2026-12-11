#pragma once

#include "fc/config.hpp"
#include "fc/matrix.hpp"

namespace fc {

// Nominal (full) state of the error-state EKF. Position and velocity are local
// NED relative to the first GPS fix. q rotates body FRD into NED.
struct EkfNominal {
    Vec3 p;
    Vec3 v;
    Quat q;
    Vec3 accel_bias;
    Vec3 gyro_bias;
};

// Error-state layout: dp, dv, dtheta, d accel bias, d gyro bias.
constexpr int kEkfN = 15;
constexpr int kIdxP = 0;
constexpr int kIdxV = 3;
constexpr int kIdxTheta = 6;
constexpr int kIdxBa = 9;
constexpr int kIdxBg = 12;

// One IMU step of the nominal state. Bias-corrected IMU, gravity down positive.
// Uses the attitude at the start of the step for the specific-force rotation.
void ekfPropagateNominal(EkfNominal& x, const Vec3& accel_frd, const Vec3& gyro_frd, float dt);

// Discrete error-state transition F = I + A*dt about the nominal state x
// (evaluated before x is propagated).
void ekfTransition(const EkfNominal& x, const Vec3& accel_frd, const Vec3& gyro_frd, float dt,
                   Mat<kEkfN, kEkfN>& F);

// x <- x (+) dx. Attitude error is local: q <- q * dq(dtheta).
void ekfInject(EkfNominal& x, const float dx[kEkfN]);

// Roll and pitch from a body specific-force sample at rest, yaw = 0.
Quat tiltFromAccel(const Vec3& accel_frd);

// 15-state error-state EKF (Sola, "Quaternion kinematics for the error-state
// Kalman filter", 2017, section 5 and 6). IMU predicts, GPS position corrects.
// P and all large temporaries are members: the ESP32 Arduino loop task has an
// 8 KB stack and one 15x15 float matrix is 900 B.
class ErrorStateEkf {
public:
    ErrorStateEkf();

    EkfConfig& config() { return cfg_; }
    const EkfConfig& config() const { return cfg_; }

    void reset();
    // Starts the filter at position p and attitude q with zero velocity and
    // zero biases. P is diagonal from the config sigmas.
    void initialize(const Vec3& p, const Quat& q);
    bool initialized() const { return init_; }

    void predict(const Vec3& accel_frd, const Vec3& gyro_frd, float dt);
    // True when the fix passed the chi-square gate and was applied.
    bool updatePosition(const Vec3& z_ned, float sigma_ne, float sigma_d);

    const EkfNominal& state() const { return x_; }
    void setState(const EkfNominal& x) { x_ = x; }
    float covariance(int r, int c) const { return P_(r, c); }
    float positionTrace() const { return P_(0, 0) + P_(1, 1) + P_(2, 2); }
    int rejected() const { return rejected_; }
    float lastMahalanobis2() const { return last_maha2_; }

private:
    EkfConfig cfg_;
    bool init_;
    EkfNominal x_;
    int rejected_;
    float last_maha2_;
    Mat<kEkfN, kEkfN> P_;
    Mat<kEkfN, kEkfN> F_;    // transition in predict, I-KH in update
    Mat<kEkfN, kEkfN> tmp_;  // F*P or (I-KH)*P
    Mat<kEkfN, 3> K_;
};

}  // namespace fc
