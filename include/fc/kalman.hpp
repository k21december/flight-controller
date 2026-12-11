#pragma once

#include "fc/config.hpp"
#include "fc/matrix.hpp"

namespace fc {

// Loosely coupled linear Kalman filter for local-NED position and velocity.
// predict() is the INS mechanization step and runs on every IMU sample.
// updateGps() runs only when a lower-rate fix arrives. With no fix, the
// filter coasts and the covariance grows. Attitude is an input, not a state.
class PositionKalman {
public:
    PositionKalman();

    void reset();
    void initialize(const Vec3& position_ned, const KalmanConfig& cfg);
    bool initialized() const { return init_; }

    void predict(const Vec3& specific_force_ned, float dt, const KalmanConfig& cfg);
    // False when the fix is gated out or the filter is not initialized.
    bool updateGps(const Vec3& position_ned, const KalmanConfig& cfg);

    Vec3 position() const;
    Vec3 velocity() const;
    float trace() const;
    float covariance(int r, int c) const { return P_(r, c); }
    int rejected() const { return rejected_; }
    bool symmetric(float eps) const;

    void setState(const Vec3& position, const Vec3& velocity);
    void setCovarianceDiag(float position_var, float velocity_var);

private:
    bool init_;
    float x_[6];
    Mat<6, 6> P_;
    int rejected_;
};

}  // namespace fc
