#pragma once

#include "fc/config.hpp"

namespace fc {

// Gyro integration with an accelerometer tilt correction on roll and pitch.
// Yaw is gyro-only: this board has no magnetometer. Specific force is in
// body FRD (at rest, approximately (0, 0, -g)).
class AttitudeEstimator {
public:
    AttitudeEstimator();

    void reset();
    void alignFromAccel(const Vec3& accel_frd);
    bool aligned() const { return aligned_; }

    void update(const Vec3& gyro_frd, const Vec3& accel_frd, float dt, const AttitudeConfig& cfg);

    const Quat& quaternion() const { return q_; }
    Vec3 rotateBodyToNed(const Vec3& v_body) const { return q_.rotate(v_body); }
    void euler(float& roll, float& pitch, float& yaw) const { eulerFromQuat(q_, roll, pitch, yaw); }

private:
    Quat q_;
    bool aligned_;
};

// Small-angle attitude error, radians, in the estimated body frame.
// Driving this error to zero with a positive body rate takes q_est to q_des.
Vec3 attitudeError(const Quat& q_est, const Quat& q_des);

// Desired body-to-NED attitude from a NED acceleration command and a yaw.
// Positive pitch is nose-up. Forward acceleration commands nose-down.
Quat desiredAttitude(const Vec3& a_cmd_ned, float yaw, float gravity);

}  // namespace fc
