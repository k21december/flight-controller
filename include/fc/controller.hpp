#pragma once

#include "fc/config.hpp"
#include "fc/pid.hpp"

namespace fc {

// Small-angle attitude error, radians, in the estimated body frame.
// Driving this error to zero with a positive body rate takes q_est to q_des.
Vec3 attitudeError(const Quat& q_est, const Quat& q_des);

// Desired body-to-NED attitude from a NED acceleration command and a yaw.
// Positive pitch is nose-up. Forward acceleration commands nose-down.
Quat desiredAttitude(const Vec3& a_cmd_ned, float yaw, float gravity);

struct Estimate {
    Vec3 position_ned;
    Vec3 velocity_ned;
    Quat q;
    Vec3 omega_frd;
};

struct Setpoint {
    Vec3 position_ned;
    Vec3 velocity_ned;
    float yaw_rad;
    Setpoint() : yaw_rad(0.f) {}
};

struct ControlCommand {
    float motor[4];
    float thrust_n;
    float torque_nm[3];
    float roll_sp;
    float pitch_sp;
    float yaw_sp;
    ControlCommand() : thrust_n(0.f), roll_sp(0.f), pitch_sp(0.f), yaw_sp(0.f) {
        motor[0] = motor[1] = motor[2] = motor[3] = 0.f;
        torque_nm[0] = torque_nm[1] = torque_nm[2] = 0.f;
    }
};

// Position PID -> velocity, velocity PID -> acceleration, attitude P -> rate,
// rate PID -> body torque, then the mixer. Velocity feedforward is added
// when the setpoint carries a velocity.
class Pilot {
public:
    Pilot();

    void setGains(const PilotGains& gains);
    void reset();
    ControlCommand step(const Estimate& est, const Setpoint& sp, float dt, const VehicleConfig& vehicle);

private:
    PilotGains g_;
    Pid pos_[3];
    Pid vel_[3];
    Pid att_[3];
    Pid rate_[3];
};

}  // namespace fc
