#include "fc/controller.hpp"

#include "fc/mixer.hpp"

namespace fc {

Pilot::Pilot() { setGains(PilotGains()); }

void Pilot::setGains(const PilotGains& gains) {
    g_ = gains;
    for (int i = 0; i < 3; ++i) {
        pos_[i].setGains(g_.pos);
        vel_[i].setGains(g_.vel);
    }
    att_[0].setGains(g_.att);
    att_[1].setGains(g_.att);
    att_[2].setGains(g_.att_yaw);
    rate_[0].setGains(g_.rate);
    rate_[1].setGains(g_.rate);
    rate_[2].setGains(g_.rate_yaw);
}

void Pilot::reset() {
    for (int i = 0; i < 3; ++i) {
        pos_[i].reset();
        vel_[i].reset();
        att_[i].reset();
        rate_[i].reset();
    }
}

ControlCommand Pilot::step(const Estimate& est, const Setpoint& sp, float dt,
                           const VehicleConfig& vehicle) {
    ControlCommand out;
    if (!(dt > 0.f)) {
        return out;
    }
    const float ep[3] = {sp.position_ned.x - est.position_ned.x, sp.position_ned.y - est.position_ned.y,
                         sp.position_ned.z - est.position_ned.z};
    const float spv[3] = {sp.velocity_ned.x, sp.velocity_ned.y, sp.velocity_ned.z};
    const float ev_meas[3] = {est.velocity_ned.x, est.velocity_ned.y, est.velocity_ned.z};
    float a_cmd[3];
    for (int i = 0; i < 3; ++i) {
        float v_fb = pos_[i].step(ep[i], dt);
        float v_cmd = clampf(spv[i] + v_fb, -g_.max_vel, g_.max_vel);
        a_cmd[i] = vel_[i].step(v_cmd - ev_meas[i], dt);
    }
    float ah = std::sqrt(a_cmd[0] * a_cmd[0] + a_cmd[1] * a_cmd[1]);
    float max_ah = std::tan(g_.max_tilt_rad) * vehicle.gravity;
    if (ah > max_ah && ah > 1e-6f) {
        float scale = max_ah / ah;
        a_cmd[0] *= scale;
        a_cmd[1] *= scale;
    }
    // NED down is positive, so a climb command is a negative a_d.
    a_cmd[2] = clampf(a_cmd[2], -g_.max_climb_accel, g_.max_descent_accel);

    Vec3 accel(a_cmd[0], a_cmd[1], a_cmd[2]);
    Quat q_des = desiredAttitude(accel, sp.yaw_rad, vehicle.gravity);
    float roll_sp = 0.f, pitch_sp = 0.f, yaw_sp = 0.f;
    eulerFromQuat(q_des, roll_sp, pitch_sp, yaw_sp);
    out.roll_sp = roll_sp;
    out.pitch_sp = pitch_sp;
    out.yaw_sp = yaw_sp;

    Vec3 e_att = attitudeError(est.q, q_des);
    float rate_sp[3];
    for (int i = 0; i < 3; ++i) {
        rate_sp[i] = clampf(att_[i].step(e_att[i], dt), -g_.max_rate, g_.max_rate);
    }
    const float omega[3] = {est.omega_frd.x, est.omega_frd.y, est.omega_frd.z};
    for (int i = 0; i < 3; ++i) {
        out.torque_nm[i] = rate_[i].step(rate_sp[i] - omega[i], dt);
    }

    Vec3 specific(accel.x, accel.y, accel.z - vehicle.gravity);
    float thrust = vehicle.mass_kg * norm(specific);
    float thrust_cap = 4.f * vehicle.thrust_max_n * 0.98f;
    thrust = clampf(thrust, 0.f, thrust_cap);
    out.thrust_n = thrust;
    mixMotors(thrust, out.torque_nm[0], out.torque_nm[1], out.torque_nm[2], vehicle, out.motor);
    return out;
}

}  // namespace fc
