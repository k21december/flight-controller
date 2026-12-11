#pragma once

#include "fc/mixer.hpp"

namespace fc {

struct PlantState {
    Vec3 position_ned;
    Vec3 velocity_ned;
    Quat q;
    Vec3 omega_frd;
    float thrust_n[4];

    PlantState() {
        thrust_n[0] = thrust_n[1] = thrust_n[2] = thrust_n[3] = 0.f;
    }
};

// Rigid-body plant used only by the desktop simulation. Thrust is linear in
// the motor command, drag is linear in velocity, and angular damping is a
// stand-in for aerodynamic torque. None of these coefficients are measured.
inline void stepPlant(PlantState& state, const float command_01[4], const VehicleConfig& vehicle,
                      float dt) {
    float alpha = dt / vehicle.motor_tau_s;
    if (alpha > 1.f) {
        alpha = 1.f;
    }
    for (int i = 0; i < 4; ++i) {
        float target = clampf(command_01[i], 0.f, 1.f) * vehicle.thrust_max_n;
        state.thrust_n[i] += alpha * (target - state.thrust_n[i]);
    }
    float thrust_up = 0.f;
    float tx = 0.f, ty = 0.f, tz = 0.f;
    wrenchFromThrust(state.thrust_n, vehicle, thrust_up, tx, ty, tz);
    tx -= vehicle.ang_damp * state.omega_frd.x;
    ty -= vehicle.ang_damp * state.omega_frd.y;
    tz -= vehicle.ang_damp * state.omega_frd.z;
    state.omega_frd.x += (tx / vehicle.ixx) * dt;
    state.omega_frd.y += (ty / vehicle.iyy) * dt;
    state.omega_frd.z += (tz / vehicle.izz) * dt;
    state.q.integrateRate(state.omega_frd, dt);

    Vec3 specific_body(0.f, 0.f, -thrust_up / vehicle.mass_kg);
    Vec3 accel = state.q.rotate(specific_body);
    accel.z += vehicle.gravity;
    accel = accel - state.velocity_ned * vehicle.drag_per_s;
    state.velocity_ned = state.velocity_ned + accel * dt;
    state.position_ned = state.position_ned + state.velocity_ned * dt;
}

inline Vec3 specificForceBody(const PlantState& state, const VehicleConfig& vehicle) {
    float thrust_up = 0.f;
    float tx = 0.f, ty = 0.f, tz = 0.f;
    wrenchFromThrust(state.thrust_n, vehicle, thrust_up, tx, ty, tz);
    Vec3 thrust_body(0.f, 0.f, -thrust_up / vehicle.mass_kg);
    Vec3 drag_ned = state.velocity_ned * (-vehicle.drag_per_s);
    return thrust_body + state.q.rotateInverse(drag_ned);
}

}  // namespace fc
