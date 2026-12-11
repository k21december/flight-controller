#include "fc/mixer.hpp"

namespace fc {

void wrenchFromThrust(const float thrust_n[4], const VehicleConfig& vehicle, float& thrust_up,
                      float& torque_x, float& torque_y, float& torque_z) {
    const float d = vehicle.arm_m;
    const float kq = vehicle.yaw_lever_m;
    const float t0 = thrust_n[0];
    const float t1 = thrust_n[1];
    const float t2 = thrust_n[2];
    const float t3 = thrust_n[3];
    thrust_up = t0 + t1 + t2 + t3;
    // r × F with F = (0, 0, -T) at (x, y): τx = -y T, τy = x T.
    torque_x = d * (-t0 - t1 + t2 + t3);
    torque_y = d * (t0 - t1 - t2 + t3);
    // Diagonal motors share a spin direction. +1 reaction is +yaw (nose east).
    torque_z = kq * (t0 - t1 + t2 - t3);
}

void mixMotors(float thrust_n, float torque_x, float torque_y, float torque_z,
               const VehicleConfig& vehicle, float command_01[4]) {
    const float d = vehicle.arm_m > 1e-4f ? vehicle.arm_m : 1e-4f;
    const float kq = vehicle.yaw_lever_m > 1e-5f ? vehicle.yaw_lever_m : 1e-5f;
    const float a = torque_x / (4.f * d);
    const float b = torque_y / (4.f * d);
    const float c = torque_z / (4.f * kq);
    const float base = thrust_n / 4.f;
    float thrust[4];
    thrust[0] = base - a + b + c;  // front-right
    thrust[1] = base - a - b - c;  // rear-right
    thrust[2] = base + a - b + c;  // rear-left
    thrust[3] = base + a + b - c;  // front-left
    const float tmax = vehicle.thrust_max_n > 1e-3f ? vehicle.thrust_max_n : 1e-3f;
    for (int i = 0; i < 4; ++i) {
        command_01[i] = clampf(thrust[i] / tmax, 0.f, 1.f);
    }
}

}  // namespace fc
