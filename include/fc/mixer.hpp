#pragma once

#include "fc/config.hpp"

namespace fc {

// X quad, body FRD, viewed from above:
//   M3 front-left (CCW? see README)  M0 front-right
//   M2 rear-left                     M1 rear-right
// Index: 0 FR, 1 RR, 2 RL, 3 FL.
// Positive roll torque lowers the right wing (more thrust on the left).
// Positive pitch torque raises the nose (more thrust on the front).
// Positive yaw torque yaws the nose toward the east.
void mixMotors(float thrust_n, float torque_x, float torque_y, float torque_z,
               const VehicleConfig& vehicle, float command_01[4]);

void wrenchFromThrust(const float thrust_n[4], const VehicleConfig& vehicle, float& thrust_up,
                      float& torque_x, float& torque_y, float& torque_z);

}  // namespace fc
