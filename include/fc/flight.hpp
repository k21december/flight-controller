#pragma once

#include "fc/controller.hpp"
#include "fc/geodesy.hpp"
#include "fc/gps.hpp"
#include "fc/kalman.hpp"

namespace fc {

struct FlightInput {
    bool imu_fresh;
    Vec3 accel_frd;
    Vec3 gyro_frd;
    float imu_dt;
    const GpsFix* gps;  // optional
    bool run_control;
    Setpoint setpoint;
    float control_dt;

    FlightInput()
        : imu_fresh(false), imu_dt(0.f), gps(0), run_control(false), control_dt(0.f) {}
};

struct FlightOutput {
    bool predicted;
    bool gps_initialized;
    bool gps_accepted;
    bool gps_rejected;
    bool controlled;
    ControlCommand command;
    Vec3 position_ned;  // relative to the first GPS fix
    Vec3 velocity_ned;
    float roll;
    float pitch;
    float yaw;

    FlightOutput()
        : predicted(false),
          gps_initialized(false),
          gps_accepted(false),
          gps_rejected(false),
          controlled(false),
          roll(0.f),
          pitch(0.f),
          yaw(0.f) {}
};

// One portable step used by the ESP32-S3 loop and by the desktop simulation.
// IMU samples predict. A GPS fix corrects. The PID runs on its own period.
struct FlightState {
    AttitudeEstimator attitude;
    PositionKalman kalman;
    Pilot pilot;
    VehicleConfig vehicle;
    PilotGains gains;
    KalmanConfig kalman_cfg;
    AttitudeConfig attitude_cfg;
    Vec3 last_gyro;
    bool home_set;
    Lla home;

    FlightState();
    void reset();
};

FlightOutput flightStep(FlightState& state, const FlightInput& input);

}  // namespace fc
