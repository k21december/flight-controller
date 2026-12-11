#pragma once

#include "fc/types.hpp"

namespace fc {

// Vehicle numbers are a design point for the desktop plant and the mixer.
// They are not measured properties of a built aircraft.
struct VehicleConfig {
    float mass_kg;
    float arm_m;
    float yaw_lever_m;
    float thrust_max_n;
    float ixx;
    float iyy;
    float izz;
    float drag_per_s;
    float motor_tau_s;
    float ang_damp;
    float gravity;

    VehicleConfig()
        : mass_kg(0.60f),
          arm_m(0.09f),
          yaw_lever_m(0.018f),
          thrust_max_n(4.2f),
          ixx(0.0045f),
          iyy(0.0045f),
          izz(0.0080f),
          drag_per_s(0.20f),
          motor_tau_s(0.015f),
          ang_damp(0.004f),
          gravity(kGravity) {}
};

struct PidGains {
    float kp;
    float ki;
    float kd;
    float i_limit;
    float out_limit;
    float d_filter_s;

    PidGains() : kp(0.f), ki(0.f), kd(0.f), i_limit(0.f), out_limit(1.f), d_filter_s(0.02f) {}
    PidGains(float kp_, float ki_, float kd_, float i_limit_, float out_limit_, float d_filter_s_)
        : kp(kp_), ki(ki_), kd(kd_), i_limit(i_limit_), out_limit(out_limit_), d_filter_s(d_filter_s_) {}
};

// Cascaded gains chosen against the simulation plant in sim/plant.hpp.
// They are a simulation starting point, not flight-tuned covariances or gains.
struct PilotGains {
    PidGains pos;
    PidGains vel;
    PidGains att;
    PidGains att_yaw;
    PidGains rate;
    PidGains rate_yaw;
    float max_tilt_rad;
    float max_vel;
    float max_rate;
    float max_climb_accel;
    float max_descent_accel;

    PilotGains()
        : pos(0.40f, 0.015f, 0.0f, 0.15f, 1.2f, 0.05f),
          vel(1.20f, 0.12f, 0.0f, 0.35f, 2.5f, 0.05f),
          att(6.0f, 0.0f, 0.0f, 0.0f, 3.5f, 0.02f),
          att_yaw(2.8f, 0.0f, 0.0f, 0.0f, 1.8f, 0.02f),
          rate(0.18f, 0.06f, 0.0025f, 0.08f, 0.50f, 0.008f),
          rate_yaw(0.07f, 0.02f, 0.0008f, 0.03f, 0.12f, 0.008f),
          max_tilt_rad(12.f * kPi / 180.f),
          max_vel(1.6f),
          max_rate(3.0f),
          max_climb_accel(2.0f),
          max_descent_accel(1.5f) {}
};

// Process-noise PSD and GPS variances are parameters. The defaults below are
// matched to the noise model in sim/simulate.cpp so the desktop run is a
// consistent filter. Revising them from flight logs is future work.
struct KalmanConfig {
    float q_accel;
    float r_horiz;
    float r_vert;
    float gate;
    float p0_vel;

    KalmanConfig()
        : q_accel(0.20f), r_horiz(1.44f), r_vert(6.25f), gate(100.f), p0_vel(1.0f) {}
};

struct AttitudeConfig {
    float accel_gain;
    float accel_gate;

    // Slow tilt correction. A tight |‖f‖-g| gate leaves real acceleration to the
    // gyro and the position filter; otherwise the correction eats horizontal
    // specific force and the velocity prediction goes blind.
    AttitudeConfig() : accel_gain(0.20f), accel_gate(0.30f) {}
};

// Scheduler constants for the ESP32-S3 firmware. These are targets written
// into the loop, not rates measured on hardware.
constexpr uint32_t kImuPeriodUs = 1000;       // 1 kHz poll, matches configured IMU ODR
constexpr uint32_t kControlPeriodUs = 10000;  // 100 Hz control period
constexpr uint32_t kPwmHz = 400;
constexpr int kEscMinUs = 1000;
constexpr int kEscMaxUs = 2000;

struct BoardPins {
    static constexpr int imu_sck = 12;
    static constexpr int imu_mosi = 11;
    static constexpr int imu_miso = 13;
    static constexpr int imu_cs = 10;
    static constexpr int imu_int = 9;
    static constexpr int gps_tx = 17;  // MCU TX -> GPS RX
    static constexpr int gps_rx = 18;  // MCU RX <- GPS TX
    static constexpr int motor[4] = {4, 5, 6, 7};
    static constexpr int led = 8;
    static constexpr int uart_tx = 43;
    static constexpr int uart_rx = 44;
};

}  // namespace fc
