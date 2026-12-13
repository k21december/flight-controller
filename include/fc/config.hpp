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

// Error-state EKF noise and initial uncertainty. Densities are continuous-time
// (per sqrt(s)); predict() multiplies by dt. Values are tuned against the
// noise model in sim/simulate.cpp, not flight logs.
struct EkfConfig {
    float accel_noise;       // m/s^2/sqrt(Hz)
    float gyro_noise;        // rad/s/sqrt(Hz)
    float accel_bias_rw;     // m/s^3/sqrt(Hz)
    float gyro_bias_rw;      // rad/s^2/sqrt(Hz)
    float sigma0_pos;        // m
    float sigma0_vel;        // m/s
    float sigma0_att;        // rad, roll/pitch/yaw error after accel alignment
    float sigma0_accel_bias; // m/s^2
    float sigma0_gyro_bias;  // rad/s
    float gps_sigma_ne;      // m
    float gps_sigma_d;       // m
    float gate_chi2;         // Mahalanobis^2 threshold, chi-square with 3 dof

    EkfConfig()
        : accel_noise(0.01f),       // ~3x the sim's 0.05 m/s^2 @ 200 Hz (0.0035): covers sampling/linearization error
          gyro_noise(5e-4f),         // ~3.5x the sim's 0.002 rad/s @ 200 Hz (1.4e-4), same reason
          accel_bias_rw(1e-3f),      // lets b_a move slowly; 10x up or down changed sim max dropout error < 0.1 m
          gyro_bias_rw(1e-5f),       // same, for b_g
          sigma0_pos(1.5f),          // first fix sets the origin, so position starts at about GPS noise
          sigma0_vel(0.5f),          // lock is taken near hover/rest
          sigma0_att(0.02f),         // ~1 deg: accel alignment error from bias plus vibration
          sigma0_accel_bias(0.1f),   // 3x the largest sim bias (0.04 m/s^2)
          sigma0_gyro_bias(0.005f),  // 5x the largest sim bias (0.001 rad/s)
          gps_sigma_ne(1.2f),        // sim GPS noise; a real receiver should use its hAcc/vAcc
          gps_sigma_d(2.5f),
          gate_chi2(16.27f) {}       // chi2(3) 99.9%. 11.34 (99%) rejected 2 good sim fixes and lost 1.6 m altitude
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
    static constexpr int gps_scl = 2;  // Rev B: mast compass on the GPS JST-GH, 4.7k pull-ups on board
    static constexpr int gps_sda = 1;
};

}  // namespace fc
