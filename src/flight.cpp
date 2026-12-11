#include "fc/flight.hpp"

namespace fc {

FlightState::FlightState() : home_set(false) { reset(); }

void FlightState::reset() {
    ekf.reset();
    pilot.setGains(gains);
    pilot.reset();
    last_gyro = Vec3();
    last_accel = Vec3();
    home_set = false;
    home = Lla();
}

FlightOutput flightStep(FlightState& state, const FlightInput& input) {
    FlightOutput out;
    if (input.imu_fresh) {
        state.last_gyro = input.gyro_frd;
        state.last_accel = input.accel_frd;
        if (state.ekf.initialized()) {
            state.ekf.predict(input.accel_frd, input.gyro_frd, input.imu_dt);
            out.predicted = true;
        }
    }

    if (input.gps != 0 && input.gps->valid) {
        if (!state.home_set) {
            state.home = Lla(input.gps->lat_deg, input.gps->lon_deg, input.gps->alt_m);
            state.home_set = true;
            // Roll/pitch from the latest accel sample (assumes near-rest at lock), yaw 0:
            // there is no magnetometer, so the frame's yaw is whatever the vehicle had.
            state.ekf.initialize(Vec3(0.f, 0.f, 0.f), tiltFromAccel(state.last_accel));
            out.gps_initialized = true;
            out.gps_accepted = true;
        } else {
            Ned ned = llaToNed(Lla(input.gps->lat_deg, input.gps->lon_deg, input.gps->alt_m), state.home);
            const EkfConfig& cfg = state.ekf.config();
            if (state.ekf.updatePosition(ned.vec(), cfg.gps_sigma_ne, cfg.gps_sigma_d)) {
                out.gps_accepted = true;
            } else {
                out.gps_rejected = true;
            }
        }
    }

    if (state.ekf.initialized()) {
        const EkfNominal& x = state.ekf.state();
        out.position_ned = x.p;
        out.velocity_ned = x.v;
        eulerFromQuat(x.q, out.roll, out.pitch, out.yaw);
    }

    if (input.run_control && state.ekf.initialized()) {
        const EkfNominal& x = state.ekf.state();
        Estimate est;
        est.position_ned = x.p;
        est.velocity_ned = x.v;
        est.q = x.q;
        est.omega_frd = state.last_gyro - x.gyro_bias;
        out.command = state.pilot.step(est, input.setpoint, input.control_dt, state.vehicle);
        out.controlled = true;
    }
    return out;
}

}  // namespace fc
