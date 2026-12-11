#include "fc/flight.hpp"

namespace fc {

FlightState::FlightState() : home_set(false) { reset(); }

void FlightState::reset() {
    attitude.reset();
    kalman.reset();
    pilot.setGains(gains);
    pilot.reset();
    last_gyro = Vec3();
    home_set = false;
    home = Lla();
}

FlightOutput flightStep(FlightState& state, const FlightInput& input) {
    FlightOutput out;
    if (input.imu_fresh) {
        state.attitude.update(input.gyro_frd, input.accel_frd, input.imu_dt, state.attitude_cfg);
        state.last_gyro = input.gyro_frd;
        if (state.kalman.initialized()) {
            Vec3 specific_ned = state.attitude.rotateBodyToNed(input.accel_frd);
            state.kalman.predict(specific_ned, input.imu_dt, state.kalman_cfg);
            out.predicted = true;
        }
    }

    if (input.gps != 0 && input.gps->valid) {
        if (!state.home_set) {
            state.home = Lla(input.gps->lat_deg, input.gps->lon_deg, input.gps->alt_m);
            state.home_set = true;
            state.kalman.initialize(Vec3(0.f, 0.f, 0.f), state.kalman_cfg);
            out.gps_initialized = true;
            out.gps_accepted = true;
        } else {
            Ned ned = llaToNed(Lla(input.gps->lat_deg, input.gps->lon_deg, input.gps->alt_m), state.home);
            if (state.kalman.updateGps(ned.vec(), state.kalman_cfg)) {
                out.gps_accepted = true;
            } else {
                out.gps_rejected = true;
            }
        }
    }

    if (state.kalman.initialized()) {
        out.position_ned = state.kalman.position();
        out.velocity_ned = state.kalman.velocity();
        state.attitude.euler(out.roll, out.pitch, out.yaw);
    }

    if (input.run_control && state.kalman.initialized()) {
        Estimate est;
        est.position_ned = state.kalman.position();
        est.velocity_ned = state.kalman.velocity();
        est.q = state.attitude.quaternion();
        est.omega_frd = state.last_gyro;
        out.command = state.pilot.step(est, input.setpoint, input.control_dt, state.vehicle);
        out.controlled = true;
    }
    return out;
}

}  // namespace fc
