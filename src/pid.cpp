#include "fc/pid.hpp"

namespace fc {

Pid::Pid() : integ_(0.f), prev_err_(0.f), d_state_(0.f), have_prev_(false) {}

Pid::Pid(const PidGains& gains)
    : g_(gains), integ_(0.f), prev_err_(0.f), d_state_(0.f), have_prev_(false) {}

void Pid::setGains(const PidGains& gains) { g_ = gains; }

void Pid::reset() {
    integ_ = 0.f;
    prev_err_ = 0.f;
    d_state_ = 0.f;
    have_prev_ = false;
}

float Pid::step(float error, float dt) {
    if (!(dt > 0.f)) {
        return clampf(g_.kp * error + g_.ki * integ_, -g_.out_limit, g_.out_limit);
    }
    float d_raw = 0.f;
    if (have_prev_) {
        d_raw = (error - prev_err_) / dt;
    }
    have_prev_ = true;
    prev_err_ = error;
    float tau = g_.d_filter_s;
    if (tau < 1e-4f) {
        d_state_ = d_raw;
    } else {
        float alpha = dt / (tau + dt);
        d_state_ += alpha * (d_raw - d_state_);
    }

    float integ_new = integ_ + error * dt;
    integ_new = clampf(integ_new, -g_.i_limit, g_.i_limit);
    float u = g_.kp * error + g_.ki * integ_new + g_.kd * d_state_;
    if (u > g_.out_limit) {
        u = g_.out_limit;
        if (error > 0.f) {
            integ_new = integ_;
        }
    } else if (u < -g_.out_limit) {
        u = -g_.out_limit;
        if (error < 0.f) {
            integ_new = integ_;
        }
    }
    integ_ = clampf(integ_new, -g_.i_limit, g_.i_limit);
    return u;
}

}  // namespace fc
