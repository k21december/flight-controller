#pragma once

#include "fc/config.hpp"

namespace fc {

class Pid {
public:
    Pid();
    explicit Pid(const PidGains& gains);

    void setGains(const PidGains& gains);
    void reset();
    float step(float error, float dt);
    float integrator() const { return integ_; }

private:
    PidGains g_;
    float integ_;
    float prev_err_;
    float d_state_;
    bool have_prev_;
};

}  // namespace fc
