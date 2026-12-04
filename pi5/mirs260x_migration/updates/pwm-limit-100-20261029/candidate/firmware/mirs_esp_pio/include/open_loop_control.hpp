#pragma once
#include <cmath>

// Provisional feed-forward only. These are NOT measured speed guarantees.
// Gains approximate a prior successful 0.1 m/s trial (~30 PWM on each side).
constexpr double OPEN_LOOP_GAIN_L = 300.0;
constexpr double OPEN_LOOP_GAIN_R = 290.0;
constexpr double OPEN_LOOP_MAX_PWM = 100.0;
constexpr double OPEN_LOOP_PWM_STEP = 2.0;

inline double open_loop_target(double request,double gain) {
    if (!std::isfinite(request) || std::fabs(request)<1e-6) return 0.;
    return std::copysign(std::fmin(OPEN_LOOP_MAX_PWM,std::fabs(request)*gain),request);
}

inline double open_loop_step(double target,double previous) {
    if (target==0. || target*previous<0.) return 0.;
    if (std::fabs(target)<=std::fabs(previous)) return target;
    return std::copysign(std::fmin(std::fabs(target),std::fabs(previous)+OPEN_LOOP_PWM_STEP),target);
}
