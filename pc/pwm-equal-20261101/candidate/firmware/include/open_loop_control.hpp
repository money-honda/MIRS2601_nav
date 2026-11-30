#pragma once
#include <cmath>

// Provisional feed-forward only. These are NOT measured speed guarantees.
// 2026-11-01: the operator requested equal PWM for equal wheel commands.
// One shared gain keeps both sides equal; actual wheel speed is uncalibrated.
constexpr double OPEN_LOOP_GAIN = 300.0;
constexpr double OPEN_LOOP_GAIN_L = OPEN_LOOP_GAIN;
constexpr double OPEN_LOOP_GAIN_R = OPEN_LOOP_GAIN;
constexpr double OPEN_LOOP_MAX_PWM = 100.0;
constexpr double OPEN_LOOP_PWM_STEP = 2.0;
// Provisional breakaway output for counter-rotating wheels only; not feedback.
constexpr bool OPEN_LOOP_TURN_BOOST_ENABLED = true;
constexpr double OPEN_LOOP_TURN_MIN_PWM_L = 60.0;
constexpr double OPEN_LOOP_TURN_MIN_PWM_R = 60.0;
static_assert(OPEN_LOOP_TURN_MIN_PWM_L>=0. && OPEN_LOOP_TURN_MIN_PWM_L<=OPEN_LOOP_MAX_PWM,
              "Left turn minimum must stay within the shared PWM cap");
static_assert(OPEN_LOOP_TURN_MIN_PWM_R>=0. && OPEN_LOOP_TURN_MIN_PWM_R<=OPEN_LOOP_MAX_PWM,
              "Right turn minimum must stay within the shared PWM cap");

inline bool open_loop_pure_turn(double left,double right) {
    return OPEN_LOOP_TURN_BOOST_ENABLED && std::isfinite(left) && std::isfinite(right) &&
           std::fabs(left)>=1e-6 && std::fabs(right)>=1e-6 &&
           ((left<0.) != (right<0.)) && std::fabs(left+right)<1e-6;
}

inline double open_loop_target(double request,double gain,double minimum=0.) {
    if (!std::isfinite(request) || !std::isfinite(gain) || gain<=0. ||
        !std::isfinite(minimum) || minimum<0. || std::fabs(request)<1e-6) return 0.;
    return std::copysign(std::fmin(OPEN_LOOP_MAX_PWM,std::fmax(minimum,std::fabs(request)*gain)),request);
}

inline double open_loop_step(double target,double previous,double minimum=0.) {
    if (target==0. || target*previous<0.) return 0.;
    if (std::fabs(target)<=std::fabs(previous)) return target;
    // Short turn pulses must reach breakaway PWM before the pulse ends.
    // A reversal still gets a zero cycle above, and zero is never boosted.
    if (minimum>0. && std::fabs(previous)<minimum)
        return std::copysign(std::fmin(std::fabs(target),minimum),target);
    return std::copysign(std::fmin(std::fabs(target),std::fabs(previous)+OPEN_LOOP_PWM_STEP),target);
}
