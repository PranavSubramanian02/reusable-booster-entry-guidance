#pragma once

#include <algorithm>

#include "constants.hpp"
#include "types.hpp"

namespace ethrealx::actuators {

inline double clip(double val, double lo, double hi) {
    return std::clamp(val, lo, hi);
}

/// First-order lag + rate & position limit ODE for a scalar actuator channel.
inline double first_order_rate(double current, double cmd, double lo, double hi,
                               double tau_s, double rate_limit_per_s) {
    const double cmd_sat = clip(cmd, lo, hi);
    const double raw_rate = (cmd_sat - current) / tau_s;
    double rate = clip(raw_rate, -rate_limit_per_s, rate_limit_per_s);
    if ((current >= hi && rate > 0.0) || (current <= lo && rate < 0.0)) {
        rate = 0.0;
    }
    return rate;
}

/// Computes continuous actuator rates given current state and ZOH command.
inline ActuatorRates compute_rates(const ActuatorState& act, const ControlCommand& cmd) {
    ActuatorRates r{};
    if (cmd.engine_on) {
        r.throttle_rate_per_s = first_order_rate(
            act.throttle, cmd.throttle_cmd,
            constants::kThrottleMin, constants::kThrottleMax,
            constants::kThrottleTauS, constants::kThrottleRateLimitPerS);
    } else {
        r.throttle_rate_per_s = 0.0;
    }
    r.tvc_d1_rate_rad_s = first_order_rate(
        act.tvc_d1_rad, cmd.tvc_d1_cmd_rad,
        -constants::kTvcLimitRad, constants::kTvcLimitRad,
        constants::kTvcTauS, constants::kTvcRateLimitRadPerS);
    r.tvc_d2_rate_rad_s = first_order_rate(
        act.tvc_d2_rad, cmd.tvc_d2_cmd_rad,
        -constants::kTvcLimitRad, constants::kTvcLimitRad,
        constants::kTvcTauS, constants::kTvcRateLimitRadPerS);
    r.cf_x_rate_per_s = first_order_rate(
        act.cf_x, cmd.cf_x_cmd,
        -constants::kCfXLimit, constants::kCfXLimit,
        constants::kFinTauS, constants::kFinRateLimitPerS);
    r.cf_y_rate_per_s = first_order_rate(
        act.cf_y, cmd.cf_y_cmd,
        -constants::kCfYLimit, constants::kCfYLimit,
        constants::kFinTauS, constants::kFinRateLimitPerS);
    return r;
}

/// Applies discrete engine ignition/cutoff gate and enforces actuator position invariants.
inline void sync_gate_and_clamp(ActuatorState& act, const ControlCommand& cmd) {
    if (cmd.engine_on && !act.engine_on) {
        act.engine_on = true;
        act.throttle = clip(cmd.throttle_cmd, constants::kThrottleMin, constants::kThrottleMax);
    } else if (!cmd.engine_on) {
        act.engine_on = false;
        act.throttle = 0.0;
    } else {
        act.throttle = clip(act.throttle, constants::kThrottleMin, constants::kThrottleMax);
    }
    act.tvc_d1_rad = clip(act.tvc_d1_rad, -constants::kTvcLimitRad, constants::kTvcLimitRad);
    act.tvc_d2_rad = clip(act.tvc_d2_rad, -constants::kTvcLimitRad, constants::kTvcLimitRad);
    act.cf_x = clip(act.cf_x, -constants::kCfXLimit, constants::kCfXLimit);
    act.cf_y = clip(act.cf_y, -constants::kCfYLimit, constants::kCfYLimit);
}

}  // namespace ethrealx::actuators
