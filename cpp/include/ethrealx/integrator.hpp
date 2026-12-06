#pragma once

#include "actuators.hpp"
#include "dynamics.hpp"
#include "types.hpp"

namespace ethrealx::integrator {

inline TruthState add_scaled(const TruthState& s, const dynamics::StateDerivative& k, double h) {
    TruthState out = s;
    out.t_s += h;
    out.pos_m += h * k.vel_mps;
    out.vel_mps += h * k.acc_mps2;
    out.mass_kg += h * k.mass_rate_kg_s;
    out.act.throttle += h * k.act_rates.throttle_rate_per_s;
    out.act.tvc_d1_rad += h * k.act_rates.tvc_d1_rate_rad_s;
    out.act.tvc_d2_rad += h * k.act_rates.tvc_d2_rate_rad_s;
    out.act.cf_x += h * k.act_rates.cf_x_rate_per_s;
    out.act.cf_y += h * k.act_rates.cf_y_rate_per_s;
    return out;
}

/// Fixed-step 4th-order Runge-Kutta step for full 12-state truth/predictor ODEs.
inline TruthState rk4_step(const TruthState& s, const ControlCommand& cmd,
                           const dynamics::EnvModelParams& env, double dt_s) {
    TruthState s0 = s;
    actuators::sync_gate_and_clamp(s0.act, cmd);

    const auto k1 = dynamics::evaluate_ode(s0, cmd, env);
    TruthState s1 = add_scaled(s0, k1, 0.5 * dt_s);
    actuators::sync_gate_and_clamp(s1.act, cmd);

    const auto k2 = dynamics::evaluate_ode(s1, cmd, env);
    TruthState s2 = add_scaled(s0, k2, 0.5 * dt_s);
    actuators::sync_gate_and_clamp(s2.act, cmd);

    const auto k3 = dynamics::evaluate_ode(s2, cmd, env);
    TruthState s3 = add_scaled(s0, k3, dt_s);
    actuators::sync_gate_and_clamp(s3.act, cmd);

    const auto k4 = dynamics::evaluate_ode(s3, cmd, env);

    TruthState next = s0;
    next.t_s = s0.t_s + dt_s;
    const double w = dt_s / 6.0;
    next.pos_m += w * (k1.vel_mps + 2.0 * k2.vel_mps + 2.0 * k3.vel_mps + k4.vel_mps);
    next.vel_mps += w * (k1.acc_mps2 + 2.0 * k2.acc_mps2 + 2.0 * k3.acc_mps2 + k4.acc_mps2);
    next.mass_kg += w * (k1.mass_rate_kg_s + 2.0 * k2.mass_rate_kg_s +
                         2.0 * k3.mass_rate_kg_s + k4.mass_rate_kg_s);
    next.act.throttle += w * (k1.act_rates.throttle_rate_per_s + 2.0 * k2.act_rates.throttle_rate_per_s +
                              2.0 * k3.act_rates.throttle_rate_per_s + k4.act_rates.throttle_rate_per_s);
    next.act.tvc_d1_rad += w * (k1.act_rates.tvc_d1_rate_rad_s + 2.0 * k2.act_rates.tvc_d1_rate_rad_s +
                                2.0 * k3.act_rates.tvc_d1_rate_rad_s + k4.act_rates.tvc_d1_rate_rad_s);
    next.act.tvc_d2_rad += w * (k1.act_rates.tvc_d2_rate_rad_s + 2.0 * k2.act_rates.tvc_d2_rate_rad_s +
                                2.0 * k3.act_rates.tvc_d2_rate_rad_s + k4.act_rates.tvc_d2_rate_rad_s);
    next.act.cf_x += w * (k1.act_rates.cf_x_rate_per_s + 2.0 * k2.act_rates.cf_x_rate_per_s +
                          2.0 * k3.act_rates.cf_x_rate_per_s + k4.act_rates.cf_x_rate_per_s);
    next.act.cf_y += w * (k1.act_rates.cf_y_rate_per_s + 2.0 * k2.act_rates.cf_y_rate_per_s +
                          2.0 * k3.act_rates.cf_y_rate_per_s + k4.act_rates.cf_y_rate_per_s);
    actuators::sync_gate_and_clamp(next.act, cmd);
    return next;
}

/// Hermite cubic root-finding + interpolation for exact first descending crossing of z = z_target.
inline bool check_and_interpolate_handoff(const TruthState& prev, const TruthState& curr,
                                          double z_target_m, TruthState& out_crossing) {
    if (!(prev.pos_m.z > z_target_m && curr.pos_m.z <= z_target_m && curr.vel_mps.z < 0.0)) {
        return false;
    }
    const double dt = curr.t_s - prev.t_s;
    // Cubic Hermite polynomial z(theta) on theta in [0, 1] matching endpoint z and vz*dt
    const double z0 = prev.pos_m.z - z_target_m;
    const double z1 = curr.pos_m.z - z_target_m;
    const double m0 = prev.vel_mps.z * dt;
    const double m1 = curr.vel_mps.z * dt;

    auto eval_z = [&](double th) {
        const double t2 = th * th;
        const double t3 = t2 * th;
        return (2 * t3 - 3 * t2 + 1) * z0 + (t3 - 2 * t2 + th) * m0 +
               (-2 * t3 + 3 * t2) * z1 + (t3 - t2) * m1;
    };
    auto eval_dz = [&](double th) {
        const double t2 = th * th;
        return (6 * t2 - 6 * th) * z0 + (3 * t2 - 4 * th + 1) * m0 +
               (-6 * t2 + 6 * th) * z1 + (3 * t2 - 2 * th) * m1;
    };

    double theta = std::clamp(-z0 / (z1 - z0), 0.0, 1.0);
    for (int i = 0; i < 6; ++i) {
        const double f = eval_z(theta);
        const double df = eval_dz(theta);
        if (std::abs(df) > 1.0e-9) {
            theta = std::clamp(theta - f / df, 0.0, 1.0);
        }
    }

    const double t2 = theta * theta;
    const double t3 = t2 * theta;
    const double h00 = 2 * t3 - 3 * t2 + 1;
    const double h10 = t3 - 2 * t2 + theta;
    const double h01 = -2 * t3 + 3 * t2;
    const double h11 = t3 - t2;

    out_crossing = prev;
    out_crossing.t_s = prev.t_s + theta * dt;
    out_crossing.pos_m = h00 * prev.pos_m + h10 * (dt * prev.vel_mps) +
                         h01 * curr.pos_m + h11 * (dt * curr.vel_mps);
    out_crossing.pos_m.z = z_target_m;
    out_crossing.vel_mps = prev.vel_mps + theta * (curr.vel_mps - prev.vel_mps);
    out_crossing.mass_kg = prev.mass_kg + theta * (curr.mass_kg - prev.mass_kg);
    out_crossing.act.throttle = prev.act.throttle + theta * (curr.act.throttle - prev.act.throttle);
    out_crossing.act.tvc_d1_rad = prev.act.tvc_d1_rad + theta * (curr.act.tvc_d1_rad - prev.act.tvc_d1_rad);
    out_crossing.act.tvc_d2_rad = prev.act.tvc_d2_rad + theta * (curr.act.tvc_d2_rad - prev.act.tvc_d2_rad);
    out_crossing.act.cf_x = prev.act.cf_x + theta * (curr.act.cf_x - prev.act.cf_x);
    out_crossing.act.cf_y = prev.act.cf_y + theta * (curr.act.cf_y - prev.act.cf_y);
    return true;
}

}  // namespace ethrealx::integrator
