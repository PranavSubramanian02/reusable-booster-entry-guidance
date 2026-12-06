#pragma once

#include <algorithm>
#include <cmath>

#include "constants.hpp"
#include "dynamics.hpp"
#include "integrator.hpp"
#include "types.hpp"

namespace ethrealx::guidance {

struct PolicyParams {
    double z_ign_m{60500.0};
    double burn_dur_s{15.0};
    double eta_base{0.65};
    double tvc_d1_rad{0.0};
    double tvc_d2_rad{0.0};
    double cfx_hi{0.25};
    double cfx_lo{0.02};
    double cfy{0.0};
    double z_cfx_switch_m{13000.0};
};

inline double scheduled_cfx(double alt_m, const PolicyParams& p) {
    const double half_band = 2500.0;
    if (alt_m >= p.z_cfx_switch_m + half_band) {
        return p.cfx_hi;
    }
    if (alt_m <= p.z_cfx_switch_m - half_band) {
        return p.cfx_lo;
    }
    const double s = (alt_m - (p.z_cfx_switch_m - half_band)) / (2.0 * half_band);
    return p.cfx_lo + s * (p.cfx_hi - p.cfx_lo);
}

inline double smoothstep01(double x) {
    const double t = std::clamp(x, 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

/// Fast internal predictor rollout from current estimated state to z = 3,000 m.
inline PredictionSummary rollout_to_handoff(
    const EstimatorState& est,
    FlightMode current_mode,
    double burn_elapsed_s,
    double blend_elapsed_s,
    const PolicyParams& p,
    double dt_pred_s = 0.25) {
    TruthState s{};
    s.t_s = est.t_exec_s;
    s.pos_m = est.pos_est_m;
    s.vel_mps = est.vel_est_mps;
    s.mass_kg = est.mass_est_kg;
    s.act = est.act_est;

    const dynamics::EnvModelParams env{est.density_scale_est, 1.0, est.wind_est_mps};
    FlightMode sim_mode = current_mode;
    double tb = burn_elapsed_s;
    double tbl = blend_elapsed_s;

    PredictionSummary out{};
    out.q_peak_pa = 0.0;
    out.a_spec_peak_mps2 = 0.0;

    const int max_steps = static_cast<int>(280.0 / dt_pred_s);
    for (int step = 0; step < max_steps; ++step) {
        if (s.pos_m.z <= constants::kHandoffAltM && s.vel_mps.z < 0.0) {
            out.valid = true;
            out.x_handoff_m = s.pos_m.x;
            out.y_handoff_m = s.pos_m.y;
            out.vx_handoff_mps = s.vel_mps.x;
            out.vy_handoff_mps = s.vel_mps.y;
            out.vz_handoff_mps = s.vel_mps.z;
            out.m_handoff_kg = s.mass_kg;
            out.t_handoff_s = s.t_s;
            return out;
        }

        // Mode transitions inside predictor
        if (sim_mode == FlightMode::COAST_TO_ENTRY_BURN) {
            const double z_ign_clamped = std::clamp(p.z_ign_m, constants::kIgnAltMinM, constants::kIgnAltMaxM);
            if (s.pos_m.z <= z_ign_clamped) {
                sim_mode = FlightMode::ENTRY_BURN;
                tb = 0.0;
            }
        } else if (sim_mode == FlightMode::ENTRY_BURN) {
            const double min_safe_mass = std::max(
                constants::kMinHandoffMassKg + 100.0,
                (constants::kThrottleMin * constants::kMaxThrustN) / (5.44 * constants::kG0Mps2));
            const bool min_dur_ok = (tb >= constants::kBurnDurMinS - 1.0e-6);
            if (tb >= constants::kBurnDurMaxS ||
                (min_dur_ok && (tb >= p.burn_dur_s || s.mass_kg <= min_safe_mass))) {
                sim_mode = FlightMode::BLEND_SETTLE;
                tbl = 0.0;
            }
        } else if (sim_mode == FlightMode::BLEND_SETTLE) {
            if (tbl >= constants::kBlendDurationS) {
                sim_mode = FlightMode::GRID_FIN_GUIDANCE;
            }
        }

        double q_pa = 0.0;
        const units::Vec3 f_aero_est = dynamics::compute_aero_force(
            s.pos_m, s.vel_mps, s.act.cf_x, s.act.cf_y, env, &q_pa);

        ControlCommand cmd{};
        cmd.t_exec_s = s.t_s;
        if (sim_mode == FlightMode::COAST_TO_ENTRY_BURN) {
            cmd.engine_on = false;
        } else if (sim_mode == FlightMode::ENTRY_BURN) {
            cmd.engine_on = true;
            const double eta_cap =
                (5.36 * constants::kG0Mps2 * s.mass_kg - units::norm(f_aero_est)) / constants::kMaxThrustN;
            cmd.throttle_cmd = std::clamp(p.eta_base, constants::kThrottleMin,
                                          std::clamp(eta_cap, constants::kThrottleMin, constants::kThrottleMax));
            cmd.tvc_d1_cmd_rad = std::clamp(p.tvc_d1_rad, -constants::kTvcLimitRad, constants::kTvcLimitRad);
            cmd.tvc_d2_cmd_rad = std::clamp(p.tvc_d2_rad, -constants::kTvcLimitRad, constants::kTvcLimitRad);
            // Pre-schedule grid fins smoothly in final 1.0 s of burn
            if (p.burn_dur_s - tb <= 1.0) {
                cmd.cf_x_cmd = std::clamp(0.25 * p.cfx_hi, -constants::kCfXLimit, constants::kCfXLimit);
                cmd.cf_y_cmd = std::clamp(0.25 * p.cfy, -constants::kCfYLimit, constants::kCfYLimit);
            }
        } else if (sim_mode == FlightMode::BLEND_SETTLE) {
            const double alpha = smoothstep01(tbl / constants::kBlendDurationS);
            cmd.engine_on = false;
            cmd.cf_x_cmd = std::clamp(alpha * scheduled_cfx(s.pos_m.z, p), -constants::kCfXLimit, constants::kCfXLimit);
            cmd.cf_y_cmd = std::clamp(alpha * p.cfy, -constants::kCfYLimit, constants::kCfYLimit);
        } else {
            cmd.engine_on = false;
            cmd.cf_x_cmd = std::clamp(scheduled_cfx(s.pos_m.z, p), -constants::kCfXLimit, constants::kCfXLimit);
            cmd.cf_y_cmd = std::clamp(p.cfy, -constants::kCfYLimit, constants::kCfYLimit);
        }

        const auto deriv = dynamics::evaluate_ode(s, cmd, env);
        out.q_peak_pa = std::max(out.q_peak_pa, deriv.dyn_pressure_pa);
        out.a_spec_peak_mps2 = std::max(out.a_spec_peak_mps2, deriv.spec_force_mps2);

        const TruthState s_next = integrator::rk4_step(s, cmd, env, dt_pred_s);
        if (sim_mode == FlightMode::ENTRY_BURN) {
            tb += dt_pred_s;
        } else if (sim_mode == FlightMode::BLEND_SETTLE) {
            tbl += dt_pred_s;
        }

        TruthState crossing{};
        if (integrator::check_and_interpolate_handoff(s, s_next, constants::kHandoffAltM, crossing)) {
            out.valid = true;
            out.x_handoff_m = crossing.pos_m.x;
            out.y_handoff_m = crossing.pos_m.y;
            out.vx_handoff_mps = crossing.vel_mps.x;
            out.vy_handoff_mps = crossing.vel_mps.y;
            out.vz_handoff_mps = crossing.vel_mps.z;
            out.m_handoff_kg = crossing.mass_kg;
            out.t_handoff_s = crossing.t_s;
            return out;
        }
        s = s_next;
    }
    out.valid = false;
    return out;
}

}  // namespace ethrealx::guidance
