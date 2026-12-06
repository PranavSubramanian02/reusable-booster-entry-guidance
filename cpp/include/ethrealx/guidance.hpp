#pragma once

#include <algorithm>
#include <cmath>

#include "actuators.hpp"
#include "constants.hpp"
#include "dynamics.hpp"
#include "guidance_predictor.hpp"
#include "types.hpp"

namespace ethrealx::guidance {

struct GuidanceOutput {
    ControlCommand cmd{};
    PredictionSummary pred{};
    SaturationFlags sat{};
    double requested_lat_accel_mps2{0.0};
    double available_lat_accel_mps2{0.0};
    double requested_long_accel_mps2{0.0};
    double available_long_accel_mps2{0.0};
    bool infeasible{false};
};

/// Closed-loop Numerical Predictor-Corrector + proactive constrained Control Allocator.
class GuidanceController {
public:
    GuidanceOutput compute(const EstimatorState& est, const ModeManagerState& mm,
                           GuidanceMemory& mem) const {
        GuidanceOutput out{};
        const FlightMode mode = mm.mode;
        const double t_now = est.t_exec_s;
        const double tb = (mm.burn_start_s >= 0.0 && mode == FlightMode::ENTRY_BURN)
                              ? (t_now - mm.burn_start_s)
                              : 0.0;
        const double tbl = (mm.blend_start_s >= 0.0 && mode == FlightMode::BLEND_SETTLE)
                               ? (t_now - mm.blend_start_s)
                               : 0.0;

        PolicyParams p{};
        p.z_ign_m = std::clamp(est.pos_est_m.z, constants::kIgnAltMinM, constants::kIgnAltMaxM);
        p.burn_dur_s = mem.t_burn_planned_s;
        p.eta_base = 0.65;
        p.tvc_d1_rad = mem.d1_cmd_warm_rad;
        p.tvc_d2_rad = mem.d2_cmd_warm_rad;
        p.cfx_hi = mem.cfx_hi_warm;
        p.cfx_lo = mem.cfx_lo_warm;
        p.cfy = mem.cfy_warm;

        int iters = 0;
        const double x_target = -1800.0;
        const double vx_target = 60.0;
        const double y_target = 0.0;

        double raw_throttle = 0.0;
        double raw_d1 = 0.0;
        double raw_d2 = 0.0;
        double raw_cfx = 0.0;
        double raw_cfy = 0.0;

        if (mode == FlightMode::COAST_TO_ENTRY_BURN) {
            p.z_ign_m = std::clamp(std::min(est.pos_est_m.z, 61500.0),
                                   constants::kIgnAltMinM, constants::kIgnAltMaxM);
            // Solve crossrange TVC preview + burn duration preview
            out.pred = rollout_to_handoff(est, mode, 0.0, 0.0, p, 0.30);
            iters = 1;
            if (out.pred.valid) {
                const double eps_d2 = constants::kTvcLimitRad * 0.15;
                PolicyParams p2 = p;
                p2.tvc_d2_rad += eps_d2;
                const auto pred2 = rollout_to_handoff(est, mode, 0.0, 0.0, p2, 0.30);
                iters++;
                const double dy_dd2 = (pred2.y_handoff_m - out.pred.y_handoff_m) / eps_d2;
                if (std::abs(dy_dd2) > 1.0e2) {
                    mem.d2_cmd_warm_rad = std::clamp(
                        p.tvc_d2_rad - 0.6 * (out.pred.y_handoff_m - y_target) / dy_dd2,
                        -constants::kTvcLimitRad, constants::kTvcLimitRad);
                }
            }
            out.pred.predictor_iters = iters;
        } else if (mode == FlightMode::ENTRY_BURN) {
            // Compute conservative throttle ceiling protecting 5.5 g AND 12 s min burn
            const dynamics::EnvModelParams env_est{est.density_scale_est, 1.0, est.wind_est_mps};
            const units::Vec3 f_aero = dynamics::compute_aero_force(
                est.pos_est_m, est.vel_est_mps, est.act_est.cf_x, est.act_est.cf_y, env_est);
            const double aero_norm = units::norm(f_aero);
            // Account for mass drop over next 0.20 s ZOH cycle and early mass uncertainty
            const double m_end_of_cycle = std::max(
                constants::kMinHandoffMassKg,
                est.mass_est_kg - (0.75 * constants::kMaxThrustN / constants::kExhaustVelMps) * constants::kGuidanceDtS);
            const double g_cap = (tb < 1.8) ? 5.05 : 5.26;
            const double eta_g_cap = (g_cap * constants::kG0Mps2 * m_end_of_cycle - aero_norm) /
                                     constants::kMaxThrustN;

            // Ensure propellant lasts at least 12.2 s even if initial mass was -4% (32,160 kg)
            double eta_prop_pace = 1.0;
            if (tb < 12.2) {
                const double m_floor_12s = std::max(
                    constants::kMinHandoffMassKg + 150.0,
                    (constants::kThrottleMin * constants::kMaxThrustN) / (5.43 * constants::kG0Mps2));
                const double conservative_mass = (tb < 1.8) ? (est.mass_est_kg * 0.96) : est.mass_est_kg;
                const double m_avail = std::max(0.0, conservative_mass - m_floor_12s);
                const double rem_min = std::max(0.5, 12.3 - tb);
                const double mdot_max_pace = m_avail / rem_min;
                eta_prop_pace = (mdot_max_pace * constants::kExhaustVelMps) / constants::kMaxThrustN;
            }
            const double eta_max_allowed = std::clamp(
                std::min(eta_g_cap, eta_prop_pace), constants::kThrottleMin, constants::kThrottleMax);

            // Predictor-corrector (up to 4 damped Newton steps) on burn_dur, d1, d2
            double dur = std::clamp(mem.t_burn_planned_s, std::max(constants::kBurnDurMinS, tb + 0.5), 22.0);
            double d1 = mem.d1_cmd_warm_rad;
            double d2 = mem.d2_cmd_warm_rad;
            double eta_des = std::clamp(0.65, constants::kThrottleMin, eta_max_allowed);

            for (int iter = 0; iter < 4; ++iter) {
                p.burn_dur_s = dur;
                p.eta_base = eta_des;
                p.tvc_d1_rad = d1;
                p.tvc_d2_rad = d2;
                const auto base = rollout_to_handoff(est, mode, tb, 0.0, p, 0.25);
                iters++;
                if (!base.valid) {
                    break;
                }
                out.pred = base;
                const double ex = base.x_handoff_m - x_target;
                const double ey = base.y_handoff_m - y_target;
                const double eq = base.q_peak_pa * 1.24 - 59500.0;

                if (std::abs(ex) < 250.0 && std::abs(ey) < 150.0 && eq <= 0.0) {
                    break;
                }

                // Sensitivity w.r.t. d2 (crossrange TVC)
                const double eps_a = 0.015;
                PolicyParams p_d2 = p;
                p_d2.tvc_d2_rad = std::clamp(d2 + eps_a, -constants::kTvcLimitRad, constants::kTvcLimitRad);
                const auto r_d2 = rollout_to_handoff(est, mode, tb, 0.0, p_d2, 0.25);
                iters++;
                const double da = p_d2.tvc_d2_rad - d2;
                if (r_d2.valid && std::abs(da) > 1.0e-5) {
                    const double dy_dd2 = (r_d2.y_handoff_m - base.y_handoff_m) / da;
                    if (std::abs(dy_dd2) > 500.0) {
                        d2 = std::clamp(d2 - 0.85 * ey / dy_dd2,
                                        -constants::kTvcLimitRad, constants::kTvcLimitRad);
                    }
                }

                // Sensitivity w.r.t. d1 (pitch TVC) & burn_dur (energy/q shaping)
                PolicyParams p_d1 = p;
                p_d1.tvc_d1_rad = std::clamp(d1 + eps_a, -constants::kTvcLimitRad, constants::kTvcLimitRad);
                const auto r_d1 = rollout_to_handoff(est, mode, tb, 0.0, p_d1, 0.25);
                iters++;
                const double da1 = p_d1.tvc_d1_rad - d1;
                if (r_d1.valid && std::abs(da1) > 1.0e-5) {
                    const double dx_dd1 = (r_d1.x_handoff_m - base.x_handoff_m) / da1;
                    if (std::abs(dx_dd1) > 500.0) {
                        d1 = std::clamp(d1 - 0.70 * ex / dx_dd1,
                                        -constants::kTvcLimitRad, constants::kTvcLimitRad);
                    }
                }

                if (eq > 0.0 || std::abs(ey) > 1500.0) {
                    dur = std::min(22.0, dur + 0.6);
                    eta_des = std::min(eta_max_allowed, eta_des + 0.03);
                } else if (ex < -1800.0 && dur > 12.5) {
                    dur = std::max(constants::kBurnDurMinS, dur - 0.4);
                } else if (ex > 1000.0) {
                    dur = std::min(22.0, dur + 0.4);
                }
                eta_des = std::clamp(eta_des, constants::kThrottleMin, eta_max_allowed);
            }

            if (!out.pred.valid) {
                p.burn_dur_s = dur;
                p.eta_base = eta_des;
                p.tvc_d1_rad = std::clamp(d1, -constants::kTvcLimitRad, constants::kTvcLimitRad);
                p.tvc_d2_rad = std::clamp(d2, -constants::kTvcLimitRad, constants::kTvcLimitRad);
                out.pred = rollout_to_handoff(est, mode, tb, 0.0, p, 0.25);
                iters++;
            }
            out.pred.predictor_iters = iters;

            mem.t_burn_planned_s = dur;
            mem.d1_cmd_warm_rad = std::clamp(d1, -constants::kTvcLimitRad, constants::kTvcLimitRad);
            mem.d2_cmd_warm_rad = std::clamp(d2, -constants::kTvcLimitRad, constants::kTvcLimitRad);

            raw_throttle = eta_des;
            raw_d1 = d1;
            raw_d2 = d2;

            // Pre-schedule grid fins in last 1.0 s of burn to eliminate lag at Blend start
            if (dur - tb <= 1.0) {
                raw_cfx = 0.25 * mem.cfx_hi_warm;
                raw_cfy = 0.25 * mem.cfy_warm;
            }

            const double t_n = eta_des * constants::kMaxThrustN;
            out.available_lat_accel_mps2 = (t_n * std::sin(constants::kTvcLimitRad)) / est.mass_est_kg;
            out.requested_lat_accel_mps2 = (t_n * std::sin(std::abs(raw_d2))) / est.mass_est_kg;
            out.available_long_accel_mps2 = (t_n * std::sin(constants::kTvcLimitRad)) / est.mass_est_kg;
            out.requested_long_accel_mps2 = (t_n * std::sin(std::abs(raw_d1))) / est.mass_est_kg;
            out.sat.g_limit_active = (eta_des >= eta_g_cap - 1.0e-3);
            out.sat.propellant_limit_near = (est.mass_est_kg <= constants::kMinHandoffMassKg + 1200.0);
        } else if (mode == FlightMode::BLEND_SETTLE || mode == FlightMode::GRID_FIN_GUIDANCE) {
            const double z = est.pos_est_m.z;
            double cfx_hi = mem.cfx_hi_warm;
            double cfx_lo = mem.cfx_lo_warm;
            double cfy = mem.cfy_warm;

            // 2-stage Gauss-Newton Predictor-Corrector for (cfx_hi, cfx_lo, cfy)
            const int max_iters = 3;
            const double eps_c = 0.03;
            for (int iter = 0; iter < max_iters; ++iter) {
                p.cfx_hi = std::clamp(cfx_hi, -constants::kCfXLimit, constants::kCfXLimit);
                p.cfx_lo = std::clamp(cfx_lo, -constants::kCfXLimit, constants::kCfXLimit);
                p.cfy = std::clamp(cfy, -constants::kCfYLimit, constants::kCfYLimit);

                const auto base = rollout_to_handoff(est, mode, 0.0, tbl, p, 0.25);
                iters++;
                if (!base.valid) {
                    break;
                }
                out.pred = base;
                const double ex = base.x_handoff_m - x_target;
                const double ey = base.y_handoff_m - y_target;
                const double evx = base.vx_handoff_mps - vx_target;

                if (std::abs(ex) < 120.0 && std::abs(ey) < 50.0 && std::abs(evx) < 1.5) {
                    break;
                }

                const double prev_hi = p.cfx_hi;
                const double prev_lo = p.cfx_lo;
                const double prev_y = p.cfy;

                // Crossrange Jacobian d(y_f)/d(cfy)
                PolicyParams py = p;
                const double step_y = (p.cfy + eps_c <= constants::kCfYLimit) ? eps_c : -eps_c;
                py.cfy = p.cfy + step_y;
                const auto ry = rollout_to_handoff(est, mode, 0.0, tbl, py, 0.25);
                iters++;
                if (ry.valid) {
                    const double dy_dcy = (ry.y_handoff_m - base.y_handoff_m) / step_y;
                    if (std::abs(dy_dcy) > 100.0) {
                        cfy -= 0.75 * ey / dy_dcy;
                    }
                }

                // Downrange Jacobian: above 15 km tune cfx_hi for range; below 18 km jointly tune cfx_lo for (x, Vx)
                if (z > p.z_cfx_switch_m + 2000.0) {
                    PolicyParams px = p;
                    const double step_x = (p.cfx_hi + eps_c <= constants::kCfXLimit) ? eps_c : -eps_c;
                    px.cfx_hi = p.cfx_hi + step_x;
                    const auto rx = rollout_to_handoff(est, mode, 0.0, tbl, px, 0.25);
                    iters++;
                    if (rx.valid) {
                        const double dx_dcx = (rx.x_handoff_m - base.x_handoff_m) / step_x;
                        if (std::abs(dx_dcx) > 100.0) {
                            cfx_hi -= 0.70 * ex / dx_dcx;
                        }
                    }
                    // Gently bias cfx_lo toward meeting Vx = 60 m/s
                    cfx_lo = std::clamp(cfx_lo - 0.005 * evx, -constants::kCfXLimit, constants::kCfXLimit);
                } else {
                    PolicyParams px = p;
                    const double step_x = (p.cfx_lo + eps_c <= constants::kCfXLimit) ? eps_c : -eps_c;
                    px.cfx_lo = p.cfx_lo + step_x;
                    const auto rx = rollout_to_handoff(est, mode, 0.0, tbl, px, 0.25);
                    iters++;
                    if (rx.valid) {
                        const double dx_dc = (rx.x_handoff_m - base.x_handoff_m) / step_x;
                        const double dvx_dc = (rx.vx_handoff_mps - base.vx_handoff_mps) / step_x;
                        // Weighted Gauss-Newton step: strongly enforce x corridor bounds before Vx trim
                        const bool x_outside = (base.x_handoff_m < -4300.0 || base.x_handoff_m > 400.0);
                        const double wx = x_outside ? (1.0 / (250.0 * 250.0)) : (1.0 / (1100.0 * 1100.0));
                        const double wv = x_outside ? (1.0 / (40.0 * 40.0)) : (1.0 / (8.0 * 8.0));
                        const double grad = wx * ex * dx_dc + wv * evx * dvx_dc;
                        const double hess = wx * dx_dc * dx_dc + wv * dvx_dc * dvx_dc + 1.0e-3;
                        const double delta = -0.75 * grad / hess;
                        cfx_lo += delta;
                        if (z > p.z_cfx_switch_m - 2500.0 || x_outside) {
                            cfx_hi += 0.6 * delta;
                        }
                    }
                }

                const double d_hi = std::abs(std::clamp(cfx_hi, -constants::kCfXLimit, constants::kCfXLimit) - prev_hi);
                const double d_lo = std::abs(std::clamp(cfx_lo, -constants::kCfXLimit, constants::kCfXLimit) - prev_lo);
                const double d_y = std::abs(std::clamp(cfy, -constants::kCfYLimit, constants::kCfYLimit) - prev_y);
                if (d_hi < 5.0e-4 && d_lo < 5.0e-4 && d_y < 5.0e-4) {
                    break;
                }
            }

            mem.cfx_hi_warm = std::clamp(cfx_hi, -constants::kCfXLimit, constants::kCfXLimit);
            mem.cfx_lo_warm = std::clamp(cfx_lo, -constants::kCfXLimit, constants::kCfXLimit);
            mem.cfy_warm = std::clamp(cfy, -constants::kCfYLimit, constants::kCfYLimit);

            PolicyParams p_sol = p;
            p_sol.cfx_hi = mem.cfx_hi_warm;
            p_sol.cfx_lo = mem.cfx_lo_warm;
            p_sol.cfy = mem.cfy_warm;
            out.pred = rollout_to_handoff(est, mode, 0.0, tbl, p_sol, 0.25);
            out.pred.predictor_iters = iters + 1;

            const double cfx_unblended = (z > p.z_cfx_switch_m + 2500.0)
                                             ? cfx_hi
                                             : ((z < p.z_cfx_switch_m - 2500.0)
                                                    ? cfx_lo
                                                    : scheduled_cfx(z, p_sol));
            const double blend = (mode == FlightMode::BLEND_SETTLE)
                                     ? smoothstep01(tbl / constants::kBlendDurationS)
                                     : 1.0;
            raw_cfx = blend * cfx_unblended;
            raw_cfy = blend * cfy;

            // Compute available vs requested aerodynamic normal acceleration
            const double rho_est = atmosphere::density_kg_m3(z, est.density_scale_est);
            const units::Vec3 v_rel_est = est.vel_est_mps - est.wind_est_mps;
            const double q_est = 0.5 * rho_est * units::dot(v_rel_est, v_rel_est);
            const double qs_m = (q_est * constants::kRefAreaM2) / est.mass_est_kg;
            out.available_lat_accel_mps2 = qs_m * constants::kCfYLimit;
            out.requested_lat_accel_mps2 = qs_m * std::abs(raw_cfy);
            out.available_long_accel_mps2 = qs_m * constants::kCfXLimit;
            out.requested_long_accel_mps2 = qs_m * std::abs(raw_cfx);

            // Check feasibility when predictor settles below 12 km
            if (out.pred.valid && z < 12000.0) {
                const bool miss_x = (out.pred.x_handoff_m < constants::kHandoffXMinM - 100.0 ||
                                     out.pred.x_handoff_m > constants::kHandoffXMaxM + 100.0);
                const bool miss_y = (std::abs(out.pred.y_handoff_m) > constants::kHandoffYAbsMaxM + 100.0);
                out.infeasible = (miss_x || miss_y);
            }
        } else {
            // LANDING_HANDOFF: hold terminal fin trim cleanly with zero thrust/TVC
            raw_cfx = mem.prev_cmd.cf_x_cmd;
            raw_cfy = mem.prev_cmd.cf_y_cmd;
            out.pred = mem.last_pred;
            out.pred.predictor_iters = 0;
        }

        // Control Allocator: proactive saturation + slew-rate shaping BEFORE command issuance
        ControlCommand cmd{};
        cmd.t_exec_s = t_now;
        cmd.engine_on = (mode == FlightMode::ENTRY_BURN);

        if (cmd.engine_on) {
            const double t_clamped = std::clamp(raw_throttle, constants::kThrottleMin, constants::kThrottleMax);
            out.sat.throttle_min_sat = (raw_throttle <= constants::kThrottleMin + 1.0e-4);
            out.sat.throttle_max_sat = (raw_throttle >= constants::kThrottleMax - 1.0e-4);

            // Proactive command slew limiting relative to previous command & estimated actuator lag
            const double max_rate_band = 0.96 * constants::kThrottleRateLimitPerS * constants::kThrottleTauS;
            const double max_dt_step = 0.96 * constants::kThrottleRateLimitPerS * constants::kGuidanceDtS;
            const double prev_t = mem.prev_cmd.engine_on ? mem.prev_cmd.throttle_cmd : t_clamped;
            const double act_t = est.act_est.engine_on ? est.act_est.throttle : t_clamped;
            const double lo_t = std::max(act_t - max_rate_band, prev_t - max_dt_step);
            const double hi_t = std::min(act_t + max_rate_band, prev_t + max_dt_step);
            double t_shaped = (lo_t <= hi_t)
                                  ? std::clamp(t_clamped, lo_t, hi_t)
                                  : std::clamp(t_clamped, act_t - max_rate_band, act_t + max_rate_band);
            if (std::abs(t_shaped - t_clamped) > 1.0e-5) {
                out.sat.throttle_rate_sat = true;
            }
            cmd.throttle_cmd = std::clamp(t_shaped, constants::kThrottleMin, constants::kThrottleMax);
        } else {
            cmd.throttle_cmd = 0.0;
        }

        // TVC allocator (active in ENTRY_BURN, slews smoothly to 0 in BLEND_SETTLE)
        auto allocate_chan = [&](double raw_val, double prev_val, double act_est_val,
                                 double limit, double rate_limit, double tau_s,
                                 bool& out_pos_sat, bool& out_rate_sat) {
            const double pos_clamped = std::clamp(raw_val, -limit, limit);
            if (std::abs(raw_val) >= limit - 1.0e-6) {
                out_pos_sat = true;
            }
            const double max_rate_band = 0.96 * rate_limit * tau_s;
            const double max_step = 0.96 * rate_limit * constants::kGuidanceDtS;
            const double lo = std::max(act_est_val - max_rate_band, prev_val - max_step);
            const double hi = std::min(act_est_val + max_rate_band, prev_val + max_step);
            double shaped = pos_clamped;
            if (lo <= hi) {
                shaped = std::clamp(pos_clamped, lo, hi);
            } else {
                shaped = std::clamp(pos_clamped, act_est_val - max_rate_band, act_est_val + max_rate_band);
            }
            if (std::abs(shaped - pos_clamped) > 1.0e-6) {
                out_rate_sat = true;
            }
            return std::clamp(shaped, -limit, limit);
        };

        const double d1_raw = (mode == FlightMode::ENTRY_BURN) ? raw_d1 : 0.0;
        const double d2_raw = (mode == FlightMode::ENTRY_BURN) ? raw_d2 : 0.0;
        bool r_d1 = false, r_d2 = false;
        cmd.tvc_d1_cmd_rad = allocate_chan(
            d1_raw, mem.prev_cmd.tvc_d1_cmd_rad, est.act_est.tvc_d1_rad,
            constants::kTvcLimitRad, constants::kTvcRateLimitRadPerS, constants::kTvcTauS,
            out.sat.tvc_d1_sat, r_d1);
        cmd.tvc_d2_cmd_rad = allocate_chan(
            d2_raw, mem.prev_cmd.tvc_d2_cmd_rad, est.act_est.tvc_d2_rad,
            constants::kTvcLimitRad, constants::kTvcRateLimitRadPerS, constants::kTvcTauS,
            out.sat.tvc_d2_sat, r_d2);
        out.sat.tvc_rate_sat = (r_d1 || r_d2);

        // Grid-fin allocator
        bool r_fx = false, r_fy = false;
        cmd.cf_x_cmd = allocate_chan(
            raw_cfx, mem.prev_cmd.cf_x_cmd, est.act_est.cf_x,
            constants::kCfXLimit, constants::kFinRateLimitPerS, constants::kFinTauS,
            out.sat.cfx_sat, r_fx);
        cmd.cf_y_cmd = allocate_chan(
            raw_cfy, mem.prev_cmd.cf_y_cmd, est.act_est.cf_y,
            constants::kCfYLimit, constants::kFinRateLimitPerS, constants::kFinTauS,
            out.sat.cfy_sat, r_fy);
        out.sat.fin_rate_sat = (r_fx || r_fy);

        out.cmd = cmd;
        mem.prev_cmd = cmd;
        mem.last_pred = out.pred;
        return out;
    }
};

}  // namespace ethrealx::guidance
