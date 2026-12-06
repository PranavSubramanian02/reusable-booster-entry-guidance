#pragma once

#include <algorithm>
#include <cmath>
#include <deque>

#include "actuators.hpp"
#include "constants.hpp"
#include "dynamics.hpp"
#include "integrator.hpp"
#include "types.hpp"

namespace ethrealx::estimator {

inline ControlCommand lookup_cmd(const std::deque<ControlCommand>& history, double t_s) {
    if (history.empty()) {
        return ControlCommand{};
    }
    ControlCommand active = history.front();
    for (const auto& c : history) {
        if (c.t_exec_s <= t_s + 1.0e-9) {
            active = c;
        } else {
            break;
        }
    }
    return active;
}

/// Propagates an internal state snapshot across [t0, t1] using stored ZOH command history.
inline TruthState propagate_with_history(const TruthState& init, double t_end_s,
                                         const std::deque<ControlCommand>& history,
                                         const dynamics::EnvModelParams& env,
                                         double sub_dt_s = 0.02) {
    TruthState s = init;
    double t = s.t_s;
    while (t < t_end_s - 1.0e-9) {
        const double h = std::min(sub_dt_s, t_end_s - t);
        const ControlCommand cmd = lookup_cmd(history, t);
        s = integrator::rk4_step(s, cmd, env, h);
        t = s.t_s;
    }
    return s;
}

/// Continuous-discrete EKF at t_meas + online mass/density estimation + 0.2 s latency compensation.
class StateEstimator {
public:
    void initialize(const NavMeasurement& nav0, double t_exec_s) {
        initialized_ = true;
        t_meas_prev_s_ = nav0.t_meas_s;
        state_.t_exec_s = t_exec_s;
        state_.pos_meas_filt_m = nav0.pos_meas_m;
        state_.vel_meas_filt_mps = nav0.vel_meas_mps;
        state_.pos_est_m = nav0.pos_meas_m;
        state_.vel_est_mps = nav0.vel_meas_mps;
        state_.mass_est_kg = constants::kNominalMass0Kg;
        mass_at_meas_kg_ = constants::kNominalMass0Kg;
        state_.density_scale_est = 1.0;
        state_.wind_est_mps = {0.0, 0.0, 0.0};
        state_.act_est = ActuatorState{};
        act_at_meas_ = ActuatorState{};

        // Per-axis 2x2 covariance [p_rr, p_rv, p_vv]
        p_rr_ = constants::kNavPosNoiseSigmaM * constants::kNavPosNoiseSigmaM;
        p_rv_ = 0.0;
        p_vv_ = constants::kNavVelNoiseSigmaMps * constants::kNavVelNoiseSigmaMps;
        burn_elapsed_meas_s_ = 0.0;
        inv_mass_est_ = 1.0 / constants::kNominalMass0Kg;
        inv_mass_var_ = std::pow(0.025 / constants::kNominalMass0Kg, 2);
        rho_var_ = 0.15 * 0.15;
    }

    EstimatorState update(const NavMeasurement& nav, double t_exec_s,
                          const std::deque<ControlCommand>& cmd_history) {
        if (!initialized_) {
            initialize(nav, t_exec_s);
            return state_;
        }

        const double dt_meas = nav.t_meas_s - t_meas_prev_s_;
        const dynamics::EnvModelParams env_est{
            state_.density_scale_est, 1.0, state_.wind_est_mps};

        if (dt_meas > 1.0e-6) {
            TruthState s_meas_prev{};
            s_meas_prev.t_s = t_meas_prev_s_;
            s_meas_prev.pos_m = state_.pos_meas_filt_m;
            s_meas_prev.vel_mps = state_.vel_meas_filt_mps;
            s_meas_prev.mass_kg = mass_at_meas_kg_;
            s_meas_prev.act = act_at_meas_;

            const TruthState s_pred = propagate_with_history(
                s_meas_prev, nav.t_meas_s, cmd_history, env_est, 0.02);

            // Process noise depends on whether thrust or high-q uncertainty is active
            double q_pa = 0.0;
            const units::Vec3 f_aero = dynamics::compute_aero_force(
                s_pred.pos_m, s_pred.vel_mps, s_pred.act.cf_x, s_pred.act.cf_y, env_est, &q_pa);
            const double accel_uncert =
                (s_pred.act.engine_on ? 2.2 : 0.35) + 0.25 * (units::norm(f_aero) / s_pred.mass_kg);
            const double q_a2 = accel_uncert * accel_uncert;

            // Covariance prediction for F = [[1, dt], [0, 1]], G = [0.5*dt^2, dt]
            const double dt2 = dt_meas * dt_meas;
            const double dt3 = dt2 * dt_meas;
            const double dt4 = dt2 * dt2;
            const double p_rr_pred = p_rr_ + 2.0 * dt_meas * p_rv_ + dt2 * p_vv_ + 0.25 * dt4 * q_a2;
            const double p_rv_pred = p_rv_ + dt_meas * p_vv_ + 0.5 * dt3 * q_a2;
            const double p_vv_pred = p_vv_ + dt2 * q_a2;

            // Sequential uncorrelated position & velocity measurement updates
            const double r_pos = constants::kNavPosNoiseSigmaM * constants::kNavPosNoiseSigmaM;
            const double s_r = p_rr_pred + r_pos;
            const double kr_r = p_rr_pred / s_r;
            const double kr_v = p_rv_pred / s_r;

            const units::Vec3 innov_r = nav.pos_meas_m - s_pred.pos_m;
            units::Vec3 pos_upd = s_pred.pos_m + kr_r * innov_r;
            units::Vec3 vel_upd = s_pred.vel_mps + kr_v * innov_r;

            const double p_rr_mid = (1.0 - kr_r) * p_rr_pred;
            const double p_rv_mid = (1.0 - kr_r) * p_rv_pred;
            const double p_vv_mid = p_vv_pred - kr_v * p_rv_pred;

            const double r_vel = constants::kNavVelNoiseSigmaMps * constants::kNavVelNoiseSigmaMps;
            const double s_v = p_vv_mid + r_vel;
            const double kv_r = p_rv_mid / s_v;
            const double kv_v = p_vv_mid / s_v;

            const units::Vec3 innov_v = nav.vel_meas_mps - vel_upd;
            pos_upd += kv_r * innov_v;
            vel_upd += kv_v * innov_v;

            p_rr_ = p_rr_mid - kv_r * p_rv_mid;
            p_rv_ = p_rv_mid * (1.0 - kv_v);
            p_vv_ = (1.0 - kv_v) * p_vv_mid;

            state_.pos_meas_filt_m = pos_upd;
            state_.vel_meas_filt_mps = vel_upd;
            mass_at_meas_kg_ = s_pred.mass_kg;
            act_at_meas_ = s_pred.act;
            t_meas_prev_s_ = nav.t_meas_s;

            // Online parameter estimation from velocity innovation (strictly no truth access)
            const units::Vec3 vel_residual = nav.vel_meas_mps - s_pred.vel_mps;
            if (s_pred.act.engine_on && s_pred.act.throttle > 0.0) {
                inv_mass_est_ = 1.0 / mass_at_meas_kg_;
                burn_elapsed_meas_s_ += dt_meas;
                // Wait 0.4 s past ignition transient, then refine 1/m from thrust-axis accel residual
                if (burn_elapsed_meas_s_ >= 0.4) {
                    const units::Vec3 f_thrust = dynamics::compute_thrust_force(s_pred.vel_mps, s_pred.act);
                    const double thrust_n = units::norm(f_thrust);
                    if (thrust_n > 1.0e5) {
                        const units::Vec3 u_t = f_thrust / thrust_n;
                        const double dv_res_t = units::dot(vel_residual, u_t);
                        const double h = thrust_n * dt_meas;
                        const double r_meas = r_vel + p_vv_pred;
                        const double s_m = h * h * inv_mass_var_ + r_meas;
                        const double k_m = (inv_mass_var_ * h) / s_m;
                        inv_mass_est_ += k_m * dv_res_t;
                        inv_mass_var_ = std::max(1.0e-16, (1.0 - k_m * h) * inv_mass_var_);
                        const double m_new = std::clamp(
                            1.0 / inv_mass_est_,
                            constants::kMinHandoffMassKg,
                            1.05 * constants::kNominalMass0Kg);
                        mass_at_meas_kg_ = m_new;
                        inv_mass_est_ = 1.0 / m_new;
                    }
                }
            } else if (q_pa > 5000.0 && !s_pred.act.engine_on) {
                // Estimate effective atmospheric density scale from drag-axis deceleration residual
                const double a_drag_nom = units::norm(f_aero) / s_pred.mass_kg;
                if (a_drag_nom > 3.0) {
                    const units::Vec3 u_drag = units::normalized(f_aero);
                    const double dv_res_d = units::dot(vel_residual, u_drag);
                    const double h = (a_drag_nom / state_.density_scale_est) * dt_meas;
                    const double r_meas = r_vel + p_vv_pred + 0.10;
                    const double s_rho = h * h * rho_var_ + r_meas;
                    const double k_rho = (rho_var_ * h) / s_rho;
                    state_.density_scale_est = std::clamp(
                        state_.density_scale_est + k_rho * dv_res_d, 0.72, 1.28);
                    rho_var_ = std::max(1.0e-4, (1.0 - k_rho * h) * rho_var_);
                }
            }
        }

        // Latency compensation: propagate filtered state from t_meas -> t_exec (0.20 s)
        TruthState s_at_meas{};
        s_at_meas.t_s = t_meas_prev_s_;
        s_at_meas.pos_m = state_.pos_meas_filt_m;
        s_at_meas.vel_mps = state_.vel_meas_filt_mps;
        s_at_meas.mass_kg = mass_at_meas_kg_;
        s_at_meas.act = act_at_meas_;

        const TruthState s_now = propagate_with_history(
            s_at_meas, t_exec_s, cmd_history,
            {state_.density_scale_est, 1.0, state_.wind_est_mps}, 0.02);

        state_.t_exec_s = t_exec_s;
        state_.pos_est_m = s_now.pos_m;
        state_.vel_est_mps = s_now.vel_mps;
        state_.mass_est_kg = s_now.mass_kg;
        state_.act_est = s_now.act;
        state_.pos_var_m2 = p_rr_;
        state_.vel_var_m2_s2 = p_vv_;
        state_.mass_var_kg2 = inv_mass_var_ * std::pow(state_.mass_est_kg, 4);
        state_.rho_var = rho_var_;
        return state_;
    }

private:
    bool initialized_{false};
    double t_meas_prev_s_{0.0};
    EstimatorState state_{};
    ActuatorState act_at_meas_{};
    double mass_at_meas_kg_{constants::kNominalMass0Kg};
    double p_rr_{225.0};
    double p_rv_{0.0};
    double p_vv_{0.64};
    double burn_elapsed_meas_s_{0.0};
    double inv_mass_est_{1.0 / constants::kNominalMass0Kg};
    double inv_mass_var_{0.0};
    double rho_var_{0.0625};
};

}  // namespace ethrealx::estimator
