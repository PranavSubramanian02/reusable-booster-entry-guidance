#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include "actuators.hpp"
#include "constants.hpp"
#include "dynamics.hpp"
#include "estimator.hpp"
#include "guidance.hpp"
#include "integrator.hpp"
#include "mode_manager.hpp"
#include "nav_sensor.hpp"
#include "types.hpp"

namespace ethrealx::sim {

struct SimOutput {
    TruthDispersions disp{};
    HandoffResult handoff{};
    std::vector<PlantStepLog> plant_logs{};
    std::vector<GuidanceStepLog> guidance_logs{};
};

inline SimOutput run_simulation(const TruthDispersions& disp,
                                double plant_dt_s = constants::kPlantDtS,
                                bool record_time_series = true) {
    SimOutput out{};
    out.disp = disp;

    TruthState truth{};
    truth.t_s = 0.0;
    truth.pos_m = constants::kNominalPos0 + disp.dr0_m;
    truth.vel_mps = constants::kNominalVel0 + disp.dv0_mps;
    truth.mass_kg = constants::kNominalMass0Kg * disp.mass_scale;
    truth.act = ActuatorState{};

    const dynamics::EnvModelParams truth_env{
        disp.density_scale, disp.fin_effectiveness, disp.wind_mps};

    nav::NavSensor nav_sensor(disp.seed);
    estimator::StateEstimator est_filter{};
    guidance::ModeManager mode_mgr{};
    guidance::GuidanceController controller{};

    ModeManagerState mm{};
    GuidanceMemory mem{};
    ControlCommand active_cmd{};

    const int steps_per_guid = static_cast<int>(std::llround(constants::kGuidanceDtS / plant_dt_s));
    const int max_guid_cycles = static_cast<int>(280.0 / constants::kGuidanceDtS);

    double q_peak_pa = 0.0;
    double g_peak_mps2 = 0.0;
    bool any_cmd_viol = false;
    bool any_rate_viol = false;
    bool any_prop_viol = false;
    bool any_q_viol = false;
    bool any_g_viol = false;
    double ign_alt_m = 0.0;
    bool ign_logged = false;

    for (int g_cycle = 0; g_cycle < max_guid_cycles; ++g_cycle) {
        const double t_exec = g_cycle * constants::kGuidanceDtS;
        nav_sensor.record_truth_sample(truth);
        const NavMeasurement nav_meas = nav_sensor.measure(t_exec);

        const EstimatorState est_state = est_filter.update(nav_meas, t_exec, mem.cmd_history);
        const FlightMode prev_mode = mm.mode;
        mode_mgr.update(est_state, mem, mm, t_exec);
        if (prev_mode != FlightMode::ENTRY_BURN && mm.mode == FlightMode::ENTRY_BURN && !ign_logged) {
            ign_alt_m = truth.pos_m.z;
            ign_logged = true;
        }

        const auto guid_out = controller.compute(est_state, mm, mem);
        active_cmd = guid_out.cmd;
        if (guid_out.infeasible) {
            mm.infeasible_declared = true;
        }

        mem.cmd_history.push_back(active_cmd);
        while (mem.cmd_history.size() > 16) {
            mem.cmd_history.pop_front();
        }

        // Check command limits strictly on issued FSW command
        if (active_cmd.engine_on) {
            if (active_cmd.throttle_cmd < constants::kThrottleMin - 1.0e-6 ||
                active_cmd.throttle_cmd > constants::kThrottleMax + 1.0e-6) {
                any_cmd_viol = true;
            }
        } else if (std::abs(active_cmd.throttle_cmd) > 1.0e-9) {
            any_cmd_viol = true;
        }
        if (std::abs(active_cmd.tvc_d1_cmd_rad) > constants::kTvcLimitRad + 1.0e-6 ||
            std::abs(active_cmd.tvc_d2_cmd_rad) > constants::kTvcLimitRad + 1.0e-6 ||
            std::abs(active_cmd.cf_x_cmd) > constants::kCfXLimit + 1.0e-6 ||
            std::abs(active_cmd.cf_y_cmd) > constants::kCfYLimit + 1.0e-6) {
            any_cmd_viol = true;
        }

        if (record_time_series) {
            GuidanceStepLog glog{};
            glog.t_meas_s = nav_meas.t_meas_s;
            glog.t_exec_s = t_exec;
            glog.mode = mm.mode;
            glog.nav = nav_meas;
            glog.est = est_state;
            glog.cmd = active_cmd;
            glog.pred = guid_out.pred;
            glog.sat = guid_out.sat;
            glog.requested_lat_accel_mps2 = guid_out.requested_lat_accel_mps2;
            glog.available_lat_accel_mps2 = guid_out.available_lat_accel_mps2;
            glog.requested_long_accel_mps2 = guid_out.requested_long_accel_mps2;
            glog.available_long_accel_mps2 = guid_out.available_long_accel_mps2;
            glog.infeasible = mm.infeasible_declared;
            out.guidance_logs.push_back(glog);
        }

        for (int s_idx = 0; s_idx < steps_per_guid; ++s_idx) {
            const auto deriv = dynamics::evaluate_ode(truth, active_cmd, truth_env);
            q_peak_pa = std::max(q_peak_pa, deriv.dyn_pressure_pa);
            g_peak_mps2 = std::max(g_peak_mps2, deriv.spec_force_mps2);

            if (deriv.dyn_pressure_pa > constants::kMaxDynPressurePa + 1.0) {
                any_q_viol = true;
            }
            if (deriv.spec_force_mps2 > constants::kMaxSpecForceMps2 + 1.0e-3) {
                any_g_viol = true;
            }
            if (truth.mass_kg < constants::kMinHandoffMassKg - 1.0e-3) {
                any_prop_viol = true;
            }
            if (std::abs(deriv.act_rates.tvc_d1_rate_rad_s) > constants::kTvcRateLimitRadPerS + 1.0e-6 ||
                std::abs(deriv.act_rates.tvc_d2_rate_rad_s) > constants::kTvcRateLimitRadPerS + 1.0e-6 ||
                std::abs(deriv.act_rates.cf_x_rate_per_s) > constants::kFinRateLimitPerS + 1.0e-6 ||
                std::abs(deriv.act_rates.cf_y_rate_per_s) > constants::kFinRateLimitPerS + 1.0e-6) {
                any_rate_viol = true;
            }

            if (record_time_series) {
                PlantStepLog plog{};
                plog.t_s = truth.t_s;
                plog.mode = mm.mode;
                plog.truth = truth;
                plog.act_rates = deriv.act_rates;
                plog.dyn_pressure_pa = deriv.dyn_pressure_pa;
                plog.spec_force_mps2 = deriv.spec_force_mps2;
                plog.speed_mps = units::norm(truth.vel_mps);
                out.plant_logs.push_back(plog);
            }

            const TruthState truth_next = integrator::rk4_step(
                truth, active_cmd, truth_env, plant_dt_s);

            TruthState crossing{};
            if (integrator::check_and_interpolate_handoff(
                    truth, truth_next, constants::kHandoffAltM, crossing)) {
                if (record_time_series) {
                    const auto d_cross = dynamics::evaluate_ode(crossing, active_cmd, truth_env);
                    PlantStepLog plog{};
                    plog.t_s = crossing.t_s;
                    plog.mode = mm.mode;
                    plog.truth = crossing;
                    plog.act_rates = d_cross.act_rates;
                    plog.dyn_pressure_pa = d_cross.dyn_pressure_pa;
                    plog.spec_force_mps2 = d_cross.spec_force_mps2;
                    plog.speed_mps = units::norm(crossing.vel_mps);
                    out.plant_logs.push_back(plog);
                }

                out.handoff.reached = true;
                out.handoff.t_handoff_s = crossing.t_s;
                out.handoff.pos_m = crossing.pos_m;
                out.handoff.vel_mps = crossing.vel_mps;
                out.handoff.mass_kg = crossing.mass_kg;
                out.handoff.mode_at_handoff = mm.mode;
                out.handoff.q_peak_pa = q_peak_pa;
                out.handoff.spec_force_peak_mps2 = g_peak_mps2;
                out.handoff.ign_alt_m = ign_alt_m;
                out.handoff.burn_duration_s =
                    (mm.burn_start_s >= 0.0 && mm.burn_end_s >= 0.0)
                        ? (mm.burn_end_s - mm.burn_start_s)
                        : 0.0;
                out.handoff.infeasible_declared = mm.infeasible_declared;
                out.handoff.any_cmd_violation = any_cmd_viol;
                out.handoff.any_rate_violation = any_rate_viol;
                out.handoff.any_prop_violation = any_prop_viol || (crossing.mass_kg < constants::kMinHandoffMassKg);
                out.handoff.any_q_violation = any_q_viol;
                out.handoff.any_g_violation = any_g_viol;
                out.handoff.valid_mode_before_handoff = (mm.mode == FlightMode::LANDING_HANDOFF);
                return out;
            }
            truth = truth_next;
        }
    }
    return out;
}

}  // namespace ethrealx::sim
