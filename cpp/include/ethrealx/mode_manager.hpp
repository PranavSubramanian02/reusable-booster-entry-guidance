#pragma once

#include <algorithm>

#include "constants.hpp"
#include "dynamics.hpp"
#include "guidance_predictor.hpp"
#include "types.hpp"

namespace ethrealx::guidance {

class ModeManager {
public:
    void update(const EstimatorState& est, GuidanceMemory& mem, ModeManagerState& mm,
                double t_exec_s) const {
        const double z = est.pos_est_m.z;
        const double vz = est.vel_est_mps.z;

        // Pre-handoff terminal mode transition (proactive 1-cycle lookahead)
        if ((mm.mode == FlightMode::GRID_FIN_GUIDANCE || mm.mode == FlightMode::BLEND_SETTLE) &&
            vz < 0.0) {
            const double z_next = z + vz * constants::kGuidanceDtS;
            if (z <= constants::kHandoffAltM + 25.0 || z_next <= constants::kHandoffAltM + 10.0) {
                mm.handoff_confirm_count++;
                if (mm.handoff_confirm_count >= 1) {
                    mm.mode = FlightMode::LANDING_HANDOFF;
                    mm.handoff_time_s = t_exec_s;
                    return;
                }
            } else {
                mm.handoff_confirm_count = 0;
            }
        }

        if (mm.mode == FlightMode::COAST_TO_ENTRY_BURN) {
            if (!mm.burn_latched && z <= constants::kIgnAltMaxM && z >= constants::kIgnAltMinM) {
                PolicyParams p_now{};
                p_now.z_ign_m = z;
                p_now.burn_dur_s = 15.5;
                p_now.eta_base = 0.65;
                p_now.tvc_d1_rad = mem.d1_cmd_warm_rad;
                p_now.tvc_d2_rad = mem.d2_cmd_warm_rad;
                p_now.cfx_hi = 0.30;
                p_now.cfx_lo = 0.05;
                p_now.cfy = mem.cfy_warm;

                PolicyParams p_wait = p_now;
                p_wait.z_ign_m = std::max(constants::kIgnAltMinM, z + vz * 1.0);

                const auto pred_now = rollout_to_handoff(
                    est, FlightMode::COAST_TO_ENTRY_BURN, 0.0, 0.0, p_now, 0.30);
                const auto pred_wait = rollout_to_handoff(
                    est, FlightMode::COAST_TO_ENTRY_BURN, 0.0, 0.0, p_wait, 0.30);

                // Ignite lower (~60 km) where gravity re-acceleration post-MECO is minimized,
                // unless waiting increases predicted q_peak past the density-margined ceiling
                const double q_coast_margin = pred_wait.q_peak_pa * 1.22;
                const bool q_rising_threat =
                    (pred_wait.q_peak_pa > pred_now.q_peak_pa + 250.0) && (q_coast_margin > 63500.0);
                const bool target_window_trigger =
                    (z <= 60200.0 && pred_now.valid && pred_now.x_handoff_m >= -4500.0);
                const bool floor_guard = (z <= constants::kIgnAltMinM + 700.0);

                if (q_rising_threat || target_window_trigger || floor_guard) {
                    mm.ignite_confirm_count++;
                } else {
                    mm.ignite_confirm_count = 0;
                }

                if (mm.ignite_confirm_count >= 2 || z <= constants::kIgnAltMinM + 350.0) {
                    mm.mode = FlightMode::ENTRY_BURN;
                    mm.burn_latched = true;
                    mm.burn_start_s = t_exec_s;
                    mm.ignite_confirm_count = 0;
                    mm.cutoff_confirm_count = 0;
                }
            }
            return;
        }

        if (mm.mode == FlightMode::ENTRY_BURN) {
            const double tb = t_exec_s - mm.burn_start_s;
            const dynamics::EnvModelParams env_est{est.density_scale_est, 1.0, est.wind_est_mps};
            const units::Vec3 f_aero = dynamics::compute_aero_force(
                est.pos_est_m, est.vel_est_mps, est.act_est.cf_x, est.act_est.cf_y, env_est);
            const double m_g_floor =
                (constants::kThrottleMin * constants::kMaxThrustN + units::norm(f_aero)) /
                (5.44 * constants::kG0Mps2);
            const double m_next =
                est.mass_est_kg - (constants::kThrottleMin * constants::kMaxThrustN / constants::kExhaustVelMps) * 0.22;

            if (tb >= constants::kBurnDurMaxS - constants::kGuidanceDtS) {
                mm.mode = FlightMode::BLEND_SETTLE;
                mm.burn_end_s = t_exec_s;
                mm.blend_start_s = t_exec_s;
                return;
            }

            if (tb >= constants::kBurnDurMinS) {
                if (m_next <= std::max(constants::kMinHandoffMassKg + 100.0, m_g_floor)) {
                    mm.mode = FlightMode::BLEND_SETTLE;
                    mm.burn_end_s = t_exec_s;
                    mm.blend_start_s = t_exec_s;
                    return;
                }

                PolicyParams p_cut{};
                p_cut.burn_dur_s = tb;
                p_cut.eta_base = 0.64;
                p_cut.tvc_d1_rad = mem.d1_cmd_warm_rad;
                p_cut.tvc_d2_rad = mem.d2_cmd_warm_rad;
                p_cut.cfx_hi = 0.30;
                p_cut.cfx_lo = 0.04;
                p_cut.cfy = mem.cfy_warm;
                const auto pred_cut = rollout_to_handoff(
                    est, FlightMode::ENTRY_BURN, tb, 0.0, p_cut, 0.25);

                const double q_margin = pred_cut.q_peak_pa * 1.22;
                const bool q_safe = (q_margin <= 60500.0);
                const bool y_safe = (std::abs(pred_cut.y_handoff_m) <= 1400.0 || tb >= 18.0);
                const bool x_getting_short = (pred_cut.x_handoff_m < -3200.0);
                const bool range_safe = (!pred_cut.valid || pred_cut.x_handoff_m <= -1200.0);
                if ((q_safe && x_getting_short && y_safe && tb >= 12.2) ||
                    (tb >= mem.t_burn_planned_s && q_safe && y_safe) ||
                    (q_safe && range_safe && y_safe && tb >= 14.5)) {
                    mm.cutoff_confirm_count++;
                } else {
                    mm.cutoff_confirm_count = 0;
                }
                if (mm.cutoff_confirm_count >= 2) {
                    mm.mode = FlightMode::BLEND_SETTLE;
                    mm.burn_end_s = t_exec_s;
                    mm.blend_start_s = t_exec_s;
                    mm.cutoff_confirm_count = 0;
                }
            }
            return;
        }

        if (mm.mode == FlightMode::BLEND_SETTLE) {
            if (t_exec_s - mm.blend_start_s >= constants::kBlendDurationS - 1.0e-6) {
                mm.mode = FlightMode::GRID_FIN_GUIDANCE;
            }
        }
    }
};

}  // namespace ethrealx::guidance
