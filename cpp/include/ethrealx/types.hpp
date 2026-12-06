#pragma once

#include <cstdint>
#include <deque>
#include <string>

#include "constants.hpp"
#include "units.hpp"

namespace ethrealx {

enum class FlightMode : int {
    COAST_TO_ENTRY_BURN = 0,
    ENTRY_BURN = 1,
    BLEND_SETTLE = 2,
    GRID_FIN_GUIDANCE = 3,
    LANDING_HANDOFF = 4,
};

inline const char* to_string(FlightMode m) {
    switch (m) {
        case FlightMode::COAST_TO_ENTRY_BURN: return "COAST_TO_ENTRY_BURN";
        case FlightMode::ENTRY_BURN: return "ENTRY_BURN";
        case FlightMode::BLEND_SETTLE: return "BLEND_SETTLE";
        case FlightMode::GRID_FIN_GUIDANCE: return "GRID_FIN_GUIDANCE";
        case FlightMode::LANDING_HANDOFF: return "LANDING_HANDOFF";
    }
    return "UNKNOWN";
}

/// Truth-only environmental and vehicle dispersions (NEVER exposed to FSW/Guidance).
struct TruthDispersions {
    uint64_t seed{0};
    bool is_corner{false};
    double density_scale{1.0};
    double fin_effectiveness{1.0};
    units::Vec3 wind_mps{0.0, 0.0, 0.0};
    units::Vec3 dr0_m{0.0, 0.0, 0.0};
    units::Vec3 dv0_mps{0.0, 0.0, 0.0};
    double mass_scale{1.0};
};

struct ActuatorState {
    bool engine_on{false};
    double throttle{0.0};
    double tvc_d1_rad{0.0};
    double tvc_d2_rad{0.0};
    double cf_x{0.0};
    double cf_y{0.0};
};

struct ActuatorRates {
    double throttle_rate_per_s{0.0};
    double tvc_d1_rate_rad_s{0.0};
    double tvc_d2_rate_rad_s{0.0};
    double cf_x_rate_per_s{0.0};
    double cf_y_rate_per_s{0.0};
};

struct ControlCommand {
    double t_exec_s{0.0};
    bool engine_on{false};
    double throttle_cmd{0.0};
    double tvc_d1_cmd_rad{0.0};
    double tvc_d2_cmd_rad{0.0};
    double cf_x_cmd{0.0};
    double cf_y_cmd{0.0};
};

struct TruthState {
    double t_s{0.0};
    units::Vec3 pos_m{constants::kNominalPos0};
    units::Vec3 vel_mps{constants::kNominalVel0};
    double mass_kg{constants::kNominalMass0Kg};
    ActuatorState act{};
};

/// Output of delayed + noisy navigation sensor; sole external state input to FSW.
struct NavMeasurement {
    double t_meas_s{0.0};
    units::Vec3 pos_meas_m{};
    units::Vec3 vel_meas_mps{};
};

/// Onboard filter + latency-compensated state + online parameter estimates.
struct EstimatorState {
    double t_exec_s{0.0};
    units::Vec3 pos_meas_filt_m{};
    units::Vec3 vel_meas_filt_mps{};
    units::Vec3 pos_est_m{};
    units::Vec3 vel_est_mps{};
    double mass_est_kg{constants::kNominalMass0Kg};
    double density_scale_est{1.0};
    units::Vec3 wind_est_mps{0.0, 0.0, 0.0};
    ActuatorState act_est{};
    // 6x6 diagonal/block EKF variances stored compactly
    double pos_var_m2{constants::kNavPosNoiseSigmaM * constants::kNavPosNoiseSigmaM};
    double vel_var_m2_s2{constants::kNavVelNoiseSigmaMps * constants::kNavVelNoiseSigmaMps};
    double mass_var_kg2{1500.0 * 1500.0};
    double rho_var{0.04};
};

struct ModeManagerState {
    FlightMode mode{FlightMode::COAST_TO_ENTRY_BURN};
    bool burn_latched{false};
    double burn_start_s{-1.0};
    double burn_end_s{-1.0};
    double blend_start_s{-1.0};
    double handoff_time_s{-1.0};
    int ignite_confirm_count{0};
    int cutoff_confirm_count{0};
    int handoff_confirm_count{0};
    bool infeasible_declared{false};
};

struct PredictionSummary {
    bool valid{false};
    double x_handoff_m{0.0};
    double y_handoff_m{0.0};
    double vx_handoff_mps{0.0};
    double vy_handoff_mps{0.0};
    double vz_handoff_mps{0.0};
    double m_handoff_kg{0.0};
    double q_peak_pa{0.0};
    double a_spec_peak_mps2{0.0};
    double t_handoff_s{0.0};
    int predictor_iters{0};
};

struct GuidanceMemory {
    double t_burn_planned_s{14.5};
    double d1_cmd_warm_rad{0.0};
    double d2_cmd_warm_rad{0.0};
    double cfx_hi_warm{0.25};
    double cfx_lo_warm{0.05};
    double cfy_warm{0.0};
    ControlCommand prev_cmd{};
    std::deque<ControlCommand> cmd_history{};
    PredictionSummary last_pred{};
};

struct SaturationFlags {
    bool throttle_min_sat{false};
    bool throttle_max_sat{false};
    bool tvc_d1_sat{false};
    bool tvc_d2_sat{false};
    bool cfx_sat{false};
    bool cfy_sat{false};
    bool throttle_rate_sat{false};
    bool tvc_rate_sat{false};
    bool fin_rate_sat{false};
    bool propellant_limit_near{false};
    bool g_limit_active{false};
};

struct GuidanceStepLog {
    double t_meas_s{0.0};
    double t_exec_s{0.0};
    FlightMode mode{FlightMode::COAST_TO_ENTRY_BURN};
    NavMeasurement nav{};
    EstimatorState est{};
    ControlCommand cmd{};
    PredictionSummary pred{};
    SaturationFlags sat{};
    double requested_lat_accel_mps2{0.0};
    double available_lat_accel_mps2{0.0};
    double requested_long_accel_mps2{0.0};
    double available_long_accel_mps2{0.0};
    bool infeasible{false};
};

struct PlantStepLog {
    double t_s{0.0};
    FlightMode mode{FlightMode::COAST_TO_ENTRY_BURN};
    TruthState truth{};
    ActuatorRates act_rates{};
    double dyn_pressure_pa{0.0};
    double spec_force_mps2{0.0};
    double speed_mps{0.0};
};

struct HandoffResult {
    bool reached{false};
    double t_handoff_s{0.0};
    units::Vec3 pos_m{};
    units::Vec3 vel_mps{};
    double mass_kg{0.0};
    FlightMode mode_at_handoff{FlightMode::COAST_TO_ENTRY_BURN};
    double q_peak_pa{0.0};
    double spec_force_peak_mps2{0.0};
    double ign_alt_m{0.0};
    double burn_duration_s{0.0};
    bool infeasible_declared{false};
    bool any_cmd_violation{false};
    bool any_rate_violation{false};
    bool any_prop_violation{false};
    bool any_q_violation{false};
    bool any_g_violation{false};
    bool valid_mode_before_handoff{false};
};

}  // namespace ethrealx
