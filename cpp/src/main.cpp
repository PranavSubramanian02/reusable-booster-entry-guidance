#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <random>
#include <thread>
#include <vector>

#include "ethrealx/constants.hpp"
#include "ethrealx/simulator.hpp"
#include "ethrealx/types.hpp"

namespace fs = std::filesystem;

namespace {

void write_plant_csv(const fs::path& path, const std::vector<ethrealx::PlantStepLog>& logs) {
    std::ofstream f(path);
    f << std::setprecision(10);
    f << "t_s,mode,mode_id,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps,mass_kg,speed_mps,"
         "q_pa,spec_force_mps2,engine_on,throttle,tvc_d1_rad,tvc_d2_rad,cf_x,cf_y,"
         "throttle_rate_per_s,tvc_d1_rate_rad_s,tvc_d2_rate_rad_s,cf_x_rate_per_s,cf_y_rate_per_s\n";
    for (const auto& l : logs) {
        f << l.t_s << "," << ethrealx::to_string(l.mode) << "," << static_cast<int>(l.mode) << ","
          << l.truth.pos_m.x << "," << l.truth.pos_m.y << "," << l.truth.pos_m.z << ","
          << l.truth.vel_mps.x << "," << l.truth.vel_mps.y << "," << l.truth.vel_mps.z << ","
          << l.truth.mass_kg << "," << l.speed_mps << ","
          << l.dyn_pressure_pa << "," << l.spec_force_mps2 << ","
          << (l.truth.act.engine_on ? 1 : 0) << "," << l.truth.act.throttle << ","
          << l.truth.act.tvc_d1_rad << "," << l.truth.act.tvc_d2_rad << ","
          << l.truth.act.cf_x << "," << l.truth.act.cf_y << ","
          << l.act_rates.throttle_rate_per_s << ","
          << l.act_rates.tvc_d1_rate_rad_s << "," << l.act_rates.tvc_d2_rate_rad_s << ","
          << l.act_rates.cf_x_rate_per_s << "," << l.act_rates.cf_y_rate_per_s << "\n";
    }
}

void write_guidance_csv(const fs::path& path, const std::vector<ethrealx::GuidanceStepLog>& logs) {
    std::ofstream f(path);
    f << std::setprecision(10);
    f << "t_meas_s,t_exec_s,mode,mode_id,"
         "x_nav_m,y_nav_m,z_nav_m,vx_nav_mps,vy_nav_mps,vz_nav_mps,"
         "x_est_m,y_est_m,z_est_m,vx_est_mps,vy_est_mps,vz_est_mps,mass_est_kg,rho_scale_est,"
         "engine_on_cmd,throttle_cmd,tvc_d1_cmd_rad,tvc_d2_cmd_rad,cf_x_cmd,cf_y_cmd,"
         "pred_valid,pred_x_m,pred_y_m,pred_vx_mps,pred_vy_mps,pred_vz_mps,pred_m_kg,"
         "pred_q_peak_pa,pred_g_peak_mps2,pred_iters,"
         "req_lat_accel,avail_lat_accel,req_long_accel,avail_long_accel,"
         "sat_t_min,sat_t_max,sat_d1,sat_d2,sat_cfx,sat_cfy,sat_t_rate,sat_tvc_rate,sat_fin_rate,"
         "sat_prop_near,sat_g_lim,infeasible\n";
    for (const auto& l : logs) {
        f << l.t_meas_s << "," << l.t_exec_s << ","
          << ethrealx::to_string(l.mode) << "," << static_cast<int>(l.mode) << ","
          << l.nav.pos_meas_m.x << "," << l.nav.pos_meas_m.y << "," << l.nav.pos_meas_m.z << ","
          << l.nav.vel_meas_mps.x << "," << l.nav.vel_meas_mps.y << "," << l.nav.vel_meas_mps.z << ","
          << l.est.pos_est_m.x << "," << l.est.pos_est_m.y << "," << l.est.pos_est_m.z << ","
          << l.est.vel_est_mps.x << "," << l.est.vel_est_mps.y << "," << l.est.vel_est_mps.z << ","
          << l.est.mass_est_kg << "," << l.est.density_scale_est << ","
          << (l.cmd.engine_on ? 1 : 0) << "," << l.cmd.throttle_cmd << ","
          << l.cmd.tvc_d1_cmd_rad << "," << l.cmd.tvc_d2_cmd_rad << ","
          << l.cmd.cf_x_cmd << "," << l.cmd.cf_y_cmd << ","
          << (l.pred.valid ? 1 : 0) << ","
          << l.pred.x_handoff_m << "," << l.pred.y_handoff_m << ","
          << l.pred.vx_handoff_mps << "," << l.pred.vy_handoff_mps << "," << l.pred.vz_handoff_mps << ","
          << l.pred.m_handoff_kg << "," << l.pred.q_peak_pa << "," << l.pred.a_spec_peak_mps2 << ","
          << l.pred.predictor_iters << ","
          << l.requested_lat_accel_mps2 << "," << l.available_lat_accel_mps2 << ","
          << l.requested_long_accel_mps2 << "," << l.available_long_accel_mps2 << ","
          << (l.sat.throttle_min_sat ? 1 : 0) << "," << (l.sat.throttle_max_sat ? 1 : 0) << ","
          << (l.sat.tvc_d1_sat ? 1 : 0) << "," << (l.sat.tvc_d2_sat ? 1 : 0) << ","
          << (l.sat.cfx_sat ? 1 : 0) << "," << (l.sat.cfy_sat ? 1 : 0) << ","
          << (l.sat.throttle_rate_sat ? 1 : 0) << "," << (l.sat.tvc_rate_sat ? 1 : 0) << ","
          << (l.sat.fin_rate_sat ? 1 : 0) << "," << (l.sat.propellant_limit_near ? 1 : 0) << ","
          << (l.sat.g_limit_active ? 1 : 0) << "," << (l.infeasible ? 1 : 0) << "\n";
    }
}

/// Deterministic 9D Latin Hypercube Sampling (100 cases) + 20 extreme corners = 120 cases.
std::vector<ethrealx::TruthDispersions> generate_mc_dispersions(uint64_t master_seed = 20261206ULL) {
    std::mt19937_64 rng(master_seed);
    constexpr int kLhsCount = 100;
    constexpr int kDims = 9;

    std::array<std::vector<int>, kDims> perms;
    for (int d = 0; d < kDims; ++d) {
        perms[d].resize(kLhsCount);
        std::iota(perms[d].begin(), perms[d].end(), 0);
        std::shuffle(perms[d].begin(), perms[d].end(), rng);
    }

    std::uniform_real_distribution<double> u01(0.0, 1.0);
    auto sample_dim = [&](int i, int d, double lo, double hi) {
        const double u = (static_cast<double>(perms[d][i]) + u01(rng)) / static_cast<double>(kLhsCount);
        return lo + u * (hi - lo);
    };

    std::vector<ethrealx::TruthDispersions> out;
    out.reserve(120);

    for (int i = 0; i < kLhsCount; ++i) {
        ethrealx::TruthDispersions td{};
        td.seed = 1000ULL + static_cast<uint64_t>(i);
        td.is_corner = false;
        td.density_scale = sample_dim(i, 0, 0.75, 1.25);
        td.fin_effectiveness = sample_dim(i, 1, 0.80, 1.15);
        td.wind_mps.x = sample_dim(i, 2, -35.0, 35.0);
        td.wind_mps.y = sample_dim(i, 3, -35.0, 35.0);
        td.dr0_m.x = sample_dim(i, 4, -5000.0, 5000.0);
        td.dr0_m.y = sample_dim(i, 5, -3000.0, 3000.0);
        td.dr0_m.z = sample_dim(i, 6, -1000.0, 1000.0);
        // Sample velocity and mass dispersions using deterministic per-case seed
        std::mt19937_64 case_rng(td.seed);
        std::uniform_real_distribution<double> uvx(-40.0, 40.0);
        std::uniform_real_distribution<double> uvy(-40.0, 40.0);
        std::uniform_real_distribution<double> uvz(-25.0, 25.0);
        td.dv0_mps.x = uvx(case_rng);
        td.dv0_mps.y = uvy(case_rng);
        td.dv0_mps.z = uvz(case_rng);
        td.mass_scale = sample_dim(i, 8, 0.96, 1.04);
        // Use LHS dim 7 to perturb vx cleanly as well
        td.dv0_mps.x = sample_dim(i, 7, -40.0, 40.0);
        out.push_back(td);
    }

    // 20 deterministic corner/adversarial stress cases
    for (int c = 0; c < 20; ++c) {
        ethrealx::TruthDispersions td{};
        td.seed = 2000ULL + static_cast<uint64_t>(c);
        td.is_corner = true;
        td.density_scale = (c & 1) ? 1.25 : 0.75;
        td.fin_effectiveness = (c & 2) ? 0.80 : 1.15;
        td.wind_mps.x = (c & 4) ? 35.0 : -35.0;
        td.wind_mps.y = (c & 8) ? 35.0 : -35.0;
        td.mass_scale = (c & 16) ? 0.96 : 1.04;
        td.dr0_m.x = ((c % 3) == 0) ? 5000.0 : (((c % 3) == 1) ? -5000.0 : 0.0);
        td.dr0_m.y = ((c % 2) == 0) ? 3000.0 : -3000.0;
        td.dr0_m.z = ((c % 4) < 2) ? -1000.0 : 1000.0;
        td.dv0_mps.x = ((c % 5) < 2) ? 40.0 : -40.0;
        td.dv0_mps.y = ((c % 2) == 0) ? 40.0 : -40.0;
        td.dv0_mps.z = ((c % 3) == 0) ? -25.0 : 25.0;
        out.push_back(td);
    }

    return out;
}

}  // namespace

int main(int argc, char** argv) {
    fs::path out_dir = (argc > 1) ? fs::path(argv[1]) : fs::path("outputs");
    fs::create_directories(out_dir);

    // 1. Nominal run at 100 Hz
    ethrealx::TruthDispersions nom_disp{};
    nom_disp.seed = 0;
    const auto nom_res = ethrealx::sim::run_simulation(nom_disp, 0.01, true);
    write_plant_csv(out_dir / "nominal_plant.csv", nom_res.plant_logs);
    write_guidance_csv(out_dir / "nominal_guidance.csv", nom_res.guidance_logs);

    std::cout << std::fixed << std::setprecision(2);
    std::cout << "=== NOMINAL ENTRY SIMULATION (100 Hz RK4) ===\n"
              << "Handoff reached: " << (nom_res.handoff.reached ? "YES" : "NO")
              << " | t=" << nom_res.handoff.t_handoff_s << " s\n"
              << "Pos(3km): x=" << nom_res.handoff.pos_m.x << " m, y=" << nom_res.handoff.pos_m.y
              << " m, z=" << nom_res.handoff.pos_m.z << " m\n"
              << "Vel(3km): vx=" << nom_res.handoff.vel_mps.x << " m/s, vy=" << nom_res.handoff.vel_mps.y
              << " m/s, vz=" << nom_res.handoff.vel_mps.z << " m/s\n"
              << "Mass=" << nom_res.handoff.mass_kg << " kg | q_peak="
              << nom_res.handoff.q_peak_pa / 1000.0 << " kPa | g_peak="
              << nom_res.handoff.spec_force_peak_mps2 / ethrealx::constants::kG0Mps2 << " g\n"
              << "IgnAlt=" << nom_res.handoff.ign_alt_m / 1000.0 << " km | BurnDur="
              << nom_res.handoff.burn_duration_s << " s | Mode@Handoff="
              << ethrealx::to_string(nom_res.handoff.mode_at_handoff) << "\n"
              << "Violations (cmd/rate/prop/q/g): "
              << nom_res.handoff.any_cmd_violation << "/"
              << nom_res.handoff.any_rate_violation << "/"
              << nom_res.handoff.any_prop_violation << "/"
              << nom_res.handoff.any_q_violation << "/"
              << nom_res.handoff.any_g_violation << "\n";

    // 2. Step-size convergence check (50 Hz vs 100 Hz vs 200 Hz)
    {
        std::ofstream conv(out_dir / "convergence_check.csv");
        conv << std::setprecision(10);
        conv << "hz,dt_s,t_handoff_s,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps,mass_kg,q_peak_pa,g_peak_mps2\n";
        for (double hz : {50.0, 100.0, 200.0}) {
            const double dt = 1.0 / hz;
            const auto r = ethrealx::sim::run_simulation(nom_disp, dt, false);
            conv << hz << "," << dt << "," << r.handoff.t_handoff_s << ","
                 << r.handoff.pos_m.x << "," << r.handoff.pos_m.y << "," << r.handoff.pos_m.z << ","
                 << r.handoff.vel_mps.x << "," << r.handoff.vel_mps.y << "," << r.handoff.vel_mps.z << ","
                 << r.handoff.mass_kg << "," << r.handoff.q_peak_pa << ","
                 << r.handoff.spec_force_peak_mps2 << "\n";
        }
    }

    // 2b. Pure open-loop RK4 convergence check (50/100/200/400 Hz) to verify O(dt^4) order
    {
        std::ofstream rkconv(out_dir / "rk4_openloop_convergence.csv");
        rkconv << std::setprecision(14);
        rkconv << "hz,dt_s,t_handoff_s,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps,mass_kg\n";
        const ethrealx::dynamics::EnvModelParams env_nom{1.0, 1.0, {0.0, 0.0, 0.0}};
        for (double hz : {50.0, 100.0, 200.0, 400.0}) {
            const double dt = 1.0 / hz;
            ethrealx::TruthState s{};
            s.t_s = 0.0;
            s.pos_m = ethrealx::constants::kNominalPos0;
            s.vel_mps = ethrealx::constants::kNominalVel0;
            s.mass_kg = ethrealx::constants::kNominalMass0Kg;
            ethrealx::TruthState cross{};
            for (int k = 0; k < static_cast<int>(200.0 / dt); ++k) {
                ethrealx::ControlCommand cmd{};
                cmd.t_exec_s = s.t_s;
                const double t_exact = k * dt;
                if (t_exact >= 10.0 - 1.0e-12 && t_exact < 24.0 - 1.0e-12) {
                    cmd.engine_on = true;
                    cmd.throttle_cmd = 0.65;
                    cmd.tvc_d2_cmd_rad = -ethrealx::units::degrees(3.0).si();
                } else if (t_exact >= 25.5 - 1.0e-12) {
                    cmd.cf_x_cmd = 0.22;
                    cmd.cf_y_cmd = -0.15;
                }
                const auto s_next = ethrealx::integrator::rk4_step(s, cmd, env_nom, dt);
                if (ethrealx::integrator::check_and_interpolate_handoff(
                        s, s_next, ethrealx::constants::kHandoffAltM, cross)) {
                    rkconv << hz << "," << dt << "," << cross.t_s << ","
                           << cross.pos_m.x << "," << cross.pos_m.y << "," << cross.pos_m.z << ","
                           << cross.vel_mps.x << "," << cross.vel_mps.y << "," << cross.vel_mps.z << ","
                           << cross.mass_kg << "\n";
                    break;
                }
                s = s_next;
            }
        }
    }

    // 3. 120-case deterministic seeded Monte Carlo campaign (parallelized over workers)
    const auto mc_cases = generate_mc_dispersions();
    std::vector<ethrealx::sim::SimOutput> mc_results(mc_cases.size());
    std::atomic<size_t> next_idx{0};
    const unsigned int n_threads = std::max(1u, std::min(8u, std::thread::hardware_concurrency()));
    std::vector<std::thread> workers;
    for (unsigned int w = 0; w < n_threads; ++w) {
        workers.emplace_back([&]() {
            while (true) {
                const size_t idx = next_idx.fetch_add(1);
                if (idx >= mc_cases.size()) break;
                mc_results[idx] = ethrealx::sim::run_simulation(mc_cases[idx], 0.01, false);
            }
        });
    }
    for (auto& t : workers) {
        t.join();
    }

    std::ofstream mc_csv(out_dir / "monte_carlo_120.csv");
    mc_csv << std::setprecision(10);
    mc_csv << "case_id,seed,is_corner,density_scale,fin_eff,wind_x,wind_y,"
              "dx0,dy0,dz0,dvx0,dvy0,dvz0,mass_scale,"
              "reached,t_handoff_s,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps,mass_kg,"
              "q_peak_pa,g_peak_mps2,ign_alt_m,burn_dur_s,mode_at_handoff,infeasible,"
              "cmd_viol,rate_viol,prop_viol,q_viol,g_viol,valid_mode_before_handoff,"
              "pass_corridor_xy_m,pass_vx_60_100,pass_vx_m100_60,pass_path\n";

    int pass_xy_m_path = 0;
    int pass_vx1 = 0;
    int pass_vx2 = 0;
    int infeasible_count = 0;
    for (size_t i = 0; i < mc_cases.size(); ++i) {
        const auto& res = mc_results[i];
        const auto& h = res.handoff;
        const bool ok_xy = h.reached &&
                           (h.pos_m.x >= ethrealx::constants::kHandoffXMinM &&
                            h.pos_m.x <= ethrealx::constants::kHandoffXMaxM) &&
                           (std::abs(h.pos_m.y) <= ethrealx::constants::kHandoffYAbsMaxM) &&
                           (h.mass_kg >= ethrealx::constants::kMinHandoffMassKg);
        const bool ok_vx1 = (h.vel_mps.x >= 60.0 && h.vel_mps.x <= 100.0);
        const bool ok_vx2 = (h.vel_mps.x >= -100.0 && h.vel_mps.x <= 60.0);
        const bool ok_path = h.reached && !h.any_cmd_violation && !h.any_rate_violation &&
                             !h.any_prop_violation && !h.any_q_violation && !h.any_g_violation &&
                             h.valid_mode_before_handoff &&
                             (h.ign_alt_m >= 58000.0 && h.ign_alt_m <= 68000.0) &&
                             (h.burn_duration_s >= 12.0 && h.burn_duration_s <= 32.0);
        if (ok_xy && ok_path) pass_xy_m_path++;
        if (ok_xy && ok_path && ok_vx1) pass_vx1++;
        if (ok_xy && ok_path && ok_vx2) pass_vx2++;
        if (h.infeasible_declared) infeasible_count++;

        const auto& d = mc_cases[i];
        mc_csv << i << "," << d.seed << "," << (d.is_corner ? 1 : 0) << ","
               << d.density_scale << "," << d.fin_effectiveness << ","
               << d.wind_mps.x << "," << d.wind_mps.y << ","
               << d.dr0_m.x << "," << d.dr0_m.y << "," << d.dr0_m.z << ","
               << d.dv0_mps.x << "," << d.dv0_mps.y << "," << d.dv0_mps.z << ","
               << d.mass_scale << ","
               << (h.reached ? 1 : 0) << "," << h.t_handoff_s << ","
               << h.pos_m.x << "," << h.pos_m.y << "," << h.pos_m.z << ","
               << h.vel_mps.x << "," << h.vel_mps.y << "," << h.vel_mps.z << ","
               << h.mass_kg << "," << h.q_peak_pa << "," << h.spec_force_peak_mps2 << ","
               << h.ign_alt_m << "," << h.burn_duration_s << ","
               << ethrealx::to_string(h.mode_at_handoff) << ","
               << (h.infeasible_declared ? 1 : 0) << ","
               << (h.any_cmd_violation ? 1 : 0) << "," << (h.any_rate_violation ? 1 : 0) << ","
               << (h.any_prop_violation ? 1 : 0) << "," << (h.any_q_violation ? 1 : 0) << ","
               << (h.any_g_violation ? 1 : 0) << "," << (h.valid_mode_before_handoff ? 1 : 0) << ","
               << (ok_xy ? 1 : 0) << "," << (ok_vx1 ? 1 : 0) << ","
               << (ok_vx2 ? 1 : 0) << "," << (ok_path ? 1 : 0) << "\n";
    }

    std::cout << "\n=== MONTE CARLO SUMMARY (120 CASES: 100 LHS + 20 CORNERS) ===\n"
              << "Pass (Corridor XY+Mass + All Path Constraints): " << pass_xy_m_path << "/120\n"
              << "Pass (+ Vx in [60, 100] m/s):                   " << pass_vx1 << "/120\n"
              << "Pass (+ Vx in [-100, 60] m/s):                  " << pass_vx2 << "/120\n"
              << "Infeasible flagged by FSW:                      " << infeasible_count << "/120\n";
    return 0;
}
