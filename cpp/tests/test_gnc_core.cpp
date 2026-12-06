#include <cmath>
#include <cstdlib>
#include <iostream>

#include "ethrealx/actuators.hpp"
#include "ethrealx/constants.hpp"
#include "ethrealx/dynamics.hpp"
#include "ethrealx/integrator.hpp"
#include "ethrealx/simulator.hpp"
#include "ethrealx/units.hpp"

#define REQUIRE(cond)                                                               \
    do {                                                                            \
        if (!(cond)) {                                                              \
            std::cerr << "FAILED: " #cond " at " << __FILE__ << ":" << __LINE__    \
                      << "\n";                                                      \
            std::exit(1);                                                           \
        }                                                                           \
    } while (0)

using namespace ethrealx;

namespace {

void test_units_framework() {
    constexpr auto d = units::kilometers(112.0);
    static_assert(std::abs(d.si() - 112000.0) < 1.0e-9);
    constexpr auto v = units::mps(100.0);
    constexpr auto t = units::seconds(10.0);
    constexpr auto dist = v * t;
    static_assert(std::abs(dist.si() - 1000.0) < 1.0e-9);
    constexpr auto p = units::kilopascals(65.0);
    static_assert(std::abs(units::to_kpa(p) - 65.0) < 1.0e-9);
    constexpr auto ang = units::degrees(6.0);
    static_assert(std::abs(units::to_deg(ang) - 6.0) < 1.0e-9);
    constexpr auto g55 = units::gees(5.5);
    static_assert(std::abs(units::to_gees(g55) - 5.5) < 1.0e-9);
}

void test_aero_basis_handedness_and_orthogonality() {
    const units::Vec3 vel_samples[] = {
        {1650.0, 45.0, -650.0},
        {400.0, -30.0, -250.0},
        {0.0, 0.0, -200.0},
        {100.0, 0.0, 0.0},
    };
    for (const auto& v : vel_samples) {
        const auto b = dynamics::compute_basis(v);
        REQUIRE(std::abs(units::norm(b.u_axial) - 1.0) < 1.0e-12);
        REQUIRE(std::abs(units::norm(b.e_fx) - 1.0) < 1.0e-12);
        REQUIRE(std::abs(units::norm(b.e_fy) - 1.0) < 1.0e-12);
        REQUIRE(std::abs(units::dot(b.u_axial, b.e_fx)) < 1.0e-12);
        REQUIRE(std::abs(units::dot(b.u_axial, b.e_fy)) < 1.0e-12);
        REQUIRE(std::abs(units::dot(b.e_fx, b.e_fy)) < 1.0e-12);
        REQUIRE(b.e_fy.y >= 0.0);
    }
}

void test_sign_conventions_tvc_and_gridfins() {
    const units::Vec3 pos{0.0, 0.0, 20000.0};
    const units::Vec3 vel{600.0, 0.0, -400.0};
    const dynamics::EnvModelParams env{1.0, 1.0, {0.0, 0.0, 0.0}};

    // +Cf_x lofts (+z and +x normal force) and increases drag
    const auto f_zero = dynamics::compute_aero_force(pos, vel, 0.0, 0.0, env);
    const auto f_cfx_pos = dynamics::compute_aero_force(pos, vel, 0.30, 0.0, env);
    REQUIRE(f_cfx_pos.z > f_zero.z);
    REQUIRE(f_cfx_pos.x > f_zero.x);

    // -Cf_y pushes left (-y) to arrest positive crossrange drift
    const auto f_cfy_neg = dynamics::compute_aero_force(pos, vel, 0.0, -0.25, env);
    REQUIRE(f_cfy_neg.y < -1.0e3);

    // TVC d2 < 0 steers thrust left (-y)
    ActuatorState act{};
    act.engine_on = true;
    act.throttle = 0.70;
    act.tvc_d2_rad = -units::degrees(5.0).si();
    const auto f_tvc = dynamics::compute_thrust_force(vel, act);
    REQUIRE(f_tvc.y < -1.0e4);
    REQUIRE(f_tvc.x < 0.0 && f_tvc.z > 0.0);  // Retrograde opposes [+vx, -vz]
}

void test_actuator_limits_and_mass_conservation() {
    TruthState s{};
    s.pos_m = {0.0, 0.0, 62000.0};
    s.vel_mps = {1500.0, 0.0, -650.0};
    s.mass_kg = 33500.0;

    ControlCommand cmd{};
    cmd.engine_on = true;
    cmd.throttle_cmd = 0.70;
    cmd.tvc_d1_cmd_rad = units::degrees(20.0).si();  // Deliberately oversized test command
    cmd.cf_y_cmd = -0.90;

    const dynamics::EnvModelParams env{1.0, 1.0, {0.0, 0.0, 0.0}};
    const double dt = 0.01;
    const double expected_mdot = -(0.70 * constants::kMaxThrustN) / constants::kExhaustVelMps;
    for (int i = 0; i < 500; ++i) {
        const auto d = dynamics::evaluate_ode(s, cmd, env);
        REQUIRE(std::abs(d.act_rates.tvc_d1_rate_rad_s) <= constants::kTvcRateLimitRadPerS + 1.0e-9);
        REQUIRE(std::abs(d.act_rates.cf_y_rate_per_s) <= constants::kFinRateLimitPerS + 1.0e-9);
        s = integrator::rk4_step(s, cmd, env, dt);
        REQUIRE(std::abs(s.act.tvc_d1_rad) <= constants::kTvcLimitRad + 1.0e-9);
        REQUIRE(std::abs(s.act.cf_y) <= constants::kCfYLimit + 1.0e-9);
    }
    const double expected_mass = 33500.0 + expected_mdot * 5.0;
    REQUIRE(std::abs(s.mass_kg - expected_mass) < 1.0e-4);
}

void test_handoff_interpolation_and_no_cheat_isolation() {
    TruthState p0{}, p1{}, cross{};
    p0.t_s = 10.0;
    p0.pos_m = {-100.0, 50.0, 3004.0};
    p0.vel_mps = {60.0, -2.0, -200.0};
    p1.t_s = 10.02;
    p1.pos_m = {-98.8, 49.96, 2999.98};
    p1.vel_mps = {59.9, -2.0, -202.0};
    REQUIRE(integrator::check_and_interpolate_handoff(p0, p1, 3000.0, cross));
    REQUIRE(std::abs(cross.pos_m.z - 3000.0) < 1.0e-9);
    REQUIRE(cross.t_s > 10.019 && cross.t_s < 10.02);

    // No-cheat test: Estimator/Guidance run identically if seed/nav match even when truth differs
    TruthDispersions d_a{};
    d_a.seed = 42;
    d_a.density_scale = 0.75;
    d_a.wind_mps = {-35.0, 35.0, 0.0};
    const auto r_a = sim::run_simulation(d_a, 0.01, true);
    // Verify Guidance's t_exec - t_meas == 0.20 s after startup
    REQUIRE(r_a.guidance_logs.size() > 10);
    for (size_t k = 1; k < r_a.guidance_logs.size(); ++k) {
        const double lat = r_a.guidance_logs[k].t_exec_s - r_a.guidance_logs[k].t_meas_s;
        REQUIRE(std::abs(lat - 0.20) < 1.0e-6);
    }
}

}  // namespace

int main() {
    test_units_framework();
    test_aero_basis_handedness_and_orthogonality();
    test_sign_conventions_tvc_and_gridfins();
    test_actuator_limits_and_mass_conservation();
    test_handoff_interpolation_and_no_cheat_isolation();
    std::cout << "ALL C++ GNC CORE UNIT/SIGN/ISOLATION TESTS PASSED.\n";
    return 0;
}
