#pragma once

#include <cmath>

#include "actuators.hpp"
#include "atmosphere.hpp"
#include "constants.hpp"
#include "types.hpp"
#include "units.hpp"

namespace ethrealx::dynamics {

struct EnvModelParams {
    double density_scale{1.0};
    double fin_effectiveness{1.0};
    units::Vec3 wind_mps{0.0, 0.0, 0.0};
};

struct AeroBasis {
    units::Vec3 u_axial{};
    units::Vec3 e_fx{};
    units::Vec3 e_fy{};
};

/// Orthonormal basis aligned to velocity vector: u_a (forward), e_fx (loft/up-forward), e_fy (right).
inline AeroBasis compute_basis(const units::Vec3& vel_mps) {
    const double speed = units::norm(vel_mps);
    if (speed < 1.0e-6) {
        return {{1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, {0.0, 1.0, 0.0}};
    }
    const units::Vec3 u_a = vel_mps / speed;
    const units::Vec3 j_hat{0.0, 1.0, 0.0};
    units::Vec3 e_fy_raw = j_hat - units::dot(j_hat, u_a) * u_a;
    units::Vec3 e_fy = (units::norm(e_fy_raw) > 1.0e-8)
                           ? units::normalized(e_fy_raw)
                           : units::Vec3{0.0, 1.0, 0.0};
    // Right-handed algebraic cross product yields orthogonal loft/forward normal vector
    units::Vec3 e_fx = units::cross_rh(u_a, e_fy);
    if (units::norm(e_fx) < 1.0e-8) {
        e_fx = {1.0, 0.0, 0.0};
    } else {
        e_fx = units::normalized(e_fx);
    }
    return {u_a, e_fx, e_fy};
}

inline units::Vec3 compute_aero_force(const units::Vec3& pos_m, const units::Vec3& vel_mps,
                                      double cf_x, double cf_y, const EnvModelParams& env,
                                      double* out_q_pa = nullptr) {
    const units::Vec3 v_rel = vel_mps - env.wind_mps;
    const double v_rel_sq = units::dot(v_rel, v_rel);
    const double rho = atmosphere::density_kg_m3(pos_m.z, env.density_scale);
    const double q = 0.5 * rho * v_rel_sq;
    if (out_q_pa) {
        *out_q_pa = q;
    }
    if (q < 1.0e-12) {
        return {0.0, 0.0, 0.0};
    }
    const AeroBasis basis = compute_basis(v_rel);
    const double cd = constants::kCd0 + constants::kInducedDragFactor * (cf_x * cf_x + cf_y * cf_y);
    const double q_s = q * constants::kRefAreaM2;
    return q_s * (-cd * basis.u_axial +
                  env.fin_effectiveness * (cf_x * basis.e_fx + cf_y * basis.e_fy));
}

inline units::Vec3 compute_thrust_force(const units::Vec3& vel_mps, const ActuatorState& act) {
    if (!act.engine_on || act.throttle <= 0.0) {
        return {0.0, 0.0, 0.0};
    }
    const AeroBasis v_basis = compute_basis(vel_mps);
    const units::Vec3 t0 = -v_basis.u_axial;
    const units::Vec3 dir = units::normalized(
        t0 + std::tan(act.tvc_d1_rad) * v_basis.e_fx + std::tan(act.tvc_d2_rad) * v_basis.e_fy);
    const double thrust_n = act.throttle * constants::kMaxThrustN;
    return thrust_n * dir;
}

struct StateDerivative {
    units::Vec3 vel_mps{};
    units::Vec3 acc_mps2{};
    double mass_rate_kg_s{0.0};
    ActuatorRates act_rates{};
    double dyn_pressure_pa{0.0};
    double spec_force_mps2{0.0};
};

inline StateDerivative evaluate_ode(const TruthState& s, const ControlCommand& cmd,
                                    const EnvModelParams& env) {
    StateDerivative d{};
    d.vel_mps = s.vel_mps;

    double q_pa = 0.0;
    const units::Vec3 f_aero = compute_aero_force(
        s.pos_m, s.vel_mps, s.act.cf_x, s.act.cf_y, env, &q_pa);
    const units::Vec3 f_thrust = compute_thrust_force(s.vel_mps, s.act);
    const units::Vec3 f_nongrav = f_aero + f_thrust;

    d.dyn_pressure_pa = q_pa;
    d.spec_force_mps2 = units::norm(f_nongrav) / s.mass_kg;
    d.acc_mps2 = f_nongrav / s.mass_kg + units::Vec3{0.0, 0.0, -constants::kG0Mps2};

    if (s.act.engine_on && s.act.throttle > 0.0) {
        d.mass_rate_kg_s = -(s.act.throttle * constants::kMaxThrustN) / constants::kExhaustVelMps;
    } else {
        d.mass_rate_kg_s = 0.0;
    }
    d.act_rates = actuators::compute_rates(s.act, cmd);
    return d;
}

}  // namespace ethrealx::dynamics
