#pragma once

#include <algorithm>
#include <cmath>

#include "constants.hpp"

namespace ethrealx::atmosphere {

/// Exponential atmosphere density rho(z) = scale * rho0 * exp(-max(z, 0) / Hs).
inline double density_kg_m3(double altitude_m, double density_scale = 1.0) {
    const double h_clamped = std::max(0.0, altitude_m);
    return density_scale * constants::kRho0KgM3 *
           std::exp(-h_clamped / constants::kScaleHeightM);
}

}  // namespace ethrealx::atmosphere
