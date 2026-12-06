#pragma once

#include <deque>
#include <random>

#include "constants.hpp"
#include "types.hpp"

namespace ethrealx::nav {

struct TruthSample {
    double t_s{0.0};
    units::Vec3 pos_m{};
    units::Vec3 vel_mps{};
};

/// Simulates 1-cycle (0.2 s) delayed navigation measurements with zero-mean Gaussian noise.
class NavSensor {
public:
    explicit NavSensor(uint64_t seed)
        : rng_(seed ^ 0x9E3779B97F4A7C15ULL),
          pos_noise_(0.0, constants::kNavPosNoiseSigmaM),
          vel_noise_(0.0, constants::kNavVelNoiseSigmaMps) {}

    void record_truth_sample(const TruthState& truth) {
        buffer_.push_back({truth.t_s, truth.pos_m, truth.vel_mps});
        while (buffer_.size() > 8) {
            buffer_.pop_front();
        }
    }

    NavMeasurement measure(double t_exec_s) {
        const double target_t = (t_exec_s >= constants::kNavLatencyS - 1.0e-6)
                                    ? (t_exec_s - constants::kNavLatencyS)
                                    : 0.0;
        TruthSample best = buffer_.front();
        double best_err = std::abs(best.t_s - target_t);
        for (const auto& s : buffer_) {
            const double err = std::abs(s.t_s - target_t);
            if (err < best_err) {
                best = s;
                best_err = err;
            }
        }
        NavMeasurement m{};
        m.t_meas_s = best.t_s;
        m.pos_meas_m = {
            best.pos_m.x + pos_noise_(rng_),
            best.pos_m.y + pos_noise_(rng_),
            best.pos_m.z + pos_noise_(rng_),
        };
        m.vel_meas_mps = {
            best.vel_mps.x + vel_noise_(rng_),
            best.vel_mps.y + vel_noise_(rng_),
            best.vel_mps.z + vel_noise_(rng_),
        };
        return m;
    }

private:
    std::mt19937_64 rng_;
    std::normal_distribution<double> pos_noise_;
    std::normal_distribution<double> vel_noise_;
    std::deque<TruthSample> buffer_;
};

}  // namespace ethrealx::nav
