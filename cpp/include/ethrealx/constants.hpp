#pragma once

#include "units.hpp"

namespace ethrealx::constants {

namespace u = ethrealx::units;

// Initial conditions (Section 3, nominal SI)
inline constexpr u::Vec3 kNominalPos0{
    u::kilometers(-112.0).si(),
    u::kilometers(8.0).si(),
    u::kilometers(72.0).si(),
};
inline constexpr u::Vec3 kNominalVel0{
    u::mps(1650.0).si(),
    u::mps(45.0).si(),
    u::mps(-650.0).si(),
};
inline constexpr double kNominalMass0Kg = u::kilograms(33500.0).si();

// Vehicle mass & propulsion (Section 5)
inline constexpr double kDryMassKg = u::kilograms(22000.0).si();
inline constexpr double kUsablePropellantKg = u::kilograms(9000.0).si();
inline constexpr double kMandatoryReserveKg = u::kilograms(2500.0).si();
inline constexpr double kMinHandoffMassKg = kDryMassKg + kMandatoryReserveKg;

inline constexpr double kRefAreaM2 = u::m2(25.0).si();
inline constexpr double kCd0 = 0.58;
inline constexpr double kInducedDragFactor = 0.55;

inline constexpr double kMaxThrustN = u::meganewtons(2.28).si();
inline constexpr double kIspS = u::seconds(285.0).si();
inline constexpr double kG0Mps2 = u::kG0Si;
inline constexpr double kExhaustVelMps = kIspS * kG0Mps2;

inline constexpr double kThrottleMin = 0.60;
inline constexpr double kThrottleMax = 1.00;
// Justified engineering assumption for throttle actuator lag/rate (assessed in design doc)
inline constexpr double kThrottleTauS = 0.15;
inline constexpr double kThrottleRateLimitPerS = 1.50;

inline constexpr double kTvcLimitRad = u::degrees(6.0).si();
inline constexpr double kTvcRateLimitRadPerS = u::deg_per_sec(10.0).si();
inline constexpr double kTvcTauS = 0.50;

inline constexpr double kCfXLimit = 0.34;
inline constexpr double kCfYLimit = 0.28;
inline constexpr double kFinRateLimitPerS = 0.55;
inline constexpr double kFinTauS = 0.35;

// Environment & rates (Section 5)
inline constexpr double kRho0KgM3 = u::kg_per_m3(1.225).si();
inline constexpr double kScaleHeightM = u::meters(7200.0).si();

inline constexpr double kGuidanceHz = 5.0;
inline constexpr double kGuidanceDtS = 1.0 / kGuidanceHz;  // 0.20 s
inline constexpr double kNavLatencyS = kGuidanceDtS;       // 1-cycle latency

inline constexpr double kPlantHz = 100.0;
inline constexpr double kPlantDtS = 1.0 / kPlantHz;        // 0.01 s (> 50 Hz min)

// Hybrid sequence & path constraints (Sections 4, 6, 7)
inline constexpr double kHandoffAltM = u::kilometers(3.0).si();
inline constexpr double kHandoffXMinM = u::meters(-5000.0).si();
inline constexpr double kHandoffXMaxM = u::meters(1000.0).si();
inline constexpr double kHandoffYAbsMaxM = u::meters(2000.0).si();
inline constexpr double kHandoffVxAlt1MinMps = 60.0;
inline constexpr double kHandoffVxAlt1MaxMps = 100.0;
inline constexpr double kHandoffVxAlt2MinMps = -100.0;
inline constexpr double kHandoffVxAlt2MaxMps = 60.0;

inline constexpr double kIgnAltMinM = u::kilometers(58.0).si();
inline constexpr double kIgnAltMaxM = u::kilometers(68.0).si();
inline constexpr double kBurnDurMinS = 12.0;
inline constexpr double kBurnDurMaxS = 32.0;
inline constexpr double kBlendDurationS = 1.5;

inline constexpr double kMaxDynPressurePa = u::kilopascals(65.0).si();
inline constexpr double kMaxSpecForceMps2 = u::gees(5.5).si();

// Navigation noise (Section 8)
inline constexpr double kNavPosNoiseSigmaM = 15.0;
inline constexpr double kNavVelNoiseSigmaMps = 0.8;

}  // namespace ethrealx::constants
