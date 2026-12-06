#pragma once

#include <array>
#include <cmath>
#include <numbers>

namespace ethrealx::units {

/// Compile-time dimensional quantity enforcing strict SI consistency: [M, L, T, A].
template <int M, int L, int T, int A = 0>
struct Quantity {
    double value{0.0};

    constexpr Quantity() = default;
    explicit constexpr Quantity(double si_val) : value(si_val) {}

    constexpr double si() const { return value; }

    constexpr Quantity operator+(Quantity rhs) const { return Quantity(value + rhs.value); }
    constexpr Quantity operator-(Quantity rhs) const { return Quantity(value - rhs.value); }
    constexpr Quantity operator-() const { return Quantity(-value); }
    constexpr Quantity operator*(double s) const { return Quantity(value * s); }
    constexpr Quantity operator/(double s) const { return Quantity(value / s); }

    constexpr Quantity& operator+=(Quantity rhs) { value += rhs.value; return *this; }
    constexpr Quantity& operator-=(Quantity rhs) { value -= rhs.value; return *this; }

    constexpr bool operator<(Quantity rhs) const { return value < rhs.value; }
    constexpr bool operator<=(Quantity rhs) const { return value <= rhs.value; }
    constexpr bool operator>(Quantity rhs) const { return value > rhs.value; }
    constexpr bool operator>=(Quantity rhs) const { return value >= rhs.value; }
};

template <int M, int L, int T, int A>
constexpr Quantity<M, L, T, A> operator*(double s, Quantity<M, L, T, A> q) {
    return Quantity<M, L, T, A>(s * q.value);
}

template <int M1, int L1, int T1, int A1, int M2, int L2, int T2, int A2>
constexpr Quantity<M1 + M2, L1 + L2, T1 + T2, A1 + A2> operator*(
    Quantity<M1, L1, T1, A1> a, Quantity<M2, L2, T2, A2> b) {
    return Quantity<M1 + M2, L1 + L2, T1 + T2, A1 + A2>(a.value * b.value);
}

template <int M1, int L1, int T1, int A1, int M2, int L2, int T2, int A2>
constexpr Quantity<M1 - M2, L1 - L2, T1 - T2, A1 - A2> operator/(
    Quantity<M1, L1, T1, A1> a, Quantity<M2, L2, T2, A2> b) {
    return Quantity<M1 - M2, L1 - L2, T1 - T2, A1 - A2>(a.value / b.value);
}

using Scalar = Quantity<0, 0, 0, 0>;
using Mass = Quantity<1, 0, 0, 0>;
using Length = Quantity<0, 1, 0, 0>;
using Area = Quantity<0, 2, 0, 0>;
using Time = Quantity<0, 0, 1, 0>;
using Frequency = Quantity<0, 0, -1, 0>;
using Velocity = Quantity<0, 1, -1, 0>;
using Acceleration = Quantity<0, 1, -2, 0>;
using Force = Quantity<1, 1, -2, 0>;
using Pressure = Quantity<1, -1, -2, 0>;
using Density = Quantity<1, -3, 0, 0>;
using MassFlow = Quantity<1, 0, -1, 0>;
using Angle = Quantity<0, 0, 0, 1>;
using AngularRate = Quantity<0, 0, -1, 1>;

constexpr double kPi = std::numbers::pi;
constexpr double kG0Si = 9.80665;

// Boundary conversion helpers (external specs/IO <-> strict internal SI)
constexpr Length meters(double m) { return Length(m); }
constexpr Length kilometers(double km) { return Length(km * 1000.0); }
constexpr Mass kilograms(double kg) { return Mass(kg); }
constexpr Time seconds(double s) { return Time(s); }
constexpr Frequency hertz(double hz) { return Frequency(hz); }
constexpr Velocity mps(double v) { return Velocity(v); }
constexpr Acceleration mps2(double a) { return Acceleration(a); }
constexpr Acceleration gees(double g) { return Acceleration(g * kG0Si); }
constexpr Force newtons(double n) { return Force(n); }
constexpr Force meganewtons(double mn) { return Force(mn * 1.0e6); }
constexpr Pressure pascals(double pa) { return Pressure(pa); }
constexpr Pressure kilopascals(double kpa) { return Pressure(kpa * 1.0e3); }
constexpr Density kg_per_m3(double rho) { return Density(rho); }
constexpr Area m2(double a) { return Area(a); }
constexpr Angle radians(double rad) { return Angle(rad); }
constexpr Angle degrees(double deg) { return Angle(deg * kPi / 180.0); }
constexpr AngularRate rad_per_sec(double rps) { return AngularRate(rps); }
constexpr AngularRate deg_per_sec(double dps) { return AngularRate(dps * kPi / 180.0); }

constexpr double to_km(Length l) { return l.si() / 1000.0; }
constexpr double to_deg(Angle a) { return a.si() * 180.0 / kPi; }
constexpr double to_deg_per_sec(AngularRate w) { return w.si() * 180.0 / kPi; }
constexpr double to_kpa(Pressure p) { return p.si() / 1000.0; }
constexpr double to_gees(Acceleration a) { return a.si() / kG0Si; }

/// 3D vector of homogeneous SI quantities.
struct Vec3 {
    double x{0.0};
    double y{0.0};
    double z{0.0};

    constexpr Vec3 operator+(const Vec3& r) const { return {x + r.x, y + r.y, z + r.z}; }
    constexpr Vec3 operator-(const Vec3& r) const { return {x - r.x, y - r.y, z - r.z}; }
    constexpr Vec3 operator-() const { return {-x, -y, -z}; }
    constexpr Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    constexpr Vec3 operator/(double s) const { return {x / s, y / s, z / s}; }
    constexpr Vec3& operator+=(const Vec3& r) { x += r.x; y += r.y; z += r.z; return *this; }
};

constexpr Vec3 operator*(double s, const Vec3& v) { return {s * v.x, s * v.y, s * v.z}; }

constexpr double dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

/// Standard algebraic cross product (orthogonal to a, b in R^3).
constexpr Vec3 cross_rh(const Vec3& a, const Vec3& b) {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    };
}

inline double norm(const Vec3& v) { return std::sqrt(dot(v, v)); }

inline Vec3 normalized(const Vec3& v, const Vec3& fallback = {1.0, 0.0, 0.0}) {
    const double n = norm(v);
    return (n > 1.0e-12) ? (v / n) : fallback;
}

}  // namespace ethrealx::units
