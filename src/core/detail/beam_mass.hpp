#pragma once

// Feature 032 (design 032 §4.2, ADR 0030): what the masses of the beams share.

#include <fem/core/beam_element.hpp>

#include <Eigen/Core>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>

namespace fem::core::detail {

using Matrix6 = Eigen::Matrix<double, 6, 6>;
using Vector6 = Eigen::Matrix<double, 6, 1>;

// The mass per length on (u, v, w, rx, ry, rz) at the centroid, in the
// principal axes.
inline Vector6 lineMass(const BeamMass& mass)
{
    Vector6 d;
    d << mass.line, mass.line, mass.line, mass.polar, mass.rotaryY, mass.rotaryZ;
    return d;
}

// The rigid body of a `part` of the flexible length on its node, on the
// global (u, v, w, rx, ry, rz): turned from the principal axes there (columns
// of `axes`) and moved by the rigid offset from the node. A plane without
// rotary inertia (Euler-Bernoulli) takes `bending` instead, a share of the
// rho A L^3 / 78 of the lumped (HRZ) cubic beam, to keep the mass definite;
// the others do without it, which is more accurate.
inline Matrix6 lumpedNodeMass(const BeamMass& mass, double part, double bending,
                              const Eigen::Matrix3d& axes, const Eigen::Vector3d& offset)
{
    Vector6 d = lineMass(mass) * part;
    for (const int rotation : {4, 5}) {
        if (!(d(rotation) > 0.0)) {
            d(rotation) = bending;
        }
    }
    // u_end = u + theta x offset.
    Eigen::Matrix3d lever;
    lever << 0.0, offset.z(), -offset.y(), //
        -offset.z(), 0.0, offset.x(),      //
        offset.y(), -offset.x(), 0.0;
    const Eigen::Matrix3d inertia = axes * d.tail<3>().asDiagonal() * axes.transpose();
    Matrix6 m;
    m.topLeftCorner<3, 3>() = d(0) * Eigen::Matrix3d::Identity();
    m.topRightCorner<3, 3>() = d(0) * lever;
    m.bottomLeftCorner<3, 3>() = d(0) * lever.transpose();
    m.bottomRightCorner<3, 3>() = d(0) * lever.transpose() * lever;
    // Symmetric to the last bit.
    m.bottomRightCorner<3, 3>() += (inertia + inertia.transpose()) / 2.0;
    return m;
}

// The same for an end of a beam with two nodes: half of the flexible length.
inline Matrix6 lumpedEndMass(const BeamMass& mass, double length, const Eigen::Matrix3d& axes,
                             const Eigen::Vector3d& offset)
{
    return lumpedNodeMass(mass, length / 2.0, mass.line * length * length * length / 78.0, axes,
                          offset);
}

// Gauss-Legendre on [0, 1], up to kMaxMassPoints points (exact to the degree
// 2 count - 1), by Newton's iterations on the Legendre polynomial.
inline constexpr int kMaxMassPoints = 16;
struct MassRule
{
    int count = 0;
    std::array<double, kMaxMassPoints> x{};
    std::array<double, kMaxMassPoints> w{};
};

inline MassRule massRuleOf(int count)
{
    MassRule rule;
    rule.count = count;
    for (int i = 0; i < count; ++i) {
        double x = std::cos(std::numbers::pi * (i + 0.75) / (count + 0.5));
        double slope = 1.0;
        for (int iteration = 0; iteration < 8; ++iteration) {
            double p = 1.0;
            double before = 0.0;
            for (int k = 1; k <= count; ++k) {
                const double next = ((2 * k - 1) * x * p - (k - 1) * before) / k;
                before = p;
                p = next;
            }
            slope = count * (x * p - before) / (x * x - 1.0);
            const double step = p / slope;
            x -= step;
            if (std::abs(step) < 1e-15) {
                break;
            }
        }
        rule.x.at(static_cast<std::size_t>(i)) = (1.0 - x) / 2.0;
        rule.w.at(static_cast<std::size_t>(i)) = 1.0 / ((1.0 - x * x) * slope * slope);
    }
    return rule;
}

} // namespace fem::core::detail
