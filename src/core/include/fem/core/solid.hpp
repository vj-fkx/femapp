#pragma once

#include <Eigen/Core>
#include <cstdint>

namespace fem::core {

// REQ-025-02: the formulation of a Hex8: with nine incompatible modes
// (Wilson-Taylor, condensed, corrected to pass the patch test) or the
// standard trilinear one with 2 x 2 x 2 points.
enum class HexFormulation : std::uint8_t { IncompatibleModes, Standard };

// REQ-025-21: a symmetric 3D tensor. For strains, xy, yz, zx are the
// engineering shear strains (gamma).
struct SolidTensor
{
    double xx = 0.0;
    double yy = 0.0;
    double zz = 0.0;
    double xy = 0.0;
    double yz = 0.0;
    double zx = 0.0;

    friend bool operator==(const SolidTensor&, const SolidTensor&) = default;
};

// The principal stresses, s1 >= s2 >= s3.
struct Principal3
{
    double s1 = 0.0;
    double s2 = 0.0;
    double s3 = 0.0;
};

[[nodiscard]] Principal3 principal(const SolidTensor& stress) noexcept;
[[nodiscard]] double vonMises(const SolidTensor& stress) noexcept;
[[nodiscard]] double tresca(const SolidTensor& stress) noexcept; // s1 - s3

// REQ-025-01: the isotropic 6 x 6 constitutive matrix, order xx yy zz xy yz
// zx, engineering shear strains.
[[nodiscard]] Eigen::Matrix<double, 6, 6> elasticity3d(double youngsModulus,
                                                       double poissonsRatio) noexcept;

} // namespace fem::core
