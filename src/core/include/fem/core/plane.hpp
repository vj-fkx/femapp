#pragma once

#include <Eigen/Core>
#include <cstdint>

namespace fem::core {

// REQ-024-01: the state of a 2D elasticity model, in the global XY plane.
// Axisymmetric: x is the radius r >= 0, y the axis; everything is integrated
// over the whole turn (2 pi r).
enum class PlaneState : std::uint8_t { PlaneStress, PlaneStrain, Axisymmetric };

// REQ-024-02: the formulation of a Quad4 (a Tri3 is always the constant
// strain triangle).
enum class QuadFormulation : std::uint8_t {
    IncompatibleModes, // QM6 (Taylor, Beresford, Wilson 1976), patch-test corrected
    Standard           // bilinear, 2 x 2 Gauss
};

// REQ-024-05: a symmetric 2D tensor with its out-of-plane normal component.
// Stress: sigma_x, sigma_y, tau_xy and sigma_z (plane strain), sigma_theta
// (axisymmetric; x = r, y = z) or 0 (plane stress). Strain: eps_x, eps_y,
// gamma_xy (engineering) and eps_z / eps_theta.
struct PlaneTensor
{
    double xx = 0.0;
    double yy = 0.0;
    double xy = 0.0;
    double zz = 0.0;

    friend bool operator==(const PlaneTensor&, const PlaneTensor&) = default;
};

// REQ-024-05: the principal stresses, s1 >= s2 >= s3, the out-of-plane one
// among them, and the angle of the larger in-plane one from x (radians, in
// (-pi/2, pi/2]).
struct Principal
{
    double s1 = 0.0;
    double s2 = 0.0;
    double s3 = 0.0;
    double angle = 0.0;
};

[[nodiscard]] Principal principal(const PlaneTensor& stress) noexcept;
[[nodiscard]] double vonMises(const PlaneTensor& stress) noexcept;
// The largest difference of the three principal stresses (s1 - s3).
[[nodiscard]] double tresca(const PlaneTensor& stress) noexcept;

// The constitutive matrix of an isotropic material for the strain vector
// (eps_x, eps_y, gamma_xy, eps_zz): plane stress and plane strain use the
// upper 3 x 3 (the fourth row and column are zero); axisymmetric uses all
// four, eps_zz being eps_theta.
[[nodiscard]] Eigen::Matrix4d elasticity(PlaneState state, double youngsModulus,
                                         double poissonsRatio) noexcept;

// The out-of-plane stress of a plane strain state: nu (sx + sy) - E alpha dT
// (the thermal part only: `freeStrain` is the out-of-plane strain that the
// material would take freely, alpha dT). 0 for the other states, whose zz
// comes from the matrix.
[[nodiscard]] double outOfPlaneStress(PlaneState state, double youngsModulus,
                                      double poissonsRatio, double sx, double sy,
                                      double freeStrain) noexcept;

} // namespace fem::core
