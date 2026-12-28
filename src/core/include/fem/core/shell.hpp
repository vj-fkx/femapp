#pragma once

#include <fem/core/plane.hpp>

#include <Eigen/Core>
#include <cstdint>
#include <optional>

namespace fem::core {

// REQ-035-09: the internal forces of a shell per length, in its local axes:
// membrane forces (tension positive), moments (positive: tension at the top,
// the side of the normal) and transverse shear forces. The same type holds
// the generalized strains: eps_x, eps_y, gamma_xy of the middle surface, the
// curvatures kappa_x, kappa_y, 2 kappa_xy and gamma_xz, gamma_yz.
struct ShellTensor
{
    double nxx = 0.0;
    double nyy = 0.0;
    double nxy = 0.0;
    double mxx = 0.0;
    double myy = 0.0;
    double mxy = 0.0;
    double vxz = 0.0;
    double vyz = 0.0;

    friend bool operator==(const ShellTensor&, const ShellTensor&) = default;
};

// REQ-035-10: where in the thickness: z = +t/2 (the side of the normal), 0
// or -t/2.
enum class ShellSide : std::uint8_t { Top, Middle, Bottom };

// REQ-035-09: the local axes of a shell: x and the normal (y = normal x x),
// unit and square to each other.
struct ShellFrame
{
    Eigen::Vector3d x = Eigen::Vector3d::UnitX();
    Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();

    [[nodiscard]] Eigen::Vector3d y() const;
    friend bool operator==(const ShellFrame&, const ShellFrame&) = default;
};

// Design 035 §4.2: the axes at a point with the unit normal `normal` (already
// turned as the assignment asks): x is `reference` (global X without one)
// projected on the tangent plane; global Y, or Z when the reference is along
// Y, where the reference is within 0.6 degrees of the normal.
[[nodiscard]] ShellFrame shellFrame(const Eigen::Vector3d& normal,
                                    const std::optional<Eigen::Vector3d>& reference);

// Design 035 §4.3: sigma = N/t + 12 M z / t^3 and eps = eps0 + z kappa at the
// side, in the local axes; zz (0) is the normal to the shell. The transverse
// shear is not part of it.
[[nodiscard]] PlaneTensor surfaceStress(const ShellTensor& forces, double thickness,
                                        ShellSide side) noexcept;
[[nodiscard]] PlaneTensor surfaceStrain(const ShellTensor& strains, double thickness,
                                        ShellSide side) noexcept;

} // namespace fem::core
