#pragma once

// Feature 035 (design 035 §4.1, ADR 0033): the generalized strains of the
// shell element at its integration points, as fixed size matrices: nothing
// here allocates.

#include <fem/core/expected.hpp>
#include <fem/core/isoparametric.hpp>
#include <fem/core/shell_element.hpp>

#include <Eigen/Core>
#include <array>

namespace fem::core::detail {

inline constexpr int kShellNodes = 4;
inline constexpr int kShellDofs = 6 * kShellNodes; // u, v, w, rx, ry, rz per node
// The dofs inside the element, condensed: the QM6 modes of a Quad4 (four) or
// the rotation of the bubble of a Tri3 (two).
inline constexpr int kShellInner = 4;
inline constexpr int kShellAll = kShellDofs + kShellInner;
inline constexpr int kShellPoints = 7;
// eps_x, eps_y, gamma_xy, kappa_x, kappa_y, 2 kappa_xy, gamma_xz, gamma_yz
// (as ShellTensor) and theta.n minus the mean in-plane rotation of the
// membrane.
inline constexpr int kShellRows = 9;
inline constexpr int kDrillRow = 8;

// The stiffness of the rotation about the normal of a Quad4, against the mean
// rotation of its membrane: this times G t. Measured with N divisions, value
// over reference (test_shell_benchmarks.cpp):
//   factor                          0.01    0.1     1
//   Cook's membrane, N = 4          1.282   1.035   0.991
//   Scordelis-Lo roof, N = 4        1.186   1.076   1.050
//   hemisphere with a hole, N = 8   0.925   0.887   0.655
//   twisted beam, t/L = 1/3750,
//     N = 16, force in the plane    0.959   0.840   0.585
//   Raasch's hook, N = 32           1.025   1.003   1.000
// Too soft, the rotations of a coarse mesh are loose and so are its
// membranes; too stiff, they lock the warped and the curved shells. At N = 32
// they agree within 1 %, but for the thin beam and the hook. The patch test
// and the rigid motions are exact for any of them.
inline constexpr double kShellDrill = 0.1;

// alpha_b of Felippa's triangle (3/2 is its optimum), for both elements: a
// side of length L bulges outwards in the surface by the area
// kSideBulge / 12 L^2 (theta_end - theta_start), counterclockwise.
inline constexpr double kSideBulge = 1.5;

using ShellStrain = Eigen::Matrix<double, kShellRows, 1>;
using ShellB = Eigen::Matrix<double, kShellRows, kShellAll>;

// One point of the middle surface. `axes` has the local x, y and the normal
// as columns; the normal is already turned by ShellData::flip.
struct ShellPoint
{
    std::array<double, kShellNodes> n{}; // the shape functions
    double area = 0.0;                   // the weight times the area element
    Eigen::Matrix3d axes = Eigen::Matrix3d::Identity();
    ShellB b = ShellB::Zero();
};

struct ShellPoints
{
    int nodes = 0;
    int inner = 0;
    int count = 0;
    std::array<ShellPoint, kShellPoints> point{};
    std::array<Eigen::Vector3d, kShellNodes> normals{}; // at the nodes
    // The axes at the nodes and, last, at the centre: those of the points,
    // carried along the surface.
    std::array<Eigen::Matrix3d, kShellNodes + 1> axes{};
};

// Fails for another type of element, a zero area or a folded quadrilateral.
[[nodiscard]] Expected<ShellPoints> shellPoints(const ElementNodes& nodes, const ShellData& data);

// A point of side k (from vertex k to k + 1), `s` from 0 to 1 along it: the
// unit normal (turned by `flip`) and the outward direction in the surface.
struct ShellSidePoint
{
    Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
    Eigen::Vector3d outward = Eigen::Vector3d::UnitX();
};
[[nodiscard]] ShellSidePoint shellSidePoint(const ElementNodes& nodes, int side, double s,
                                            bool flip);

// The forces per generalized strain: symmetric and block diagonal.
struct ShellRigidity
{
    Eigen::Matrix3d membrane = Eigen::Matrix3d::Zero();
    Eigen::Matrix3d bending = Eigen::Matrix3d::Zero();
    double shear = 0.0;
    double drill = 0.0; // of kDrillRow

    [[nodiscard]] ShellStrain forces(const ShellStrain& strain) const;
};
[[nodiscard]] ShellRigidity shellRigidity(const ShellData& data, int nodes);

// The recovered membrane strain of a Tri3 at its corners, minus its mean
// (rows: eps_x, eps_y, gamma_xy in the axes of the element) for the motions
// `u` of its nodes.
[[nodiscard]] std::array<Eigen::Vector3d, 3>
triangleMembraneVariation(const ElementNodes& nodes, const ShellPoints& points,
                          const Eigen::Matrix<double, kShellDofs, 1>& u);

} // namespace fem::core::detail
