#pragma once

#include <fem/core/element_type.hpp>
#include <fem/core/quadrature.hpp>

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <span>

namespace fem::core {

// REQ-028-03: Full by default; Reduced only where it exists (else Full).
enum class Integration : std::uint8_t { Full, Reduced };

// Quad8, Quad9, Hex20, Hex27, Wedge15 and Wedge18.
[[nodiscard]] bool hasReducedIntegration(ElementType type) noexcept;

// The integration rule of an elasticity element (design 028 §5.2), in Gmsh's
// reference element of the type:
//   Tri6       3 points (degree 2); axisymmetric 6 points (degree 4)
//   Quad8/9    3 x 3; reduced 2 x 2
//   Tet10      14 points (degree 5, positive weights)
//   Hex20/27   3 x 3 x 3; reduced 2 x 2 x 2
//   Wedge15/18 6 triangle points x 3; reduced 3 x 2
//   Pyramid13/14 collapsed 3 x 3 x 3 Gauss (27 points, degree 3)
// The linear types get rules with the point sets their elements use (the
// order of the points may differ): Tri3 1 point (axisymmetric 3), Quad4
// 2 x 2, Tet4 1, Hex8 2 x 2 x 2, Wedge6 3 x 2, Pyramid5 collapsed 2 x 2 x 2.
// `Reduced` on a type without it gives the full rule; `axisymmetric` only
// matters for the triangles. Other types: an empty span. The points live as
// long as the program.
[[nodiscard]] std::span<const QuadraturePoint>
integrationRule(ElementType type, Integration integration, bool axisymmetric = false);

// REQ-032-01, 02 (design 032 §4.1): the rule of the mass: integrates N^T N
// exactly on an affine element, and the inertia of a rigid motion on any
// element of straight sides; `axisymmetric` adds the factor r (2D only):
//   Tri3       3 points; axisymmetric 6
//   Tri6       6 points; axisymmetric 7
//   Quad4      2 x 2; axisymmetric 3 x 3
//   Quad8/9    3 x 3; axisymmetric 4 x 4
//   Tet4       4 points; Tet10 14
//   Hex8, Hex20/27  3 x 3 x 3
//   Wedge6     6 triangle points x 3; Wedge15/18 7 x 3
//   Pyramid5   collapsed 3 x 3 x 3; Pyramid13/14 4 x 4 x 4
// Other types: an empty span. The points live as long as the program.
[[nodiscard]] std::span<const QuadraturePoint> massRule(ElementType type,
                                                        bool axisymmetric = false);

// REQ-028-18: where the stresses of a quadratic element are computed and
// how they reach the nodes (design 029 §5.10, amending 028 §5.3): the points
// of the type's full rule (Tri6 the 6-point degree 4 rule, Quad8/9 3 x 3,
// Tet10 14, Hex20/27 3 x 3 x 3, Wedge15/18 6 x 3) and the least squares fit
// through them of the complete quadratic polynomial in the reference
// coordinates (6 terms in 2D, 10 in 3D), evaluated at every node (toNodes)
// and at the centre of the reference element (toCentre). Exact for a
// quadratic stress field in the reference coordinates. Pyramid13/14 keep
// the symmetric 5-point degree 2 rule and the least squares fit of
// a + b x + c y + d z. Independent of the integration chosen.
struct RecoveryRule
{
    std::span<const QuadraturePoint> points;
    Eigen::MatrixXd toNodes;        // nodeCount x points.size()
    Eigen::RowVectorXd toCentre;    // 1 x points.size()
    std::array<double, 3> centre{}; // the reference centre toCentre gives
};

// The rule of a quadratic type; other types get an empty rule (no points,
// a 0 x 0 matrix: the linear elements keep their corner values). Built
// once, on first use (thread safe).
[[nodiscard]] const RecoveryRule& recoveryRule(ElementType type);

} // namespace fem::core
