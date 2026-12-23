#pragma once

#include <fem/core/element_type.hpp>
#include <fem/core/quadrature.hpp>

#include <Eigen/Core>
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

// REQ-028-18: where the stresses of a quadratic element are computed
// (design 028 §5.3, the Barlow points: Tri6 3, Quad8/9 2 x 2, Tet10 4,
// Hex20/27 2 x 2 x 2, Wedge15/18 3 x 2, Pyramid13/14 a symmetric 5-point
// degree 2 rule), and the matrix that takes the values at those points to
// every node of the element: the linear field through them (the space of
// the corresponding linear type; for the pyramid, the least squares fit of
// a + b x + c y + d z), evaluated at the nodes. The mean of the points is
// the centroid of the reference element.
struct RecoveryRule
{
    std::span<const QuadraturePoint> points;
    Eigen::MatrixXd toNodes; // nodeCount x points.size()
};

// The rule of a quadratic type; other types get an empty rule (no points,
// a 0 x 0 matrix: the linear elements keep their corner values). Built
// once, on first use (thread safe).
[[nodiscard]] const RecoveryRule& recoveryRule(ElementType type);

} // namespace fem::core
