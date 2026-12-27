#include <fem/core/element_integration.hpp>

#include <Eigen/QR>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace fem::core {

namespace {

using Rule = std::vector<QuadraturePoint>;

// Collapsed n x n x n Gauss on Gmsh's pyramid (Duffy): x = a (1 - w),
// y = b (1 - w), z = w, with the Jacobian (1 - w)^2 in the weights; exact
// for polynomials of degree 2 n - 3. The rational Pyramid13 and Pyramid14
// functions are polynomials in (a, b, w), so their stiffness is integrated
// without the singularity at the apex.
Rule collapsedPyramidRule(int n)
{
    const std::span<const QuadraturePoint> g = quadrature(ElementFamily::Line, 2 * n - 1);
    Rule rule;
    for (const QuadraturePoint& k : g) {
        const double w = 0.5 * (k.xi[0] + 1.0);
        const double scale = (1.0 - w) * (1.0 - w) * 0.5 * k.weight;
        for (const QuadraturePoint& i : g) {
            for (const QuadraturePoint& j : g) {
                rule.push_back({.xi = {i.xi[0] * (1.0 - w), j.xi[0] * (1.0 - w), w},
                                .weight = i.weight * j.weight * scale});
            }
        }
    }
    return rule;
}

// A symmetric 5-point rule of degree 2 on Gmsh's pyramid (volume 4/3), with
// equal weights 4/15: (+-a, 0, h), (0, +-a, h) and (0, 0, c), from the
// moments of x^2, z and z^2; the mean of the points is the centroid
// (0, 0, 1/4).
Rule pyramidRecoveryPoints()
{
    const double a = std::sqrt(0.5);
    const double root15 = std::sqrt(15.0);
    const double h = (10.0 - root15) / 40.0;
    const double c = 0.25 + root15 / 10.0;
    constexpr double kWeight = 4.0 / 15.0;
    return {{.xi = {a, 0.0, h}, .weight = kWeight},
            {.xi = {-a, 0.0, h}, .weight = kWeight},
            {.xi = {0.0, a, h}, .weight = kWeight},
            {.xi = {0.0, -a, h}, .weight = kWeight},
            {.xi = {0.0, 0.0, c}, .weight = kWeight}};
}

// The rules built here rather than taken from quadrature().
struct LocalRules
{
    Rule pyramid8 = collapsedPyramidRule(2);
    Rule pyramid27 = collapsedPyramidRule(3);
    Rule pyramid64 = collapsedPyramidRule(4);
    Rule pyramidRecovery = pyramidRecoveryPoints();
};

const LocalRules& localRules()
{
    static const LocalRules rules;
    return rules;
}

// The monomials of the field through the recovery points of a type
// (design 029 §5.10): the complete quadratic polynomial in the reference
// coordinates (6 terms in 2D, 10 in 3D); the pyramid keeps the linear
// a + b x + c y + d z of design 028 §5.3. Fitted by least squares.
using Monomial = std::array<int, 3>;

std::vector<Monomial> recoverySpaceOf(ElementFamily family)
{
    switch (family) {
    case ElementFamily::Triangle:
    case ElementFamily::Quadrilateral:
        return {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {2, 0, 0}, {1, 1, 0}, {0, 2, 0}};
    case ElementFamily::Tetrahedron:
    case ElementFamily::Hexahedron:
    case ElementFamily::Wedge:
        return {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {2, 0, 0},
                {0, 2, 0}, {0, 0, 2}, {1, 1, 0}, {0, 1, 1}, {1, 0, 1}};
    case ElementFamily::Pyramid:
        return {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    default:
        return {};
    }
}

// The centre of Gmsh's reference element of a family.
std::array<double, 3> referenceCentre(ElementFamily family)
{
    switch (family) {
    case ElementFamily::Triangle:
        return {1.0 / 3.0, 1.0 / 3.0, 0.0};
    case ElementFamily::Tetrahedron:
        return {0.25, 0.25, 0.25};
    case ElementFamily::Wedge:
        return {1.0 / 3.0, 1.0 / 3.0, 0.0};
    case ElementFamily::Pyramid:
        return {0.0, 0.0, 0.25};
    default:
        return {0.0, 0.0, 0.0};
    }
}

double monomial(const Monomial& m, const std::array<double, 3>& xi)
{
    double value = 1.0;
    for (std::size_t k = 0; k < 3; ++k) {
        for (int p = 0; p < m.at(k); ++p) {
            value *= xi.at(k);
        }
    }
    return value;
}

bool isQuadraticSolidOrPlane(ElementType type) noexcept
{
    switch (type) {
    case ElementType::Tri6:
    case ElementType::Quad8:
    case ElementType::Quad9:
    case ElementType::Tet10:
    case ElementType::Hex20:
    case ElementType::Hex27:
    case ElementType::Wedge15:
    case ElementType::Wedge18:
    case ElementType::Pyramid13:
    case ElementType::Pyramid14:
        return true;
    default:
        return false;
    }
}

// The recovery points of a quadratic type (design 029 §5.10): the points
// of its full rule (Tri6: the 6-point degree 4 rule); the pyramids keep the
// 5 points of design 028 §5.3.
std::span<const QuadraturePoint> recoveryPointsOf(ElementType type)
{
    switch (elementTypeInfo(type).family) {
    case ElementFamily::Triangle:
        return quadrature(ElementFamily::Triangle, 4);
    case ElementFamily::Quadrilateral:
        return quadrature(ElementFamily::Quadrilateral, 5);
    case ElementFamily::Tetrahedron:
        return quadrature(ElementFamily::Tetrahedron, 5);
    case ElementFamily::Hexahedron:
        return quadrature(ElementFamily::Hexahedron, 5);
    case ElementFamily::Wedge:
        return quadrature(ElementFamily::Wedge, 4);
    case ElementFamily::Pyramid:
        return localRules().pyramidRecovery;
    default:
        return {};
    }
}

RecoveryRule makeRecoveryRule(ElementType type)
{
    RecoveryRule rule;
    if (!isQuadraticSolidOrPlane(type)) {
        return rule;
    }
    const ElementFamily family = elementTypeInfo(type).family;
    rule.points = recoveryPointsOf(type);
    rule.centre = referenceCentre(family);
    const std::vector<Monomial> space = recoverySpaceOf(family);
    const auto nodes = referenceNodeCoordinates(type);
    const auto terms = static_cast<Eigen::Index>(space.size());
    const auto pointCount = static_cast<Eigen::Index>(rule.points.size());
    const auto nodeCount = static_cast<Eigen::Index>(nodes.size());
    Eigen::MatrixXd atPoints(pointCount, terms);
    Eigen::MatrixXd atNodes(nodeCount, terms);
    Eigen::RowVectorXd atCentre(terms);
    for (Eigen::Index j = 0; j < terms; ++j) {
        const Monomial& m = space[static_cast<std::size_t>(j)];
        for (Eigen::Index q = 0; q < pointCount; ++q) {
            atPoints(q, j) = monomial(m, rule.points[static_cast<std::size_t>(q)].xi);
        }
        for (Eigen::Index i = 0; i < nodeCount; ++i) {
            atNodes(i, j) = monomial(m, nodes[static_cast<std::size_t>(i)]);
        }
        atCentre(j) = monomial(m, rule.centre);
    }
    // The least squares fit (Tri6: square, the interpolation).
    const Eigen::MatrixXd fit = atPoints.completeOrthogonalDecomposition().pseudoInverse();
    rule.toNodes = atNodes * fit;
    rule.toCentre = atCentre * fit;
    return rule;
}

} // namespace

bool hasReducedIntegration(ElementType type) noexcept
{
    switch (type) {
    case ElementType::Quad8:
    case ElementType::Quad9:
    case ElementType::Hex20:
    case ElementType::Hex27:
    case ElementType::Wedge15:
    case ElementType::Wedge18:
        return true;
    default:
        return false;
    }
}

std::span<const QuadraturePoint> integrationRule(ElementType type, Integration integration,
                                                 bool axisymmetric)
{
    const bool reduced = integration == Integration::Reduced && hasReducedIntegration(type);
    switch (type) {
    case ElementType::Tri3:
        return quadrature(ElementFamily::Triangle, axisymmetric ? 2 : 1);
    case ElementType::Tri6:
        return quadrature(ElementFamily::Triangle, axisymmetric ? 4 : 2);
    case ElementType::Quad4:
        return quadrature(ElementFamily::Quadrilateral, 3);
    case ElementType::Quad8:
    case ElementType::Quad9:
        return quadrature(ElementFamily::Quadrilateral, reduced ? 3 : 5);
    case ElementType::Tet4:
        return quadrature(ElementFamily::Tetrahedron, 1);
    case ElementType::Tet10:
        // 14 points (degree 5): exact patch test on curved Tet10 too.
        return quadrature(ElementFamily::Tetrahedron, 5);
    case ElementType::Hex8:
        return quadrature(ElementFamily::Hexahedron, 3);
    case ElementType::Hex20:
    case ElementType::Hex27:
        return quadrature(ElementFamily::Hexahedron, reduced ? 3 : 5);
    case ElementType::Wedge6:
        return quadrature(ElementFamily::Wedge, 2);
    case ElementType::Wedge15:
    case ElementType::Wedge18:
        return quadrature(ElementFamily::Wedge, reduced ? 2 : 4);
    case ElementType::Pyramid5:
        return localRules().pyramid8;
    case ElementType::Pyramid13:
    case ElementType::Pyramid14:
        return localRules().pyramid27;
    default:
        return {};
    }
}

// REQ-032-01, 02. The degree of N^T N, plus that of det J on a straight-sided
// quadrilateral, hexahedron or wedge as far as the mass of a rigid motion
// needs it, plus one for r. In the collapsed coordinates of a pyramid N^T N
// (1 - w)^2 is a polynomial, of degree 4 (linear) or 6 (quadratic) in w.
std::span<const QuadraturePoint> massRule(ElementType type, bool axisymmetric)
{
    const int ring = axisymmetric ? 1 : 0;
    switch (type) {
    case ElementType::Tri3:
        return quadrature(ElementFamily::Triangle, 2 + ring);
    case ElementType::Tri6:
        return quadrature(ElementFamily::Triangle, 4 + ring);
    case ElementType::Quad4:
        return quadrature(ElementFamily::Quadrilateral, 3 + ring);
    case ElementType::Quad8:
    case ElementType::Quad9:
        return quadrature(ElementFamily::Quadrilateral, 5 + ring);
    case ElementType::Tet4:
        return quadrature(ElementFamily::Tetrahedron, 2);
    case ElementType::Tet10:
        return quadrature(ElementFamily::Tetrahedron, 4);
    case ElementType::Hex8:
        return quadrature(ElementFamily::Hexahedron, 4);
    case ElementType::Hex20:
    case ElementType::Hex27:
        return quadrature(ElementFamily::Hexahedron, 5);
    case ElementType::Wedge6:
        return quadrature(ElementFamily::Wedge, 4);
    case ElementType::Wedge15:
    case ElementType::Wedge18:
        return quadrature(ElementFamily::Wedge, 5);
    case ElementType::Pyramid5:
        return localRules().pyramid27;
    case ElementType::Pyramid13:
    case ElementType::Pyramid14:
        return localRules().pyramid64;
    default:
        return {};
    }
}

const RecoveryRule& recoveryRule(ElementType type)
{
    static const auto tables = [] {
        std::array<RecoveryRule, kElementTypeCount> all{};
        for (const ElementType t : allElementTypes()) {
            all.at(static_cast<std::size_t>(t)) = makeRecoveryRule(t);
        }
        return all;
    }();
    return tables.at(static_cast<std::size_t>(type));
}

} // namespace fem::core
