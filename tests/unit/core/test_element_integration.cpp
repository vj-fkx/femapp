#include <fem/core/element_integration.hpp>
#include <fem/core/element_type.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <random>
#include <span>
#include <string>
#include <utility>

using fem::core::ElementFamily;
using fem::core::ElementType;
using fem::core::Integration;
using fem::core::QuadraturePoint;

namespace {

double factorial(int n)
{
    double f = 1.0;
    for (int k = 2; k <= n; ++k) {
        f *= k;
    }
    return f;
}

// The integral of s^a on [-1, 1].
double line(int a)
{
    return a % 2 == 1 ? 0.0 : 2.0 / (a + 1);
}

// The integral of x^a y^b z^c over Gmsh's reference element of the family.
double exactIntegral(ElementFamily family, int a, int b, int c)
{
    switch (family) {
    case ElementFamily::Triangle:
        return factorial(a) * factorial(b) / factorial(a + b + 2);
    case ElementFamily::Quadrilateral:
        return line(a) * line(b);
    case ElementFamily::Tetrahedron:
        return factorial(a) * factorial(b) * factorial(c) / factorial(a + b + c + 3);
    case ElementFamily::Hexahedron:
        return line(a) * line(b) * line(c);
    case ElementFamily::Wedge:
        return factorial(a) * factorial(b) / factorial(a + b + 2) * line(c);
    case ElementFamily::Pyramid:
        // The section at height z is [-r, r]^2, r = 1 - z.
        return line(a) * line(b) * factorial(c) * factorial(a + b + 2) / factorial(a + b + c + 3);
    default:
        return 0.0;
    }
}

double integrate(std::span<const QuadraturePoint> rule, int a, int b, int c)
{
    double sum = 0.0;
    for (const QuadraturePoint& q : rule) {
        sum += q.weight * std::pow(q.xi[0], a) * std::pow(q.xi[1], b) * std::pow(q.xi[2], c);
    }
    return sum;
}

// Every monomial x^a y^b z^c of total degree <= `degree` (in the variables
// of the family) is integrated exactly.
void checkExact(ElementType type, std::span<const QuadraturePoint> rule, int degree)
{
    const auto& info = fem::core::elementTypeInfo(type);
    for (int a = 0; a <= degree; ++a) {
        for (int b = 0; b <= degree - a; ++b) {
            for (int c = 0; c <= (info.dimension == 3 ? degree - a - b : 0); ++c) {
                INFO(std::string(info.name) << " x^" << a << " y^" << b << " z^" << c);
                CHECK(std::abs(integrate(rule, a, b, c) - exactIntegral(info.family, a, b, c)) <
                      1e-13);
            }
        }
    }
}

struct Expected
{
    ElementType type;
    std::size_t full;
    std::size_t reduced;
    int fullDegree;
    int reducedDegree;
};

// Design 028 §5.2 (the degree is the total degree integrated exactly).
constexpr std::array<Expected, 9> kQuadratic = {{
    {.type = ElementType::Tri6, .full = 3, .reduced = 3, .fullDegree = 2, .reducedDegree = 2},
    {.type = ElementType::Quad8, .full = 9, .reduced = 4, .fullDegree = 5, .reducedDegree = 3},
    {.type = ElementType::Quad9, .full = 9, .reduced = 4, .fullDegree = 5, .reducedDegree = 3},
    {.type = ElementType::Tet10, .full = 14, .reduced = 14, .fullDegree = 5, .reducedDegree = 5},
    {.type = ElementType::Hex20, .full = 27, .reduced = 8, .fullDegree = 5, .reducedDegree = 3},
    {.type = ElementType::Hex27, .full = 27, .reduced = 8, .fullDegree = 5, .reducedDegree = 3},
    {.type = ElementType::Wedge15, .full = 18, .reduced = 6, .fullDegree = 4, .reducedDegree = 2},
    {.type = ElementType::Wedge18, .full = 18, .reduced = 6, .fullDegree = 4, .reducedDegree = 2},
    {.type = ElementType::Pyramid13,
     .full = 27,
     .reduced = 27,
     .fullDegree = 3,
     .reducedDegree = 3},
}};

} // namespace

// REQ-028-03: the rules of the table, with the reduced one only where it
// exists, and exact to their degree on the reference element.
TEST_CASE("REQ-028-03: integration rules of the quadratic types", "[core][integration]")
{
    for (const Expected& e : kQuadratic) {
        INFO(std::string(fem::core::elementTypeInfo(e.type).name));
        CHECK(fem::core::hasReducedIntegration(e.type) == (e.full != e.reduced));
        const auto full = fem::core::integrationRule(e.type, Integration::Full);
        const auto reduced = fem::core::integrationRule(e.type, Integration::Reduced);
        CHECK(full.size() == e.full);
        CHECK(reduced.size() == e.reduced);
        checkExact(e.type, full, e.fullDegree);
        checkExact(e.type, reduced, e.reducedDegree);
    }
    // Axisymmetric Tri6: 6 points, degree 4; the others do not change.
    const auto axisymmetric =
        fem::core::integrationRule(ElementType::Tri6, Integration::Full, true);
    CHECK(axisymmetric.size() == 6);
    checkExact(ElementType::Tri6, axisymmetric, 4);
    CHECK(fem::core::integrationRule(ElementType::Quad8, Integration::Reduced, true).size() == 4);
    CHECK(fem::core::integrationRule(ElementType::Quad9, Integration::Full, true).size() == 9);
}

// REQ-028-03: the linear types get the point counts their elements use; the
// others have no rule.
TEST_CASE("REQ-028-03: integration rules of the linear types", "[core][integration]")
{
    CHECK(fem::core::integrationRule(ElementType::Tri3, Integration::Full).size() == 1);
    CHECK(fem::core::integrationRule(ElementType::Tri3, Integration::Full, true).size() == 3);
    CHECK(fem::core::integrationRule(ElementType::Quad4, Integration::Full).size() == 4);
    CHECK(fem::core::integrationRule(ElementType::Tet4, Integration::Full).size() == 1);
    CHECK(fem::core::integrationRule(ElementType::Hex8, Integration::Full).size() == 8);
    CHECK(fem::core::integrationRule(ElementType::Wedge6, Integration::Full).size() == 6);
    const auto pyramid = fem::core::integrationRule(ElementType::Pyramid5, Integration::Reduced);
    CHECK(pyramid.size() == 8);
    checkExact(ElementType::Pyramid5, pyramid, 1);
    for (const ElementType t : {ElementType::Tri3, ElementType::Quad4, ElementType::Tet4,
                                ElementType::Hex8, ElementType::Wedge6, ElementType::Pyramid5}) {
        CHECK_FALSE(fem::core::hasReducedIntegration(t));
    }
    CHECK(fem::core::integrationRule(ElementType::Line3, Integration::Full).empty());
    CHECK(fem::core::integrationRule(ElementType::Tri10, Integration::Full).empty());
}

// REQ-028-18, design 029 §5.10: the recovery points (the full rule; the
// pyramid's 5 points), and toNodes and toCentre that reproduce any complete
// quadratic field in the reference coordinates exactly (the pyramid: any
// linear field) at every node and at the centre.
TEST_CASE("NFR-029-02: recovery rules reproduce quadratic fields at all nodes",
          "[core][integration]")
{
    constexpr std::array<std::pair<ElementType, std::size_t>, 10> kPoints = {{
        {ElementType::Tri6, 6},
        {ElementType::Quad8, 9},
        {ElementType::Quad9, 9},
        {ElementType::Tet10, 14},
        {ElementType::Hex20, 27},
        {ElementType::Hex27, 27},
        {ElementType::Wedge15, 18},
        {ElementType::Wedge18, 18},
        {ElementType::Pyramid13, 5},
        {ElementType::Pyramid14, 5},
    }};
    std::mt19937 random(3);
    std::uniform_real_distribution<double> coefficient(-2.0, 2.0);
    for (const auto& [type, count] : kPoints) {
        const auto& info = fem::core::elementTypeInfo(type);
        INFO(std::string(info.name));
        const bool pyramid = info.family == ElementFamily::Pyramid;
        const fem::core::RecoveryRule& rule = fem::core::recoveryRule(type);
        REQUIRE(rule.points.size() == count);
        REQUIRE(rule.toNodes.rows() == info.nodeCount);
        REQUIRE(rule.toNodes.cols() == static_cast<Eigen::Index>(count));
        REQUIRE(rule.toCentre.cols() == static_cast<Eigen::Index>(count));
        // The points are inside and integrate a constant.
        checkExact(type, rule.points, pyramid ? 2 : 1);

        // The centre: the centroid of the reference element.
        const auto nodes = fem::core::referenceNodeCoordinates(type);
        std::array<double, 3> centroid{};
        for (const auto& node : nodes.first(static_cast<std::size_t>(info.vertexCount))) {
            for (std::size_t k = 0; k < 3; ++k) {
                centroid.at(k) += node.at(k) / info.vertexCount;
            }
        }
        if (pyramid) {
            centroid = {0.0, 0.0, 0.25};
        }
        for (std::size_t k = 0; k < 3; ++k) {
            CHECK(std::abs(rule.centre.at(k) - centroid.at(k)) < 1e-14);
        }

        const bool solid = info.dimension == 3;
        for (int trial = 0; trial < 5; ++trial) {
            std::array<double, 10> c{};
            for (double& v : c) {
                v = coefficient(random);
            }
            if (pyramid) {
                std::fill(c.begin() + 4, c.end(), 0.0);
            }
            const auto field = [&c, solid](const std::array<double, 3>& p) {
                const double x = p[0];
                const double y = p[1];
                const double z = solid ? p[2] : 0.0;
                return c[0] + c[1] * x + c[2] * y + c[3] * z + c[4] * x * x + c[5] * y * y +
                       c[6] * z * z + c[7] * x * y + c[8] * y * z + c[9] * x * z;
            };
            Eigen::VectorXd values(static_cast<Eigen::Index>(count));
            for (std::size_t q = 0; q < count; ++q) {
                values(static_cast<Eigen::Index>(q)) = field(rule.points[q].xi);
            }
            const Eigen::VectorXd atNodes = rule.toNodes * values;
            for (std::size_t i = 0; i < nodes.size(); ++i) {
                INFO("node " << i);
                CHECK(std::abs(atNodes(static_cast<Eigen::Index>(i)) - field(nodes[i])) < 1e-11);
            }
            CHECK(std::abs(rule.toCentre.dot(values) - field(rule.centre)) < 1e-11);
        }
    }
    CHECK(fem::core::recoveryRule(ElementType::Hex8).points.empty());
    CHECK(fem::core::recoveryRule(ElementType::Hex8).toNodes.size() == 0);
}
