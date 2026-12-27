// Feature 032, T02 (REQ-032-01, 02, 07; NFR-032-01): the mass of the 2D and
// 3D elasticity elements, consistent and lumped.

#include "solid_models.hpp"
#include "unit_meshes.hpp"

#include <fem/core/element_integration.hpp>
#include <fem/core/isoparametric.hpp>
#include <fem/core/mass_matrix.hpp>
#include <fem/core/plane_element.hpp>
#include <fem/core/quadrature.hpp>
#include <fem/core/shape_functions.hpp>
#include <fem/core/solid_element.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <numbers>
#include <span>
#include <string>
#include <vector>

using Catch::Approx;
using fem::core::ElementFamily;
using fem::core::ElementNodes;
using fem::core::ElementType;
using fem::core::HexFormulation;
using fem::core::Integration;
using fem::core::MassKind;
using fem::core::PlaneData;
using fem::core::PlaneState;
using fem::core::QuadFormulation;
using fem::core::QuadraturePoint;
using fem::core::ShapeValues;
using fem::core::SolidData;

namespace {

constexpr double kDensity = 2.5;
constexpr double kThickness = 0.3;

using Map = std::function<Eigen::Vector3d(const Eigen::Vector3d&)>;
using Rule = std::vector<QuadraturePoint>;

constexpr std::array<ElementType, 5> kPlaneTypes = {ElementType::Tri3, ElementType::Quad4,
                                                    ElementType::Tri6, ElementType::Quad8,
                                                    ElementType::Quad9};
constexpr std::array<ElementType, 11> kSolidTypes = {
    ElementType::Tet4,    ElementType::Pyramid5,  ElementType::Wedge6,    ElementType::Hex8,
    ElementType::Tet10,   ElementType::Pyramid13, ElementType::Pyramid14, ElementType::Wedge15,
    ElementType::Wedge18, ElementType::Hex20,     ElementType::Hex27};

int dimensionOf(ElementType type)
{
    return fem::core::elementTypeInfo(type).dimension;
}

std::string nameOf(ElementType type)
{
    return std::string(fem::core::elementTypeInfo(type).name);
}

// The types above, 2D and 3D.
std::vector<ElementType> everyType()
{
    std::vector<ElementType> all(kPlaneTypes.begin(), kPlaneTypes.end());
    all.insert(all.end(), kSolidTypes.begin(), kSolidTypes.end());
    return all;
}

bool isQuadratic(ElementType type)
{
    const auto& info = fem::core::elementTypeInfo(type);
    return info.nodeCount > info.vertexCount;
}

// A rule independent of the ones of the mass: the unit square or cube, each
// side in two parts of 5 Gauss points, collapsed onto the reference element.
Rule richRule(ElementFamily family)
{
    std::vector<std::array<double, 2>> line; // on [0, 1]
    for (const double start : {0.0, 0.5}) {
        for (const QuadraturePoint& q : fem::core::quadrature(ElementFamily::Line, 9)) {
            line.push_back({start + (0.25 * (q.xi[0] + 1.0)), 0.25 * q.weight});
        }
    }
    Rule rule;
    if (family == ElementFamily::Triangle || family == ElementFamily::Quadrilateral) {
        for (const auto& [b, wb] : line) {
            for (const auto& [a, wa] : line) {
                const double s = 1.0 - b;
                if (family == ElementFamily::Triangle) {
                    rule.push_back({.xi = {a * s, b, 0.0}, .weight = wa * wb * s});
                } else {
                    rule.push_back(
                        {.xi = {(2.0 * a) - 1.0, (2.0 * b) - 1.0, 0.0}, .weight = 4.0 * wa * wb});
                }
            }
        }
        return rule;
    }
    for (const auto& [c, wc] : line) {
        for (const auto& [b, wb] : line) {
            for (const auto& [a, wa] : line) {
                const double w = wa * wb * wc;
                const double s = 1.0 - b;
                const double t = 1.0 - c;
                const double x = (2.0 * a) - 1.0;
                const double y = (2.0 * b) - 1.0;
                const double z = (2.0 * c) - 1.0;
                switch (family) {
                case ElementFamily::Tetrahedron:
                    rule.push_back({.xi = {a * s * t, b * t, c}, .weight = w * s * t * t});
                    break;
                case ElementFamily::Hexahedron:
                    rule.push_back({.xi = {x, y, z}, .weight = 8.0 * w});
                    break;
                case ElementFamily::Wedge:
                    rule.push_back({.xi = {a * s, b, z}, .weight = 2.0 * w * s});
                    break;
                default: // Pyramid
                    rule.push_back({.xi = {x * t, y * t, c}, .weight = 4.0 * w * t * t});
                    break;
                }
            }
        }
    }
    return rule;
}

// The linear type of the same family (the geometry of straight sides).
ElementType cornersOf(ElementType type)
{
    return fem::core::elementTypeInfo(type).family == ElementFamily::Pyramid
               ? ElementType::Pyramid5
               : fem::core::test::linearOf(type);
}

// The element whose reference nodes are moved by `map`.
ElementNodes mapped(ElementType type, const Map& map)
{
    const auto reference = fem::core::referenceNodeCoordinates(type);
    ElementNodes nodes;
    nodes.type = type;
    nodes.count = static_cast<int>(reference.size());
    for (std::size_t i = 0; i < reference.size(); ++i) {
        nodes.x.at(i) = map(Eigen::Vector3d(reference[i][0], reference[i][1], reference[i][2]));
        if (dimensionOf(type) == 2) {
            nodes.x.at(i).z() = 0.0;
        }
    }
    return nodes;
}

// An affine map with x > 0 (for the axisymmetric state).
Eigen::Vector3d affine(const Eigen::Vector3d& xi)
{
    Eigen::Matrix3d a;
    a << 1.3, 0.2, 0.1, -0.3, 0.9, 0.25, 0.15, -0.1, 0.8;
    return a * xi + Eigen::Vector3d(4.0, 2.0, -1.0);
}

// Straight sides (the quadrilateral faces perhaps not flat): the corners
// moved one by one, the other nodes in the middle.
ElementNodes straightSided(ElementType type)
{
    ElementNodes corners = mapped(cornersOf(type), affine);
    const double out = dimensionOf(type) == 2 ? 0.0 : 0.12;
    for (int i = 0; i < corners.count; ++i) {
        corners.x.at(static_cast<std::size_t>(i)) += Eigen::Vector3d(
            0.12 * std::sin(3.0 * i), 0.12 * std::cos(5.0 * i), out * std::sin(7.0 * i));
    }
    return mapped(type, [&](const Eigen::Vector3d& xi) {
        ShapeValues shape;
        fem::core::evaluateShape(corners.type, {xi.x(), xi.y(), xi.z()}, shape);
        Eigen::Vector3d x = Eigen::Vector3d::Zero();
        for (std::size_t i = 0; i < static_cast<std::size_t>(corners.count); ++i) {
            x += shape.n.at(i) * corners.x.at(i);
        }
        return x;
    });
}

// The same 2D body with its nodes in the opposite orientation.
ElementNodes reversed(const ElementNodes& nodes)
{
    ElementNodes out = nodes;
    const auto corners =
        static_cast<std::size_t>(fem::core::elementTypeInfo(nodes.type).vertexCount);
    for (std::size_t i = 0; i < corners; ++i) {
        out.x.at(i) = nodes.x.at((corners - i) % corners);
        if (isQuadratic(nodes.type)) { // the side k to k + 1
            out.x.at(corners + i) = nodes.x.at((2 * corners) - 1 - i);
        }
    }
    return out;
}

// The integral of f(x, N) over the element with the rich rule; `ring` over
// the whole turn.
template <class Value, class F>
Value integral(const ElementNodes& nodes, Value sum, bool ring, const F& f)
{
    for (const QuadraturePoint& q : richRule(fem::core::elementTypeInfo(nodes.type).family)) {
        const auto g = fem::core::test::checked(fem::core::evaluateGeometry(nodes, q.xi));
        const double around = ring ? 2.0 * std::numbers::pi * g.position.x() : 1.0;
        sum += (q.weight * g.measure * around) * f(g.position, g.shape);
    }
    return sum;
}

double volumeOf(const ElementNodes& nodes, bool ring = false)
{
    return integral(nodes, 0.0, ring,
                    [](const Eigen::Vector3d& /*x*/, const ShapeValues& /*n*/) { return 1.0; });
}

// The scalar block, integral of N^T N.
Eigen::MatrixXd referenceBlock(const ElementNodes& nodes, bool ring = false)
{
    const Eigen::Index n = nodes.count;
    return integral(nodes, Eigen::MatrixXd(Eigen::MatrixXd::Zero(n, n)), ring,
                    [n](const Eigen::Vector3d& /*x*/, const ShapeValues& shape) {
                        const Eigen::Map<const Eigen::VectorXd> v(shape.n.data(), n);
                        return Eigen::MatrixXd(v * v.transpose());
                    });
}

// The block repeated in every direction.
Eigen::MatrixXd expand(const Eigen::MatrixXd& block, int dims)
{
    Eigen::MatrixXd full = Eigen::MatrixXd::Zero(block.rows() * dims, block.cols() * dims);
    for (Eigen::Index a = 0; a < block.rows(); ++a) {
        for (Eigen::Index b = 0; b < block.cols(); ++b) {
            full.block(dims * a, dims * b, dims, dims).diagonal().setConstant(block(a, b));
        }
    }
    return full;
}

Eigen::MatrixXd planeMass(const ElementNodes& nodes, PlaneData data, MassKind kind)
{
    data.density = kDensity;
    const std::array<PlaneData, 1> all = {data};
    Eigen::MatrixXd m =
        Eigen::MatrixXd::Zero(Eigen::Index{2} * nodes.count, Eigen::Index{2} * nodes.count);
    const auto done = fem::core::PlaneElement(all).mass(nodes, 0, kind, m);
    INFO((done ? std::string() : done.error().message));
    REQUIRE(done.has_value());
    return m;
}

Eigen::MatrixXd solidMass(const ElementNodes& nodes, SolidData data, MassKind kind)
{
    data.density = kDensity;
    const std::array<SolidData, 1> all = {data};
    Eigen::MatrixXd m =
        Eigen::MatrixXd::Zero(Eigen::Index{3} * nodes.count, Eigen::Index{3} * nodes.count);
    const auto done = fem::core::SolidElement(all).mass(nodes, 0, kind, m);
    INFO((done ? std::string() : done.error().message));
    REQUIRE(done.has_value());
    return m;
}

Eigen::MatrixXd massOf(const ElementNodes& nodes, MassKind kind)
{
    return dimensionOf(nodes.type) == 2 ? planeMass(nodes, {}, kind) : solidMass(nodes, {}, kind);
}

// The largest difference relative to the largest term.
double difference(const Eigen::MatrixXd& a, const Eigen::MatrixXd& b)
{
    return (a - b).cwiseAbs().maxCoeff() / b.cwiseAbs().maxCoeff();
}

// What every mass has: symmetric, positive definite, the mass of the element
// in every direction; the lumped one diagonal, with positive terms.
void checkMass(const Eigen::MatrixXd& consistent, const Eigen::MatrixXd& lumped, int dims,
               double mass)
{
    CHECK((consistent - consistent.transpose()).cwiseAbs().maxCoeff() == 0.0);
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigen(consistent);
    CHECK(eigen.eigenvalues().minCoeff() > 1e-4 * eigen.eigenvalues().maxCoeff());
    const Eigen::MatrixXd diagonal = lumped.diagonal().asDiagonal();
    CHECK((lumped - diagonal).cwiseAbs().maxCoeff() == 0.0);
    CHECK(lumped.diagonal().minCoeff() > 0.0);
    for (Eigen::Index c = 0; c < dims; ++c) {
        Eigen::VectorXd t = Eigen::VectorXd::Zero(consistent.rows());
        for (Eigen::Index i = c; i < t.size(); i += dims) {
            t(i) = 1.0;
        }
        CHECK(t.dot(consistent * t) == Approx(mass).epsilon(1e-12));
        CHECK(t.dot(lumped * t) == Approx(mass).epsilon(1e-12));
    }
}

// The inertia about the direction `axis` through the origin.
double rotationOf(const Eigen::MatrixXd& m, const ElementNodes& nodes, const Eigen::Vector3d& axis)
{
    const int dims = dimensionOf(nodes.type);
    Eigen::VectorXd r(m.rows());
    for (int i = 0; i < nodes.count; ++i) {
        const Eigen::Vector3d u = axis.cross(nodes.x.at(static_cast<std::size_t>(i)));
        r.segment(Eigen::Index{dims} * i, dims) = u.head(dims);
    }
    return r.dot(m * r);
}

void checkRotations(const ElementNodes& nodes)
{
    const Eigen::MatrixXd m = massOf(nodes, MassKind::Consistent);
    for (int k = dimensionOf(nodes.type) == 2 ? 2 : 0; k < 3; ++k) {
        const Eigen::Vector3d axis = Eigen::Vector3d::Unit(k);
        const double exact =
            integral(nodes, 0.0, false, [&](const Eigen::Vector3d& x, const ShapeValues& /*n*/) {
                return axis.cross(x).squaredNorm();
            });
        CHECK(rotationOf(m, nodes, axis) == Approx(kDensity * exact).epsilon(1e-10));
    }
}

std::string planeError(const ElementNodes& nodes, const PlaneData& data = {})
{
    const std::array<PlaneData, 1> all = {data};
    Eigen::MatrixXd m = Eigen::MatrixXd::Zero(81, 81);
    const auto done = fem::core::PlaneElement(all).mass(nodes, 0, MassKind::Consistent, m);
    return done ? std::string() : done.error().message;
}

std::string solidError(const ElementNodes& nodes)
{
    const std::array<SolidData, 1> all{};
    Eigen::MatrixXd m = Eigen::MatrixXd::Zero(81, 81);
    const auto done = fem::core::SolidElement(all).mass(nodes, 0, MassKind::Lumped, m);
    return done ? std::string() : done.error().message;
}

bool contains(const std::string& text, const char* part)
{
    return text.find(part) != std::string::npos;
}

// The integral of r N^T N on the reference element, r = 1 or linear.
Eigen::MatrixXd referenceSum(ElementType type, bool ring, std::span<const QuadraturePoint> rule)
{
    const Eigen::Index n = fem::core::elementTypeInfo(type).nodeCount;
    Eigen::MatrixXd m = Eigen::MatrixXd::Zero(n, n);
    ShapeValues shape;
    for (const QuadraturePoint& q : rule) {
        fem::core::evaluateShape(type, q.xi, shape);
        const Eigen::Map<const Eigen::VectorXd> v(shape.n.data(), n);
        const double r = ring ? 3.0 + q.xi[0] - (0.7 * q.xi[1]) : 1.0;
        m += (q.weight * r) * v * v.transpose();
    }
    return m;
}

} // namespace

TEST_CASE("REQ-032-01, 02: the rule of the mass is exact on the reference element", "[core][mass]")
{
    CHECK(fem::core::massRule(ElementType::Line2).empty());
    for (const ElementType type : everyType()) {
        INFO(nameOf(type));
        const auto rule = fem::core::massRule(type);
        const Rule rich = richRule(fem::core::elementTypeInfo(type).family);
        CHECK(difference(referenceSum(type, false, rule), referenceSum(type, false, rich)) < 1e-13);
        if (dimensionOf(type) == 2) {
            CHECK(difference(referenceSum(type, true, fem::core::massRule(type, true)),
                             referenceSum(type, true, rich)) < 1e-13);
        }
    }
}

TEST_CASE("REQ-032-01, 07: the mass of every 2D element", "[core][mass]")
{
    const PlaneState state =
        GENERATE(PlaneState::PlaneStress, PlaneState::PlaneStrain, PlaneState::Axisymmetric);
    const bool ring = state == PlaneState::Axisymmetric;
    const PlaneData data{.state = state, .thickness = kThickness};
    // The thickness is only used in plane stress.
    const double factor = kDensity * (state == PlaneState::PlaneStress ? kThickness : 1.0);
    for (const ElementType type : kPlaneTypes) {
        INFO(nameOf(type) << ", state " << static_cast<int>(state));
        const ElementNodes parallel = mapped(type, affine);
        const ElementNodes straight = straightSided(type);
        for (const ElementNodes& nodes :
             {parallel, straight, reversed(parallel), reversed(straight)}) {
            const Eigen::MatrixXd consistent = planeMass(nodes, data, MassKind::Consistent);
            CHECK(difference(consistent, factor * expand(referenceBlock(nodes, ring), 2)) < 1e-12);
            checkMass(consistent, planeMass(nodes, data, MassKind::Lumped), 2,
                      factor * volumeOf(nodes, ring));
        }
        checkRotations(parallel);
        checkRotations(straight);
    }
}

TEST_CASE("REQ-032-02, 07: the mass of every 3D element", "[core][mass]")
{
    for (const ElementType type : kSolidTypes) {
        INFO(nameOf(type));
        const ElementNodes nodes = mapped(type, affine);
        CHECK(difference(solidMass(nodes, {}, MassKind::Consistent),
                         kDensity * expand(referenceBlock(nodes), 3)) < 1e-12);
        for (const ElementNodes& body : {nodes, straightSided(type)}) {
            checkMass(solidMass(body, {}, MassKind::Consistent),
                      solidMass(body, {}, MassKind::Lumped), 3, kDensity * volumeOf(body));
            checkRotations(body);
        }
    }
}

TEST_CASE("NFR-032-01: the inertia of a box and of a rectangle", "[core][mass]")
{
    // The reference square or cube scaled to the sides, about its centre.
    const Eigen::Vector3d side(3.0, 0.5, 2.0);
    for (const ElementType type : {ElementType::Quad4, ElementType::Quad8, ElementType::Quad9,
                                   ElementType::Hex8, ElementType::Hex20, ElementType::Hex27}) {
        INFO(nameOf(type));
        const ElementNodes nodes = mapped(type, [&](const Eigen::Vector3d& xi) {
            return Eigen::Vector3d(0.5 * xi.cwiseProduct(side));
        });
        const Eigen::MatrixXd m = massOf(nodes, MassKind::Consistent);
        const bool plane = dimensionOf(type) == 2;
        const double mass = kDensity * side.x() * side.y() * (plane ? 1.0 : side.z());
        for (int k = plane ? 2 : 0; k < 3; ++k) {
            const double diagonal2 = side.squaredNorm() - (side(k) * side(k));
            CHECK(rotationOf(m, nodes, Eigen::Vector3d::Unit(k)) ==
                  Approx(mass * diagonal2 / 12.0).epsilon(1e-12));
        }
    }
}

TEST_CASE("REQ-032-01, 02: Tri3 and Tet4 against the closed form", "[core][mass]")
{
    // rho V / 12 (1 + delta_ij) and rho V / 20 (1 + delta_ij).
    const auto block = [](double mass, int n) {
        const Eigen::MatrixXd ones = Eigen::MatrixXd::Ones(n, n);
        const Eigen::MatrixXd one = Eigen::MatrixXd::Identity(n, n);
        return Eigen::MatrixXd(mass / (n * (n + 1)) * (ones + one));
    };
    ElementNodes tri;
    tri.type = ElementType::Tri3;
    tri.count = 3;
    tri.x[0] = {1.0, 1.0, 0.0};
    tri.x[1] = {4.0, 1.0, 0.0};
    tri.x[2] = {2.0, 3.0, 0.0}; // area 3
    const PlaneData stress{.thickness = kThickness};
    const double plate = kDensity * kThickness * 3.0;
    CHECK(difference(planeMass(tri, stress, MassKind::Consistent), expand(block(plate, 3), 2)) <
          1e-14);
    CHECK(planeMass(tri, stress, MassKind::Lumped)
              .isApprox(Eigen::MatrixXd::Identity(6, 6) * (plate / 3.0), 1e-14));

    ElementNodes tet;
    tet.type = ElementType::Tet4;
    tet.count = 4;
    tet.x[0] = {0.0, 0.0, 0.0};
    tet.x[1] = {3.0, 0.0, 0.0};
    tet.x[2] = {1.0, 2.0, 0.0};
    tet.x[3] = {-1.0, 0.5, 4.0}; // volume 4
    CHECK(difference(solidMass(tet, {}, MassKind::Consistent),
                     expand(block(kDensity * 4.0, 4), 3)) < 1e-14);
    CHECK(solidMass(tet, {}, MassKind::Lumped)
              .isApprox(Eigen::MatrixXd::Identity(12, 12) * kDensity, 1e-14));
}

TEST_CASE("REQ-032-07: the HRZ mass of a square", "[core][mass]")
{
    // Quad4: a quarter each. Quad8 with the exact integral: 3/76 at the
    // corners and 16/76 at the mid nodes. Quad9: 1/36, 4/36 and 16/36.
    const auto fractions = [](ElementType type) {
        const ElementNodes nodes =
            mapped(type, [](const Eigen::Vector3d& xi) { return Eigen::Vector3d(xi); });
        return Eigen::VectorXd(planeMass(nodes, {}, MassKind::Lumped).diagonal() /
                               (4.0 * kDensity));
    };
    CHECK(fractions(ElementType::Quad4).isApproxToConstant(0.25, 1e-13));
    const Eigen::VectorXd quad8 = fractions(ElementType::Quad8);
    CHECK(quad8.head(8).isApproxToConstant(3.0 / 76.0, 1e-13));
    CHECK(quad8.tail(8).isApproxToConstant(16.0 / 76.0, 1e-13));
    const Eigen::VectorXd quad9 = fractions(ElementType::Quad9);
    CHECK(quad9.head(8).isApproxToConstant(1.0 / 36.0, 1e-13));
    CHECK(quad9.segment(8, 8).isApproxToConstant(4.0 / 36.0, 1e-13));
    CHECK(quad9.tail(2).isApproxToConstant(16.0 / 36.0, 1e-13));
}

TEST_CASE("REQ-032-02: the mass does not depend on the formulation nor on the integration",
          "[core][mass]")
{
    const MassKind kind = GENERATE(MassKind::Consistent, MassKind::Lumped);
    const Integration integration = GENERATE(Integration::Full, Integration::Reduced);
    for (const ElementType type : {ElementType::Hex8, ElementType::Hex20, ElementType::Wedge15}) {
        const ElementNodes nodes = straightSided(type);
        for (const auto hex : {HexFormulation::IncompatibleModes, HexFormulation::Standard}) {
            const SolidData data{.hex = hex, .integration = integration};
            CHECK(solidMass(nodes, data, kind) == solidMass(nodes, {}, kind));
        }
    }
    for (const ElementType type : {ElementType::Quad4, ElementType::Quad8}) {
        const ElementNodes nodes = straightSided(type);
        for (const auto quad : {QuadFormulation::IncompatibleModes, QuadFormulation::Standard}) {
            const PlaneData data{.quad = quad, .integration = integration};
            CHECK(planeMass(nodes, data, kind) == planeMass(nodes, {}, kind));
        }
    }
}

TEST_CASE("REQ-032-01: the mass of an axisymmetric ring", "[core][mass]")
{
    // Radii 2 and 5, height 1.5; the triangles are half of the section.
    for (const ElementType type : kPlaneTypes) {
        INFO(nameOf(type));
        const bool triangle = fem::core::elementTypeInfo(type).family == ElementFamily::Triangle;
        const ElementNodes nodes = mapped(type, [&](const Eigen::Vector3d& xi) {
            const double s = triangle ? xi.x() : (xi.x() + 1.0) / 2.0;
            const double t = triangle ? xi.y() : (xi.y() + 1.0) / 2.0;
            return Eigen::Vector3d(2.0 + (3.0 * s), 1.5 * t, 0.0);
        });
        // Triangle, by Pappus: the area times the turn of its centroid.
        const double volume = std::numbers::pi * (triangle ? 2.0 * 3.0 * 2.25 : (25.0 - 4.0) * 1.5);
        const PlaneData ring{.state = PlaneState::Axisymmetric};
        for (const MassKind kind : {MassKind::Consistent, MassKind::Lumped}) {
            const Eigen::MatrixXd m = planeMass(nodes, ring, kind);
            CHECK(m.sum() == Approx(2.0 * kDensity * volume).epsilon(1e-12)); // u and v
        }
    }
}

TEST_CASE("REQ-032-01, 02: the mass of a curved quadratic element", "[core][mass]")
{
    // A sector of 25 degrees, with bent ends.
    const Map curved = [](const Eigen::Vector3d& xi) {
        const double r = 4.0 + (0.8 * xi.x());
        const double angle = 0.22 * xi.y();
        return Eigen::Vector3d(r * std::cos(angle), r * std::sin(angle),
                               xi.z() + (0.05 * xi.x() * xi.x()));
    };
    for (const ElementType type : everyType()) {
        if (!isQuadratic(type)) {
            continue;
        }
        const ElementNodes nodes = mapped(type, curved);
        const Eigen::MatrixXd exact = kDensity * expand(referenceBlock(nodes), dimensionOf(type));
        const Eigen::MatrixXd m = massOf(nodes, MassKind::Consistent);
        const double terms = difference(m, exact);
        const double total = std::abs((m.sum() / exact.sum()) - 1.0);
        INFO(nameOf(type) << ": terms " << terms << ", mass " << total);
        // The Jacobian is no longer constant: the rule is not exact for the
        // terms (at most 0.19 %, Tri6), only for the mass of the element.
        CHECK(terms < 2e-3);
        CHECK(total < 1e-12);
    }
}

TEST_CASE("REQ-032-09: a density of zero gives a zero mass", "[core][mass]")
{
    const std::array<SolidData, 1> all{};
    for (const MassKind kind : {MassKind::Consistent, MassKind::Lumped}) {
        Eigen::MatrixXd m = Eigen::MatrixXd::Zero(24, 24);
        REQUIRE(fem::core::SolidElement(all)
                    .mass(mapped(ElementType::Hex8, affine), 0, kind, m)
                    .has_value());
        CHECK(m.isZero(0.0));
    }
}

TEST_CASE("REQ-032-01, 02: the mass of a bad element is an error", "[core][mass]")
{
    const Map flat = [](const Eigen::Vector3d& xi) {
        return Eigen::Vector3d(xi.x() + xi.y(), 2.0 * (xi.x() + xi.y()), xi.z());
    };
    const Map mirrored = [](const Eigen::Vector3d& xi) {
        return Eigen::Vector3d(-xi.x(), xi.y(), xi.z());
    };
    for (const ElementType type : kPlaneTypes) {
        INFO(nameOf(type));
        CHECK(contains(planeError(mapped(type, flat)), "Jacobian is zero"));
        CHECK_FALSE(solidError(mapped(type, affine)).empty()); // not a 3D element
    }
    for (const ElementType type : kSolidTypes) {
        INFO(nameOf(type));
        CHECK(contains(solidError(mapped(type, flat)), "zero or negative"));
        CHECK(contains(solidError(mapped(type, mirrored)), "inverted"));
        CHECK_FALSE(planeError(mapped(type, affine)).empty()); // not a 2D element
    }

    // Folded: a corner beyond the opposite one.
    ElementNodes folded = mapped(ElementType::Quad4, affine);
    folded.x[2] = (1.5 * folded.x[0]) - (0.5 * folded.x[2]);
    CHECK(contains(planeError(folded), "changes sign"));

    const Map left = [](const Eigen::Vector3d& xi) {
        return Eigen::Vector3d(xi.x() - 5.0, xi.y(), 0.0);
    };
    CHECK(contains(planeError(mapped(ElementType::Tri6, left), {.state = PlaneState::Axisymmetric}),
                   "x > 0"));
}

TEST_CASE("REQ-032-10: the mass and the centre of solids with a truss", "[core][mass]")
{
    // A brick 2 x 1 x 1 from (1, 2, 3), and a bar of 4 from its corner.
    auto box = fem::core::test::brick(2, 1, 1, 2.0, 1.0, 1.0, {1.0, 2.0, 3.0});
    box.mesh.lines.push_back({box.node(2, 1, 1), static_cast<int>(box.mesh.nodes.size())});
    box.mesh.nodes.emplace_back(3.0, 3.0, 8.0);
    auto model = fem::core::test::solidModel(fem::core::test::buildMesh(box.mesh), 1.0e3, 0.3);
    model.materials.front().density = kDensity;
    model.materials.push_back(fem::core::test::elastic("Bar", 2.0e3, 0.3));
    model.materials.back().density = 7.0;
    model.sections.push_back({.name = "Round", .area = 0.25});
    model.assignments.push_back({.elements = fem::core::GroupRef{"bars"},
                                 .kind = fem::core::ElementKind::Truss3D,
                                 .material = "Bar",
                                 .section = "Round"});
    const auto summary = fem::core::test::checked(fem::core::massSummary(model));
    const double solid = kDensity * 2.0;
    const double bar = 7.0 * 0.25 * 4.0;
    CHECK(summary.mass == Approx(solid + bar).epsilon(1e-13));
    const Eigen::Vector3d centre =
        (solid * Eigen::Vector3d(2.0, 2.5, 3.5) + bar * Eigen::Vector3d(3.0, 3.0, 6.0)) /
        (solid + bar);
    CHECK(summary.centre.isApprox(centre, 1e-12));

    // In the plane: a plate 4 x 2 x 0.3 from (1, 1).
    auto plate = fem::core::test::planeModel(
        fem::core::test::buildMesh(fem::core::test::rectangle(3, 2, 4.0, 2.0, 1.0, 1.0).mesh),
        PlaneState::PlaneStress, 1.0e3, 0.3, kThickness);
    plate.materials.front().density = kDensity;
    const auto thin = fem::core::test::checked(fem::core::massSummary(plate));
    CHECK(thin.mass == Approx(kDensity * 8.0 * kThickness).epsilon(1e-13));
    CHECK(thin.centre.isApprox(Eigen::Vector3d(3.0, 2.0, 0.0), 1e-12));

    // The same section turned about the y axis: the centre is on the axis.
    plate.planeAssignments.front().state = PlaneState::Axisymmetric;
    const auto turned = fem::core::test::checked(fem::core::massSummary(plate));
    CHECK(turned.mass == Approx(kDensity * std::numbers::pi * (25.0 - 1.0) * 2.0).epsilon(1e-13));
    CHECK(turned.centre.isApprox(Eigen::Vector3d(0.0, 2.0, 0.0), 1e-12));
}
