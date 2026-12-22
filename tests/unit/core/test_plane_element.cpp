// REQ-024-01 to 05, 11, 14: the 2D elasticity element on its own: the
// matrix (symmetry, rigid modes), the loads of temperature, weight and sides,
// the springs of the sides and the stresses of appendPlaneResult.

#include "element_results.hpp"

#include <fem/core/plane_element.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <string>
#include <vector>

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
using fem::core::EdgeAxes;
using fem::core::ElementNodes;
using fem::core::ElementType;
using fem::core::PlaneData;
using fem::core::PlaneElement;
using fem::core::PlaneState;
using fem::core::QuadFormulation;

namespace {

// The three element kinds of the tests.
enum class Kind : std::uint8_t { Tri3, Quad4Standard, Quad4Qm6 };

struct Local
{
    Eigen::MatrixXd matrix;
    Eigen::VectorXd vector;
};

template <typename T>
T checked(const fem::core::Expected<T>& value)
{
    REQUIRE(value.has_value());
    return value.value(); // NOLINT(bugprone-unchecked-optional-access)
}

ElementNodes makeNodes(const std::vector<Eigen::Vector2d>& points)
{
    ElementNodes nodes;
    nodes.type = points.size() == 3 ? ElementType::Tri3 : ElementType::Quad4;
    nodes.count = static_cast<int>(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        nodes.x[i] = Eigen::Vector3d(points[i].x(), points[i].y(), 0.0);
    }
    return nodes;
}

PlaneData baseData(PlaneState state, Kind kind)
{
    PlaneData data;
    data.state = state;
    data.quad = kind == Kind::Quad4Standard ? QuadFormulation::Standard
                                            : QuadFormulation::IncompatibleModes;
    data.youngsModulus = 1000.0;
    data.poissonsRatio = 0.3;
    data.thickness = state == PlaneState::PlaneStress ? 0.5 : 1.0;
    return data;
}

Local computeElement(const ElementNodes& nodes, const PlaneData& data)
{
    const std::vector<PlaneData> all = {data};
    const PlaneElement element(all);
    const int size = 2 * nodes.count;
    Local local{.matrix = Eigen::MatrixXd::Zero(size, size), .vector = Eigen::VectorXd::Zero(size)};
    REQUIRE(element.compute(nodes, 0, local.matrix, local.vector).has_value());
    return local;
}

// A distorted quadrilateral (counterclockwise) and a triangle, away from the axis.
std::vector<Eigen::Vector2d> shapeOf(Kind kind)
{
    if (kind == Kind::Tri3) {
        return {{1.0, 0.2}, {3.1, 0.5}, {1.7, 2.3}};
    }
    return {{1.0, 0.0}, {3.2, 0.4}, {2.8, 2.1}, {1.3, 1.6}};
}

std::vector<Eigen::Vector2d> zeros(int count)
{
    return std::vector<Eigen::Vector2d>(static_cast<std::size_t>(count), Eigen::Vector2d::Zero());
}

} // namespace

TEST_CASE("plane element dofs and unsupported types", "[plane][element]")
{
    const std::vector<PlaneData> all(1);
    const PlaneElement element(all);
    using fem::core::DofType;
    CHECK(element.dofsAt(ElementType::Quad4, 2) ==
          (fem::core::mask(DofType::U) | fem::core::mask(DofType::V)));

    // A cubic triangle has no 2D elasticity element (REQ-028-09: the
    // quadratic ones do).
    ElementNodes tri10;
    tri10.type = ElementType::Tri10;
    tri10.count = 10;
    Eigen::MatrixXd k = Eigen::MatrixXd::Zero(20, 20);
    Eigen::VectorXd f = Eigen::VectorXd::Zero(20);
    const auto refused = element.compute(tri10, 0, k, f);
    REQUIRE_FALSE(refused.has_value());
    CHECK(refused.error().message.find("Tri6, Quad8 or Quad9") != std::string::npos);

    // A bow tie (det J changes sign) and a collapsed triangle.
    const PlaneData data = baseData(PlaneState::PlaneStress, Kind::Quad4Standard);
    const std::vector<PlaneData> one = {data};
    const PlaneElement plane(one);
    const ElementNodes bowTie = makeNodes({{0.0, 0.0}, {1.0, 1.0}, {1.0, 0.0}, {0.0, 1.0}});
    Eigen::MatrixXd k8 = Eigen::MatrixXd::Zero(8, 8);
    Eigen::VectorXd f8 = Eigen::VectorXd::Zero(8);
    CHECK_FALSE(plane.compute(bowTie, 0, k8, f8).has_value());
    const ElementNodes flat = makeNodes({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}});
    Eigen::MatrixXd k6 = Eigen::MatrixXd::Zero(6, 6);
    Eigen::VectorXd f6 = Eigen::VectorXd::Zero(6);
    CHECK_FALSE(plane.compute(flat, 0, k6, f6).has_value());
}

// REQ-024-01 to 03: symmetric, positive semidefinite, with exactly the rigid
// body modes (3 in the plane, 1 axisymmetric: the axial translation).
TEST_CASE("plane element stiffness and rigid modes", "[plane][element]")
{
    const Kind kind = GENERATE(Kind::Tri3, Kind::Quad4Standard, Kind::Quad4Qm6);
    const PlaneState state =
        GENERATE(PlaneState::PlaneStress, PlaneState::PlaneStrain, PlaneState::Axisymmetric);
    const bool clockwise = GENERATE(false, true);
    CAPTURE(static_cast<int>(kind), static_cast<int>(state), clockwise);

    std::vector<Eigen::Vector2d> points = shapeOf(kind);
    if (clockwise) {
        std::ranges::reverse(points);
    }
    const ElementNodes nodes = makeNodes(points);
    const PlaneData data = baseData(state, kind);
    const Local local = computeElement(nodes, data);
    const Eigen::MatrixXd& k = local.matrix;
    CHECK(k.isApprox(k.transpose(), 1e-12));

    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(k);
    const Eigen::VectorXd& values = solver.eigenvalues();
    const double largest = values.maxCoeff();
    int zero = 0;
    for (Eigen::Index i = 0; i < values.size(); ++i) {
        CHECK(values(i) >= -1e-9 * largest);
        if (std::abs(values(i)) < 1e-9 * largest) {
            ++zero;
        }
    }
    CHECK(zero == (state == PlaneState::Axisymmetric ? 1 : 3));

    // A rigid translation (axial in axisymmetric) gives no force and no stress.
    const int n = nodes.count;
    std::vector<Eigen::Vector2d> moved(static_cast<std::size_t>(n));
    Eigen::VectorXd u(2 * n);
    const Eigen::Vector2d shift =
        state == PlaneState::Axisymmetric ? Eigen::Vector2d(0.0, 0.7) : Eigen::Vector2d(0.4, -0.7);
    for (int i = 0; i < n; ++i) {
        // Plus a small rotation in the plane states.
        const Eigen::Vector2d x = points[static_cast<std::size_t>(i)];
        const double theta = state == PlaneState::Axisymmetric ? 0.0 : 1e-3;
        moved[static_cast<std::size_t>(i)] = shift + theta * Eigen::Vector2d(-x.y(), x.x());
        u.segment<2>(Eigen::Index{2} * i) = moved[static_cast<std::size_t>(i)];
    }
    CHECK((k * u).norm() <= 1e-10 * largest * u.norm());
    const auto result = checked(fem::test::planeResultOf(nodes, data, moved));
    CHECK(result.corners == n);
    for (int i = 0; i < n; ++i) {
        const auto& s = result.stress[static_cast<std::size_t>(i)];
        CHECK(std::abs(s.xx) + std::abs(s.yy) + std::abs(s.xy) + std::abs(s.zz) < 1e-9);
    }
}

TEST_CASE("plane stress thickness scales the element", "[plane][element]")
{
    const Kind kind = GENERATE(Kind::Tri3, Kind::Quad4Qm6);
    const ElementNodes nodes = makeNodes(shapeOf(kind));
    PlaneData data = baseData(PlaneState::PlaneStress, kind);
    data.thickness = 1.0;
    const Local one = computeElement(nodes, data);
    data.thickness = 2.5;
    const Local more = computeElement(nodes, data);
    CHECK(more.matrix.isApprox(2.5 * one.matrix, 1e-13));
}

// REQ-024-04: a heated element with all its nodes fixed: sigma = -D eps0.
TEST_CASE("restrained heated element", "[plane][element]")
{
    const Kind kind = GENERATE(Kind::Tri3, Kind::Quad4Standard, Kind::Quad4Qm6);
    const PlaneState state =
        GENERATE(PlaneState::PlaneStress, PlaneState::PlaneStrain, PlaneState::Axisymmetric);
    CAPTURE(static_cast<int>(kind), static_cast<int>(state));
    const ElementNodes nodes = makeNodes(shapeOf(kind));
    PlaneData data = baseData(state, kind);
    const double e = data.youngsModulus;
    const double nu = data.poissonsRatio;
    const double free = 1.2e-3; // alpha dT
    data.freeStrain = free;

    const auto result = checked(fem::test::planeResultOf(nodes, data, zeros(nodes.count)));
    double expected = -e * free / (1.0 - nu); // biaxial plane stress
    if (state != PlaneState::PlaneStress) {
        expected = -e * free / (1.0 - 2.0 * nu); // hydrostatic, all three directions
    }
    for (int i = 0; i < nodes.count; ++i) {
        const auto& s = result.stress[static_cast<std::size_t>(i)];
        CHECK_THAT(s.xx, WithinRel(expected, 1e-12));
        CHECK_THAT(s.yy, WithinRel(expected, 1e-12));
        CHECK_THAT(s.xy, WithinAbs(0.0, 1e-9));
        if (state == PlaneState::PlaneStress) {
            CHECK(s.zz == 0.0);
        } else {
            CHECK_THAT(s.zz, WithinRel(expected, 1e-12));
        }
    }
    CHECK_THAT(result.centroidStress.xx, WithinRel(expected, 1e-12));

    // The bar of REQ-024-04: nu = 0, plane stress: sigma = -E alpha dT exactly.
    PlaneData bar = baseData(PlaneState::PlaneStress, kind);
    bar.poissonsRatio = 0.0;
    bar.freeStrain = free;
    const auto barResult = checked(fem::test::planeResultOf(nodes, bar, zeros(nodes.count)));
    CHECK_THAT(barResult.centroidStress.xx, WithinRel(-e * free, 1e-12));

    // Free to expand (a single node fixed): no stress at all.
    const Local local = computeElement(nodes, data);
    Eigen::VectorXd u = Eigen::VectorXd::Zero(Eigen::Index{2} * nodes.count);
    std::vector<Eigen::Vector2d> grown(static_cast<std::size_t>(nodes.count));
    for (int i = 0; i < nodes.count; ++i) {
        const double factor = state == PlaneState::PlaneStrain ? (1.0 + nu) * free : free;
        grown[static_cast<std::size_t>(i)] =
            factor * nodes.x[static_cast<std::size_t>(i)].head<2>();
        u.segment<2>(Eigen::Index{2} * i) = grown[static_cast<std::size_t>(i)];
    }
    // K u = f: the free expansion is in equilibrium with the thermal loads.
    CHECK((local.matrix * u - local.vector).norm() <= 1e-10 * local.vector.norm());
    const auto freeResult = checked(fem::test::planeResultOf(nodes, data, grown));
    for (int i = 0; i < nodes.count; ++i) {
        const auto& s = freeResult.stress[static_cast<std::size_t>(i)];
        CHECK(std::abs(s.xx) + std::abs(s.yy) + std::abs(s.xy) < 1e-9);
        if (state == PlaneState::PlaneStrain) {
            // The constraint of plane strain: sigma_z = -E alpha dT.
            CHECK_THAT(s.zz, WithinRel(-e * free, 1e-10));
        } else {
            CHECK(std::abs(s.zz) < 1e-9);
        }
    }
    if (state == PlaneState::PlaneStress) {
        CHECK_THAT(freeResult.strain[0].zz, WithinRel(free, 1e-10));
    }
}

// REQ-024-04: the user's initial strain acts like a thermal strain.
TEST_CASE("initial strain", "[plane][element]")
{
    const Kind kind = GENERATE(Kind::Tri3, Kind::Quad4Qm6);
    const ElementNodes nodes = makeNodes(shapeOf(kind));
    PlaneData data = baseData(PlaneState::PlaneStress, kind);
    data.initialStrain = {.xx = 1e-3, .yy = 0.0, .xy = 2e-3, .zz = 0.0};
    const auto result = checked(fem::test::planeResultOf(nodes, data, zeros(nodes.count)));
    const Eigen::Matrix4d d = fem::core::elasticity(PlaneState::PlaneStress, 1000.0, 0.3);
    const Eigen::Vector4d expected = -d * Eigen::Vector4d(1e-3, 0.0, 2e-3, 0.0);
    CHECK_THAT(result.centroidStress.xx, WithinRel(expected(0), 1e-12));
    CHECK_THAT(result.centroidStress.yy, WithinRel(expected(1), 1e-12));
    CHECK_THAT(result.centroidStress.xy, WithinRel(expected(2), 1e-12));
}

// REQ-024-03: the weight's resultant is rho g times the volume.
TEST_CASE("body force resultant", "[plane][element]")
{
    const Kind kind = GENERATE(Kind::Tri3, Kind::Quad4Standard, Kind::Quad4Qm6);
    const PlaneState state = GENERATE(PlaneState::PlaneStress, PlaneState::Axisymmetric);
    const ElementNodes nodes = makeNodes({{1.0, 0.0}, {3.0, 0.0}, {3.0, 2.0}, {1.0, 2.0}});
    const ElementNodes tri = makeNodes({{1.0, 0.0}, {3.0, 0.0}, {1.0, 2.0}});
    const ElementNodes& use = kind == Kind::Tri3 ? tri : nodes;
    PlaneData data = baseData(state, kind);
    data.bodyForce = Eigen::Vector2d(3.0, -10.0);
    const Local local = computeElement(use, data);
    double volume = kind == Kind::Tri3 ? 2.0 : 4.0;
    if (state == PlaneState::PlaneStress) {
        volume *= data.thickness;
    } else {
        // 2 pi times the first moment: centroid r = 5/3 (triangle) or 2.
        volume *= 2.0 * std::numbers::pi * (kind == Kind::Tri3 ? 5.0 / 3.0 : 2.0);
    }
    double fx = 0.0;
    double fy = 0.0;
    for (int i = 0; i < use.count; ++i) {
        fx += local.vector(Eigen::Index{2} * i);
        fy += local.vector(2 * i + 1);
    }
    // The QM6 modes carry part of the weight too (condensed): a rigid
    // translation leaves the resultant, but a radial one is not rigid in
    // axisymmetric, so there only the axial resultant is kept.
    if (kind != Kind::Quad4Qm6 || state != PlaneState::Axisymmetric) {
        CHECK_THAT(fx, WithinRel(3.0 * volume, 1e-12));
    }
    CHECK_THAT(fy, WithinRel(-10.0 * volume, 1e-12));
}

// REQ-024-11: tractions on a side.
TEST_CASE("side traction resultant and moment", "[plane][element][side]")
{
    const Kind kind = GENERATE(Kind::Tri3, Kind::Quad4Standard, Kind::Quad4Qm6);
    // Side 0 from (0, 0) to (L, 0).
    const double length = 3.0;
    const ElementNodes nodes = kind == Kind::Tri3
                                   ? makeNodes({{0.0, 0.0}, {length, 0.0}, {1.0, 2.0}})
                                   : makeNodes({{0.0, 0.0}, {length, 0.0}, {2.5, 2.0}, {0.5, 1.8}});
    PlaneData data = baseData(PlaneState::PlaneStress, kind);
    data.hasSides = true;
    const double p0 = 4.0;
    const double p1 = 10.0;
    data.sides[0].tractionStart = Eigen::Vector2d(1.0, p0);
    data.sides[0].tractionEnd = Eigen::Vector2d(1.0, p1);
    const Local local = computeElement(nodes, data);
    const double t = data.thickness;
    // Resultants.
    CHECK_THAT(local.vector(0) + local.vector(2), WithinRel(1.0 * length * t, 1e-12));
    CHECK_THAT(local.vector(1) + local.vector(3), WithinRel(0.5 * (p0 + p1) * length * t, 1e-12));
    // Linear traction: the consistent nodal forces, and the moment about node 0.
    CHECK_THAT(local.vector(1), WithinRel(length * t * (p0 / 3.0 + p1 / 6.0), 1e-12));
    CHECK_THAT(local.vector(3) * length,
               WithinRel(length * length * t * (p0 / 6.0 + p1 / 3.0), 1e-12));
    for (int i = 4; i < 2 * nodes.count; ++i) {
        CHECK(local.vector(i) == 0.0);
    }
    // The matrix is unchanged by a traction.
    PlaneData bare = data;
    bare.hasSides = false;
    CHECK(computeElement(nodes, bare).matrix.isApprox(local.matrix, 1e-14));
}

// REQ-024-11: a pressure (NormalTangent (-p, 0)) pushes into the element in
// both orientations.
TEST_CASE("side pressure direction", "[plane][element][side]")
{
    const bool clockwise = GENERATE(false, true);
    const Kind kind = GENERATE(Kind::Tri3, Kind::Quad4Qm6);
    std::vector<Eigen::Vector2d> points =
        kind == Kind::Tri3
            ? std::vector<Eigen::Vector2d>{{0.0, 0.0}, {2.0, 0.0}, {0.0, 2.0}}
            : std::vector<Eigen::Vector2d>{{0.0, 0.0}, {2.0, 0.0}, {2.0, 2.0}, {0.0, 2.0}};
    if (clockwise) {
        std::reverse(points.begin() + 1, points.end());
    }
    // Side 0 is the bottom (counterclockwise) or the left side (clockwise).
    const ElementNodes nodes = makeNodes(points);
    PlaneData data = baseData(PlaneState::PlaneStrain, kind);
    data.hasSides = true;
    const double p = 5.0;
    data.sides[0].tractionAxes = EdgeAxes::NormalTangent;
    data.sides[0].tractionStart = Eigen::Vector2d(-p, 0.0);
    data.sides[0].tractionEnd = Eigen::Vector2d(-p, 0.0);
    const Local local = computeElement(nodes, data);
    const Eigen::Vector2d total = local.vector.segment<2>(0) + local.vector.segment<2>(2);
    const Eigen::Vector2d inward =
        clockwise ? Eigen::Vector2d(1.0, 0.0) : Eigen::Vector2d(0.0, 1.0);
    CHECK((total - p * 2.0 * inward).norm() < 1e-12);

    // A tangential traction follows t = z x n: a counterclockwise walk.
    data.sides[0].tractionStart = Eigen::Vector2d(0.0, 1.0);
    data.sides[0].tractionEnd = Eigen::Vector2d(0.0, 1.0);
    const Local shear = computeElement(nodes, data);
    const Eigen::Vector2d along = shear.vector.segment<2>(0) + shear.vector.segment<2>(2);
    const Eigen::Vector2d walk = clockwise ? Eigen::Vector2d(0.0, -1.0) : Eigen::Vector2d(1.0, 0.0);
    CHECK((along - 2.0 * walk).norm() < 1e-12);
}

TEST_CASE("axisymmetric side traction", "[plane][element][side]")
{
    // Side 0 from r = 1 to r = 3 at z = 0, uniform axial traction q.
    const ElementNodes nodes = makeNodes({{1.0, 0.0}, {3.0, 0.0}, {3.0, 1.0}, {1.0, 1.0}});
    PlaneData data = baseData(PlaneState::Axisymmetric, Kind::Quad4Qm6);
    data.hasSides = true;
    const double q = 2.0;
    data.sides[0].tractionStart = Eigen::Vector2d(0.0, q);
    data.sides[0].tractionEnd = Eigen::Vector2d(0.0, q);
    const Local local = computeElement(nodes, data);
    // q times the annulus area pi (3^2 - 1^2).
    CHECK_THAT(local.vector(1) + local.vector(3), WithinRel(q * std::numbers::pi * 8.0, 1e-12));
}

// REQ-024-14: distributed springs on a side, per length (not times t).
TEST_CASE("side spring stiffness", "[plane][element][side]")
{
    const Kind kind = GENERATE(Kind::Tri3, Kind::Quad4Standard, Kind::Quad4Qm6);
    const PlaneState state = GENERATE(PlaneState::PlaneStress, PlaneState::Axisymmetric);
    const ElementNodes nodes = kind == Kind::Tri3
                                   ? makeNodes({{1.0, 0.0}, {4.0, 0.0}, {2.0, 2.0}})
                                   : makeNodes({{1.0, 0.0}, {4.0, 0.0}, {3.5, 2.0}, {1.5, 1.8}});
    PlaneData data = baseData(state, kind);
    const Local bare = computeElement(nodes, data);
    data.hasSides = true;
    data.sides[0].springAxes = EdgeAxes::NormalTangent;
    data.sides[0].springStiffness = Eigen::Vector2d(50.0, 7.0); // normal, tangent
    const Local sprung = computeElement(nodes, data);
    const Eigen::MatrixXd ks = sprung.matrix - bare.matrix;
    CHECK(ks.isApprox(ks.transpose(), 1e-12));

    const int n = nodes.count;
    Eigen::VectorXd ux = Eigen::VectorXd::Zero(Eigen::Index{2} * n);
    Eigen::VectorXd uy = Eigen::VectorXd::Zero(Eigen::Index{2} * n);
    std::vector<Eigen::Vector2d> uyNodes(static_cast<std::size_t>(n), Eigen::Vector2d(0.0, 1.0));
    for (int i = 0; i < n; ++i) {
        ux(Eigen::Index{2} * i) = 1.0;
        uy(2 * i + 1) = 1.0;
    }
    // Length 3, normal = -y; axisymmetric: times 2 pi r_mean = 2 pi 2.5.
    const double measure =
        state == PlaneState::Axisymmetric ? 3.0 * 2.0 * std::numbers::pi * 2.5 : 3.0;
    const Eigen::VectorXd fx = ks * ux;
    const Eigen::VectorXd fy = ks * uy;
    CHECK_THAT(fx(0) + fx(2), WithinRel(7.0 * measure, 1e-12));
    CHECK_THAT(fy(1) + fy(3), WithinRel(50.0 * measure, 1e-12));
    CHECK_THAT(fx(1) + fx(3), WithinAbs(0.0, 1e-9));

    // sideSpringForces gives K_s u per node.
    const auto forces = fem::core::sideSpringForces(nodes, data, uyNodes);
    CHECK_THAT(forces[0].y() + forces[1].y(), WithinRel(50.0 * measure, 1e-12));
    CHECK(forces[2].isZero(1e-12));
    for (int i = 0; i < n; ++i) {
        CHECK((forces[static_cast<std::size_t>(i)] - fy.segment<2>(Eigen::Index{2} * i)).norm() <
              1e-10);
    }
    data.hasSides = false;
    CHECK(fem::core::sideSpringForces(nodes, data, uyNodes)[0].isZero(0.0));
}

// REQ-024-02, 05: one QM6 rectangle under pure bending reproduces beam theory
// (Taylor, Beresford, Wilson 1976).
TEST_CASE("QM6 pure bending", "[plane][element]")
{
    const PlaneState state = GENERATE(PlaneState::PlaneStress, PlaneState::PlaneStrain);
    const double length = 10.0;
    const double h = 2.0;
    const ElementNodes nodes =
        makeNodes({{0.0, -h / 2}, {length, -h / 2}, {length, h / 2}, {0.0, h / 2}});
    PlaneData const data = baseData(state, Kind::Quad4Qm6);
    const Local local = computeElement(nodes, data);
    const double t = data.thickness;
    const double force = 3.0;
    Eigen::VectorXd f = Eigen::VectorXd::Zero(8);
    f(2) = -force;
    f(4) = force;
    // Fixed: u, v at node 0 and u at node 3.
    const std::array<int, 5> free = {2, 3, 4, 5, 7};
    Eigen::MatrixXd kff(5, 5);
    Eigen::VectorXd ff(5);
    for (std::size_t i = 0; i < 5; ++i) {
        ff(static_cast<Eigen::Index>(i)) = f(free[i]);
        for (std::size_t j = 0; j < 5; ++j) {
            kff(static_cast<Eigen::Index>(i), static_cast<Eigen::Index>(j)) =
                local.matrix(free[i], free[j]);
        }
    }
    const Eigen::VectorXd uf = kff.ldlt().solve(ff);
    std::vector<Eigen::Vector2d> u = zeros(4);
    for (std::size_t i = 0; i < 5; ++i) {
        const int dof = free[i];
        u[static_cast<std::size_t>(dof / 2)](dof % 2) = uf(static_cast<Eigen::Index>(i));
    }
    double e = data.youngsModulus;
    if (state == PlaneState::PlaneStrain) {
        e /= 1.0 - data.poissonsRatio * data.poissonsRatio;
    }
    const double moment = force * h;
    const double inertia = t * h * h * h / 12.0;
    const double tip = -moment * length * length / (2.0 * e * inertia);
    CHECK_THAT(u[1].y(), WithinRel(tip, 1e-10));
    CHECK_THAT(u[2].y(), WithinRel(tip, 1e-10));
    const double top = moment * (h / 2) / inertia;
    CHECK_THAT(u[2].x(), WithinRel(top / e * length, 1e-10));

    const auto result = checked(fem::test::planeResultOf(nodes, data, u));
    const std::array<double, 4> sign = {-1.0, -1.0, 1.0, 1.0};
    for (std::size_t i = 0; i < 4; ++i) {
        CHECK_THAT(result.stress[i].xx, WithinRel(sign[i] * top, 1e-10));
        CHECK_THAT(result.stress[i].yy, WithinAbs(0.0, 1e-9 * top));
        CHECK_THAT(result.stress[i].xy, WithinAbs(0.0, 1e-9 * top));
    }
    CHECK_THAT(result.centroidStress.xx, WithinAbs(0.0, 1e-9 * top));

    // The standard Quad4 is too stiff (shear locking).
    PlaneData standard = data;
    standard.quad = QuadFormulation::Standard;
    const Local stiff = computeElement(nodes, standard);
    CHECK(stiff.matrix(3, 3) > local.matrix(3, 3));
}
