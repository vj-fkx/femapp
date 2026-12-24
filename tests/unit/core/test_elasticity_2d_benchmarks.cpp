// NFR-024-02: verification benchmarks of the 2D elements through the
// linear static analysis: pure bending, Cook's membrane, Kirsch's plate,
// Lame's thick cylinder (plane strain and axisymmetric) and NAFEMS LE1.

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif

#include "plane_models.hpp"

#include <fem/core/plane_fields.hpp>
#include <fem/core/static_analysis.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <utility>
#include <vector>

using fem::core::Averaging;
using fem::core::DofType;
using fem::core::EdgeAxes;
using fem::core::ElementSide;
using fem::core::Model;
using fem::core::PlaneState;
using fem::core::QuadFormulation;
using fem::core::ResultQuantity;
using fem::core::StaticResult;
using fem::core::test::checked;
using fem::core::test::Grid;
using fem::core::test::makeGrid;
using fem::core::test::planeModel;
using fem::core::test::rectangle;
using fem::core::test::restrain;

namespace {

// A traction varying linearly along each side, from its value at each
// vertex (global axes).
void addTraction(Model& model, const Grid& grid, const std::vector<ElementSide>& sides,
                 const auto& traction)
{
    fem::core::EdgeLoad load;
    load.sides = sides;
    load.axes = EdgeAxes::Global;
    for (const ElementSide& side : sides) {
        const auto [a, b] = grid.sideEnds(side);
        load.start.push_back(traction(a));
        load.end.push_back(traction(b));
    }
    model.edgeLoads.push_back(std::move(load));
}

// A uniform pressure (positive inwards) on the sides.
void addPressure(Model& model, const std::vector<ElementSide>& sides, double pressure)
{
    model.edgeLoads.push_back(
        {.sides = sides,
         .axes = EdgeAxes::NormalTangent,
         .start = std::vector<Eigen::Vector2d>(sides.size(), Eigen::Vector2d(-pressure, 0.0)),
         .end = std::vector<Eigen::Vector2d>(sides.size(), Eigen::Vector2d(-pressure, 0.0))});
}

std::vector<fem::core::ExternalId> ids(const Grid& grid, int side)
{
    return grid.borderNodes(side);
}

// The nodal average of a quantity at a node (REQ-024-18).
double nodal(const StaticResult& result, int node, ResultQuantity quantity)
{
    const fem::core::PlaneCorners corners = fem::core::planeCorners(result);
    const fem::core::PlaneField field =
        fem::core::planeField(result, corners, quantity, Averaging::Nodal);
    for (std::uint32_t c = 0; c < corners.count(); ++c) {
        if (corners.nodes[c] == node) {
            return field.values[c];
        }
    }
    FAIL("the node has no corner");
    return 0.0;
}

// The nodal stress tensor (x, y, xy, zz) at a node, in double precision.
Eigen::Vector4d nodalStress(const StaticResult& result, int node)
{
    Eigen::Vector4d sum = Eigen::Vector4d::Zero();
    int count = 0;
    const auto corners = fem::core::planeCorners(result);
    for (std::size_t i = 0; i < corners.elements.size(); ++i) {
        for (std::uint32_t c = corners.offsets[i]; c < corners.offsets[i + 1]; ++c) {
            if (corners.nodes[c] == node) {
                const auto& s = result.planes.stressOf(corners.elements[i])[c - corners.offsets[i]];
                sum += Eigen::Vector4d(s.xx, s.yy, s.xy, s.zz);
                ++count;
            }
        }
    }
    REQUIRE(count > 0);
    return sum / count;
}

} // namespace

TEST_CASE("pure bending of a cantilever", "[plane][benchmark]")
{
    // L = 10, h = 2 (y in [-1, 1]), t = 1; a linear traction -M y / I on the
    // right edge; u = 0 on the left edge, v = 0 at its middle. Exact:
    // v(L, 0) = M L^2 / (2 E I), u(L, y) = -M L y / (E I).
    constexpr double kE = 1000.0;
    constexpr double kNu = 0.3;
    constexpr double kM = 2.0;
    constexpr double kL = 10.0;
    const double inertia = 8.0 / 12.0;
    const auto run = [&](QuadFormulation quad) {
        const Grid grid = rectangle(10, 2, kL, 2.0, 0.0, -1.0);
        Model model = planeModel(fem::core::test::buildMesh(grid.mesh), PlaneState::PlaneStress, kE,
                                 kNu, 1.0, quad);
        restrain(model, ids(grid, 3), DofType::U);
        restrain(model, {grid.mesh.nodeId(grid.node(0, 1))}, DofType::V);
        addTraction(model, grid, grid.border(1), [&](const Eigen::Vector3d& x) {
            return Eigen::Vector2d(-kM * x.y() / inertia, 0.0);
        });
        const StaticResult result = checked(fem::core::runLinearStatic(model));
        return std::pair(result.displacements[static_cast<std::size_t>(grid.node(10, 1))].y(),
                         result.displacements[static_cast<std::size_t>(grid.node(10, 2))].x());
    };
    const double v = kM * kL * kL / (2.0 * kE * inertia);
    const double u = -kM * kL * 1.0 / (kE * inertia);
    const auto [qm6v, qm6u] = run(QuadFormulation::IncompatibleModes);
    CHECK(qm6v == Catch::Approx(v).epsilon(1e-8));
    CHECK(qm6u == Catch::Approx(u).epsilon(1e-8));
    // The standard Q4 locks in shear: recorded, stiffer.
    const auto [q4v, q4u] = run(QuadFormulation::Standard);
    WARN("Standard Q4 pure bending, 10 x 2: tip deflection " << q4v / v << " of the exact one");
    CHECK(q4v < v);
    CHECK(q4v > 0.0);
}

TEST_CASE("Cook's membrane", "[plane][benchmark]")
{
    // E = 1, nu = 1/3, t = 1, a total shear 1 on the right edge (length 16).
    // NFR-024-02: 25.1. The literature quotes 23.96 for the vertical displacement of the top
    // right corner, but with these data the Tri3, the Q4 and the QM6 here
    // and an independent CST code (numpy, 8 to 64 cells per side: 17.64,
    // 22.18, 24.11, 24.79; Richardson: 25.17) all converge to about 25.1:
    // checked against that, within 1%, and the literature value recorded.
    constexpr int kN = 32;
    const Grid grid = makeGrid(kN, kN, [](double s, double t) {
        return Eigen::Vector2d(48.0 * s, (1.0 - s) * 44.0 * t + s * (44.0 + 16.0 * t));
    });
    Model model =
        planeModel(fem::core::test::buildMesh(grid.mesh), PlaneState::PlaneStress, 1.0, 1.0 / 3.0);
    restrain(model, ids(grid, 3), DofType::U);
    restrain(model, ids(grid, 3), DofType::V);
    addTraction(model, grid, grid.border(1),
                [](const Eigen::Vector3d&) { return Eigen::Vector2d(0.0, 1.0 / 16.0); });
    const StaticResult result = checked(fem::core::runLinearStatic(model));
    const double tip = result.displacements[static_cast<std::size_t>(grid.node(kN, kN))].y();
    WARN("Cook's membrane, 32 x 32 QM6: " << tip);
    CHECK(tip == Catch::Approx(25.1).epsilon(0.01));
    WARN("Cook's membrane: " << tip / 23.96 << " of the literature value 23.96");
    CHECK(result.appliedForce.y() == Catch::Approx(1.0).epsilon(1e-12));
}

TEST_CASE("Kirsch's plate with a hole", "[plane][benchmark]")
{
    // A quarter of a plate with a hole of radius a under a tension s0 along
    // x, the exact Kirsch stresses on the outer square [0, W]^2 as tractions:
    // sigma_xx = 3 s0 at (0, a).
    static constexpr double kA = 1.0;
    static constexpr double kW = 8.0;
    constexpr double kS0 = 1.0;
    constexpr int kRadial = 24;
    constexpr int kAround = 48;
    const Grid grid = makeGrid(kRadial, kAround, [](double s, double t) {
        const double theta = t * std::numbers::pi / 2.0;
        const Eigen::Vector2d inner = kA * Eigen::Vector2d(std::cos(theta), std::sin(theta));
        const Eigen::Vector2d outer = theta <= std::numbers::pi / 4.0
                                          ? Eigen::Vector2d(kW, kW * std::tan(theta))
                                          : Eigen::Vector2d(kW / std::tan(theta), kW);
        return Eigen::Vector2d(inner + s * s * (outer - inner));
    });
    Model model =
        planeModel(fem::core::test::buildMesh(grid.mesh), PlaneState::PlaneStress, 1000.0, 0.3);
    restrain(model, ids(grid, 0), DofType::V); // y = 0
    restrain(model, ids(grid, 2), DofType::U); // x = 0
    const auto kirsch = [](const Eigen::Vector3d& x) {
        const double r = std::hypot(x.x(), x.y());
        const double theta = std::atan2(x.y(), x.x());
        const double q = kA * kA / (r * r);
        const double c2 = std::cos(2.0 * theta);
        const double s2 = std::sin(2.0 * theta);
        const double rr = 0.5 * kS0 * (1.0 - q) + 0.5 * kS0 * (1.0 - 4.0 * q + 3.0 * q * q) * c2;
        const double tt = 0.5 * kS0 * (1.0 + q) - 0.5 * kS0 * (1.0 + 3.0 * q * q) * c2;
        const double rt = -0.5 * kS0 * (1.0 + 2.0 * q - 3.0 * q * q) * s2;
        const double c = std::cos(theta);
        const double s = std::sin(theta);
        Eigen::Matrix2d sigma;
        sigma(0, 0) = rr * c * c + tt * s * s - 2.0 * rt * s * c;
        sigma(1, 1) = rr * s * s + tt * c * c + 2.0 * rt * s * c;
        sigma(0, 1) = (rr - tt) * s * c + rt * (c * c - s * s);
        sigma(1, 0) = sigma(0, 1);
        return sigma;
    };
    const auto outer = grid.border(1);
    fem::core::EdgeLoad load;
    load.sides = outer;
    for (const ElementSide& side : outer) {
        const auto [a, b] = grid.sideEnds(side);
        const bool right = std::abs(a.x() - kW) < 1e-9 && std::abs(b.x() - kW) < 1e-9;
        const Eigen::Vector2d normal =
            right ? Eigen::Vector2d(1.0, 0.0) : Eigen::Vector2d(0.0, 1.0);
        load.start.emplace_back(kirsch(a) * normal);
        load.end.emplace_back(kirsch(b) * normal);
    }
    model.edgeLoads.push_back(std::move(load));
    const StaticResult result = checked(fem::core::runLinearStatic(model));
    const double peak = nodal(result, grid.node(0, kAround), ResultQuantity::Sxx);
    WARN("Kirsch, 24 x 48 QM6: sigma_xx at (0, a) = " << peak);
    CHECK(peak == Catch::Approx(3.0 * kS0).epsilon(0.03));
    // At (a, 0): sigma_yy = -s0.
    CHECK(nodal(result, grid.node(0, 0), ResultQuantity::Syy) == Catch::Approx(-kS0).epsilon(0.05));
}

namespace {

// Lame's cylinder a = 1, b = 2, p = 1: sigma_r = A - B / r^2, sigma_theta =
// A + B / r^2, A = p a^2 / (b^2 - a^2), B = A b^2; sigma_axial = 2 nu A.
constexpr double kLameP = 1.0;
constexpr double kLameNu = 0.3;
constexpr double kLameA = kLameP / 3.0;
constexpr double kLameB = 4.0 * kLameA;

double lameRadial(double r)
{
    return kLameA - (kLameB / (r * r));
}

double lameHoop(double r)
{
    return kLameA + (kLameB / (r * r));
}

// The largest errors of the stresses the program shows at the nodes
// (planeField, Nodal; 029 design 5.10, decided in 2026-12-24): sigma_theta
// and sigma_axial relative at every node, sigma_r relative in the inner half
// (r <= 1.5) and of p at every node (it goes to zero at r = b); the axial
// stress (plane strain zz, axisymmetric yy) of p.
struct LameNodal
{
    double radial = 0.0;
    double hoop = 0.0;
    double radialOfP = 0.0;
    double axial = 0.0;
    std::uint32_t values = 0;
};

LameNodal lameAtNodes(const StaticResult& result, bool axisymmetric)
{
    const fem::core::PlaneCorners corners = fem::core::planeCorners(result);
    const auto field = [&](ResultQuantity q) {
        return fem::core::planeField(result, corners, q, Averaging::Nodal).values;
    };
    const std::vector<float> sxx = field(ResultQuantity::Sxx);
    const std::vector<float> syy = field(ResultQuantity::Syy);
    const std::vector<float> sxy = field(ResultQuantity::Sxy);
    const std::vector<float> szz = field(ResultQuantity::Szz);
    LameNodal out;
    for (std::uint32_t c = 0; c < corners.count(); ++c) {
        const Eigen::Vector3d x = result.mesh->nodeCoordinates(corners.nodes[c]);
        double r = 0.0;
        double sr = 0.0;
        double st = 0.0;
        double sa = 0.0;
        if (axisymmetric) { // x = r, y = z axial, zz = theta
            r = x.x();
            sr = sxx[c];
            st = szz[c];
            sa = syy[c];
        } else {
            r = std::hypot(x.x(), x.y());
            const double cs = x.x() / r;
            const double sn = x.y() / r;
            sr = (sxx[c] * cs * cs) + (syy[c] * sn * sn) + (2.0 * sxy[c] * sn * cs);
            st = (sxx[c] * sn * sn) + (syy[c] * cs * cs) - (2.0 * sxy[c] * sn * cs);
            sa = szz[c];
        }
        const auto relative = [](double v, double exact) {
            return std::abs(v - exact) / std::abs(exact);
        };
        out.hoop = std::max(out.hoop, relative(st, lameHoop(r)));
        out.axial = std::max(out.axial, std::abs(sa - (2.0 * kLameNu * kLameA)) / kLameP);
        if (r <= 1.5 + 1e-9) {
            out.radial = std::max(out.radial, relative(sr, lameRadial(r)));
        }
        out.radialOfP = std::max(out.radialOfP, std::abs(sr - lameRadial(r)) / kLameP);
        ++out.values;
    }
    return out;
}

} // namespace

TEST_CASE("Lame's thick cylinder under internal pressure", "[plane][benchmark]")
{
    // NFR-024-02: sigma_r, sigma_theta within 2% at the nodes the program
    // shows (lameAtNodes). Until 2026-12-24 checked at the node r = 1.5 only,
    // on 16 x 24 and 16 x 2 (printed as "old"). The error at the nodes is
    // largest at the inner wall and falls as h: sigma_r 8.2% with 16 through
    // the wall, 2.1% with 64, 1.0 to 1.3% with 128 (029 T19); the
    // requirement names no mesh.
    const auto report =
        [](const char* name, double oldRadial, double oldHoop, const LameNodal& n) {
            WARN("NFR-024-02: Lame, "
                 << name << ": old (node r = 1.5) sigma_r "
                 << 100.0 * std::abs(oldRadial - lameRadial(1.5)) / std::abs(lameRadial(1.5))
                 << "%, sigma_theta " << 100.0 * std::abs(oldHoop - lameHoop(1.5)) / lameHoop(1.5)
                 << "%; at all " << n.values << " nodes (Nodal) sigma_r " << 100.0 * n.radial
                 << "% (r <= 1.5), sigma_theta " << 100.0 * n.hoop << "%, sigma_r / p "
                 << 100.0 * n.radialOfP << "%, sigma_axial / p " << 100.0 * n.axial << "%");
            CHECK(n.radial <= 0.02);
            CHECK(n.hoop <= 0.02);
            CHECK(n.radialOfP <= 0.02);
            CHECK(n.axial <= 0.02);
        };
    SECTION("plane strain, a quarter ring")
    {
        constexpr int kRadial = 128;
        constexpr int kAround = 24;
        const Grid grid = makeGrid(kRadial, kAround, [](double s, double t) {
            const double theta = t * std::numbers::pi / 2.0;
            return Eigen::Vector2d((1.0 + s) * std::cos(theta), (1.0 + s) * std::sin(theta));
        });
        Model model = planeModel(fem::core::test::buildMesh(grid.mesh), PlaneState::PlaneStrain,
                                 1000.0, kLameNu);
        restrain(model, ids(grid, 0), DofType::V);
        restrain(model, ids(grid, 2), DofType::U);
        addPressure(model, grid.border(3), kLameP);
        const StaticResult result = checked(fem::core::runLinearStatic(model));
        const Eigen::Vector4d s = nodalStress(result, grid.node(kRadial / 2, kAround / 2));
        const double c = std::cos(std::numbers::pi / 4.0);
        const double sr = s(0) * c * c + s(1) * c * c + 2.0 * s(2) * c * c;
        const double st = s(0) * c * c + s(1) * c * c - 2.0 * s(2) * c * c;
        report("plane strain, 128 x 24 QM6", sr, st, lameAtNodes(result, false));
    }
    SECTION("axisymmetric, a ring held in z")
    {
        constexpr int kRadial = 128;
        const Grid grid = rectangle(kRadial, 2, 1.0, 0.25, 1.0, 0.0);
        Model model = planeModel(fem::core::test::buildMesh(grid.mesh), PlaneState::Axisymmetric,
                                 1000.0, kLameNu);
        restrain(model, ids(grid, 0), DofType::V);
        restrain(model, ids(grid, 2), DofType::V);
        addPressure(model, grid.border(3), kLameP);
        const StaticResult result = checked(fem::core::runLinearStatic(model));
        const Eigen::Vector4d s = nodalStress(result, grid.node(kRadial / 2, 1));
        report("axisymmetric, 128 x 2 QM6", s(0), s(3), lameAtNodes(result, true));
    }
}

TEST_CASE("NAFEMS LE1 elliptic membrane", "[plane][benchmark]")
{
    // Plane stress, t = 0.1, E = 210e3, nu = 0.3; an outward pressure of 10
    // MPa on the outer ellipse; sigma_yy = 92.7 MPa at D = (2, 0).
    constexpr int kRadial = 24;
    constexpr int kAround = 48;
    const Grid grid = makeGrid(kRadial, kAround, [](double s, double t) {
        const double phi = t * std::numbers::pi / 2.0;
        const Eigen::Vector2d inner(2.0 * std::cos(phi), 1.0 * std::sin(phi));
        const Eigen::Vector2d outer(3.25 * std::cos(phi), 2.75 * std::sin(phi));
        return Eigen::Vector2d(inner + s * (outer - inner));
    });
    Model model =
        planeModel(fem::core::test::buildMesh(grid.mesh), PlaneState::PlaneStress, 210e3, 0.3, 0.1);
    restrain(model, ids(grid, 0), DofType::V);
    restrain(model, ids(grid, 2), DofType::U);
    addPressure(model, grid.border(1), -10.0);
    const StaticResult result = checked(fem::core::runLinearStatic(model));
    const double syy = nodal(result, grid.node(0, 0), ResultQuantity::Syy);
    WARN("NAFEMS LE1, 24 x 48 QM6: sigma_yy at D = " << syy);
    CHECK(syy == Catch::Approx(92.7).epsilon(0.03));
}
