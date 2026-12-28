// NFR-035-02 to 04: the plates, the shells of MacNeal and Harder (1985, "A
// proposed standard set of problems to test finite element accuracy", Finite
// Elem. Anal. Des. 1), Cook's membrane and the frequencies of a plate with
// the shell elements. The errors are printed against the mesh.

#include "detail/lanczos.hpp"
#include "shell_models.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

using Eigen::Vector3d;
using fem::core::DofType;
using fem::core::MassKind;
using fem::core::ShellData;
using fem::core::ShellMotion;
using fem::core::test::nameOf;
using fem::core::test::shellGrid;
using fem::core::test::ShellMesh;
using fem::core::test::ShellModel;

namespace {

constexpr double kDegree = std::numbers::pi / 180.0;

// Of a node of a shellGrid().
int nodeAt(int nx, int i, int j)
{
    return (j * (nx + 1)) + i;
}

double component(const ShellModel& model, int node, int dof)
{
    return model.solve()[static_cast<std::size_t>(node)](dof);
}

// The value over the reference for each mesh, printed; returns the last.
double convergence(const std::string& what, const std::vector<int>& meshes,
                   const std::function<double(int)>& ratio)
{
    std::ostringstream text;
    text << what << ":";
    double last = 0.0;
    for (const int n : meshes) {
        last = ratio(n);
        text << "  " << n << ": " << last;
    }
    WARN(text.str());
    return last;
}

// The limit of the error: of the Quad4 and of the Tri3.
double limit(ShellMesh kind, double quad, double triangle)
{
    return kind == ShellMesh::Quad4 ? quad : triangle;
}

// A square plate of side 1 and thickness t in the plane xy.
ShellModel plate(int n, ShellMesh kind, double thickness, bool clamped)
{
    ShellModel model =
        shellGrid(n, n, kind, [](double s, double t) { return Vector3d(s, t, 0.0); });
    ShellData data;
    data.youngsModulus = 1.0e7;
    data.poissonsRatio = 0.3;
    data.thickness = thickness;
    model.data = {data};
    for (int j = 0; j <= n; ++j) {
        for (int i = 0; i <= n; ++i) {
            const int node = nodeAt(n, i, j);
            const bool alongY = i == 0 || i == n;
            const bool alongX = j == 0 || j == n;
            if (!alongX && !alongY) {
                continue;
            }
            if (clamped) {
                model.clamp(node);
                continue;
            }
            // Hard support: no rotation in the plane of the edge.
            model.support(node, {DofType::U, DofType::V, DofType::W});
            if (alongY) {
                model.support(node, {DofType::RX});
            }
            if (alongX) {
                model.support(node, {DofType::RY});
            }
        }
    }
    return model;
}

double rigidityOf(const ShellData& d)
{
    return d.youngsModulus * std::pow(d.thickness, 3) /
           (12.0 * (1.0 - (d.poissonsRatio * d.poissonsRatio)));
}

// The deflection of the centre under a uniform pressure over the reference
// of Kirchhoff's plate (Timoshenko and Woinowsky-Krieger; Taylor and
// Govindjee 2004 for the clamped one): w D / (q L^4).
double plateRatio(int n, ShellMesh kind, double thickness, bool clamped)
{
    ShellModel model = plate(n, kind, thickness, clamped);
    model.data[0].pressure = 1.0;
    const double w = component(model, nodeAt(n, n / 2, n / 2), 2);
    return -w * rigidityOf(model.data[0]) / (clamped ? 0.00126532 : 0.00406235);
}

// N x N over a quarter of the roof: x along the axis, from the diaphragm to
// the middle; the angle from the crown to the free edge.
double scordelisLo(int n, ShellMesh kind)
{
    constexpr double kRadius = 25.0;
    ShellModel model = shellGrid(n, n, kind, [](double s, double t) {
        const double a = 40.0 * kDegree * t;
        return Vector3d(25.0 * s, kRadius * std::sin(a), kRadius * std::cos(a));
    });
    ShellData data;
    data.youngsModulus = 4.32e8;
    data.poissonsRatio = 0.0;
    data.thickness = 0.25;
    data.traction = Vector3d(0.0, 0.0, -90.0);
    model.data = {data};
    for (int k = 0; k <= n; ++k) {
        model.support(nodeAt(n, 0, k), {DofType::V, DofType::W});
        model.support(nodeAt(n, n, k), {DofType::U, DofType::RY, DofType::RZ});
        model.support(nodeAt(n, k, 0), {DofType::V, DofType::RX, DofType::RZ});
    }
    // The vertical deflection at the middle of the free edge.
    return -component(model, nodeAt(n, n, n), 2) / 0.3024;
}

// N x N over an eighth of the cylinder: x along the axis, from the diaphragm
// to the middle; the angle from the load.
double pinchedCylinder(int n, ShellMesh kind)
{
    constexpr double kRadius = 300.0;
    ShellModel model = shellGrid(n, n, kind, [](double s, double t) {
        const double a = 90.0 * kDegree * t;
        return Vector3d(300.0 * s, kRadius * std::sin(a), kRadius * std::cos(a));
    });
    ShellData data;
    data.youngsModulus = 3.0e6;
    data.poissonsRatio = 0.3;
    data.thickness = 3.0;
    model.data = {data};
    for (int k = 0; k <= n; ++k) {
        model.support(nodeAt(n, 0, k), {DofType::V, DofType::W});
        model.support(nodeAt(n, n, k), {DofType::U, DofType::RY, DofType::RZ});
        model.support(nodeAt(n, k, 0), {DofType::V, DofType::RX, DofType::RZ});
        model.support(nodeAt(n, k, n), {DofType::W, DofType::RX, DofType::RY});
    }
    const int loaded = nodeAt(n, n, 0);
    model.loads = {{.node = loaded, .type = DofType::W, .value = -0.25}};
    return -component(model, loaded, 2) / 1.8248e-5;
}

// N x N over a quarter of the hemisphere with a hole of 18 degrees.
double hemisphere(int n, ShellMesh kind)
{
    constexpr double kRadius = 10.0;
    ShellModel model = shellGrid(n, n, kind, [](double s, double t) {
        const double a = 90.0 * kDegree * s;
        const double b = 72.0 * kDegree * t;
        return Vector3d(kRadius * std::cos(b) * std::cos(a), kRadius * std::cos(b) * std::sin(a),
                        kRadius * std::sin(b));
    });
    ShellData data;
    data.youngsModulus = 6.825e7;
    data.poissonsRatio = 0.3;
    data.thickness = 0.04;
    model.data = {data};
    for (int k = 0; k <= n; ++k) {
        model.support(nodeAt(n, 0, k), {DofType::V, DofType::RX, DofType::RZ});
        model.support(nodeAt(n, n, k), {DofType::U, DofType::RY, DofType::RZ});
    }
    model.support(0, {DofType::W});
    // Forces of 2 on the whole shell, halved by the symmetry.
    model.loads = {{.node = 0, .type = DofType::U, .value = 1.0},
                   {.node = nodeAt(n, n, 0), .type = DofType::V, .value = -1.0}};
    return component(model, 0, 0) / 0.0940;
}

// N x width over a beam twisted by 90 degrees, clamped at x = 0, with a unit
// force spread over its end: along its width there (in the plane of the end)
// or across it.
double twistedBeam(int n, int width, ShellMesh kind, bool inPlane, bool thin = false)
{
    ShellModel model = shellGrid(n, width, kind, [](double s, double t) {
        const double a = 90.0 * kDegree * s;
        const double y = 1.1 * (t - 0.5);
        return Vector3d(12.0 * s, y * std::cos(a), y * std::sin(a));
    });
    ShellData data;
    data.youngsModulus = 29.0e6;
    data.poissonsRatio = 0.22;
    data.thickness = thin ? 0.0032 : 0.32;
    model.data = {data};
    for (int j = 0; j <= width; ++j) {
        model.clamp(nodeAt(n, 0, j));
        const double share = j == 0 || j == width ? 0.5 : 1.0;
        model.loads.push_back({.node = nodeAt(n, n, j),
                               .type = inPlane ? DofType::W : DofType::V,
                               .value = (thin ? 1e-6 : 1.0) * share / width});
    }
    const double reference = thin ? (inPlane ? 5.256e-3 : 1.294e-3) : inPlane ? 5.424e-3 : 1.754e-3;
    return component(model, nodeAt(n, n, width / 2), inPlane ? 2 : 1) / reference;
}

double cook(int n, ShellMesh kind)
{
    ShellModel model = shellGrid(n, n, kind, [](double s, double t) {
        const double bottom = 44.0 * s;
        const double top = 44.0 + (16.0 * s);
        return Vector3d(48.0 * s, bottom + (t * (top - bottom)), 0.0);
    });
    ShellData data;
    data.youngsModulus = 1.0;
    data.poissonsRatio = 1.0 / 3.0;
    data.thickness = 1.0;
    // A unit shear spread over the end.
    ShellData end = data;
    end.hasEdges = true;
    end.edges[1].global = Vector3d(0.0, 1.0 / 16.0, 0.0);
    for (const auto& element : model.elements) {
        const bool last = element[1] % (n + 1) == n && element[2] % (n + 1) == n;
        model.data.push_back(last ? end : data);
    }
    for (int j = 0; j <= n; ++j) {
        model.clamp(nodeAt(n, 0, j));
    }
    return component(model, nodeAt(n, n, n / 2), 1) / 23.96;
}

// The hook of Raasch (Knight 1997, "Raasch challenge for shell elements",
// AIAA J. 35), clamped at one end, with a unit force across its other one:
// it twists, and the twist passes from facet to facet by the rotations about
// their normals. n (a multiple of 8) x width cells. The reference is that of
// Ko, Lee, Lee and Bathe (2017), Comput. Struct. 193.
double raaschHook(int n, int width, ShellMesh kind)
{
    const auto arc = [](Vector3d& p, double& heading, double radius, double turn) {
        const double end = heading + turn;
        const double r = turn > 0.0 ? radius : -radius;
        p +=
            r * Vector3d(std::sin(end) - std::sin(heading), std::cos(heading) - std::cos(end), 0.0);
        heading = end;
    };
    ShellModel model = shellGrid(n, width, kind, [&](double s, double t) {
        Vector3d p(0.0, 0.0, 20.0 * t);
        double heading = 0.0;
        arc(p, heading, 14.0, 60.0 * kDegree * std::min(1.0, 8.0 * s));
        if (s > 0.125) {
            arc(p, heading, 46.0, -150.0 * kDegree * (8.0 * s - 1.0) / 7.0);
        }
        return p;
    });
    ShellData data;
    data.youngsModulus = 3300.0;
    data.poissonsRatio = 0.35;
    data.thickness = 2.0;
    model.data = {data};
    for (int j = 0; j <= width; ++j) {
        model.clamp(nodeAt(n, 0, j));
        model.loads.push_back({.node = nodeAt(n, n, j),
                               .type = DofType::W,
                               .value = (j == 0 || j == width ? 0.5 : 1.0) / width});
    }
    return component(model, nodeAt(n, n, width / 2), 2) / 4.82482;
}

// The first `count` angular frequencies of a plate with hard supports.
std::vector<double> plateFrequencies(int n, ShellMesh kind, double thickness, MassKind mass,
                                     int count)
{
    ShellModel model = plate(n, kind, thickness, false);
    model.data[0].density = 1.0;
    const auto problem = model.prepare();
    const auto system = fem::core::assemble(problem->mesh, problem->dofs, problem->sets, {});
    const auto m = fem::core::assembleMass(problem->mesh, problem->dofs, problem->sets, mass);
    REQUIRE(system.has_value());
    REQUIRE(m.has_value());
    fem::core::SparseCholesky solver;
    REQUIRE(solver.factorize(system->matrix).has_value());
    fem::core::detail::BlockLanczos lanczos(*m, solver, 0.0, {.count = count});
    REQUIRE(lanczos.run().has_value());
    std::vector<double> out;
    for (const double value : lanczos.pairs().values) {
        out.push_back(std::sqrt(value));
    }
    REQUIRE(static_cast<int>(out.size()) == count);
    return out;
}

// The exact ones of Mindlin's plate, with the shear factor 5/6 and the rotary
// inertia, for the half waves a and b along the sides: the smaller root of
// (D k + S - I w)(S k - m w) = S^2 k, k = pi^2 (a^2 + b^2), w = omega^2.
double exactFrequency(double thickness, int a, int b)
{
    constexpr double kE = 1.0e7;
    constexpr double kNu = 0.3;
    const double k = std::numbers::pi * std::numbers::pi * ((a * a) + (b * b));
    const double d = kE * std::pow(thickness, 3) / (12.0 * (1.0 - (kNu * kNu)));
    const double shear = 5.0 / 6.0 * kE / (2.0 * (1.0 + kNu)) * thickness;
    const double inertia = std::pow(thickness, 3) / 12.0;
    const double p = (thickness * ((d * k) + shear)) + (inertia * shear * k);
    const double q = d * shear * k * k;
    // 2 q / (p + root): without the difference of the plain formula.
    return std::sqrt(2.0 * q / (p + std::sqrt((p * p) - (4.0 * thickness * inertia * q))));
}

constexpr std::array<std::array<int, 2>, 5> kPlateModes = {
    {{1, 1}, {1, 2}, {2, 1}, {2, 2}, {1, 3}}};

// The largest error of the first five, printed with each of them.
double frequencyError(int n, ShellMesh kind, double thickness, MassKind mass)
{
    const auto found = plateFrequencies(n, kind, thickness, mass, 5);
    std::ostringstream text;
    text << nameOf(kind) << (mass == MassKind::Lumped ? " lumped" : " consistent")
         << " frequencies, t/L " << thickness << ", " << n << " x " << n << ":";
    double worst = 0.0;
    for (std::size_t i = 0; i < found.size(); ++i) {
        const auto [a, b] = kPlateModes.at(i);
        const double error = (found[i] / exactFrequency(thickness, a, b)) - 1.0;
        text << "  (" << a << "," << b << ") " << 100.0 * error << "%";
        worst = std::max(worst, std::abs(error));
    }
    WARN(text.str());
    return worst;
}

} // namespace

TEST_CASE("NFR-035-02: square plates, thin and very thin", "[shell][benchmark]")
{
    const ShellMesh kind = GENERATE(ShellMesh::Quad4, ShellMesh::Tri3);
    const bool clamped = GENERATE(false, true);
    std::array<double, 3> ratios{};
    const std::array<double, 3> thicknesses = {1e-2, 1e-3, 1e-4};
    for (std::size_t i = 0; i < 3; ++i) {
        std::ostringstream what;
        what << nameOf(kind) << (clamped ? " clamped" : " supported") << " plate, t/L "
             << thicknesses.at(i);
        ratios.at(i) = convergence(what.str(), {4, 8, 16}, [&](int n) {
            return plateRatio(n, kind, thicknesses.at(i), clamped);
        });
        CHECK(std::abs(ratios.at(i) - 1.0) < limit(kind, 0.02, 0.03));
    }
    CHECK(std::abs(ratios[0] - ratios[2]) < 0.01);
    CHECK(std::abs(ratios[1] - ratios[2]) < 0.01);
}

TEST_CASE("NFR-035-02: the moments of a supported plate", "[shell][benchmark]")
{
    // 0.0479 q L^2 at the centre (Timoshenko and Woinowsky-Krieger, table 8),
    // tension on the side away from the pressure.
    const ShellMesh kind = GENERATE(ShellMesh::Quad4, ShellMesh::Tri3);
    constexpr int kCells = 16;
    ShellModel model = plate(kCells, kind, 0.01, false);
    model.data[0].pressure = 1.0;
    const auto motions = model.solve();
    const int centre = nodeAt(kCells, kCells / 2, kCells / 2);
    double sum = 0.0;
    int count = 0;
    for (std::size_t e = 0; e < model.elements.size(); ++e) {
        std::vector<ShellMotion> local;
        for (const int node : model.elements[e]) {
            local.push_back(motions[static_cast<std::size_t>(node)]);
        }
        for (std::size_t i = 0; i < local.size(); ++i) {
            if (model.elements[e][i] == centre) {
                fem::core::ShellTensors out;
                REQUIRE(fem::core::appendShellResult(model.nodesOf(e), model.data[0], local, out)
                            .has_value());
                sum += out.stress[i].mxx;
                ++count;
            }
        }
    }
    REQUIRE(count > 0);
    // The pressure goes down, against the normal: the bottom is in tension.
    const double ratio = sum / count / -0.0479;
    WARN(nameOf(kind) << " moment at the centre, 16 x 16: " << ratio);
    CHECK(std::abs(ratio - 1.0) < 0.03);
}

TEST_CASE("NFR-035-03: the shells of MacNeal and Harder", "[shell][benchmark]")
{
    // References: Scordelis-Lo 0.3024, pinched cylinder 1.8248e-5, hemisphere
    // 0.0940, twisted beam 5.424e-3 and 1.754e-3 (MacNeal and Harder 1985; Ko,
    // Lee, Lee and Bathe 2017 use the same but for 0.0930 in the hemisphere).
    const ShellMesh kind = GENERATE(ShellMesh::Quad4, ShellMesh::Tri3);
    const std::string name = nameOf(kind);
    const std::vector<int> meshes = {8, 16, 32};
    const double allowed = limit(kind, 0.03, 0.05);
    const auto check = [&](const std::string& what, const std::function<double(int)>& ratio) {
        CHECK(std::abs(convergence(name + " " + what, meshes, ratio) - 1.0) < allowed);
    };
    check("Scordelis-Lo roof", [&](int n) { return scordelisLo(n, kind); });
    check("pinched cylinder", [&](int n) { return pinchedCylinder(n, kind); });
    check("hemisphere with a hole", [&](int n) { return hemisphere(n, kind); });
    check("twisted beam, n x 4, force in the plane",
          [&](int n) { return twistedBeam(n, 4, kind, true); });
    check("twisted beam, n x 4, force across it",
          [&](int n) { return twistedBeam(n, 4, kind, false); });
}

TEST_CASE("NFR-035-03: harder shells, for the record", "[shell][benchmark]")
{
    // Not in the requirement: the twisted beam of t/L = 1/3750 (Belytschko;
    // the references of Ko et al. 2017) and the hook of Raasch.
    const ShellMesh kind = GENERATE(ShellMesh::Quad4, ShellMesh::Tri3);
    const std::string name = nameOf(kind);
    const double thin =
        convergence(name + " thin twisted beam, n x n / 4, force in the plane", {16, 32, 64},
                    [&](int n) { return twistedBeam(n, n / 4, kind, true, true); });
    CHECK(thin < 1.01);
    const double hook = convergence(name + " Raasch's hook, n x n / 8", {16, 32, 64},
                                    [&](int n) { return raaschHook(n, n / 8, kind); });
    CHECK(std::abs(hook - 1.0) < 0.05);
}

TEST_CASE("NFR-035-04: Cook's membrane with shells", "[shell][benchmark]")
{
    const ShellMesh kind = GENERATE(ShellMesh::Quad4, ShellMesh::Tri3);
    const double ratio = convergence(nameOf(kind) + " Cook's membrane", {4, 8, 16},
                                     [&](int n) { return cook(n, kind); });
    CHECK(std::abs(ratio - 1.0) < limit(kind, 0.02, 0.03));
}

TEST_CASE("NFR-035-04: five frequencies of a supported plate", "[shell][benchmark]")
{
    const ShellMesh kind = GENERATE(ShellMesh::Quad4, ShellMesh::Tri3);
    const MassKind mass = GENERATE(MassKind::Consistent, MassKind::Lumped);
    // 5.3 cells per half wave of the (1, 3) mode on the first mesh: printed.
    (void)frequencyError(16, kind, 0.01, mass);
    CHECK(frequencyError(32, kind, 0.01, mass) < 0.02);
    // The little inertia of the rotation about the normal adds no mode, not
    // even in a thick plate.
    CHECK(frequencyError(32, kind, 0.1, mass) < 0.02);
}
