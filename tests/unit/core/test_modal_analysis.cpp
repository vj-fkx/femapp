// Feature 033, T02: the modal analysis (REQ-033-01 to 08, NFR-033-02, 04).

#include "beam_models.hpp"
#include "detail/static_stages.hpp"
#include "plane_models.hpp"
#include "solid_models.hpp"

#include <fem/core/mass_matrix.hpp>
#include <fem/core/modal_analysis.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <functional>
#include <map>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

using fem::core::DofType;
using fem::core::ElementIds;
using fem::core::ElementKind;
using fem::core::ExternalId;
using fem::core::MassKind;
using fem::core::ModalOptions;
using fem::core::ModalResult;
using fem::core::Model;
using fem::core::NodeIds;
using fem::core::runModal;
using fem::core::SolverKind;
using fem::core::test::beamModel;
using fem::core::test::checked;
using fem::core::test::fixAll;
using fem::core::test::kArea;
using fem::core::test::kE;
using fem::core::test::kG;
using fem::core::test::kIy;
using fem::core::test::kIz;
using fem::core::test::kJ;
using fem::core::test::near;
using fem::core::test::restrain;
using fem::core::test::TrussSpec;

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kDensity = 7850.0;
constexpr double kLength = 10.0;

// A straight line of n beams along x.
Model line(int n, ElementKind kind, double length = kLength)
{
    TrussSpec spec;
    for (int i = 0; i <= n; ++i) {
        spec.nodes.emplace_back(length * i / n, 0.0, 0.0);
    }
    for (int i = 0; i < n; ++i) {
        spec.bars.push_back({i, i + 1});
    }
    return beamModel(spec, kind);
}

// (beta L)^2 / (2 pi L^2) sqrt(EI / (rho A)).
double bending(double betaL, double inertia, double length = kLength)
{
    return betaL * betaL / (2.0 * kPi * length * length) *
           std::sqrt(kE * inertia / (kDensity * kArea));
}

const std::array<double, 3> kClampedFree = {1.8751040687, 4.6940911330, 7.8547574382};
const std::array<double, 4> kFreeFree = {4.7300407449, 7.8532046241, 10.9956078380, 14.1371654913};

ModalResult solved(const Model& model, const ModalOptions& options = {})
{
    auto result = runModal(model, options);
    if (!result) {
        INFO(result.error().message);
        REQUIRE(result.has_value());
    }
    return std::move(*result);
}

// The frequencies from the dense matrices of the problem.
std::vector<double> dense(const Model& model, MassKind kind = MassKind::Consistent)
{
    const auto problem = fem::core::detail::StaticProblem::prepare(model, {}, false);
    REQUIRE(problem);
    const auto system = (*problem)->assemble();
    const auto mass = (*problem)->assembleMass(kind);
    REQUIRE(system);
    REQUIRE(mass);
    const fem::core::SparseMatrix stiffness = system->matrix.selfadjointView<Eigen::Lower>();
    const fem::core::SparseMatrix inertia = mass->selfadjointView<Eigen::Lower>();
    const Eigen::MatrixXd k(stiffness);
    const Eigen::MatrixXd m(inertia);
    const Eigen::GeneralizedSelfAdjointEigenSolver<Eigen::MatrixXd> eigen(m, k);
    std::vector<double> out;
    for (Eigen::Index i = k.rows() - 1; i >= 0 && eigen.eigenvalues()[i] > 0.0; --i) {
        out.push_back(1.0 / std::sqrt(eigen.eigenvalues()[i]) / (2.0 * kPi));
    }
    return out;
}

void checkFrequencies(const ModalResult& result, const std::vector<double>& reference,
                      double tolerance)
{
    REQUIRE(result.modes.size() <= reference.size());
    for (std::size_t i = 0; i < result.modes.size(); ++i) {
        INFO("mode " << i << ": " << result.modes[i].frequency << " Hz, reference "
                     << reference[i]);
        CHECK(near(result.modes[i].frequency, reference[i], tolerance));
    }
}

double largest(const std::vector<Eigen::Vector3d>& values)
{
    double top = 0.0;
    for (const Eigen::Vector3d& v : values) {
        top = std::max(top, v.cwiseAbs().maxCoeff());
    }
    return top;
}

Eigen::Vector3d effectiveSum(const ModalResult& result)
{
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    for (const auto& mode : result.modes) {
        sum += mode.effectiveMass;
    }
    return sum;
}

Model brickModel(int nx, int ny, int nz, double a, double b, double c, bool held)
{
    const auto box = fem::core::test::brick(nx, ny, nz, a, b, c);
    Model model = fem::core::test::solidModel(fem::core::test::buildMesh(box.mesh), 2.1e11, 0.3);
    model.materials[0].density = kDensity;
    if (held) {
        for (const DofType dof : {DofType::U, DofType::V, DofType::W}) {
            restrain(model, box.sideNodes(5), dof);
        }
    }
    return model;
}

} // namespace

TEST_CASE("REQ-033-01, 05: a simply supported beam, with its shape along the bars", "[core][modal]")
{
    const bool lumped = GENERATE(false, true); // REQ-033-02
    Model model = line(32, ElementKind::Beam2D);
    restrain(model, {1}, {DofType::U, DofType::V});
    restrain(model, {33}, {DofType::V});
    const auto result =
        solved(model, {.count = 4, .mass = lumped ? MassKind::Lumped : MassKind::Consistent});
    REQUIRE(result.modes.size() == 4);
    CHECK(result.rigidModes == 0);
    CHECK(result.note.empty());
    CHECK(near(result.mass, kDensity * kArea * kLength, 1e-9));
    CHECK(near(result.centre.x(), kLength / 2.0, 1e-9));
    for (std::size_t i = 0; i < 4; ++i) {
        const auto& mode = result.modes[i];
        const double n = static_cast<double>(i) + 1.0;
        INFO("mode " << i << ": " << mode.frequency << " Hz");
        CHECK(near(mode.frequency, bending(n * kPi, kIz), lumped ? 3e-3 : 1e-4));
        CHECK(near(largest(mode.displacements), 1.0, 1e-12));
        // sin(n pi x / L) at the middle of a bar, up to the sign.
        REQUIRE(mode.beams[5]);
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
        const auto& beam = *mode.beams[5];
        const double x = 5.5 * kLength / 32.0;
        const double shape = beam.at(beam.length() / 2.0).displacement.y();
        CHECK(near(std::abs(shape), std::abs(std::sin(n * kPi * x / kLength)), 2e-3, 1.0));
    }
}

TEST_CASE("REQ-033-01, 06: a cantilever and its effective masses", "[core][modal]")
{
    Model model = line(24, ElementKind::Beam2D);
    fixAll(model, {1}, ElementKind::Beam2D);
    const auto result = solved(model, {.count = 3});
    REQUIRE(result.modes.size() == 3);
    // Blevins: the part of the mass of each mode of a cantilever.
    const std::array<double, 3> parts = {0.6131, 0.1883, 0.0647};
    for (std::size_t i = 0; i < 3; ++i) {
        const auto& mode = result.modes[i];
        CHECK(near(mode.frequency, bending(kClampedFree.at(i), kIz), 1e-4));
        CHECK(near(mode.effectiveMass.y() / result.mass, parts.at(i), 1e-2));
        CHECK(near(mode.effectiveMass.y(), mode.participation.y() * mode.participation.y(), 1e-12));
        CHECK(std::abs(mode.effectiveMass.x()) <= 1e-9 * result.mass);
        CHECK(std::isnan(mode.effectiveMass.z()));
        CHECK(std::isnan(mode.participation.z()));
        // The factor goes with the sign of the shape shown.
        double mean = 0.0;
        for (const auto& u : mode.displacements) {
            mean += u.y();
        }
        CHECK(mean * mode.participation.y() > 0.0);
    }
}

TEST_CASE("REQ-033-03: free beams have their rigid motions at 0 Hz", "[core][modal]")
{
    SECTION("2D")
    {
        const auto result = solved(line(24, ElementKind::Beam2D), {.count = 6});
        REQUIRE(result.modes.size() == 6);
        CHECK(result.rigidModes == 3);
        CHECK(result.note.empty());
        for (std::size_t i = 0; i < 3; ++i) {
            CHECK(result.modes[i].frequency == 0.0);
            CHECK(near(largest(result.modes[i].displacements), 1.0, 1e-12));
            CHECK(near(result.modes[i + 3].frequency, bending(kFreeFree.at(i), kIz), 1e-3));
        }
        // The rigid motions carry the whole mass.
        const Eigen::Vector3d sum = effectiveSum(result);
        CHECK(near(sum.x(), result.mass, 1e-8));
        CHECK(near(sum.y(), result.mass, 1e-8));
    }
    SECTION("3D")
    {
        const auto result = solved(line(24, ElementKind::Beam3D), {.count = 14});
        REQUIRE(result.modes.size() == 14);
        CHECK(result.rigidModes == 6);
        std::vector<double> expected(6, 0.0);
        for (const double betaL : kFreeFree) {
            expected.push_back(bending(betaL, kIy));
            expected.push_back(bending(betaL, kIz));
        }
        for (int n = 1; n <= 3; ++n) {
            expected.push_back(n / (2.0 * kLength) * std::sqrt(kE / kDensity));
            expected.push_back(n / (2.0 * kLength) * std::sqrt(kG * kJ / (kDensity * (kIy + kIz))));
        }
        std::ranges::sort(expected);
        checkFrequencies(result, expected, 2e-3);
        CHECK(near(effectiveSum(result).z(), result.mass, 1e-8));
    }
    SECTION("only rigid motions asked, fewer than there are")
    {
        const auto result = solved(line(24, ElementKind::Beam3D), {.count = 4});
        CHECK(result.rigidModes == 4);
        CHECK(result.note.empty());
    }
}

TEST_CASE("REQ-033-03: the shift works on very fine meshes", "[core][modal]")
{
    // The largest eigenvalue is 1e13 times the first here.
    constexpr int kParts = 600;
    Model cantilever = line(kParts, ElementKind::Beam2D);
    const auto free = solved(cantilever, {.count = 5});
    CHECK(free.rigidModes == 3);
    CHECK(near(free.modes[3].frequency, bending(kFreeFree[0], kIz), 1e-3));
    CHECK(near(free.modes[4].frequency, bending(kFreeFree[1], kIz), 1e-3));
    fixAll(cantilever, {1}, ElementKind::Beam2D);
    const auto held = solved(cantilever, {.count = 3});
    CHECK(held.rigidModes == 0);
    for (std::size_t i = 0; i < 3; ++i) {
        CHECK(near(held.modes[i].frequency, bending(kClampedFree.at(i), kIz), 1e-3));
    }
}

TEST_CASE("REQ-033-03, 06: a free solid, all its modes and its whole mass", "[core][modal]")
{
    const Model model = brickModel(4, 2, 1, 0.4, 0.2, 0.1, false);
    const auto kind = GENERATE(MassKind::Consistent, MassKind::Lumped);
    const auto result = solved(model, {.count = 200, .mass = kind});
    REQUIRE(result.modes.size() == 90);
    CHECK(result.rigidModes == 6);
    CHECK(result.modes[6].frequency > 100.0);
    CHECK(result.note.find("only 90 of the 200") != std::string::npos);
    const Eigen::Vector3d sum = effectiveSum(result);
    for (int axis = 0; axis < 3; ++axis) {
        CHECK(near(sum[axis], result.mass, 1e-7));
    }
    CHECK(near(result.mass, kDensity * 0.4 * 0.2 * 0.1, 1e-9));
}

TEST_CASE("REQ-033-06: the effective masses of a held model add up to what moves", "[core][modal]")
{
    // Consistent mass: r^T M_af M_ff^-1 M_fa r, with the coupling to the
    // supports; near the mass less the share of the held nodes.
    Model model = line(3, ElementKind::Beam3D);
    fixAll(model, {1}, ElementKind::Beam3D);
    const auto lumped = solved(model, {.count = 100, .mass = MassKind::Lumped});
    CHECK(lumped.note.find("natural frequencies asked") != std::string::npos);
    const Eigen::Vector3d sum = effectiveSum(lumped);
    for (int axis = 0; axis < 3; ++axis) {
        CHECK(near(sum[axis], lumped.mass * 5.0 / 6.0, 1e-7));
    }
    // Point masses, on the support and off it, count once each.
    Model massive = model;
    massive.nodalMasses.push_back({.nodes = NodeIds{{1}}, .mass = 300.0});
    massive.nodalMasses.push_back(
        {.nodes = NodeIds{{3, 4}}, .mass = 120.0, .inertia = Eigen::Vector3d(4.0, 5.0, 6.0)});
    const auto loaded = solved(massive, {.count = 100, .mass = MassKind::Lumped});
    CHECK(near(loaded.mass, lumped.mass + 300.0 + 240.0, 1e-9));
    const Eigen::Vector3d carried = effectiveSum(loaded);
    for (int axis = 0; axis < 3; ++axis) {
        CHECK(near(carried[axis], loaded.mass - 300.0 - (lumped.mass / 6.0), 1e-7));
    }
    const auto consistent = solved(model, {.count = 100});
    CHECK(near(effectiveSum(consistent).x(), consistent.mass, 0.1));
}

TEST_CASE("REQ-033-04: every copy of a repeated frequency", "[core][modal]")
{
    // A star of equal cantilevers of a square section from one held node:
    // each frequency 2 x arms times, more than the vectors of a step.
    const int arms = GENERATE(1, 2, 5);
    constexpr int kParts = 4;
    TrussSpec spec;
    spec.nodes.emplace_back(0.0, 0.0, 0.0);
    for (int a = 0; a < arms; ++a) {
        const double angle = 2.0 * kPi * a / arms;
        for (int i = 1; i <= kParts; ++i) {
            const double r = 2.0 * i / kParts;
            const int node = (a * kParts) + i;
            spec.nodes.emplace_back(r * std::cos(angle), r * std::sin(angle), 0.0);
            spec.bars.push_back({i == 1 ? 0 : node - 1, node});
        }
    }
    Model model = beamModel(spec, ElementKind::Beam3D);
    model.sections[0].inertiaY = kIz;
    fixAll(model, {1}, ElementKind::Beam3D);
    const int count = (2 * arms) + 1;
    const auto result = solved(model, {.count = count});
    REQUIRE(result.modes.size() == static_cast<std::size_t>(count));
    CHECK(result.note.empty());
    for (int i = 0; i < 2 * arms; ++i) {
        CHECK(near(result.modes[static_cast<std::size_t>(i)].frequency,
                   bending(kClampedFree[0], kIz, 2.0), 1e-4));
    }
    CHECK(result.modes.back().frequency > 1.5 * result.modes.front().frequency);
}

TEST_CASE("REQ-033-03, 04: a mechanism with more motions than the vectors of a step",
          "[core][modal]")
{
    // A line of 3D trusses held only along x: 2 x 12 motions at 0 Hz.
    TrussSpec spec;
    for (int i = 0; i <= 12; ++i) {
        spec.nodes.emplace_back(0.5 * i, 0.0, 0.0);
    }
    for (int i = 0; i < 12; ++i) {
        spec.bars.push_back({i, i + 1});
    }
    Model model = beamModel(spec, ElementKind::Truss3D);
    restrain(model, {1}, {DofType::U, DofType::V, DofType::W});
    const auto result = solved(model, {.count = 26});
    REQUIRE(result.modes.size() == 26);
    CHECK(result.rigidModes == 24);
    CHECK(result.note.empty());
    CHECK(near(result.modes[24].frequency, std::sqrt(kE / kDensity) / (4.0 * 6.0), 1e-3));
}

TEST_CASE("REQ-033-01: a square plate in its plane has its pairs", "[core][modal]")
{
    const auto grid = fem::core::test::rectangle(8, 8, 1.0, 1.0);
    Model model =
        fem::core::test::planeModel(fem::core::test::buildMesh(grid.mesh),
                                    fem::core::PlaneState::PlaneStress, 2.1e11, 0.3, 0.01);
    model.materials[0].density = kDensity;
    for (int side = 0; side < 4; ++side) {
        restrain(model, grid.borderNodes(side), DofType::U);
        restrain(model, grid.borderNodes(side), DofType::V);
    }
    const auto result = solved(model, {.count = 9});
    REQUIRE(result.modes.size() == 9);
    checkFrequencies(result, dense(model), 1e-8);
    CHECK(near(result.modes[0].frequency, result.modes[1].frequency, 1e-9));
    CHECK(std::isnan(result.modes[0].effectiveMass.z()));
}

TEST_CASE("REQ-033-01: beams, solids, springs and foundations together", "[core][modal]")
{
    // A brick on springs and a guy, and beside it a post on a foundation.
    auto box = fem::core::test::brick(3, 2, 1, 0.6, 0.4, 0.2);
    auto& mesh = box.mesh;
    const auto add = [&mesh](double x, double y, double z) {
        mesh.nodes.emplace_back(x, y, z);
        return static_cast<int>(mesh.nodes.size()) - 1;
    };
    const int anchor = add(1.0, 0.8, 1.0);
    const int base = add(2.0, 0.0, 0.0);
    mesh.lines.push_back({box.node(3, 2, 1), anchor});
    for (int i = 0; i < 4; ++i) {
        const int last = i == 0 ? base : static_cast<int>(mesh.nodes.size()) - 1;
        mesh.lines.push_back({last, add(2.0, 0.0, 0.5 * (i + 1))});
    }
    mesh.lines.push_back({box.node(0, 0, 0), box.node(1, 0, 0)}); // takes no part
    Model model = fem::core::test::solidModel(fem::core::test::buildMesh(mesh), 2.1e11, 0.3);
    model.materials[0].density = kDensity;
    model.sections.push_back(fem::core::test::genericSection());
    model.assignments.push_back({.elements = ElementIds{{1}},
                                 .kind = ElementKind::Truss3D,
                                 .material = "Steel",
                                 .section = "S"});
    model.assignments.push_back({.elements = ElementIds{{2, 3, 4, 5}},
                                 .kind = ElementKind::Beam3D,
                                 .material = "Steel",
                                 .section = "S"});
    model.inactive.ids = {6};
    model.nodalSprings.push_back(
        {.nodes = NodeIds{box.sideNodes(0)}, .translational = Eigen::Vector3d(1e6, 2e6, 5e6)});
    model.foundations.push_back(
        {.elements = ElementIds{{2, 3}}, .translational = Eigen::Vector3d(0.0, 2e5, 3e5)});
    restrain(model, {mesh.nodeId(anchor)}, {DofType::U, DofType::V, DofType::W});
    fixAll(model, {mesh.nodeId(base)}, ElementKind::Beam3D);
    const auto kind = GENERATE(MassKind::Consistent, MassKind::Lumped);
    const auto result = solved(model, {.count = 12, .mass = kind});
    REQUIRE(result.modes.size() == 12);
    CHECK(result.rigidModes == 0);
    CHECK(result.note.empty());
    checkFrequencies(result, dense(model, kind), 1e-7);
    REQUIRE(result.modes[0].beams.size() == static_cast<std::size_t>(model.mesh->elementCount()));
    CHECK(result.modes[0].beams[1].has_value());
    using Role = fem::core::ElementRole;
    std::vector<Role> roles = {Role::Truss, Role::Beam, Role::Beam,
                               Role::Beam,  Role::Beam, Role::None};
    roles.resize(static_cast<std::size_t>(model.mesh->elementCount()), Role::Solid);
    CHECK(result.roles == roles);
}

TEST_CASE("REQ-033-01: a free beam on an elastic foundation", "[core][modal]")
{
    // It moves as a whole, up and down and about its middle, at
    // sqrt(k / (rho A)); along its axis nothing holds it.
    Model model = line(20, ElementKind::Beam2D);
    ElementIds all;
    for (int i = 1; i <= 20; ++i) {
        all.ids.push_back(i);
    }
    constexpr double kFoundation = 1e6;
    model.foundations.push_back(
        {.elements = all, .translational = Eigen::Vector3d(0.0, kFoundation, 0.0)});
    const auto result = solved(model, {.count = 4});
    REQUIRE(result.modes.size() == 4);
    CHECK(result.rigidModes == 1);
    const double lowest = std::sqrt(kFoundation / (kDensity * kArea)) / (2.0 * kPi);
    CHECK(near(result.modes[1].frequency, lowest, 1e-5));
    CHECK(near(result.modes[2].frequency, lowest, 1e-5));
    const double first = bending(kFreeFree[0], kIz);
    CHECK(near(result.modes[3].frequency, std::hypot(first, lowest), 1e-3));
}

TEST_CASE("REQ-033-01: a mass on a light spring", "[core][modal]")
{
    // f = sqrt(k / m) / (2 pi), the bar all but massless: its own frequency
    // is very far above and does not spoil the shift.
    TrussSpec spec;
    spec.nodes = {{0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}};
    spec.bars = {{0, 1}};
    Model model = beamModel(spec, ElementKind::Truss3D);
    model.materials[0].density = GENERATE(1e-9, 0.0);
    const double mass = 250.0;
    model.nodalMasses.push_back({.nodes = NodeIds{{2}}, .mass = mass});
    restrain(model, {1}, {DofType::U, DofType::V, DofType::W});
    const double expected = std::sqrt(kE * kArea / 2.0 / mass) / (2.0 * kPi);
    SECTION("held aside")
    {
        restrain(model, {2}, {DofType::V, DofType::W});
        const auto result = solved(model);
        REQUIRE(result.modes.size() == 1);
        CHECK(near(result.modes[0].frequency, expected, 1e-10));
        CHECK(near(result.modes[0].effectiveMass.x(), mass, 1e-10));
    }
    SECTION("free to swing")
    {
        const auto result = solved(model);
        REQUIRE(result.modes.size() == 3);
        CHECK(result.rigidModes == 2);
        CHECK(near(result.modes[2].frequency, expected, 1e-10));
    }
}

TEST_CASE("REQ-033-07: the loads and the settlements change nothing", "[core][modal]")
{
    Model model = line(6, ElementKind::Beam3D);
    fixAll(model, {1}, ElementKind::Beam3D);
    restrain(model, {7}, {DofType::V});
    const auto plain = solved(model, {.count = 5});
    Model loaded = model;
    loaded.restraints.back().value = 0.05;
    loaded.gravity = Eigen::Vector3d(0.0, 0.0, -9.81);
    loaded.nodalForces.push_back({.nodes = NodeIds{{4}}, .force = Eigen::Vector3d(1e6, 0.0, 1e6)});
    loaded.temperatureChanges.push_back({.elements = ElementIds{{1, 2}}, .deltaT = 60.0});
    loaded.temperatureGradients.push_back({.elements = ElementIds{{3}}, .alongY = 100.0});
    loaded.distributedLoads.push_back({.elements = ElementIds{{2, 3}},
                                       .startValue = Eigen::Vector3d(0.0, 1e5, 0.0),
                                       .endValue = Eigen::Vector3d(0.0, 1e5, 0.0)});
    const auto result = solved(loaded, {.count = 5});
    REQUIRE(result.modes.size() == plain.modes.size());
    for (std::size_t i = 0; i < plain.modes.size(); ++i) {
        CHECK(near(result.modes[i].frequency, plain.modes[i].frequency, 1e-12));
        CHECK(result.modes[i].displacements[6].y() == 0.0);
        for (std::size_t e = 0; e < 6; ++e) {
            const auto& a = result.modes[i].beams[e];
            const auto& b = plain.modes[i].beams[e];
            if (!a || !b) {
                FAIL("a beam without its shape");
            } else {
                const double x = 0.4 * kLength / 6.0;
                CHECK((a->at(x).displacement - b->at(x).displacement).norm() <= 1e-9);
            }
        }
    }
}

TEST_CASE("REQ-033-08: what the modal analysis refuses", "[core][modal]")
{
    Model model = line(4, ElementKind::Beam2D);
    fixAll(model, {1}, ElementKind::Beam2D);
    SECTION("a material without density")
    {
        model.materials[0].density.reset();
        const auto result = runModal(model);
        REQUIRE_FALSE(result);
        CHECK(result.error().message.find("Steel") != std::string::npos);
        CHECK(result.error().message.find("density") != std::string::npos);
    }
    SECTION("no mass")
    {
        model.materials[0].density = 0.0;
        const auto result = runModal(model);
        REQUIRE_FALSE(result);
        CHECK(result.error().message.find("no mass") != std::string::npos);
    }
    SECTION("a count out of range")
    {
        for (const int count : {0, -3, fem::core::kMaxFrequencies + 1}) {
            const auto result = runModal(model, {.count = count});
            REQUIRE_FALSE(result);
            CHECK(result.error().message.find("between 1 and 200") != std::string::npos);
        }
    }
    SECTION("the issues of the model")
    {
        model.assignments[0].section = "Missing";
        const auto result = runModal(model);
        REQUIRE_FALSE(result);
        CHECK(result.error().message.find("Missing") != std::string::npos);
    }
    SECTION("nothing free to move: no frequency, and a note")
    {
        fixAll(model, {2, 3, 4, 5}, ElementKind::Beam2D);
        const auto result = solved(model);
        CHECK(result.modes.empty());
        CHECK(result.note.find("only 0 of the 10") != std::string::npos);
    }
}

TEST_CASE("REQ-033-03: motions without stiffness and without mass are left out", "[core][modal]")
{
    // A massless strut hangs from the tip of a cantilever: it swings freely.
    TrussSpec spec;
    for (int i = 0; i <= 6; ++i) {
        spec.nodes.emplace_back(0.5 * i, 0.0, 0.0);
    }
    spec.nodes.emplace_back(4.0, -1.3, 0.0);
    for (int i = 0; i < 6; ++i) {
        spec.bars.push_back({i, i + 1});
    }
    spec.bars.push_back({6, 7});
    Model model = beamModel(spec, ElementKind::Beam2D);
    model.assignments[0].elements = ElementIds{{1, 2, 3, 4, 5, 6}};
    auto massless = fem::core::test::steel();
    massless.name = "Massless";
    massless.density = 0.0;
    model.materials.push_back(massless);
    model.assignments.push_back({.elements = ElementIds{{7}},
                                 .kind = ElementKind::Truss2D,
                                 .material = "Massless",
                                 .section = "S"});
    fixAll(model, {1}, ElementKind::Beam2D);
    const auto result = solved(model, {.count = 3});
    REQUIRE(result.modes.size() == 3);
    CHECK(result.rigidModes == 0);
    CHECK(result.note.find("moves no mass") != std::string::npos);
    for (std::size_t i = 0; i < 2; ++i) {
        CHECK(near(result.modes[i].frequency, bending(kClampedFree.at(i), kIz, 3.0), 1e-3));
    }
}

TEST_CASE("REQ-033-03, 06: an axisymmetric ring", "[core][modal]")
{
    // Free: it moves along y; its section turns about itself at 1 / sqrt(2)
    // of its breathing, which is sqrt(E / rho) / (2 pi R).
    const auto grid = fem::core::test::rectangle(2, 2, 0.01, 0.01, 1.0);
    Model model = fem::core::test::planeModel(fem::core::test::buildMesh(grid.mesh),
                                              fem::core::PlaneState::Axisymmetric, 2.1e11, 0.3);
    model.materials[0].density = kDensity;
    const auto result = solved(model, {.count = 3});
    CHECK(result.rigidModes == 1);
    CHECK(near(result.modes[0].effectiveMass.y(), result.mass, 1e-8));
    CHECK(std::isnan(result.modes[0].effectiveMass.x()));
    CHECK(std::isnan(result.modes[0].effectiveMass.z()));
    const double breathing = std::sqrt(2.1e11 / kDensity) / (2.0 * kPi * 1.005);
    CHECK(near(result.modes[1].frequency, breathing / std::numbers::sqrt2, 1e-2));
    CHECK(near(result.modes[2].frequency, breathing, 1e-3));
}

TEST_CASE("REQ-033-10, NFR-033-04: the solvers and the threads agree", "[core][modal]")
{
    const bool held = GENERATE(true, false);
    const Model model = brickModel(8, 3, 3, 0.8, 0.3, 0.3, held);
    const auto run = [&](SolverKind solver, int threads) {
        ModalOptions options{.count = 9};
        options.base.solver = solver;
        options.base.threads = threads;
        return solved(model, options);
    };
    const auto reference = run(SolverKind::Direct, 0);
    CHECK(reference.rigidModes == (held ? 0 : 6));
    CHECK(reference.note.empty());
    // The square section: the bending in pairs.
    const std::size_t first = held ? 0 : 6;
    CHECK(near(reference.modes[first].frequency, reference.modes[first + 1].frequency, 1e-8));
    for (const auto& [solver, threads] :
         {std::pair{SolverKind::Direct, 1}, std::pair{SolverKind::Iterative, 0},
          std::pair{SolverKind::Iterative, 1}}) {
        const auto other = run(solver, threads);
        REQUIRE(other.modes.size() == reference.modes.size());
        CHECK(other.rigidModes == reference.rigidModes);
        CHECK(other.note.empty());
        for (std::size_t i = 0; i < other.modes.size(); ++i) {
            INFO("mode " << i);
            CHECK(near(other.modes[i].frequency, reference.modes[i].frequency, 1e-8));
        }
        CHECK((effectiveSum(other) - effectiveSum(reference)).norm() <= 1e-5 * reference.mass);
    }
}

TEST_CASE("REQ-033-10: a cancellation stops the modal analysis at any stage", "[core][modal]")
{
    const Model model = brickModel(6, 3, 3, 0.6, 0.3, 0.3, true);
    const auto solver = GENERATE(SolverKind::Direct, SolverKind::Iterative);
    std::map<fem::core::RunStage, int> seen;
    std::atomic<bool> cancel{false};
    ModalOptions options{.count = 5};
    options.base.solver = solver;
    options.base.threads = 1;
    options.base.control.cancel = &cancel;
    options.base.control.progress = [&](const fem::core::RunProgress& p) { ++seen[p.stage]; };
    REQUIRE(runModal(model, options));
    for (const auto stage : {fem::core::RunStage::Assembly, fem::core::RunStage::Factorization,
                             fem::core::RunStage::Solution, fem::core::RunStage::Recovery}) {
        CHECK(seen[stage] > 0);
        cancel = false;
        options.base.control.progress = [&](const fem::core::RunProgress& p) {
            if (p.stage == stage) {
                cancel = true;
            }
        };
        const auto result = runModal(model, options);
        // The last report of the recovery comes when all is done.
        if (stage != fem::core::RunStage::Recovery) {
            REQUIRE_FALSE(result);
        }
        if (!result) {
            CHECK(result.error().cancelled);
        }
    }
    const auto before = runModal(model, options);
    REQUIRE_FALSE(before);
    CHECK(before.error().cancelled);
}
