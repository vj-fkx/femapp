// REQ-035-01, 04, 05, 07 to 09 and NFR-035-06: whole analyses of shells with
// known solutions.

// GCC 13 at -O2 warns that the std::vector of the inactive NodeIds or
// ElementIds alternative "may be used uninitialized" when a temporary holding
// a GroupRef is moved into the model: a false positive of its variant
// analysis.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif

#include "plane_models.hpp"

#include <fem/core/modal_analysis.hpp>
#include <fem/core/shell.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/core/transient_analysis.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numeric>
#include <string>
#include <vector>

using Catch::Approx;
using fem::core::DofType;
using fem::core::ExternalId;
using fem::core::GroupRef;
using fem::core::Model;
using fem::core::NodeIds;
using fem::core::ShellTensor;
using fem::core::StaticResult;
using fem::core::test::checked;
using fem::core::test::Grid;

namespace {

constexpr double kYoung = 2.0e8;
constexpr double kExpansion = 1.2e-5;
constexpr double kThickness = 0.1;
constexpr double kDensity = 7.85;

Model shellModel(const Grid& grid, double nu)
{
    Model model;
    model.mesh = fem::core::test::buildMesh(grid.mesh);
    fem::core::Material steel = fem::core::test::elastic("steel", kYoung, nu);
    steel.density = kDensity;
    steel.thermalExpansion = kExpansion;
    model.materials.push_back(steel);
    model.shellAssignments.push_back(
        {.elements = GroupRef{"plate"}, .material = "steel", .thickness = kThickness});
    return model;
}

const std::vector<DofType> kAll = {DofType::U,  DofType::V,  DofType::W,
                                   DofType::RX, DofType::RY, DofType::RZ};

void hold(Model& model, const std::vector<ExternalId>& nodes, const std::vector<DofType>& dofs)
{
    for (const DofType dof : dofs) {
        model.restraints.push_back({.nodes = NodeIds{nodes}, .dof = dof, .value = 0.0});
    }
}

// All four borders.
std::vector<ExternalId> outline(const Grid& grid)
{
    std::vector<ExternalId> nodes;
    for (int side = 0; side < 4; ++side) {
        const auto more = grid.borderNodes(side);
        nodes.insert(nodes.end(), more.begin(), more.end());
    }
    std::ranges::sort(nodes);
    const auto repeated = std::ranges::unique(nodes);
    nodes.erase(repeated.begin(), repeated.end());
    return nodes;
}

Eigen::Vector3d sum(const std::vector<Eigen::Vector3d>& values)
{
    return std::accumulate(values.begin(), values.end(), Eigen::Vector3d(0, 0, 0));
}

double largest(const std::vector<Eigen::Vector3d>& values)
{
    double out = 0.0;
    for (const Eigen::Vector3d& v : values) {
        out = std::max(out, v.norm());
    }
    return out;
}

const Eigen::Vector3d& at(const std::vector<Eigen::Vector3d>& values, int node)
{
    return values[static_cast<std::size_t>(node)];
}

} // namespace

TEST_CASE("REQ-035-04, 09: a strip bent by a moment on its end", "[shell][solutions]")
{
    // nu = 0: a beam in pure bending, exact with any mesh.
    const Grid grid = fem::core::test::rectangle(4, 2, 4.0, 1.0);
    Model model = shellModel(grid, 0.0);
    hold(model, grid.borderNodes(3), kAll);
    // The side 1 runs along +y; a moment about +y bends the end down (-z)
    // and puts the top in tension... of the opposite sign: w = +M x^2 / 2EI
    // comes from a moment about -y.
    const double moment = 6.0;
    model.shellEdgeLoads.push_back({.sides = grid.border(1), .moment = -moment});
    const StaticResult result = checked(fem::core::runLinearStatic(model));
    const double ei = kYoung * std::pow(kThickness, 3) / 12.0;
    const int tip = grid.node(4, 1);
    CHECK(at(result.displacements, tip).z() == Approx(moment * 16.0 / (2.0 * ei)).epsilon(1e-6));
    CHECK(at(result.rotations, tip).y() == Approx(-moment * 4.0 / ei).epsilon(1e-6));
    // Curving up puts the bottom in tension: negative (design 4.3).
    for (const ShellTensor& f : result.shells.stress) {
        CHECK(f.mxx == Approx(-moment).epsilon(1e-6));
        CHECK(std::abs(f.nxx) < 1e-6);
        CHECK(std::abs(f.vxz) < 1e-5);
    }
    CHECK(sum(result.reactions).norm() < 1e-6);
}

TEST_CASE("REQ-035-04: pressure, its flip, traction and weight are balanced", "[shell][solutions]")
{
    const Grid grid = fem::core::test::rectangle(4, 4, 2.0, 2.0);
    Model model = shellModel(grid, 0.3);
    hold(model, outline(grid), kAll);
    const auto reaction = [](const Model& m) {
        return sum(checked(fem::core::runLinearStatic(m)).reactions);
    };
    SECTION("the pressure acts against the normal")
    {
        model.shellLoads.push_back({.elements = GroupRef{"plate"}, .value = {3.0, 0, 0}});
        CHECK((reaction(model) - Eigen::Vector3d(0, 0, 12.0)).norm() < 1e-7);
        model.shellAssignments[0].flip = true;
        CHECK((reaction(model) + Eigen::Vector3d(0, 0, 12.0)).norm() < 1e-7);
    }
    SECTION("a traction keeps its direction")
    {
        model.shellAssignments[0].flip = true;
        model.shellLoads.push_back({.elements = GroupRef{"plate"},
                                    .kind = fem::core::FaceLoad::Kind::Traction,
                                    .value = {1.0, 2.0, 3.0}});
        CHECK((reaction(model) + Eigen::Vector3d(4.0, 8.0, 12.0)).norm() < 1e-7);
    }
    SECTION("the weight")
    {
        model.gravity = Eigen::Vector3d(0, 0, -10.0);
        CHECK(reaction(model).z() == Approx(kDensity * 0.1 * 4.0 * 10.0));
    }
}

TEST_CASE("REQ-035-04: temperature, uniform and across the thickness", "[shell][solutions]")
{
    const Grid grid = fem::core::test::rectangle(3, 3, 1.0, 1.0);
    Model model = shellModel(grid, 0.3);
    SECTION("free to expand: no force")
    {
        hold(model, {grid.mesh.nodeId(0)}, kAll);
        model.temperatureChanges.push_back({.elements = GroupRef{"plate"}, .deltaT = 50.0});
        const StaticResult result = checked(fem::core::runLinearStatic(model));
        const Eigen::Vector3d u = at(result.displacements, grid.node(3, 3));
        CHECK(u.x() == Approx(kExpansion * 50.0).epsilon(1e-6));
        CHECK(u.y() == Approx(kExpansion * 50.0).epsilon(1e-6));
        for (const ShellTensor& f : result.shells.stress) {
            CHECK(std::abs(f.nxx) + std::abs(f.nyy) + std::abs(f.mxx) < 1e-4);
        }
        CHECK(result.shells.strain.front().nxx == Approx(kExpansion * 50.0).epsilon(1e-6));
    }
    SECTION("held: M = -D (1 + nu) alpha dT/dz")
    {
        hold(model, outline(grid), kAll);
        model.shellGradients.push_back({.elements = GroupRef{"plate"}, .alongNormal = 100.0});
        const StaticResult result = checked(fem::core::runLinearStatic(model));
        const double d = kYoung * std::pow(kThickness, 3) / (12.0 * (1.0 - 0.09));
        CHECK(largest(result.displacements) < 1e-10);
        for (const ShellTensor& f : result.shells.stress) {
            CHECK(f.mxx == Approx(-d * 1.3 * kExpansion * 100.0).epsilon(1e-6));
            CHECK(f.myy == Approx(f.mxx).epsilon(1e-6));
        }
    }
}

TEST_CASE("REQ-035-05: a plate on springs sinks p / k", "[shell][solutions]")
{
    const Grid grid = fem::core::test::rectangle(3, 2, 3.0, 2.0);
    Model model = shellModel(grid, 0.3);
    model.shellSprings.push_back({.elements = GroupRef{"plate"},
                                  .axes = fem::core::FaceAxes::NormalTangent,
                                  .stiffness = {200.0, 50.0, 0.0}});
    model.shellLoads.push_back({.elements = GroupRef{"plate"}, .value = {4.0, 0, 0}});
    const StaticResult result = checked(fem::core::runLinearStatic(model));
    for (const Eigen::Vector3d& u : result.displacements) {
        CHECK(u.z() == Approx(-0.02).epsilon(1e-6));
    }
    CHECK(std::abs(sum(result.springForces).z()) == Approx(24.0).epsilon(1e-6));
}

TEST_CASE("REQ-035-07: beams along the edges of a strip stiffen it", "[shell][solutions]")
{
    Grid grid = fem::core::test::rectangle(4, 1, 4.0, 1.0);
    for (int i = 0; i < 4; ++i) {
        grid.mesh.lines.push_back({grid.node(i, 0), grid.node(i + 1, 0)});
        grid.mesh.lines.push_back({grid.node(i, 1), grid.node(i + 1, 1)});
    }
    Model model = shellModel(grid, 0.0);
    model.sections.push_back({.name = "rib", .shape = fem::core::Rectangle{.b = 0.05, .h = 0.2}});
    model.assignments.push_back({.elements = GroupRef{"bars"},
                                 .kind = fem::core::ElementKind::Beam3D,
                                 .material = "steel",
                                 .section = "rib"});
    hold(model, grid.borderNodes(3), kAll);
    const double moment = 10.0;
    model.shellEdgeLoads.push_back({.sides = grid.border(1), .moment = -moment});
    const StaticResult result = checked(fem::core::runLinearStatic(model));
    const double shell = kYoung * std::pow(kThickness, 3) / 12.0;
    const double beam = kYoung * 0.05 * std::pow(0.2, 3) / 12.0;
    const double curvature = moment / (shell + 2.0 * beam);
    CHECK(at(result.displacements, grid.node(4, 0)).z() ==
          Approx(0.5 * curvature * 16.0).epsilon(1e-6));
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
    const auto e = static_cast<std::size_t>(*model.mesh->findElement(grid.mesh.quadId(0)));
    const auto first = result.shells.offsets[e];
    CHECK(result.shells.stress[first].mxx == Approx(-shell * curvature).epsilon(1e-6));
    REQUIRE(result.beams.front().has_value());
}

TEST_CASE("REQ-035-06: a support that moves as a rigid body strains nothing", "[shell][solutions]")
{
    const Grid grid = fem::core::test::rectangle(3, 3, 1.0, 1.0);
    Model model = shellModel(grid, 0.3);
    const std::vector<ExternalId> corner = {grid.mesh.nodeId(0)};
    const std::vector<double> values = {0.1, -0.2, 0.3, 1e-3, 2e-3, -3e-3};
    for (std::size_t k = 0; k < kAll.size(); ++k) {
        model.restraints.push_back({.nodes = NodeIds{corner}, .dof = kAll[k], .value = values[k]});
    }
    const StaticResult result = checked(fem::core::runLinearStatic(model));
    const Eigen::Vector3d turn(1e-3, 2e-3, -3e-3);
    const Eigen::Vector3d far =
        Eigen::Vector3d(0.1, -0.2, 0.3) + turn.cross(Eigen::Vector3d(1.0, 1.0, 0.0));
    CHECK((at(result.displacements, grid.node(3, 3)) - far).norm() < 1e-8);
    CHECK((at(result.rotations, grid.node(3, 3)) - turn).norm() < 1e-8);
}

TEST_CASE("REQ-035-07: a shell with too few supports names the node", "[shell][solutions]")
{
    const Grid grid = fem::core::test::rectangle(2, 2, 1.0, 1.0);
    Model model = shellModel(grid, 0.3);
    hold(model, {grid.mesh.nodeId(0)}, {DofType::U, DofType::V, DofType::W});
    model.gravity = Eigen::Vector3d(0, 0, -10.0);
    const auto result = fem::core::runLinearStatic(model);
    REQUIRE(!result.has_value());
    CHECK(result.error().message.find("node") != std::string::npos);
}

TEST_CASE("REQ-035-08: the mass of a shell and its modes", "[shell][solutions]")
{
    const Grid grid = fem::core::test::rectangle(8, 8, 1.0, 1.0);
    Model model = shellModel(grid, 0.3);
    SECTION("free: six rigid motions")
    {
        for (const auto kind : {fem::core::MassKind::Consistent, fem::core::MassKind::Lumped}) {
            const auto result = checked(fem::core::runModal(model, {.count = 8, .mass = kind}));
            CHECK(result.rigidModes == 6);
            CHECK(result.mass == Approx(kDensity * kThickness));
            CHECK((result.centre - Eigen::Vector3d(0.5, 0.5, 0.0)).norm() < 1e-9);
            CHECK(result.modes[6].frequency > 1.0);
        }
    }
    SECTION("held: the shells are in the result")
    {
        hold(model, outline(grid), kAll);
        const auto result = checked(fem::core::runModal(model, {.count = 3}));
        CHECK(result.modes.size() == 3);
        CHECK(result.roles.front() == fem::core::ElementRole::Shell);
    }
}

TEST_CASE("REQ-035-08: the instants of a shell carry its forces", "[shell][solutions]")
{
    const Grid grid = fem::core::test::rectangle(4, 4, 1.0, 1.0);
    Model model = shellModel(grid, 0.3);
    hold(model, outline(grid), kAll);
    Model loads = model;
    loads.shellLoads.push_back({.elements = GroupRef{"plate"}, .value = {1.0, 0, 0}});
    loads.shellGradients.push_back({.elements = GroupRef{"plate"}, .alongNormal = 3.0});
    loads.shellEdgeLoads.push_back({.sides = {{.element = 6, .side = 1}}, .force = {0, 0, 2.0}});
    // A constant load from the equilibrium: nothing moves.
    fem::core::TransientOptions options;
    options.duration = 0.01;
    options.step = 0.001;
    options.outputEvery = 10;
    options.initial = fem::core::InitialState::Equilibrium;
    const auto result = checked(fem::core::runTransient(
        model, {{.loads = loads, .function = fem::core::TimeFunction{}}}, options));
    const StaticResult expected = checked(fem::core::runLinearStatic(loads));
    const StaticResult& last = result.frames.back().state;
    REQUIRE(last.shells.stress.size() == expected.shells.stress.size());
    const double scale = largest(expected.displacements);
    for (std::size_t n = 0; n < last.displacements.size(); ++n) {
        CHECK((last.displacements[n] - expected.displacements[n]).norm() < 1e-6 * scale);
    }
    for (std::size_t k = 0; k < last.shells.stress.size(); ++k) {
        CHECK(last.shells.stress[k].mxx ==
              Approx(expected.shells.stress[k].mxx).epsilon(1e-5).margin(1e-6));
    }
}

TEST_CASE("NFR-035-06: the same shells with one or more threads", "[shell][solutions]")
{
    const Grid grid = fem::core::test::rectangle(12, 12, 1.0, 1.0);
    Model model = shellModel(grid, 0.3);
    hold(model, outline(grid), kAll);
    model.shellLoads.push_back({.elements = GroupRef{"plate"}, .value = {1.0, 0, 0}});
    const StaticResult one = checked(fem::core::runLinearStatic(model, {.threads = 1}));
    const StaticResult many = checked(fem::core::runLinearStatic(model, {.threads = 4}));
    const double scale = largest(one.displacements);
    for (std::size_t n = 0; n < one.displacements.size(); ++n) {
        CHECK((one.displacements[n] - many.displacements[n]).norm() <= 1e-10 * scale);
    }
    CHECK(one.shellGroup == many.shellGroup);
    CHECK(one.shellFrames == many.shellFrames);
}
