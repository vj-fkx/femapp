// Feature 033 (REQ-033-09): the nodal masses (T03): their weight in the
// static analyses, the mass of the model and its centre, and what the
// validation says of them.

#include "beam_models.hpp"
#include "plane_models.hpp"

#include <fem/core/mass_matrix.hpp>
#include <fem/core/model.hpp>
#include <fem/core/stability_analysis.hpp>
#include <fem/core/static_analysis.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <limits>
#include <numbers>
#include <string>
#include <vector>

namespace {

using Catch::Approx;
using Eigen::Vector3d;
using fem::core::DofType;
using fem::core::ElementKind;
using fem::core::Model;
using fem::core::ModelIssue;
using fem::core::NodalMass;
using fem::core::NodeIds;
using fem::core::PlaneState;
namespace t = fem::core::test;

constexpr double kLength = 3.0;
constexpr double kGravity = 9.81;

// A cantilever along x of two elements, fixed at the node 1; the node 4 is
// of no bar.
Model cantilever(double density, ElementKind kind = ElementKind::Beam3D)
{
    Model model =
        t::beamModel({.nodes = {{0, 0, 0}, {kLength / 2.0, 0, 0}, {kLength, 0, 0}, {0, 5, 0}},
                      .bars = {{0, 1}, {1, 2}},
                      .lineGroups = {},
                      .pointGroups = {{"tip", {2}}}},
                     kind);
    model.materials.front().density = density;
    t::fixAll(model, {1}, kind);
    return model;
}

NodalMass massAt(std::vector<fem::core::ExternalId> nodes, double mass,
                 const Vector3d& inertia = Vector3d::Zero())
{
    return {.nodes = NodeIds{std::move(nodes)}, .mass = mass, .inertia = inertia};
}

std::vector<ModelIssue> issuesOf(NodalMass mass, ElementKind kind = ElementKind::Beam3D)
{
    Model model = cantilever(7850.0, kind);
    model.nodalMasses.push_back(std::move(mass));
    return fem::core::validate(model);
}

bool has(const std::vector<ModelIssue>& issues, const std::string& text, bool warning = false)
{
    return std::ranges::any_of(issues, [&](const ModelIssue& issue) {
        return issue.warning == warning && issue.message.find(text) != std::string::npos;
    });
}

} // namespace

TEST_CASE("REQ-033-09: the weight of a nodal mass on a cantilever", "[core][nodal_mass]")
{
    // A beam without mass (a density of zero, given) with a mass at its tip.
    constexpr double kMass = 120.0;
    Model model = cantilever(0.0);
    model.gravity = Vector3d(0.0, -kGravity, 0.0);
    model.nodalMasses.push_back({.nodes = fem::core::GroupRef{"tip"}, .mass = kMass});
    const fem::core::StaticResult result = t::solve(model);
    const double weight = kMass * kGravity;
    // The local y of a bar along x is the global z: bending in y takes Iy.
    const double drop = weight * kLength * kLength * kLength / (3.0 * t::kE * t::kIy);
    CHECK(result.displacements[2].y() == Approx(-drop).epsilon(1e-9));
    CHECK(result.reactions[0].y() == Approx(weight).epsilon(1e-10));
    CHECK(result.reactionMoments[0].z() == Approx(weight * kLength).epsilon(1e-10));
    CHECK((result.appliedForce - Vector3d(0.0, -weight, 0.0)).norm() <= 1e-10 * weight);

    // Without gravity a mass is no load.
    model.gravity.reset();
    model.nodalForces.push_back({.nodes = NodeIds{{3}}, .force = Vector3d(0.0, 0.0, 1.0)});
    CHECK(t::solve(model).appliedForce == Vector3d(0.0, 0.0, 1.0));
}

TEST_CASE("REQ-033-09: the weight adds to the one of the bars, at every node of the target",
          "[core][nodal_mass]")
{
    Model model = cantilever(7850.0);
    const Vector3d gravity(1.0, -2.0, -kGravity);
    model.gravity = gravity;
    const Vector3d alone = t::solve(model).appliedForce;
    model.nodalMasses.push_back(massAt({1, 3}, 50.0)); // one of them on the support
    model.nodalMasses.push_back(massAt({3}, 7.0));
    const fem::core::StaticResult result = t::solve(model);
    CHECK((result.appliedForce - alone - 107.0 * gravity).norm() <= 1e-9 * alone.norm());
    CHECK((result.reactions[0] + result.appliedForce).norm() <= 1e-8 * alone.norm());
}

TEST_CASE("REQ-033-09: the second order and the buckling take the weight of the masses",
          "[core][nodal_mass]")
{
    // Gravity along the bar, towards its base: a column with its mass on top.
    constexpr double kMass = 5000.0;
    Model model = cantilever(0.0);
    model.gravity = Vector3d(-kGravity, 0.0, 0.0);
    model.nodalForces.push_back({.nodes = NodeIds{{3}}, .force = Vector3d(0.0, 1000.0, 0.0)});
    Model asForce = model;
    model.nodalMasses.push_back(massAt({3}, kMass));
    asForce.gravity.reset();
    asForce.nodalForces.push_back(
        {.nodes = NodeIds{{3}}, .force = Vector3d(-kMass * kGravity, 0.0, 0.0)});

    const auto second = fem::core::runSecondOrderStatic(model);
    const auto expected = fem::core::runSecondOrderStatic(asForce);
    REQUIRE(second.has_value());
    REQUIRE(expected.has_value());
    CHECK(second->result.displacements[2].isApprox(expected->result.displacements[2], 1e-10));
    CHECK(second->result.displacements[2].y() > t::solve(asForce).displacements[2].y());

    model.nodalForces.clear();
    const auto buckling = fem::core::runLinearBuckling(model);
    REQUIRE(buckling.has_value());
    REQUIRE_FALSE(buckling->modes.empty());
    constexpr double kPi = std::numbers::pi;
    const double critical = kPi * kPi * t::kE * t::kIy / (4.0 * kLength * kLength);
    CHECK(buckling->modes.front().factor == Approx(critical / (kMass * kGravity)).epsilon(1e-3));
}

TEST_CASE("REQ-033-09: the mass and the centre with nodal masses", "[core][nodal_mass]")
{
    Model model = cantilever(7850.0);
    const double bars = 7850.0 * t::kArea * kLength;
    model.nodalMasses.push_back(massAt({3}, 100.0));
    const auto summary = fem::core::massSummary(model);
    REQUIRE(summary.has_value());
    CHECK(summary->mass == Approx(bars + 100.0).epsilon(1e-12));
    CHECK(summary->centre.x() ==
          Approx((bars * kLength / 2.0 + 100.0 * kLength) / (bars + 100.0)).epsilon(1e-12));

    // The nodal masses may be the only ones, with the densities given.
    model.materials.front().density = 0.0;
    model.nodalMasses.push_back(massAt({2}, 300.0));
    const auto only = fem::core::massSummary(model);
    REQUIRE(only.has_value());
    CHECK(only->mass == Approx(400.0).epsilon(1e-14));
    CHECK(only->centre.isApprox(Vector3d(0.625 * kLength, 0.0, 0.0), 1e-12));

    model.materials.front().density.reset();
    CHECK_FALSE(fem::core::massSummary(model).has_value());
    // An inertia alone is no mass.
    model.materials.front().density = 0.0;
    model.nodalMasses = {massAt({3}, 0.0, Vector3d(1.0, 0.0, 0.0))};
    const auto none = fem::core::massSummary(model);
    REQUIRE_FALSE(none.has_value());
    CHECK(none.error().message.find("no mass") != std::string::npos);
}

TEST_CASE("REQ-033-09: a nodal mass in the plane states is taken as given", "[core][nodal_mass]")
{
    // Per unit thickness in plane strain, of the whole turn when
    // axisymmetric: never scaled, as a nodal force.
    for (const PlaneState state : {PlaneState::PlaneStrain, PlaneState::Axisymmetric}) {
        CAPTURE(static_cast<int>(state));
        const t::Grid grid = t::rectangle(2, 2, 1.0, 1.0, 1.0);
        Model model = t::planeModel(t::buildMesh(grid.mesh), state, 2.0e11, 0.3);
        model.materials.front().density = 7850.0;
        const auto bare = fem::core::massSummary(model);
        REQUIRE(bare.has_value());
        std::vector<fem::core::ExternalId> base;
        for (int i = 0; i <= 2; ++i) {
            base.push_back(grid.mesh.nodeId(grid.node(i, 0)));
        }
        t::restrain(model, base, DofType::U);
        t::restrain(model, base, DofType::V);
        model.gravity = Vector3d(0.0, -kGravity, 0.0);
        const double before = t::solve(model).appliedForce.y();
        model.nodalMasses.push_back(massAt({grid.mesh.nodeId(grid.node(1, 2))}, 40.0));
        CHECK(t::solve(model).appliedForce.y() == Approx(before - 40.0 * kGravity).epsilon(1e-12));
        const auto summary = fem::core::massSummary(model);
        REQUIRE(summary.has_value());
        CHECK(summary->mass == Approx(bare->mass + 40.0).epsilon(1e-12));
        if (state == PlaneState::Axisymmetric) {
            CHECK(summary->centre.x() == 0.0);
        }
    }
}

TEST_CASE("REQ-033-09: the validation of the nodal masses", "[core][nodal_mass]")
{
    constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
    constexpr double kInfinity = std::numeric_limits<double>::infinity();
    CHECK(issuesOf(massAt({3}, 1.0, Vector3d(1.0, 2.0, 3.0))).empty());
    CHECK(issuesOf(massAt({3}, 0.0, Vector3d(1.0, 0.0, 0.0))).empty());

    CHECK(has(issuesOf(massAt({3}, -1.0)), "Nodal mass 1: the mass and the inertias"));
    CHECK(has(issuesOf(massAt({3}, 1.0, Vector3d(0.0, -1.0, 0.0))), "must not be negative"));
    CHECK(has(issuesOf(massAt({3}, kNan)), "must not be negative"));
    CHECK(has(issuesOf(massAt({3}, kInfinity)), "must not be negative"));
    CHECK(has(issuesOf(massAt({3}, 1.0, Vector3d(0.0, 0.0, kNan))), "must not be negative"));
    CHECK(has(issuesOf(massAt({3}, 0.0)), "not all zero"));
    CHECK(has(issuesOf(massAt({99}, 1.0)), "99"));
    CHECK(has(issuesOf(massAt({4}, 1.0)), "the node 4 is not connected"));
    CHECK(has(issuesOf({.nodes = fem::core::GroupRef{"nowhere"}, .mass = 1.0}), "nowhere"));

    // An inertia where the node does not rotate: a warning, the mass counts.
    const auto truss = issuesOf(massAt({2, 3}, 1.0, Vector3d(1.0, 0.0, 0.0)), ElementKind::Truss3D);
    CHECK(has(truss, "Nodal mass 1: an inertia has no effect at 2 nodes", true));
    CHECK_FALSE(has(truss, "Nodal mass")); // no error (the rotations held are one)
    const auto plane = ElementKind::Beam2D;
    CHECK(issuesOf(massAt({3}, 1.0, Vector3d(0.0, 0.0, 1.0)), plane).empty());
    CHECK(has(issuesOf(massAt({3}, 1.0, Vector3d(0.0, 1.0, 0.0)), plane), "at 1 node ", true));
}

TEST_CASE("REQ-033-09: a density of zero has a weight only with nodal masses", "[core][nodal_mass]")
{
    Model model = cantilever(0.0);
    model.gravity = Vector3d(0.0, -kGravity, 0.0);
    CHECK(has(fem::core::validate(model), "density must be given and positive"));
    model.nodalMasses.push_back(massAt({3}, 1.0));
    CHECK(fem::core::validate(model).empty());
    model.materials.front().density.reset();
    CHECK(has(fem::core::validate(model), "density must be given"));
}
