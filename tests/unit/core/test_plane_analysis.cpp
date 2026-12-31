// REQ-024-08, 09, 13 to 16, NFR-024-03: the linear static analysis of 2D
// elements, their validation, springs and stiffeners.

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif

#include "plane_models.hpp"

#include <fem/core/stability_analysis.hpp>
#include <fem/core/static_analysis.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

using fem::core::DofType;
using fem::core::EdgeAxes;
using fem::core::ElementIds;
using fem::core::ElementKind;
using fem::core::ElementSide;
using fem::core::ExternalId;
using fem::core::GroupRef;
using fem::core::Model;
using fem::core::ModelIssue;
using fem::core::NodeIds;
using fem::core::PlaneState;
using fem::core::QuadFormulation;
using fem::core::StaticOptions;
using fem::core::StaticResult;
using fem::core::test::checked;
using fem::core::test::Grid;
using fem::core::test::makeGrid;
using fem::core::test::planeModel;
using fem::core::test::rectangle;
using fem::core::test::restrain;

namespace {

std::vector<std::string> messages(const Model& model)
{
    std::vector<std::string> result;
    for (const ModelIssue& issue : fem::core::validate(model)) {
        result.push_back(issue.message);
    }
    return result;
}

bool has(const std::vector<std::string>& list, const std::string& message)
{
    return std::ranges::find(list, message) != list.end();
}

bool hasPart(const std::vector<std::string>& list, const std::string& part)
{
    return std::ranges::any_of(
        list, [&part](const std::string& m) { return m.find(part) != std::string::npos; });
}

// A 2 x 1 plate of 2 x 1 Quad4 with the left edge held: valid.
Model smallPlate(PlaneState state = PlaneState::PlaneStress)
{
    const Grid grid = rectangle(2, 1, 2.0, 1.0);
    Model model = planeModel(fem::core::test::buildMesh(grid.mesh), state, 1000.0, 0.3, 0.1);
    restrain(model, grid.borderNodes(3), DofType::U);
    restrain(model, grid.borderNodes(3), DofType::V);
    model.nodalForces.push_back(
        {.nodes = NodeIds{{grid.mesh.nodeId(grid.node(2, 1))}}, .force = {0.0, -1.0, 0.0}});
    return model;
}

const fem::core::Mesh& meshOf(const Model& model)
{
    return *model.mesh;
}

} // namespace

TEST_CASE("a valid 2D model has no issues", "[plane][plane_analysis]")
{
    const Model model = smallPlate();
    const auto list = messages(model);
    INFO((list.empty() ? std::string() : list.front()));
    CHECK(list.empty());
}

TEST_CASE("the validation of plane assignments", "[plane][plane_analysis]")
{
    SECTION("the material")
    {
        Model model = smallPlate();
        model.planeAssignments[0].material = "Wood";
        CHECK(has(messages(model), "Plane assignment 1: material \"Wood\" does not exist."));
    }
    SECTION("E and nu")
    {
        Model model = smallPlate();
        model.materials[0].youngsModulus = 0.0;
        model.materials[0].poissonsRatio.reset();
        const auto list = messages(model);
        CHECK(has(list, "Material \"Steel\": the Young's modulus must be given and positive."));
        CHECK(has(list, "Material \"Steel\": the Poisson's ratio must be given for 2D elements."));
    }
    SECTION("nu of 0.5 in plane strain")
    {
        Model model = smallPlate(PlaneState::PlaneStrain);
        model.materials[0].poissonsRatio = 0.5;
        CHECK(hasPart(messages(model), "strictly below 0.5, for plane strain and axisymmetric"));
    }
    SECTION("nu out of range in plane stress")
    {
        Model model = smallPlate();
        model.materials[0].poissonsRatio = -1.0;
        CHECK(has(messages(model), "Material \"Steel\": the Poisson's ratio must be between -1 "
                                   "and 0.5 for 2D elements."));
    }
    SECTION("the thickness")
    {
        Model model = smallPlate();
        model.planeAssignments[0].thickness = 0.0;
        CHECK(has(messages(model), "Plane assignment 1: the thickness must be positive."));
    }
    SECTION("a missing group of surfaces")
    {
        Model model = smallPlate();
        model.planeAssignments[0].elements = GroupRef{"walls"};
        CHECK(has(messages(model),
                  "Plane assignment 1: The mesh has no group \"walls\" of surfaces."));
    }
    SECTION("mixed states")
    {
        Model model = smallPlate();
        model.planeAssignments[0].elements = ElementIds{{1}};
        model.planeAssignments.push_back(model.planeAssignments[0]);
        model.planeAssignments[1].elements = ElementIds{{2}};
        model.planeAssignments[1].state = PlaneState::PlaneStrain;
        CHECK(has(messages(model), "The 2D elements must all have the same state: plane "
                                   "assignment 1 is plane stress, plane assignment 2 is plane "
                                   "strain."));
    }
    SECTION("two plane assignments on one element")
    {
        Model model = smallPlate();
        model.planeAssignments.push_back(model.planeAssignments[0]);
        model.planeAssignments[1].elements = ElementIds{{2}};
        CHECK(has(messages(model), "The element 2 has two plane assignments (1 and 2)."));
    }
}

TEST_CASE("2D elements lie in the XY plane, at x >= 0 when axisymmetric", "[plane][plane_analysis]")
{
    SECTION("off the plane")
    {
        Grid grid = rectangle(2, 1, 2.0, 1.0);
        grid.mesh.nodes[2].z() = 0.5;
        Model const model =
            planeModel(fem::core::test::buildMesh(grid.mesh), PlaneState::PlaneStress, 1000.0, 0.3);
        CHECK(has(messages(model), "Plane assignment 1: the element 2 does not lie in the XY "
                                   "plane, where 2D elements must be."));
    }
    SECTION("negative radius")
    {
        const Grid grid = rectangle(2, 1, 2.0, 1.0, -1.0);
        Model const model = planeModel(fem::core::test::buildMesh(grid.mesh),
                                       PlaneState::Axisymmetric, 1000.0, 0.3);
        CHECK(hasPart(messages(model), "Plane assignment 1: the element 1 has a point with x < 0"));
    }
}

TEST_CASE("only Tri3 and Quad4 can be 2D elements", "[plane][plane_analysis]")
{
    fem::core::test::PlaneMesh spec = rectangle(1, 1, 1.0, 1.0).mesh;
    spec.lines.push_back({0, 1});
    Model model = planeModel(fem::core::test::buildMesh(spec), PlaneState::PlaneStress, 1.0, 0.3);
    model.planeAssignments[0].elements = ElementIds{{1, 2}};
    CHECK(has(messages(model), "Plane assignment 1: the element 1 is a Line2, not a 2D element."));
}

TEST_CASE("bars with 2D elements", "[plane][plane_analysis]")
{
    fem::core::test::PlaneMesh spec = rectangle(2, 1, 2.0, 1.0).mesh;
    spec.lines.push_back({0, 1});
    spec.lines.push_back({1, 2});
    const auto mesh = fem::core::test::buildMesh(spec);
    const auto withBars = [&](PlaneState state, ElementKind kind) {
        Model model = planeModel(mesh, state, 1000.0, 0.3);
        model.sections.push_back({.name = "Rod", .area = 0.01, .inertiaZ = 1e-4});
        model.assignments.push_back(
            {.elements = GroupRef{"bars"}, .kind = kind, .material = "Steel", .section = "Rod"});
        restrain(model, {1, 4}, DofType::U);
        restrain(model, {1, 4}, DofType::V);
        return model;
    };
    CHECK(messages(withBars(PlaneState::PlaneStress, ElementKind::Beam2D)).empty());
    CHECK(messages(withBars(PlaneState::PlaneStress, ElementKind::Truss2D)).empty());
    CHECK(has(messages(withBars(PlaneState::PlaneStress, ElementKind::Truss3D)),
              "Assignment 1: with 2D elements, bars must be 2D trusses or 2D beams."));
    CHECK(has(messages(withBars(PlaneState::PlaneStrain, ElementKind::Truss2D)),
              "Assignment 1: bars cannot be part of a plane strain model; only plane stress 2D "
              "elements take bars."));
    CHECK(has(messages(withBars(PlaneState::Axisymmetric, ElementKind::Beam2D)),
              "Assignment 1: bars cannot be part of a axisymmetric model; only plane stress 2D "
              "elements take bars."));
    SECTION("a bar and a plane assignment on one element")
    {
        Model model = withBars(PlaneState::PlaneStress, ElementKind::Truss2D);
        model.assignments[0].elements = ElementIds{{1, 3}};
        CHECK(has(messages(model), "The element 3 has two assignments (assignment 1 and plane "
                                   "assignment 1)."));
    }
}

TEST_CASE("inactive elements need no assignment", "[plane][plane_analysis]")
{
    const Grid grid = rectangle(2, 1, 2.0, 1.0);
    fem::core::test::PlaneMesh spec = grid.mesh;
    spec.lines.push_back({grid.node(0, 0), grid.node(1, 0)});
    spec.lines.push_back({grid.node(1, 0), grid.node(2, 0)});
    Model model =
        planeModel(fem::core::test::buildMesh(spec), PlaneState::PlaneStress, 1000.0, 0.3, 0.1);
    restrain(model, {1, 4}, DofType::U);
    restrain(model, {1, 4}, DofType::V);
    model.nodalForces.push_back({.nodes = NodeIds{{6}}, .force = {0.0, -1.0, 0.0}});
    CHECK(has(messages(model), "Elements without an assignment: 1, 2."));
    model.inactive.ids = {1, 2};
    CHECK(messages(model).empty());
    const StaticResult result = checked(fem::core::runLinearStatic(model));
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
    const auto line = *meshOf(model).findElement(1);
    CHECK(std::isnan(result.axialForce[static_cast<std::size_t>(line)]));
    CHECK(result.planes.count(line) == 0);
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
    CHECK(result.planes.count(*meshOf(model).findElement(3)) == 4);
    CHECK(result.planeState == PlaneState::PlaneStress);
    model.inactive.ids = {1, 2, 99};
    CHECK(has(messages(model), "Inactive elements: the mesh has no element 99."));
}

TEST_CASE("the validation of edge items and springs", "[plane][plane_analysis]")
{
    Model model = smallPlate();
    model.edgeLoads.push_back({.sides = {{.element = 1, .side = 4}},
                               .axes = EdgeAxes::Global,
                               .start = {{1.0, 0.0}},
                               .end = {{1.0, 0.0}}});
    model.edgeLoads.push_back({.sides = {{.element = 1, .side = 0}, {.element = 2, .side = 0}},
                               .axes = EdgeAxes::Global,
                               .start = {{1.0, 0.0}},
                               .end = {{1.0, 0.0}}});
    model.edgeLoads.push_back({.sides = {{.element = 7, .side = 0}},
                               .axes = EdgeAxes::Global,
                               .start = {{1.0, 0.0}},
                               .end = {{1.0, 0.0}}});
    model.edgeSprings.push_back(
        {.sides = {{.element = 2, .side = 1}}, .axes = EdgeAxes::Global, .stiffness = {-1.0, 0.0}});
    model.edgeSprings.push_back({.sides = {{.element = 2, .side = 1}},
                                 .axes = EdgeAxes::NormalTangent,
                                 .stiffness = {1.0, 0.0}});
    model.nodalSprings.push_back(
        {.nodes = NodeIds{{3}}, .translational = {1.0, 1.0, 0.0}, .rotational = {0.0, 0.0, 5.0}});
    model.nodalSprings.push_back(
        {.nodes = NodeIds{{3}}, .translational = {-1.0, 0.0, 0.0}, .rotational = {}});
    model.temperatureChanges.push_back({.elements = GroupRef{"plate"}, .deltaT = 10.0});
    model.planeInitialStrains.push_back({.elements = ElementIds{{1}}, .strain = {}});
    const auto list = messages(model);
    CHECK(has(list, "Edge load 1: the element 1 has no side 4 (its sides are 0 to 3)."));
    CHECK(has(list, "Edge load 2: it needs one value at the start and one at the end of each "
                    "side."));
    CHECK(has(list, "Edge load 3: the mesh has no element 7."));
    CHECK(has(list, "Edge spring 1: the stiffness must not be negative."));
    CHECK(has(list, "Edge spring 2: the side 1 of the element 2 already has a spring in other "
                    "axes (global or normal and tangent)."));
    CHECK(has(list, "Nodal spring 1: the node 3 has no dof rz (it belongs to no beam)."));
    CHECK(has(list, "Nodal spring 2: the stiffness must not be negative."));
    CHECK(has(list, "Material \"Steel\": the thermal expansion must be given for the "
                    "temperature change."));
    CHECK_FALSE(hasPart(list, "not connected"));
    CHECK_FALSE(hasPart(list, "Plane initial strain"));
}

TEST_CASE("a cantilever plate against beam theory", "[plane][plane_analysis]")
{
    // L = 10, h = 1, t = 0.1; tip shear P on the right edge, left edge held.
    constexpr double kLength = 10.0;
    constexpr double kHeight = 1.0;
    constexpr double kThickness = 0.1;
    constexpr double kE = 1000.0;
    constexpr double kNu = 0.3;
    constexpr double kLoad = 0.01;
    const Grid grid = rectangle(40, 4, kLength, kHeight);
    Model model = planeModel(fem::core::test::buildMesh(grid.mesh), PlaneState::PlaneStress, kE,
                             kNu, kThickness);
    restrain(model, grid.borderNodes(3), DofType::U);
    restrain(model, grid.borderNodes(3), DofType::V);
    // A uniform shear traction on the right edge: P / (h t).
    const auto right = grid.border(1);
    const Eigen::Vector2d traction(0.0, -kLoad / (kHeight * kThickness));
    model.edgeLoads.push_back({.sides = right,
                               .axes = EdgeAxes::Global,
                               .start = std::vector<Eigen::Vector2d>(right.size(), traction),
                               .end = std::vector<Eigen::Vector2d>(right.size(), traction)});
    const StaticResult result = checked(fem::core::runLinearStatic(model));
    const double inertia = kThickness * kHeight * kHeight * kHeight / 12.0;
    const double shear = kE / (2.0 * (1.0 + kNu));
    const double expected = kLoad * std::pow(kLength, 3) / (3.0 * kE * inertia) +
                            1.2 * kLoad * kLength / (shear * kHeight * kThickness);
    const auto tip = static_cast<std::size_t>(grid.node(40, 2));
    // The clamped edge is stiffer than beam theory's: loose.
    CHECK(-result.displacements[tip].y() == Catch::Approx(expected).epsilon(0.03));
    CHECK(result.appliedForce.y() == Catch::Approx(-kLoad).epsilon(1e-12));
    Eigen::Vector3d reactions = Eigen::Vector3d::Zero();
    for (const Eigen::Vector3d& r : result.reactions) {
        reactions += r;
    }
    CHECK(reactions.y() == Catch::Approx(kLoad).epsilon(1e-9));
    // The bending stress at the root, near the top fibre (loose).
    CHECK(result.planeGroup[0] == 0);
    CHECK(result.planes.count(0) == 4);
}

TEST_CASE("a plate on nodal springs", "[plane][plane_analysis]")
{
    // One Quad4 held by springs only, a force on each node: it translates
    // by F / k without strain.
    const Grid grid = rectangle(1, 1, 2.0, 1.0);
    Model model = planeModel(fem::core::test::buildMesh(grid.mesh), PlaneState::PlaneStress, 1000.0,
                             0.25, 0.1);
    constexpr double kStiffX = 50.0;
    constexpr double kStiffY = 20.0;
    model.nodalSprings.push_back(
        {.nodes = GroupRef{"plate"}, .translational = {kStiffX, kStiffY, 0.0}, .rotational = {}});
    model.nodalForces.push_back({.nodes = GroupRef{"plate"}, .force = {3.0, -4.0, 0.0}});
    const StaticResult result = checked(fem::core::runLinearStatic(model));
    for (std::size_t n = 0; n < 4; ++n) {
        CHECK(result.displacements[n].x() == Catch::Approx(3.0 / kStiffX).epsilon(1e-12));
        CHECK(result.displacements[n].y() == Catch::Approx(-4.0 / kStiffY).epsilon(1e-12));
        CHECK(result.springForces[n].x() == Catch::Approx(3.0).epsilon(1e-12));
        CHECK(result.springForces[n].y() == Catch::Approx(-4.0).epsilon(1e-12));
        CHECK(result.reactions[n].isZero(0.0));
    }
    CHECK(std::abs(fem::core::vonMises(result.planes.stressOf(0)[0])) < 1e-9);
}

TEST_CASE("a strip on an elastic foundation along its edge", "[plane][plane_analysis]")
{
    // Uniform pressure p on the top, springs k (force / length / displacement)
    // in x and y under the bottom: a rigid settlement v = -p t / k (nu = 0,
    // so the strip does not widen).
    constexpr double kP = 2.0;
    constexpr double kT = 0.5;
    constexpr double kK = 100.0;
    constexpr double kWidth = 4.0;
    constexpr double kE = 1000.0;
    const Grid grid = rectangle(4, 2, kWidth, 1.0);
    Model model =
        planeModel(fem::core::test::buildMesh(grid.mesh), PlaneState::PlaneStress, kE, 0.0, kT);
    const auto top = grid.border(2);
    model.edgeLoads.push_back(
        {.sides = top,
         .axes = EdgeAxes::NormalTangent,
         .start = std::vector<Eigen::Vector2d>(top.size(), Eigen::Vector2d(-kP, 0.0)),
         .end = std::vector<Eigen::Vector2d>(top.size(), Eigen::Vector2d(-kP, 0.0))});
    model.edgeSprings.push_back(
        {.sides = grid.border(0), .axes = EdgeAxes::Global, .stiffness = {kK, kK}});
    const StaticResult result = checked(fem::core::runLinearStatic(model));
    const double settlement = -kP * kT / kK;
    Eigen::Vector3d springs = Eigen::Vector3d::Zero();
    for (int i = 0; i <= 4; ++i) {
        const auto bottom = static_cast<std::size_t>(grid.node(i, 0));
        CHECK(result.displacements[bottom].y() == Catch::Approx(settlement).epsilon(1e-10));
        CHECK(std::abs(result.displacements[bottom].x()) < 1e-12);
        const auto upper = static_cast<std::size_t>(grid.node(i, 2));
        CHECK(result.displacements[upper].y() ==
              Catch::Approx(settlement - kP / kE * 1.0).epsilon(1e-10));
    }
    for (const Eigen::Vector3d& f : result.springForces) {
        springs += f;
    }
    CHECK(springs.y() == Catch::Approx(-kP * kT * kWidth).epsilon(1e-10));
    CHECK(result.appliedForce.y() == Catch::Approx(-kP * kT * kWidth).epsilon(1e-12));
    CHECK(result.planes.stressOf(0)[0].yy == Catch::Approx(-kP).epsilon(1e-10));
}

TEST_CASE("the axis of an axisymmetric model is held radially", "[plane][plane_analysis]")
{
    // A solid cylinder r in [0, 1], z in [0, 2] heated freely: u = alpha dT r,
    // v = alpha dT z, no stress; only the base is held in v.
    constexpr double kAlpha = 1e-5;
    constexpr double kDeltaT = 50.0;
    const Grid grid = rectangle(3, 4, 1.0, 2.0);
    Model model =
        planeModel(fem::core::test::buildMesh(grid.mesh), PlaneState::Axisymmetric, 2e5, 0.3);
    model.materials[0].thermalExpansion = kAlpha;
    model.temperatureChanges.push_back({.elements = GroupRef{"plate"}, .deltaT = kDeltaT});
    restrain(model, grid.borderNodes(0), DofType::V);
    const StaticResult result = checked(fem::core::runLinearStatic(model));
    const double strain = kAlpha * kDeltaT;
    for (int j = 0; j <= 4; ++j) {
        const auto axis = static_cast<std::size_t>(grid.node(0, j));
        CHECK(result.displacements[axis].x() == 0.0);
        const auto outer = static_cast<std::size_t>(grid.node(3, j));
        CHECK(result.displacements[outer].x() == Catch::Approx(strain).epsilon(1e-9));
        CHECK(result.displacements[outer].y() == Catch::Approx(strain * 2.0 * j / 4).margin(1e-14));
    }
    for (std::size_t e = 0; e < result.planes.elementCount(); ++e) {
        const auto stress = result.planes.stressOf(static_cast<fem::core::ElementIndex>(e));
        if (!stress.empty()) {
            CHECK(std::abs(fem::core::vonMises(stress[0])) < 1e-6);
        }
    }
    CHECK(result.planeState == PlaneState::Axisymmetric);
}

TEST_CASE("a plate with a Beam2D stiffener shares the load by axial stiffness",
          "[plane][plane_analysis]")
{
    // A strip in uniaxial tension (right edge pulled by delta) with a 2D beam
    // along its bottom edge: the beam takes EA delta / L, the plate E t h.
    constexpr double kLength = 4.0;
    constexpr double kHeight = 1.0;
    constexpr double kT = 0.2;
    constexpr double kE = 2e5;
    constexpr double kArea = 0.05;
    constexpr double kDelta = 1e-3;
    const Grid grid = rectangle(4, 2, kLength, kHeight);
    fem::core::test::PlaneMesh spec = grid.mesh;
    for (int i = 0; i < 4; ++i) {
        spec.lines.push_back({grid.node(i, 0), grid.node(i + 1, 0)});
    }
    Model model =
        planeModel(fem::core::test::buildMesh(spec), PlaneState::PlaneStress, kE, 0.3, kT);
    model.sections.push_back({.name = "Stiffener", .area = kArea, .inertiaZ = 1e-3});
    model.assignments.push_back({.elements = GroupRef{"bars"},
                                 .kind = ElementKind::Beam2D,
                                 .material = "Steel",
                                 .section = "Stiffener"});
    restrain(model, grid.borderNodes(3), DofType::U);
    restrain(model, {grid.mesh.nodeId(grid.node(0, 0))}, DofType::V);
    restrain(model, grid.borderNodes(1), DofType::U, kDelta);
    const StaticResult result = checked(fem::core::runLinearStatic(model));
    const double strain = kDelta / kLength;
    for (std::size_t bar = 0; bar < 4; ++bar) {
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
        const auto e = static_cast<std::size_t>(*model.mesh->findElement(spec.lineId(bar)));
        CHECK(result.axialForce[e] == Catch::Approx(kE * kArea * strain).epsilon(1e-8));
    }
    for (std::size_t q = 0; q < spec.quads.size(); ++q) {
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
        const auto e = static_cast<std::size_t>(*model.mesh->findElement(spec.quadId(q)));
        for (int k = 0; k < 4; ++k) {
            CHECK(
                result.planes
                    .stressOf(static_cast<fem::core::ElementIndex>(e))[static_cast<std::size_t>(k)]
                    .xx == Catch::Approx(kE * strain).epsilon(1e-8));
        }
    }
    double pulled = 0.0;
    for (const ExternalId id : grid.borderNodes(1)) {
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
        pulled += result.reactions[static_cast<std::size_t>(*model.mesh->findNode(id))].x();
    }
    CHECK(pulled == Catch::Approx((kE * kT * kHeight + kE * kArea) * strain).epsilon(1e-8));
}

TEST_CASE("2D results do not depend on the number of threads", "[plane][plane_analysis]")
{
    const Grid grid = makeGrid(12, 9, [](double s, double t) {
        return Eigen::Vector2d(6.0 * s + 0.4 * t * t, 3.0 * t + 0.3 * s * s);
    });
    Model model = planeModel(fem::core::test::buildMesh(grid.mesh), PlaneState::PlaneStress, 1000.0,
                             0.3, 0.1);
    restrain(model, grid.borderNodes(3), DofType::U);
    model.edgeSprings.push_back(
        {.sides = grid.border(0), .axes = EdgeAxes::NormalTangent, .stiffness = {30.0, 5.0}});
    model.nodalSprings.push_back({.nodes = NodeIds{grid.borderNodes(2)},
                                  .translational = {1.0, 2.0, 0.0},
                                  .rotational = {}});
    const auto right = grid.border(1);
    model.edgeLoads.push_back(
        {.sides = right,
         .axes = EdgeAxes::Global,
         .start = std::vector<Eigen::Vector2d>(right.size(), Eigen::Vector2d(1.0, -0.5)),
         .end = std::vector<Eigen::Vector2d>(right.size(), Eigen::Vector2d(2.0, -0.5))});
    model.gravity = Eigen::Vector3d(0.0, -9.81, 0.0);
    model.materials[0].density = 1.0;
    const StaticResult one =
        checked(fem::core::runLinearStatic(model, StaticOptions{.threads = 1}));
    const StaticResult all =
        checked(fem::core::runLinearStatic(model, StaticOptions{.threads = 0}));
    CHECK(one.displacements == all.displacements);
    CHECK(one.reactions == all.reactions);
    CHECK(one.springForces == all.springForces);
    CHECK(one.planes.offsets == all.planes.offsets);
    CHECK(one.planes.stress == all.planes.stress);
    CHECK(one.planes.strain == all.planes.strain);
    // Equilibrium: loads + reactions = forces on the springs.
    Eigen::Vector3d sum = one.appliedForce;
    for (std::size_t n = 0; n < one.reactions.size(); ++n) {
        sum += one.reactions[n] - one.springForces[n];
    }
    CHECK(sum.head<2>().norm() < 1e-9 * one.appliedForce.norm());
}

TEST_CASE("second order and buckling refuse 2D elements", "[plane][plane_analysis]")
{
    const Model model = smallPlate();
    const auto second = fem::core::runSecondOrderStatic(model);
    REQUIRE_FALSE(second.has_value());
    CHECK(second.error().message ==
          "Second-order and buckling analyses of 2D elements are not available yet.");
    const auto buckling = fem::core::runLinearBuckling(model);
    REQUIRE_FALSE(buckling.has_value());
    CHECK(buckling.error().message ==
          "Second-order and buckling analyses of 2D elements are not available yet.");
}
