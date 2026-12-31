// REQ-025-04, 05, 07, 08, 13, 15, 17, 19, 20, NFR-025-03: the linear static
// analysis of 3D elements, its validation, springs and the choice of solver.

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif

#include "solid_models.hpp"

#include <fem/core/stability_analysis.hpp>
#include <fem/core/static_analysis.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

using fem::core::DofType;
using fem::core::ElementFace;
using fem::core::ElementIds;
using fem::core::ElementKind;
using fem::core::ElementType;
using fem::core::ExternalId;
using fem::core::FaceAxes;
using fem::core::FaceLoad;
using fem::core::GroupRef;
using fem::core::Model;
using fem::core::ModelIssue;
using fem::core::NodeIds;
using fem::core::SolidTensor;
using fem::core::SolverKind;
using fem::core::StaticOptions;
using fem::core::StaticResult;
using fem::core::test::Box;
using fem::core::test::brick;
using fem::core::test::checked;
using fem::core::test::restrain;
using fem::core::test::solidModel;

namespace {

constexpr double kE = 200000.0;
constexpr double kNu = 0.3;

std::vector<std::string> messages(const Model& model)
{
    std::vector<std::string> result;
    for (const ModelIssue& issue : fem::core::validate(model)) {
        result.push_back(issue.message);
    }
    return result;
}

bool hasPart(const std::vector<std::string>& list, const std::string& part)
{
    return std::ranges::any_of(
        list, [&part](const std::string& m) { return m.find(part) != std::string::npos; });
}

std::string joined(const std::vector<std::string>& list)
{
    std::string text;
    for (const std::string& m : list) {
        text += m + "\n";
    }
    return text;
}

// A block [0, 2] x [0, 1] x [0, 1] of 2 x 2 x 2 Hex8 on three symmetry
// planes (u on x = 0, v on y = 0, w on z = 0) under a pressure p on x = 2:
// sigma_xx = -p, the rest 0 (REQ-025-11).
Model pressedBlock(const Box& box, double p)
{
    Model model = solidModel(fem::core::test::buildMesh(box.mesh), kE, kNu);
    restrain(model, box.sideNodes(5), DofType::U);
    restrain(model, box.sideNodes(2), DofType::V);
    restrain(model, box.sideNodes(0), DofType::W);
    model.faceLoads.push_back(
        {.faces = box.side(3), .kind = FaceLoad::Kind::Pressure, .value = {p, 0.0, 0.0}});
    return model;
}

void checkTensor(const SolidTensor& actual, const SolidTensor& expected, double scale)
{
    CHECK(std::abs(actual.xx - expected.xx) <= 1e-10 * scale);
    CHECK(std::abs(actual.yy - expected.yy) <= 1e-10 * scale);
    CHECK(std::abs(actual.zz - expected.zz) <= 1e-10 * scale);
    CHECK(std::abs(actual.xy - expected.xy) <= 1e-10 * scale);
    CHECK(std::abs(actual.yz - expected.yz) <= 1e-10 * scale);
    CHECK(std::abs(actual.zx - expected.zx) <= 1e-10 * scale);
}

// A cantilever 4 x 1 x 1 of 8 x 2 x 2 Hex8, clamped at x = 0, with a
// traction down on its end.
Model cantilever(const Box& box)
{
    Model model = solidModel(fem::core::test::buildMesh(box.mesh), kE, kNu);
    for (const DofType dof : {DofType::U, DofType::V, DofType::W}) {
        restrain(model, box.sideNodes(5), dof);
    }
    model.faceLoads.push_back(
        {.faces = box.side(3), .kind = FaceLoad::Kind::Traction, .value = {0.0, -10.0, 2.0}});
    return model;
}

double largestDifference(const StaticResult& a, const StaticResult& b, double& largest)
{
    double difference = 0.0;
    largest = 0.0;
    for (std::size_t n = 0; n < a.displacements.size(); ++n) {
        difference = std::max(difference, (a.displacements[n] - b.displacements[n]).norm());
        largest = std::max(largest, a.displacements[n].norm());
    }
    return difference;
}

} // namespace

TEST_CASE("a block under pressure has the exact uniform stress", "[solid][solid_analysis]")
{
    constexpr double kPressure = 50.0;
    const Box box = brick(2, 2, 2, 2.0, 1.0, 1.0);
    const Model model = pressedBlock(box, kPressure);
    const auto list = messages(model);
    INFO(joined(list));
    REQUIRE(list.empty());
    const StaticResult result = checked(fem::core::runLinearStatic(model));
    const fem::core::Mesh& mesh = *result.mesh;
    for (fem::core::NodeIndex n = 0; n < mesh.nodeCount(); ++n) {
        const Eigen::Vector3d x = mesh.nodeCoordinates(n);
        const Eigen::Vector3d exact(-kPressure * x.x() / kE, kNu * kPressure * x.y() / kE,
                                    kNu * kPressure * x.z() / kE);
        CHECK((result.displacements[static_cast<std::size_t>(n)] - exact).norm() <=
              1e-10 * kPressure / kE);
    }
    const SolidTensor stress{.xx = -kPressure};
    const SolidTensor strain{
        .xx = -kPressure / kE, .yy = kNu * kPressure / kE, .zz = kNu * kPressure / kE};
    REQUIRE(result.solids.elementCount() == static_cast<std::size_t>(mesh.elementCount()));
    for (std::size_t e = 0; e < result.solids.elementCount(); ++e) {
        const auto element = static_cast<fem::core::ElementIndex>(e);
        REQUIRE(result.solids.count(element) == 8);
        CHECK(result.solidGroup[e] == 0);
        checkTensor(result.solids.centroidOf(element), stress, kPressure);
        for (std::size_t k = 0; k < 8; ++k) {
            checkTensor(result.solids.stressOf(element)[k], stress, kPressure);
            checkTensor(result.solids.strainOf(element)[k], strain, kPressure / kE);
        }
    }
    // The reactions balance the pressure on the 1 x 1 face x = 2.
    CHECK(result.appliedForce.x() == Catch::Approx(-kPressure).epsilon(1e-12));
    Eigen::Vector3d reaction = Eigen::Vector3d::Zero();
    for (const Eigen::Vector3d& r : result.reactions) {
        reaction += r;
    }
    CHECK(reaction.x() == Catch::Approx(kPressure).epsilon(1e-10));
}

TEST_CASE("face springs are an elastic foundation", "[solid][solid_analysis]")
{
    // REQ-025-13: a 1 x 1 x 2 block on a normal spring k (force per area per
    // displacement) under a pressure p on its top: the base settles p / k,
    // the top p / k + p h / E.
    constexpr double kPressure = 10.0;
    constexpr double kStiffness = 1000.0;
    constexpr double kHeight = 2.0;
    const Box box = brick(2, 2, 2, 1.0, 1.0, kHeight);
    Model model = solidModel(fem::core::test::buildMesh(box.mesh), kE, kNu);
    restrain(model, box.sideNodes(5), DofType::U);
    restrain(model, box.sideNodes(2), DofType::V);
    model.faceLoads.push_back(
        {.faces = box.side(1), .kind = FaceLoad::Kind::Pressure, .value = {kPressure, 0.0, 0.0}});
    model.faceSprings.push_back({.faces = box.side(0),
                                 .axes = FaceAxes::NormalTangent,
                                 .stiffness = {kStiffness, 0.0, 0.0}});
    const StaticResult result = checked(fem::core::runLinearStatic(model));
    for (const ExternalId id : box.sideNodes(0)) {
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
        const auto n = static_cast<std::size_t>(*result.mesh->findNode(id));
        CHECK(result.displacements[n].z() == Catch::Approx(-kPressure / kStiffness).epsilon(1e-10));
    }
    for (const ExternalId id : box.sideNodes(1)) {
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
        const auto n = static_cast<std::size_t>(*result.mesh->findNode(id));
        CHECK(result.displacements[n].z() ==
              Catch::Approx(-kPressure / kStiffness - kPressure * kHeight / kE).epsilon(1e-10));
    }
    // The forces on the springs carry the load: k u per node, area-weighted.
    Eigen::Vector3d total = Eigen::Vector3d::Zero();
    for (const Eigen::Vector3d& f : result.springForces) {
        total += f;
    }
    CHECK(total.z() == Catch::Approx(-kPressure).epsilon(1e-10));
    CHECK(std::abs(total.x()) <= 1e-10 * kPressure);
    // A corner node takes a quarter of a face of 0.5 x 0.5: k u A / 4.
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
    const auto corner = static_cast<std::size_t>(*result.mesh->findNode(box.mesh.nodeId(0)));
    CHECK(result.springForces[corner].z() ==
          Catch::Approx(-kPressure * 0.25 * 0.25).epsilon(1e-10));
}

TEST_CASE("nodal springs hold 3D nodes", "[solid][solid_analysis]")
{
    // REQ-025-13: one Hex8 cube on four nodal springs kz under a pressure p:
    // each spring takes p / 4.
    constexpr double kPressure = 8.0;
    constexpr double kStiffness = 500.0;
    const Box box = brick(1, 1, 1, 1.0, 1.0, 1.0);
    Model model = solidModel(fem::core::test::buildMesh(box.mesh), kE, kNu);
    restrain(model, box.sideNodes(5), DofType::U);
    restrain(model, box.sideNodes(2), DofType::V);
    model.faceLoads.push_back(
        {.faces = box.side(1), .kind = FaceLoad::Kind::Pressure, .value = {kPressure, 0.0, 0.0}});
    model.nodalSprings.push_back({.nodes = NodeIds{box.sideNodes(0)},
                                  .translational = {0.0, 0.0, kStiffness},
                                  .rotational = Eigen::Vector3d::Zero()});
    const StaticResult result = checked(fem::core::runLinearStatic(model));
    for (const ExternalId id : box.sideNodes(0)) {
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
        const auto n = static_cast<std::size_t>(*result.mesh->findNode(id));
        CHECK(result.displacements[n].z() ==
              Catch::Approx(-kPressure / (4.0 * kStiffness)).epsilon(1e-10));
        CHECK(result.springForces[n].z() == Catch::Approx(-kPressure / 4.0).epsilon(1e-10));
    }
    for (const ExternalId id : box.sideNodes(1)) {
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
        const auto n = static_cast<std::size_t>(*result.mesh->findNode(id));
        CHECK(result.displacements[n].z() ==
              Catch::Approx(-kPressure / (4.0 * kStiffness) - kPressure / kE).epsilon(1e-10));
    }
}

TEST_CASE("the 2D and line elements of a 3D mesh are inactive", "[solid][solid_analysis]")
{
    // REQ-025-07: the quads on the top and a line take no part; their nodes
    // and groups still carry supports and loads.
    constexpr double kPressure = 50.0;
    Box box = brick(2, 2, 2, 2.0, 1.0, 1.0);
    for (int j = 0; j < 2; ++j) {
        for (int i = 0; i < 2; ++i) {
            box.mesh.quads.push_back({box.node(i, j, 2), box.node(i + 1, j, 2),
                                      box.node(i + 1, j + 1, 2), box.node(i, j + 1, 2)});
        }
    }
    box.mesh.lines.push_back({box.node(0, 0, 2), box.node(2, 0, 2)});
    Model model = pressedBlock(box, kPressure);
    const auto list = messages(model);
    INFO(joined(list));
    CHECK(list.empty());
    // A load on the nodes of the face group: none, it only resolves.
    model.nodalForces.push_back({.nodes = GroupRef{"faces"}, .force = {0.0, 0.0, 0.0}});
    const StaticResult result = checked(fem::core::runLinearStatic(model));
    const fem::core::Mesh& mesh = *result.mesh;
    for (fem::core::ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        const bool solid = fem::core::elementTypeInfo(mesh.elementType(e)).dimension == 3;
        CHECK((result.solids.count(e) > 0) == solid);
        if (solid) {
            CHECK(result.solids.centroidOf(e).xx == Catch::Approx(-kPressure).epsilon(1e-10));
        }
    }
    CHECK(std::isnan(result.axialForce[0]));
}

TEST_CASE("3D elements without an assignment are a warning", "[solid][solid_analysis]")
{
    // REQ-025-08: the count and a group as an example; they are left out.
    Box box = brick(2, 1, 1, 2.0, 1.0, 1.0);
    box.mesh.volumeGroups = {"solid", "spare"};
    box.mesh.solids[1].group = 1;
    Model model = solidModel(fem::core::test::buildMesh(box.mesh), kE, kNu);
    for (const DofType dof : {DofType::U, DofType::V, DofType::W}) {
        restrain(model, box.sideNodes(5), dof);
    }
    model.nodalForces.push_back(
        {.nodes = NodeIds{{box.mesh.nodeId(box.node(1, 1, 1))}}, .force = {0.0, 0.0, -1.0}});
    const auto issues = fem::core::validate(model);
    REQUIRE(issues.size() == 1);
    CHECK(issues[0].warning);
    CHECK(issues[0].message == "1 3D element has no solid assignment (for example in the group "
                               "\"spare\"): it is left out of the analysis.");
    const StaticResult result = checked(fem::core::runLinearStatic(model));
    CHECK(result.solids.count(0) == 8);
    CHECK(result.solids.count(1) == 0);
    CHECK(result.solidGroup[1] == -1);
}

TEST_CASE("the validation of solid models", "[solid][solid_analysis]")
{
    const Box box = brick(2, 2, 2, 2.0, 1.0, 1.0);
    SECTION("the material")
    {
        Model model = pressedBlock(box, 1.0);
        model.solidAssignments[0].material = "Wood";
        CHECK(hasPart(messages(model), "Solid assignment 1: material \"Wood\" does not exist."));
        CHECK_FALSE(fem::core::runLinearStatic(model));
    }
    SECTION("E and nu")
    {
        Model model = pressedBlock(box, 1.0);
        model.materials[0].youngsModulus = -1.0;
        model.materials[0].poissonsRatio = 0.5;
        const auto list = messages(model);
        CHECK(hasPart(list, "the Young's modulus must be given and positive."));
        CHECK(hasPart(list, "strictly below 0.5, for 3D elements"));
    }
    SECTION("quadratic 3D elements")
    {
        // REQ-028-09: the quadratic shapes pass the type check since feature
        // 028.
        fem::core::test::SolidMesh spec;
        const std::vector<Eigen::Vector3d> vertices = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
        spec.nodes = vertices;
        for (const auto& [a, b] :
             std::vector<std::pair<int, int>>{{0, 1}, {1, 2}, {2, 0}, {0, 3}, {2, 3}, {1, 3}}) {
            spec.nodes.emplace_back(0.5 * (vertices[static_cast<std::size_t>(a)] +
                                           vertices[static_cast<std::size_t>(b)]));
        }
        spec.solids.push_back(
            {.type = ElementType::Tet10, .nodes = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9}, .group = 0});
        const Model model = solidModel(fem::core::test::buildMesh(spec), kE, kNu);
        CHECK_FALSE(hasPart(messages(model), "are supported as 3D elements"));
    }
    SECTION("faces")
    {
        Model model = pressedBlock(box, 1.0);
        model.faceLoads.push_back({.faces = {{.element = 99, .face = 0}},
                                   .kind = FaceLoad::Kind::Pressure,
                                   .value = {1.0, 0.0, 0.0}});
        model.faceSprings.push_back({.faces = {{.element = box.mesh.solidId(0), .face = 6}},
                                     .axes = FaceAxes::Global,
                                     .stiffness = {-1.0, 0.0, 0.0}});
        const auto list = messages(model);
        CHECK(hasPart(list, "Face load 2: the mesh has no element 99."));
        CHECK(hasPart(list, "Face spring 1: the stiffness must not be negative."));
        CHECK(hasPart(list, "Face spring 1: the element 1 has no face 6 (its faces are 0 to 5)."));
    }
    SECTION("a plane assignment on the faces of a 3D mesh")
    {
        // REQ-025-07: refused, naming the group.
        Box faced = box;
        faced.mesh.quads.push_back(
            {faced.node(0, 0, 2), faced.node(1, 0, 2), faced.node(1, 1, 2), faced.node(0, 1, 2)});
        Model model = pressedBlock(faced, 1.0);
        model.planeAssignments.push_back({.elements = GroupRef{"faces"}, .material = "Steel"});
        CHECK(hasPart(messages(model), "Plane assignment 1: the group \"faces\" belongs to a mesh "
                                       "with 3D elements"));
        CHECK_FALSE(fem::core::runLinearStatic(model));
    }
    SECTION("a beam sharing a node with 3D elements")
    {
        // REQ-036-06: it turns freely there, with a warning; a truss does
        // not turn.
        Box framed = box;
        framed.mesh.nodes.emplace_back(3.0, 0.5, 0.5);
        const int outside = static_cast<int>(framed.mesh.nodes.size()) - 1;
        framed.mesh.lines.push_back({framed.node(2, 1, 1), outside});
        Model model = pressedBlock(framed, 1.0);
        model.sections.push_back(fem::core::Section{.name = "Rod",
                                                    .area = 0.01,
                                                    .inertiaY = 1e-5,
                                                    .inertiaZ = 1e-5,
                                                    .torsionConstant = 2e-5});
        model.assignments.push_back({.elements = GroupRef{"bars"},
                                     .kind = ElementKind::Beam3D,
                                     .material = "Steel",
                                     .section = "Rod"});
        const ExternalId joint = framed.mesh.nodeId(framed.node(2, 1, 1));
        CHECK(hasPart(messages(model), "shares the node " + std::to_string(joint) +
                                           " with 3D elements without a connection"));
        model.assignments[0].kind = ElementKind::Truss3D;
        for (const DofType dof : {DofType::U, DofType::V, DofType::W}) {
            restrain(model, {framed.mesh.nodeId(outside)}, dof);
        }
        const auto list = messages(model);
        INFO(joined(list));
        CHECK(list.empty());
        const StaticResult result = checked(fem::core::runLinearStatic(model));
        CHECK(std::isfinite(result.axialForce[0]));
    }
    SECTION("second order and buckling refuse 3D elements")
    {
        const Model model = pressedBlock(box, 1.0);
        const auto second = fem::core::runSecondOrderStatic(model);
        REQUIRE_FALSE(second);
        CHECK(second.error().message.find("3D elements") != std::string::npos);
        const auto buckling = fem::core::runLinearBuckling(model);
        REQUIRE_FALSE(buckling);
        CHECK(buckling.error().message.find("3D elements") != std::string::npos);
    }
}

TEST_CASE("the iterative and the direct solver agree", "[solid][solid_analysis]")
{
    // REQ-025-16, 17, NFR-025-03: the same displacements within 1e-6.
    const Box box = brick(8, 2, 2, 4.0, 1.0, 1.0);
    const Model model = cantilever(box);
    StaticOptions direct;
    direct.solver = SolverKind::Direct;
    StaticOptions iterative;
    iterative.solver = SolverKind::Iterative;
    iterative.tolerance = 1e-10;
    const StaticResult a = checked(fem::core::runLinearStatic(model, direct));
    const StaticResult b = checked(fem::core::runLinearStatic(model, iterative));
    double largest = 0.0;
    const double difference = largestDifference(a, b, largest);
    CHECK(largest > 0.0);
    CHECK(difference <= 1e-6 * largest);
    // REQ-025-20: the reports.
    CHECK_FALSE(a.solver.iterative);
    CHECK(b.solver.iterative);
    const std::int64_t free = 3 * 9 * 3 * 3 - 3 * 9; // the nodes off x = 0
    CHECK(a.solver.dofs == free);
    CHECK(b.solver.dofs == free);
    CHECK(a.solver.iterations == 0);
    CHECK(a.solver.residual < 1e-12);
    CHECK(b.solver.iterations > 0);
    CHECK(b.solver.residual <= 1e-10);
    for (const StaticResult* r : {&a, &b}) {
        CHECK(r->solver.assembly >= 0.0);
        CHECK(r->solver.factorization >= 0.0);
        CHECK(r->solver.solution >= 0.0);
        CHECK(r->solver.recovery >= 0.0);
        CHECK(r->solver.assembly + r->solver.solution > 0.0);
    }
    // REQ-025-17: Auto takes the direct solver below the threshold.
    const StaticResult automatic = checked(fem::core::runLinearStatic(model));
    CHECK_FALSE(automatic.solver.iterative);
    CHECK(automatic.solver.dofs < fem::core::kIterativeThreshold);
}

TEST_CASE("the iterative solver reports a mechanism", "[solid][solid_analysis]")
{
    // REQ-025-19: a block held only in x and y, loaded in z, has no stiffness
    // in w: the failure names a node and the iterative solver.
    const Box box = brick(2, 1, 1, 2.0, 1.0, 1.0);
    Model model = solidModel(fem::core::test::buildMesh(box.mesh), kE, kNu);
    restrain(model, box.sideNodes(5), DofType::U);
    restrain(model, box.sideNodes(5), DofType::V);
    model.faceLoads.push_back(
        {.faces = box.side(3), .kind = FaceLoad::Kind::Traction, .value = {0.0, 0.0, 1.0}});
    StaticOptions options;
    options.solver = SolverKind::Iterative;
    options.maxIterations = 500;
    const auto result = fem::core::runLinearStatic(model, options);
    REQUIRE_FALSE(result);
    INFO(result.error().message);
    const std::string& message = result.error().message;
    CHECK((message.starts_with("The model may be a mechanism near the node") ||
           message.starts_with("The iterative solver did not converge")));
}

TEST_CASE("the direct solution of 3D elements does not depend on the threads",
          "[solid][solid_analysis]")
{
    // NFR-025-03: the assembly is the same for any number of threads.
    const Box box = brick(6, 2, 2, 3.0, 1.0, 1.0);
    const Model model = cantilever(box);
    StaticOptions one;
    one.threads = 1;
    one.solver = SolverKind::Direct;
    StaticOptions many = one;
    many.threads = 4;
    const StaticResult a = checked(fem::core::runLinearStatic(model, one));
    const StaticResult b = checked(fem::core::runLinearStatic(model, many));
    REQUIRE(a.displacements.size() == b.displacements.size());
    for (std::size_t n = 0; n < a.displacements.size(); ++n) {
        CHECK(a.displacements[n] == b.displacements[n]);
    }
    CHECK(a.solids.centroidStress == b.solids.centroidStress);
}

TEST_CASE("temperature and initial strain of 3D elements", "[solid][solid_analysis]")
{
    // REQ-025-04: a free block (held on three symmetry planes) heated by dT
    // expands alpha dT without stress; an initial strain does the same.
    constexpr double kAlpha = 1.2e-5;
    constexpr double kDeltaT = 40.0;
    const Box box = brick(2, 2, 2, 2.0, 1.0, 1.0);
    Model model = solidModel(fem::core::test::buildMesh(box.mesh), kE, kNu);
    model.materials[0].thermalExpansion = kAlpha;
    restrain(model, box.sideNodes(5), DofType::U);
    restrain(model, box.sideNodes(2), DofType::V);
    restrain(model, box.sideNodes(0), DofType::W);
    SECTION("temperature")
    {
        model.temperatureChanges.push_back({.elements = GroupRef{"solid"}, .deltaT = kDeltaT});
        const StaticResult result = checked(fem::core::runLinearStatic(model));
        const auto corner =
            // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
            static_cast<std::size_t>(*result.mesh->findNode(box.mesh.nodeId(box.node(2, 2, 2))));
        CHECK(result.displacements[corner].x() ==
              Catch::Approx(2.0 * kAlpha * kDeltaT).epsilon(1e-10));
        CHECK(result.displacements[corner].z() == Catch::Approx(kAlpha * kDeltaT).epsilon(1e-10));
        CHECK(std::abs(result.solids.centroidOf(0).xx) <= 1e-8);
    }
    SECTION("initial strain")
    {
        model.solidInitialStrains.push_back(
            {.elements = GroupRef{"solid"}, .strain = SolidTensor{.xx = 1e-4}});
        const StaticResult result = checked(fem::core::runLinearStatic(model));
        const auto corner =
            // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
            static_cast<std::size_t>(*result.mesh->findNode(box.mesh.nodeId(box.node(2, 0, 0))));
        CHECK(result.displacements[corner].x() == Catch::Approx(2e-4).epsilon(1e-10));
    }
}

TEST_CASE("an inverted 3D element is named", "[solid][solid_analysis]")
{
    // REQ-025-05: a Jacobian determinant <= 0 stops the analysis, naming the
    // element.
    Box box = brick(2, 1, 1, 2.0, 1.0, 1.0);
    auto& nodes = box.mesh.solids[1].nodes;
    std::swap_ranges(nodes.begin(), nodes.begin() + 4, nodes.begin() + 4);
    Model model = solidModel(fem::core::test::buildMesh(box.mesh), kE, kNu);
    for (const DofType dof : {DofType::U, DofType::V, DofType::W}) {
        restrain(model, box.sideNodes(5), dof);
    }
    const auto result = fem::core::runLinearStatic(model);
    REQUIRE_FALSE(result);
    INFO(result.error().message);
    CHECK(result.error().message.starts_with("Element " + std::to_string(box.mesh.solidId(1))));
    CHECK(result.error().message.find("Jacobian") != std::string::npos);
}
