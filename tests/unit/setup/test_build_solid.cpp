#include "frame_document.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/core/run_control.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/build.hpp>
#include <fem/setup/convert.hpp>
#include <fem/setup/editing.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <variant>
#include <vector>

// Feature 025, T08 (design §5.3): REQ-025-06 to 14, 17. The 3D items of the
// document built on an imported mesh: volume groups to solid assignments,
// surface groups and picked faces to element faces and their nodes, face
// loads and springs, the 2D and line elements inactive, and the solver.

namespace {

namespace s = fem::setup;
namespace c = fem::core;
using fem::geom::Drawing;
using fem::geom::Vec3;
using fem::setup::test::added;
using s::IssueKind;

// Two unit cubes along x (Hex8 101 and 102), node id 1 + i + 3 j + 6 k at
// (i, j, k). Groups: "body" (3D: both cubes), "left" (2D: the quad 201 on
// x = 0), "top" (2D: the quads 202, 203 on z = 1 and 204, which is no face)
// and the line 301, unassigned.
s::MeshContext twoCubes(std::uint64_t generation = 5)
{
    c::MeshBuilder builder;
    for (int k = 0; k < 2; ++k) {
        for (int j = 0; j < 2; ++j) {
            for (int i = 0; i < 3; ++i) {
                REQUIRE(builder.addNode(1 + i + (3 * j) + (6 * k), Vec3(i, j, k)).has_value());
            }
        }
    }
    const auto element = [&](c::ElementType type, c::ExternalId id,
                             std::vector<c::ExternalId> nodes) {
        const auto handle = builder.addElement(type, id, nodes);
        REQUIRE(handle.has_value());
        return *handle;
    };
    const auto h1 = element(c::ElementType::Hex8, 101, {1, 2, 5, 4, 7, 8, 11, 10});
    const auto h2 = element(c::ElementType::Hex8, 102, {2, 3, 6, 5, 8, 9, 12, 11});
    const auto left = element(c::ElementType::Quad4, 201, {1, 4, 10, 7});
    const auto top1 = element(c::ElementType::Quad4, 202, {7, 8, 11, 10});
    const auto top2 = element(c::ElementType::Quad4, 203, {8, 9, 12, 11});
    const auto skew = element(c::ElementType::Quad4, 204, {1, 2, 11, 10});
    element(c::ElementType::Line2, 301, {1, 2});
    REQUIRE(builder.addGroup("body", 3, {h1, h2}).has_value());
    REQUIRE(builder.addGroup("left", 2, {left}).has_value());
    REQUIRE(builder.addGroup("top", 2, {top1, top2, skew}).has_value());
    auto built = builder.build();
    REQUIRE(built.has_value());
    s::MeshContext mesh;
    mesh.mesh = std::make_shared<const c::Mesh>(std::move(*built));
    mesh.generation = generation; // imported: no map, no drawing revision
    return mesh;
}

s::Targets group(const std::string& name, int dimension)
{
    s::Targets t;
    t.groups.push_back({.name = name, .dimension = dimension});
    return t;
}

// The local face of a Hex8 whose vertices are the local nodes `local`.
int hexFace(const std::set<int>& local)
{
    const auto faces = c::elementFaces(c::ElementFamily::Hexahedron);
    int found = -1;
    for (std::size_t f = 0; f < faces.size(); ++f) {
        std::set<int> vertices;
        for (std::size_t k = 0; k < faces[f].vertexCount; ++k) {
            vertices.insert(faces[f].vertices.at(k));
        }
        if (vertices == local) {
            found = static_cast<int>(f);
            break;
        }
    }
    INFO("no such face");
    REQUIRE(found >= 0);
    return found;
}

// The node ids of a face of the mesh.
std::set<c::ExternalId> nodesOf(const c::Mesh& mesh, const c::ElementFace& face)
{
    const auto e = mesh.findElement(face.element);
    REQUIRE(e.has_value());
    std::set<c::ExternalId> out;
    for (const c::NodeIndex n :
         // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
         c::faceNodes(mesh, {.element = *e, .face = static_cast<std::uint8_t>(face.face)})) {
        out.insert(mesh.nodeId(n));
    }
    return out;
}

std::set<c::ExternalId> idsOf(const c::ElementIds& ids)
{
    return {ids.ids.begin(), ids.ids.end()};
}

bool has(const std::vector<s::BuildIssue>& issues, IssueKind kind, const std::string& detail = {},
         s::Severity severity = s::Severity::Error)
{
    return std::ranges::any_of(issues, [&](const s::BuildIssue& i) {
        return i.kind == kind && i.severity == severity && (detail.empty() || i.detail == detail);
    });
}

// A document with steel, the cubes made of it, and a load case.
struct Block
{
    s::MeshContext mesh = twoCubes();
    Drawing drawing;
    s::Document document;
    s::ItemId loadCase{};
    s::ItemId solid{};

    Block()
    {
        added(document, s::addItem(document, s::MaterialItem{.id = {},
                                                             .data = {.name = "steel",
                                                                      .youngsModulus = 2.0e8,
                                                                      .poissonsRatio = 0.3},
                                                             .standard = {},
                                                             .grade = {},
                                                             .properties = {}}));
        solid =
            added(document, s::assign(document, s::SolidAssignmentItem{
                                                    .id = {},
                                                    .targets = group("body", 3),
                                                    .data = {.elements = {},
                                                             .material = "steel",
                                                             .hex = c::HexFormulation::Standard}}));
        loadCase =
            added(document,
                  s::addItem(document,
                             s::LoadCase{.id = {}, .name = "G", .standard = {}, .category = {}}));
    }

    s::ItemId load(s::Targets targets, s::Action action)
    {
        return added(document, s::addItem(document, s::LoadItem{.id = {},
                                                                .loadCase = loadCase,
                                                                .targets = std::move(targets),
                                                                .action = std::move(action)}));
    }

    // The bottom (z = 0) held in u, v, w.
    void holdBottom()
    {
        s::SupportItem support{.id = {}, .targets = {}, .held = {}};
        support.targets.nodes = {1, 2, 3, 4, 5, 6};
        support.targets.meshGeneration = mesh.generation;
        support.held.at(0) = support.held.at(1) = support.held.at(2) = true;
        added(document, s::assign(document, support));
    }

    [[nodiscard]] s::BuildResult build(s::ItemId item) const
    {
        return s::buildModel(document, drawing, mesh, {.item = item});
    }
};

} // namespace

// AC-2: REQ-025-06, 07, 08 — volume groups assigned; the 2D and line
// elements without an assignment inactive, without an error.
TEST_CASE("solid assignments by group and the inactive elements", "[setup][solid]")
{
    Block b;
    const s::BuildResult built = b.build(b.loadCase);
    CHECK(std::ranges::none_of(
        built.issues, [](const s::BuildIssue& i) { return i.severity == s::Severity::Error; }));
    REQUIRE(built.model.solidAssignments.size() == 1);
    const c::SolidAssignment& a = built.model.solidAssignments.front();
    CHECK(idsOf(std::get<c::ElementIds>(a.elements)) == std::set<c::ExternalId>{101, 102});
    CHECK(a.material == "steel");
    CHECK(a.hex == c::HexFormulation::Standard);
    CHECK(idsOf(built.model.inactive) == std::set<c::ExternalId>{201, 202, 203, 204, 301});

    // An unknown material is refused; the core finds nothing else wrong.
    s::SolidAssignmentItem wrong = std::get<s::SolidAssignmentItem>(*b.document.find(b.solid));
    wrong.data.material = "wood";
    b.document.apply(*s::changeItem(b.document, wrong));
    CHECK(has(b.build(b.loadCase).issues, IssueKind::UnknownMaterial, "wood"));
}

// REQ-025-08: 3D elements without an assignment are a warning of the core,
// which does not keep the case from running.
TEST_CASE("unassigned 3D elements are a warning", "[setup][solid]")
{
    Block b;
    s::SolidAssignmentItem one = std::get<s::SolidAssignmentItem>(*b.document.find(b.solid));
    one.targets = {};
    one.targets.elements = {101};
    one.targets.meshGeneration = b.mesh.generation;
    b.document.apply(*s::changeItem(b.document, one));
    const auto issues = s::checkModel(b.document, b.drawing, b.mesh, {.item = b.loadCase});
    CHECK(std::ranges::any_of(issues, [](const s::BuildIssue& i) {
        return i.kind == IssueKind::Core && i.severity == s::Severity::Warning;
    }));
}

// AC-3: REQ-025-09, 10, 11 — a surface group matched to the faces of the
// cubes; its element that is no face is a warning; the value times the
// factor of the combination.
TEST_CASE("face loads on a surface group", "[setup][solid]")
{
    Block b;
    b.load(group("top", 2), s::FaceLoad{.kind = c::FaceLoad::Kind::Pressure,
                                        .value = Eigen::Vector3d(5.0, 0.0, 0.0)});
    const s::ItemId combination =
        added(b.document,
              s::addItem(b.document,
                         s::Combination{.id = {}, .name = "1.5 G", .terms = {{b.loadCase, 1.5}}}));
    const s::BuildResult built = b.build(combination);
    CHECK(has(built.issues, IssueKind::UnmatchedFaces, "1:top", s::Severity::Warning));
    REQUIRE(built.model.faceLoads.size() == 1);
    const c::FaceLoad& load = built.model.faceLoads.front();
    CHECK(load.kind == c::FaceLoad::Kind::Pressure);
    CHECK(load.value.x() == Catch::Approx(7.5));
    REQUIRE(load.faces.size() == 2);
    const c::Mesh& mesh = *b.mesh.mesh;
    CHECK(load.faces[0].element == 101);
    CHECK(nodesOf(mesh, load.faces[0]) == std::set<c::ExternalId>{7, 8, 10, 11});
    CHECK(load.faces[1].element == 102);
    CHECK(nodesOf(mesh, load.faces[1]) == std::set<c::ExternalId>{8, 9, 11, 12});

    // A traction on a picked face, and a missing group.
    s::Targets picked;
    picked.faces = {{.element = 102, .face = hexFace({1, 2, 6, 5})}}; // x = 2
    picked.meshGeneration = b.mesh.generation;
    picked.groups.push_back({.name = "gone", .dimension = 2});
    b.load(picked, s::FaceLoad{.kind = c::FaceLoad::Kind::Traction,
                               .value = Eigen::Vector3d(1.0, 2.0, 3.0)});
    const s::BuildResult both = b.build(b.loadCase);
    CHECK(has(both.issues, IssueKind::MissingGroup, "gone"));
    REQUIRE(both.model.faceLoads.size() == 2);
    const c::FaceLoad& traction = both.model.faceLoads[1];
    CHECK(traction.kind == c::FaceLoad::Kind::Traction);
    CHECK(traction.value == Eigen::Vector3d(1.0, 2.0, 3.0));
    REQUIRE(traction.faces.size() == 1);
    CHECK(nodesOf(mesh, traction.faces[0]) == std::set<c::ExternalId>{3, 6, 9, 12});
}

// AC-3: REQ-025-12, 14 — a support on picked faces holds their nodes;
// faces picked on another mesh are stale.
TEST_CASE("supports on picked faces and stale faces", "[setup][solid]")
{
    Block b;
    s::SupportItem support{.id = {}, .targets = {}, .held = {}};
    support.targets.faces = {{.element = 101, .face = hexFace({0, 3, 7, 4})}}; // x = 0
    support.targets.meshGeneration = b.mesh.generation;
    support.held.at(0) = true;
    const s::ItemId id = added(b.document, s::assign(b.document, support));
    const s::BuildResult built = b.build(b.loadCase);
    REQUIRE(built.model.restraints.size() == 1);
    CHECK(built.model.restraints.front().dof == c::DofType::U);
    CHECK(std::get<c::NodeIds>(built.model.restraints.front().nodes).ids ==
          std::vector<c::ExternalId>{1, 4, 7, 10});
    CHECK(s::targetState(support.targets, b.drawing, b.mesh) == s::TargetState::Valid);

    // A face that the element does not have.
    s::SupportItem bad = std::get<s::SupportItem>(*b.document.find(id));
    bad.targets.faces = {{.element = 101, .face = 6}, {.element = 999, .face = 0}};
    b.document.apply(*s::changeItem(b.document, bad));
    const auto issues = b.build(b.loadCase).issues;
    CHECK(has(issues, IssueKind::MissingElement, "101"));
    CHECK(has(issues, IssueKind::MissingElement, "999"));

    // A new mesh: the picked faces are stale.
    b.mesh = twoCubes(6);
    const s::BuildResult stale = b.build(b.loadCase);
    CHECK(has(stale.issues, IssueKind::StaleFaces));
    CHECK(stale.model.restraints.empty());
    CHECK(s::targetState(support.targets, b.drawing, b.mesh) == s::TargetState::StaleSelection);
}

// AC-3: REQ-025-13 — a spring on faces (picked or a surface group) is
// distributed on them; one on nodes stays nodal.
TEST_CASE("face springs and nodal springs", "[setup][solid]")
{
    Block b;
    added(b.document,
          s::assign(b.document, s::SpringItem{.id = {},
                                              .targets = group("left", 2),
                                              .axes = c::EdgeAxes::NormalTangent,
                                              .translational = Eigen::Vector3d(10.0, 1.0, 0.0),
                                              .rotational = Eigen::Vector3d::Zero()}));
    s::Targets nodes;
    nodes.nodes = {3};
    nodes.meshGeneration = b.mesh.generation;
    added(b.document,
          s::assign(b.document, s::SpringItem{.id = {},
                                              .targets = nodes,
                                              .axes = c::EdgeAxes::Global,
                                              .translational = Eigen::Vector3d(4.0, 5.0, 6.0),
                                              .rotational = Eigen::Vector3d::Zero()}));
    const s::BuildResult built = b.build(b.loadCase);
    REQUIRE(built.model.faceSprings.size() == 1);
    const c::FaceSpring& spring = built.model.faceSprings.front();
    CHECK(spring.axes == c::FaceAxes::NormalTangent);
    CHECK(spring.stiffness == Eigen::Vector3d(10.0, 1.0, 0.0));
    REQUIRE(spring.faces.size() == 1);
    CHECK(spring.faces[0] == c::ElementFace{.element = 101, .face = hexFace({0, 3, 7, 4})});
    REQUIRE(built.model.nodalSprings.size() == 1);
    CHECK(std::get<c::NodeIds>(built.model.nodalSprings.front().nodes).ids ==
          std::vector<c::ExternalId>{3});
}

// REQ-025-06, 11, 13: renaming a material, assigning over picked faces and
// the units of face loads and face springs.
TEST_CASE("editing and units of the 3D items", "[setup][solid]")
{
    Block b;
    auto steel = std::get<s::MaterialItem>(b.document.items().front());
    steel.data.name = "S355";
    b.document.apply(*s::changeItem(b.document, steel));
    CHECK(std::get<s::SolidAssignmentItem>(*b.document.find(b.solid)).data.material == "S355");
    const auto removed = s::removeItem(b.document, steel.id);
    REQUIRE_FALSE(removed.has_value());
    CHECK(removed.error().kind == s::EditRefusal::Kind::InUse);
    CHECK(s::duplicateItem(b.document, b.solid).error().kind == s::EditRefusal::Kind::Unsupported);

    // A spring on a face, then another on that face: the first goes.
    s::Targets face;
    face.faces = {{.element = 102, .face = 0}};
    face.meshGeneration = b.mesh.generation;
    const s::SpringItem spring{.id = {},
                               .targets = face,
                               .axes = c::EdgeAxes::Global,
                               .translational = Eigen::Vector3d(1.0, 2.0, 3.0),
                               .rotational = Eigen::Vector3d::Zero()};
    const s::ItemId first = added(b.document, s::assign(b.document, spring));
    added(b.document, s::assign(b.document, spring));
    CHECK(b.document.find(first) == nullptr);

    // kN/m^3 to N/mm^3, kN/m^2 to N/mm^2.
    s::Item item = spring;
    s::convertItem(item, s::UnitSystem::KilonewtonMetre, s::UnitSystem::NewtonMillimetre);
    CHECK(std::get<s::SpringItem>(item).translational.x() == Catch::Approx(1e-6));
    s::Item onGroup = s::SpringItem{.id = {},
                                    .targets = group("left", 2),
                                    .axes = c::EdgeAxes::Global,
                                    .translational = Eigen::Vector3d(1.0, 0.0, 0.0),
                                    .rotational = Eigen::Vector3d::Zero()};
    s::convertItem(onGroup, s::UnitSystem::KilonewtonMetre, s::UnitSystem::NewtonMillimetre);
    CHECK(std::get<s::SpringItem>(onGroup).translational.x() == Catch::Approx(1e-6));
    s::Item load = s::LoadItem{.id = {},
                               .loadCase = b.loadCase,
                               .targets = face,
                               .action = s::FaceLoad{.kind = c::FaceLoad::Kind::Pressure,
                                                     .value = Eigen::Vector3d(2.0, 0.0, 0.0)}};
    s::convertItem(load, s::UnitSystem::KilonewtonMetre, s::UnitSystem::NewtonMillimetre);
    CHECK(std::get<s::FaceLoad>(std::get<s::LoadItem>(load).action).value.x() ==
          Catch::Approx(2e-3));
}

// REQ-025-17: the solver of the settings reaches the core.
TEST_CASE("solver settings reach the analysis", "[setup][solid]")
{
    Block b;
    b.holdBottom();
    b.load(group("top", 2), s::FaceLoad{.kind = c::FaceLoad::Kind::Pressure,
                                        .value = Eigen::Vector3d(100.0, 0.0, 0.0)});
    const c::RunControl control;
    const auto run = [&](s::SolverChoice choice) {
        s::AnalysisSettings settings = b.document.analysis();
        settings.solver = choice;
        settings.solverTolerance = 1e-12;
        b.document.apply(s::changeAnalysis(b.document, settings));
        s::CaseOutcome outcome = s::runCase(b.document, b.drawing, b.mesh, b.loadCase, control);
        REQUIRE(outcome.result.has_value());
        CHECK(has(outcome.result->warnings, IssueKind::UnmatchedFaces, "1:top",
                  s::Severity::Warning));
        return std::get<c::StaticResult>(outcome.result->data);
    };
    const c::StaticResult direct = run(s::SolverChoice::Direct);
    const c::StaticResult iterative = run(s::SolverChoice::Iterative);
    CHECK_FALSE(direct.solver.iterative);
    CHECK(iterative.solver.iterative);
    CHECK_FALSE(run(s::SolverChoice::Auto).solver.iterative); // a small model
    // Pressure downward on the top: the top moves down, the same both ways.
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
    const auto top = static_cast<std::size_t>(*b.mesh.mesh->findNode(11));
    CHECK(direct.displacements[top].z() < 0.0);
    CHECK(iterative.displacements[top].z() ==
          Catch::Approx(direct.displacements[top].z()).epsilon(1e-6));
}
