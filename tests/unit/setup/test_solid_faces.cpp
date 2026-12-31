#include "frame_document.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/core/run_control.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/geom/solid.hpp>
#include <fem/mesher/sweep_mesher.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/build.hpp>
#include <fem/setup/convert.hpp>
#include <fem/setup/editing.hpp>
#include <fem/setup/surface_groups.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <memory>
#include <numbers>
#include <set>
#include <string>
#include <utility>
#include <variant>
#include <vector>

// Feature 026, T11 (design §5.9, ADR 0025): REQ-026-20 to 25, 27. The items
// on solids, swept regions and their faces, built on a mesh and a map made by
// hand, without the mesher.

namespace {

namespace s = fem::setup;
namespace c = fem::core;
namespace m = fem::mesher;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::EntityShape;
using fem::geom::Vec3;
using fem::setup::test::added;
using s::IssueKind;
using Ids = std::set<c::ExternalId>;
using Strings = std::vector<std::string>;
using Pairs = std::vector<std::pair<c::ExternalId, int>>;

constexpr double kYoung = 1000.0;

EntityId add(Drawing& drawing, EntityShape shape)
{
    const EntityId id = drawing.nextId();
    DrawingEdit edit;
    edit.added.push_back(Entity{.id = id, .shape = std::move(shape)});
    drawing.apply(edit);
    return id;
}

void change(Drawing& drawing, EntityId id, EntityShape shape)
{
    DrawingEdit edit;
    edit.removed.push_back(*drawing.find(id));
    edit.added.push_back(Entity{.id = id, .shape = std::move(shape)});
    drawing.apply(edit);
}

void erase(Drawing& drawing, EntityId id)
{
    DrawingEdit edit;
    edit.removed.push_back(*drawing.find(id));
    drawing.apply(edit);
}

// The box [0, 2] x [0, 1] x [0, 1]: six faces.
fem::geom::SolidEntity box()
{
    auto made = fem::geom::makeBox({}, Vec3::Zero(), Vec3(2, 1, 1), 1e-9);
    REQUIRE(made.has_value());
    return *made;
}

// The rectangle [10, 11] x [0, 1], extruded by 1 along z when `swept`.
fem::geom::RegionEntity square(bool swept)
{
    fem::geom::RegionEntity region;
    const std::vector<Vec3> p{Vec3(10, 0, 0), Vec3(11, 0, 0), Vec3(11, 1, 0), Vec3(10, 1, 0)};
    fem::geom::RegionLoop loop;
    for (std::size_t k = 0; k < p.size(); ++k) {
        loop.push_back({.shape = fem::geom::LineEntity{.start = p[k], .end = p[(k + 1) % 4]},
                        .reversed = false});
    }
    region.loops.push_back(std::move(loop));
    if (swept) {
        region.mesh.sweep = fem::geom::RegionSweep{.kind = fem::geom::SweepKind::Extrusion,
                                                   .vector = Vec3(0, 0, 1)};
    }
    return region;
}

// The local face of a Hex8 with the local nodes `local`.
std::uint8_t hexFace(const std::set<int>& local)
{
    const auto faces = c::elementFaces(c::ElementFamily::Hexahedron);
    std::size_t f = 0;
    for (; f < faces.size(); ++f) {
        std::set<int> vertices;
        for (std::size_t k = 0; k < faces[f].vertexCount; ++k) {
            vertices.insert(faces[f].vertices.at(k));
        }
        if (vertices == local) {
            break;
        }
    }
    REQUIRE(f < faces.size());
    return static_cast<std::uint8_t>(f);
}

std::uint8_t low()
{
    return hexFace({0, 1, 2, 3});
}
std::uint8_t high()
{
    return hexFace({4, 5, 6, 7});
}
std::uint8_t left()
{
    return hexFace({0, 3, 7, 4});
}
std::uint8_t right()
{
    return hexFace({1, 2, 6, 5});
}

// The numbers given here to three of the six faces of the box.
constexpr int kX0 = 0;
constexpr int kX2 = 1;
constexpr int kTop = 5;

// A drawing with the box (a solid), the swept square and a line; `cells`
// Hex8 along the box and one on the square, and the map from one to the
// other. The nodes of the box: 1 + i + (n + 1) (j + 2 k); of the square,
// from 101. The elements of the box: 1 to n; of the square, 50.
struct Parts
{
    Drawing drawing;
    EntityId solid{};
    EntityId region{};
    EntityId line{};
    s::MeshContext mesh;
    s::Document document;
    s::ItemId loadCase{};

    Parts()
    {
        solid = add(drawing, box());
        region = add(drawing, square(true));
        line = add(drawing, fem::geom::LineEntity{.start = Vec3(0, 5, 0), .end = Vec3(1, 5, 0)});
        remesh(2, 1);
        added(document, s::addItem(document, s::MaterialItem{.id = {},
                                                             .data = {.name = "steel",
                                                                      .youngsModulus = kYoung,
                                                                      .poissonsRatio = 0.0},
                                                             .standard = {},
                                                             .grade = {},
                                                             .properties = {}}));
        loadCase =
            added(document,
                  s::addItem(document,
                             s::LoadCase{.id = {}, .name = "G", .standard = {}, .category = {}}));
    }

    void remesh(int cells, std::uint64_t generation)
    {
        c::MeshBuilder builder;
        m::LineMeshMap map;
        const auto addNodes = [&](c::ExternalId first, int n, double x0, double length,
                                  EntityId id) {
            for (int k = 0; k < 2; ++k) {
                for (int j = 0; j < 2; ++j) {
                    for (int i = 0; i <= n; ++i) {
                        REQUIRE(builder
                                    .addNode(first + i + (c::ExternalId{n + 1} * (j + (2 * k))),
                                             Vec3(x0 + (length * i / n), j, k))
                                    .has_value());
                        map.nodes.push_back({.entities = {id}, .vertex = {}});
                    }
                }
            }
        };
        const auto addHexes = [&](c::ExternalId firstElement, c::ExternalId firstNode, int n,
                                  EntityId id) {
            const c::ExternalId row = n + 1;
            for (int i = 0; i < n; ++i) {
                const c::ExternalId a = firstNode + i;
                const c::ExternalId b = a + (2 * row);
                const std::vector<c::ExternalId> v{a, a + 1, a + row + 1, a + row,
                                                   b, b + 1, b + row + 1, b + row};
                REQUIRE(builder.addElement(c::ElementType::Hex8, firstElement + i, v).has_value());
                map.elements.push_back({.entity = id, .segment = 0});
            }
        };
        addNodes(1, cells, 0.0, 2.0, solid);
        addNodes(101, 1, 10.0, 1.0, region);
        addHexes(1, 1, cells, solid);
        addHexes(50, 101, 1, region);
        std::vector<c::FaceRef> top;
        top.reserve(static_cast<std::size_t>(cells));
        for (int e = 0; e < cells; ++e) {
            top.push_back({.element = e, .face = high()});
        }
        map.solidFaces = {
            {.solid = solid, .face = kX0, .faces = {{.element = 0, .face = left()}}},
            {.solid = solid, .face = kX2, .faces = {{.element = cells - 1, .face = right()}}},
            {.solid = solid, .face = kTop, .faces = top},
            // The start, and the wall of the edge 1 (x = 11).
            {.solid = region, .face = 0, .faces = {{.element = cells, .face = low()}}},
            {.solid = region, .face = 3, .faces = {{.element = cells, .face = right()}}}};
        auto built = builder.build();
        REQUIRE(built.has_value());
        mesh.mesh = std::make_shared<const c::Mesh>(std::move(*built));
        setMap(std::move(map));
        mesh.generation = generation;
        mesh.drawingRevision = drawing.revision();
    }

    void setMap(m::LineMeshMap map)
    {
        mesh.map = std::make_shared<const m::LineMeshMap>(std::move(map));
    }

    s::ItemId put(s::Item item) { return added(document, s::assign(document, std::move(item))); }

    s::ItemId load(s::Targets targets, s::Action action)
    {
        return added(document, s::addItem(document, s::LoadItem{.id = {},
                                                                .loadCase = loadCase,
                                                                .targets = std::move(targets),
                                                                .action = std::move(action)}));
    }

    s::ItemId pressure(s::Targets targets, double p = 1.0)
    {
        return load(std::move(targets),
                    s::FaceLoad{.kind = c::FaceLoad::Kind::Pressure, .value = Vec3(p, 0, 0)});
    }

    s::ItemId material(s::Targets targets)
    {
        return put(s::SolidAssignmentItem{
            .id = {},
            .targets = std::move(targets),
            .data = {.elements = {}, .material = "steel", .hex = c::HexFormulation::Standard}});
    }

    s::ItemId support(s::Targets targets, std::initializer_list<std::size_t> dofs)
    {
        s::SupportItem item{.id = {}, .targets = std::move(targets), .held = {}};
        for (const std::size_t d : dofs) {
            item.held.at(d) = true;
        }
        return put(item);
    }

    s::ItemId spring(s::Targets targets, const Vec3& k)
    {
        return put(s::SpringItem{.id = {},
                                 .targets = std::move(targets),
                                 .axes = c::EdgeAxes::NormalTangent,
                                 .translational = k,
                                 .rotational = Vec3::Zero()});
    }

    [[nodiscard]] s::BuildResult build() const
    {
        return s::buildModel(document, drawing, mesh, {.item = loadCase});
    }
};

s::Targets whole(std::vector<EntityId> ids)
{
    s::Targets t;
    t.entities = std::move(ids);
    return t;
}

s::Targets faces(EntityId solid, std::initializer_list<int> numbers)
{
    s::Targets t;
    for (const int f : numbers) {
        t.solidFaces.push_back({.solid = solid, .face = f});
    }
    return t;
}

template <class Target>
Ids elementsOf(const Target& target)
{
    const auto& ids = std::get<c::ElementIds>(target).ids;
    return {ids.begin(), ids.end()};
}

template <class Target>
Ids nodesOf(const Target& target)
{
    const auto& ids = std::get<c::NodeIds>(target).ids;
    return {ids.begin(), ids.end()};
}

// (element, face) of each, sorted (repeated ones stay).
Pairs pairs(const std::vector<c::ElementFace>& of)
{
    Pairs out;
    for (const c::ElementFace& f : of) {
        out.emplace_back(f.element, f.face);
    }
    std::ranges::sort(out);
    return out;
}

std::string text(EntityId id)
{
    return std::to_string(static_cast<std::uint64_t>(id));
}

// The details of the issues of `kind` that `item` gives, all of `severity`.
Strings details(const std::vector<s::BuildIssue>& issues, IssueKind kind, s::ItemId item,
                s::Severity severity = s::Severity::Error)
{
    Strings out;
    for (const s::BuildIssue& i : issues) {
        if (i.kind == kind && i.item == item) {
            CHECK(i.severity == severity);
            out.push_back(i.detail);
        }
    }
    return out;
}

bool clean(const std::vector<s::BuildIssue>& issues)
{
    return std::ranges::none_of(
        issues, [](const s::BuildIssue& i) { return i.severity == s::Severity::Error; });
}

} // namespace

// REQ-026-20: the 3D elements of a solid and of a swept region.
TEST_CASE("volume items on solids and swept regions", "[setup][solid-faces]")
{
    Parts p;
    p.material(whole({p.solid, p.region}));
    p.load(whole({p.solid}), c::SolidInitialStrain{.elements = {}, .strain = {.xx = 1e-3}});
    p.load(whole({p.region}), c::TemperatureChange{.elements = {}, .deltaT = 20.0});
    p.load({}, s::SelfWeight{.acceleration = Vec3(0, 0, -10)});
    const s::BuildResult built = p.build();
    CHECK(built.issues.empty());
    REQUIRE(built.model.solidAssignments.size() == 1);
    CHECK(elementsOf(built.model.solidAssignments[0].elements) == Ids{1, 2, 50});
    REQUIRE(built.model.solidInitialStrains.size() == 1);
    CHECK(elementsOf(built.model.solidInitialStrains[0].elements) == Ids{1, 2});
    REQUIRE(built.model.temperatureChanges.size() == 1);
    CHECK(elementsOf(built.model.temperatureChanges[0].elements) == Ids{50});
    CHECK(built.model.inactive.ids.empty());

    // A support on the whole solid: all the nodes of its elements, even
    // when the map names no node of it.
    m::LineMeshMap map = *p.mesh.map;
    for (m::NodeOrigin& n : map.nodes) {
        n.entities.clear();
    }
    p.setMap(std::move(map));
    p.support(whole({p.solid}), {0});
    const s::BuildResult held = p.build();
    CHECK(held.issues.empty());
    REQUIRE(held.model.restraints.size() == 1);
    CHECK(nodesOf(held.model.restraints[0].nodes) == Ids{1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12});
}

// REQ-026-21, 22: loads and springs on the element faces; supports, forces
// and settlements on their corner nodes.
TEST_CASE("items on the faces of solids", "[setup][solid-faces]")
{
    Parts p;
    s::Targets both = faces(p.solid, {kTop, kX2});
    // The top of the element 2, picked too: once only.
    both.faces = {{.element = 2, .face = high()}};
    both.meshGeneration = p.mesh.generation;
    p.pressure(both, 5.0);
    p.load(faces(p.region, {0, 3}),
           s::FaceLoad{.kind = c::FaceLoad::Kind::Traction, .value = Vec3(1, 2, 3)});
    p.spring(faces(p.solid, {kX0}), Vec3(10, 1, 0));
    p.support(faces(p.solid, {kX0}), {2});
    p.load(faces(p.region, {3}), c::NodalForce{.nodes = {}, .force = Vec3(0, 0, -1)});
    const s::BuildResult built = p.build();
    CHECK(built.issues.empty());

    REQUIRE(built.model.faceLoads.size() == 2);
    Pairs pressed{{1, high()}, {2, high()}, {2, right()}};
    std::ranges::sort(pressed);
    CHECK(pairs(built.model.faceLoads[0].faces) == pressed);
    CHECK(built.model.faceLoads[0].value.x() == 5.0);
    Pairs pulled{{50, low()}, {50, right()}};
    std::ranges::sort(pulled);
    CHECK(pairs(built.model.faceLoads[1].faces) == pulled);
    CHECK(built.model.faceLoads[1].value == Vec3(1, 2, 3));

    REQUIRE(built.model.faceSprings.size() == 1);
    CHECK(built.model.nodalSprings.empty());
    CHECK(pairs(built.model.faceSprings[0].faces) == Pairs{{1, left()}});
    CHECK(built.model.faceSprings[0].axes == c::FaceAxes::NormalTangent);

    // x = 0: i = 0 of the four rows of three nodes.
    REQUIRE(built.model.restraints.size() == 1);
    CHECK(built.model.restraints[0].dof == c::DofType::W);
    CHECK(nodesOf(built.model.restraints[0].nodes) == Ids{1, 4, 7, 10});
    // x = 11: i = 1 of the four rows of two.
    REQUIRE(built.model.nodalForces.size() == 1);
    CHECK(nodesOf(built.model.nodalForces[0].nodes) == Ids{102, 104, 106, 108});

    // A settlement goes to the nodes held.
    p.load(faces(p.solid, {kX0}), s::Settlement{.dof = c::DofType::W, .value = -0.01});
    const s::BuildResult settled = p.build();
    CHECK(settled.issues.empty());
    REQUIRE(settled.model.restraints.size() == 1);
    CHECK(settled.model.restraints[0].value == -0.01);
    CHECK(nodesOf(settled.model.restraints[0].nodes) == Ids{1, 4, 7, 10});
}

// REQ-026-22: the same document on the solid meshed again, and calculated:
// a bar of length 2 pulled by t at x = 2, with nu = 0, stretches t L / E.
TEST_CASE("the faces hold on another mesh", "[setup][solid-faces]")
{
    Parts p;
    p.material(whole({p.solid, p.region}));
    s::Targets held = faces(p.solid, {kX0});
    held.entities = {p.region};
    p.support(held, {0, 1, 2});
    p.load(faces(p.solid, {kX2}),
           s::FaceLoad{.kind = c::FaceLoad::Kind::Traction, .value = Vec3(3, 0, 0)});
    std::uint64_t generation = 1;
    for (const int cells : {2, 1, 5}) {
        CAPTURE(cells);
        p.remesh(cells, ++generation);
        const s::CaseOutcome outcome =
            s::runCase(p.document, p.drawing, p.mesh, p.loadCase, c::RunControl{});
        CHECK(clean(outcome.issues));
        REQUIRE(outcome.result.has_value());
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): required above.
        const auto& r = std::get<c::StaticResult>(outcome.result->data);
        for (const int row : {0, 1, 2, 3}) {
            const auto n = p.mesh.mesh->findNode(1 + cells + ((cells + 1) * row));
            REQUIRE(n.has_value());
            // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
            CHECK(r.displacements[static_cast<std::size_t>(*n)].x() ==
                  Catch::Approx(3.0 * 2.0 / kYoung).epsilon(1e-10));
        }
    }
}

// REQ-026-24: which solid has no mesh, and why.
TEST_CASE("a solid without a mesh is refused by its name", "[setup][solid-faces]")
{
    Parts p;
    const s::ItemId material = p.material(whole({p.solid, p.region}));
    const s::ItemId support = p.support(faces(p.solid, {kX0, kX2}), {0});
    const s::ItemId load = p.pressure(faces(p.region, {3}));
    const s::ItemId other = p.support(whole({p.line}), {0});
    // As if the mesher had left both out, the solid with a reason (8).
    m::LineMeshMap map;
    map.elements.resize(p.mesh.map->elements.size());
    map.nodes.resize(p.mesh.map->nodes.size());
    map.solidsLeftOut = {{p.solid, m::SweepLeftOut::Inverted}};
    p.setMap(std::move(map));
    const auto issues = p.build().issues;
    CHECK(details(issues, IssueKind::SolidNotMeshed, material) ==
          Strings{text(p.solid) + ":8", text(p.region)});
    CHECK(details(issues, IssueKind::SolidNotMeshed, support) == Strings{text(p.solid) + ":8"});
    CHECK(details(issues, IssueKind::SolidNotMeshed, load) == Strings{text(p.region)});
    // A line, as before.
    CHECK(details(issues, IssueKind::EntityNotMeshed, other) == Strings{text(p.line)});
    CHECK(issues.size() == 5);

    // On a mesh without a map, as any entity.
    p.mesh.map.reset();
    p.mesh.drawingRevision.reset();
    const auto imported = p.build().issues;
    CHECK(details(imported, IssueKind::EntityNotMeshed, material) ==
          Strings{text(p.solid), text(p.region)});
    CHECK(details(imported, IssueKind::EntityNotMeshed, support) == Strings{text(p.solid)});
}

// REQ-026-23: a lost face, one that is not there, and a solid gone.
TEST_CASE("faces that are not there", "[setup][solid-faces]")
{
    Parts p;
    const auto state = [&](const s::Targets& t) { return s::targetState(t, p.drawing, p.mesh); };

    const s::ItemId lost = p.pressure(faces(p.solid, {s::kLostFace, kTop}));
    const s::ItemId past = p.pressure(faces(p.solid, {6}));
    const s::ItemId wall = p.pressure(faces(p.region, {5, 6}));
    const s::ItemId onLine = p.support(faces(p.line, {0}), {0});
    const s::BuildResult built = p.build();
    CHECK(details(built.issues, IssueKind::UnknownSolidFace, lost) == Strings{text(p.solid)});
    CHECK(details(built.issues, IssueKind::UnknownSolidFace, past) ==
          Strings{text(p.solid) + ":6"});
    CHECK(details(built.issues, IssueKind::UnknownSolidFace, onLine) ==
          Strings{text(p.line) + ":0"});
    // The four walls are 2 to 5; this map has no elements on 5.
    CHECK(details(built.issues, IssueKind::UnknownSolidFace, wall) ==
          Strings{text(p.region) + ":5", text(p.region) + ":6"});
    // The face still there is loaded.
    REQUIRE(built.model.faceLoads.size() == 1);
    CHECK(built.model.faceLoads[0].faces.size() == 2);

    CHECK(state(faces(p.solid, {0, 5})) == s::TargetState::Valid);
    CHECK(state(faces(p.solid, {6})) == s::TargetState::UnknownSolidFace);
    CHECK(state(faces(p.solid, {s::kLostFace})) == s::TargetState::UnknownSolidFace);
    CHECK(state(faces(p.region, {0, 1, 5})) == s::TargetState::Valid);
    CHECK(state(faces(p.region, {6})) == s::TargetState::UnknownSolidFace);

    // A part of a turn has a start and an end, a full turn has not.
    fem::geom::RegionEntity turned = square(false);
    turned.mesh.sweep = fem::geom::RegionSweep{.kind = fem::geom::SweepKind::Revolution,
                                               .axisDirection = Vec3::UnitY(),
                                               .angle = std::numbers::pi};
    change(p.drawing, p.region, turned);
    CHECK(state(faces(p.region, {0, 1, 2})) == s::TargetState::Valid);
    turned.mesh.sweep->angle = 2.0 * std::numbers::pi;
    change(p.drawing, p.region, turned);
    CHECK(state(faces(p.region, {0})) == s::TargetState::UnknownSolidFace);
    CHECK(state(faces(p.region, {1})) == s::TargetState::UnknownSolidFace);
    CHECK(state(faces(p.region, {2, 5})) == s::TargetState::Valid);
    // Without the sweep it has no faces.
    change(p.drawing, p.region, square(false));
    CHECK(state(faces(p.region, {2})) == s::TargetState::UnknownSolidFace);

    erase(p.drawing, p.solid);
    CHECK(state(faces(p.solid, {0})) == s::TargetState::MissingEntity);
    CHECK(details(p.build().issues, IssueKind::MissingEntity, lost) == Strings{text(p.solid)});
}

// REQ-026-25: the 2D items of a swept region have no effect, with a warning
// each, and come back without the sweep.
TEST_CASE("2D items on a swept region are ignored with a warning", "[setup][solid-faces]")
{
    Parts p;
    const s::ItemId plane = p.put(
        s::PlaneAssignmentItem{.id = {},
                               .targets = whole({p.region}),
                               .data = {.elements = {}, .material = "steel", .thickness = 0.1}});
    s::Targets edges;
    edges.regionEdges = {{.region = p.region, .loop = 0, .edge = 0},
                         {.region = p.region, .loop = 0, .edge = 2}};
    const s::ItemId support = p.support(edges, {0});
    const s::ItemId spring = p.spring(edges, Vec3(1, 1, 0));
    const s::ItemId edgeLoad = p.load(edges, s::EdgeLoad{.start = Eigen::Vector2d(1, 0)});
    const s::ItemId strain =
        p.load(whole({p.region}), c::PlaneInitialStrain{.elements = {}, .strain = {.xx = 1e-3}});
    p.material(whole({p.solid, p.region}));

    const s::BuildResult built = p.build();
    CHECK(clean(built.issues));
    CHECK(built.issues.size() == 5);
    for (const s::ItemId item : {plane, support, spring, edgeLoad, strain}) {
        CHECK(details(built.issues, IssueKind::IgnoredBySweep, item, s::Severity::Warning) ==
              Strings{text(p.region)});
    }
    CHECK(built.model.planeAssignments.empty());
    CHECK(built.model.planeInitialStrains.empty());
    CHECK(built.model.edgeLoads.empty());
    CHECK(built.model.edgeSprings.empty());
    CHECK(built.model.restraints.empty());

    // The sweep taken away: no longer ignored (the mesh here is the old one,
    // without nodes on the edges).
    change(p.drawing, p.region, square(false));
    const s::BuildResult back = p.build();
    CHECK(std::ranges::count(back.issues, IssueKind::IgnoredBySweep, &s::BuildIssue::kind) == 0);
    REQUIRE(back.model.planeAssignments.size() == 1);
    CHECK(elementsOf(back.model.planeAssignments[0].elements) == Ids{50});
    CHECK(details(back.issues, IssueKind::EntityNotMeshed, edgeLoad) ==
          Strings{text(p.region) + "/0/0", text(p.region) + "/0/2"});
}

// REQ-026-21, 22: assigning over some of the faces of an item takes only
// those out of it, whatever the mesh; the units of a spring on a face.
TEST_CASE("assigning over faces of solids, and their units", "[setup][solid-faces]")
{
    Parts p;
    const s::ItemId first = p.support(faces(p.solid, {kX0, kX2}), {0});
    s::Targets again = faces(p.solid, {kX2});
    again.meshGeneration = 9;
    p.support(again, {1});
    CHECK(std::get<s::SupportItem>(*p.document.find(first)).targets.solidFaces ==
          faces(p.solid, {kX0}).solidFaces);
    // The same number on another solid is another face.
    p.support(faces(p.region, {kX0}), {2});
    CHECK(p.document.find(first) != nullptr);
    p.support(faces(p.solid, {kX0}), {2});
    CHECK(p.document.find(first) == nullptr);

    // 1 kN/m^3 = 1e-6 N/mm^3.
    s::Item spring = s::SpringItem{.id = {},
                                   .targets = faces(p.solid, {kX0}),
                                   .axes = c::EdgeAxes::Global,
                                   .translational = Vec3(1, 0, 0),
                                   .rotational = Vec3::Zero()};
    s::convertItem(spring, s::UnitSystem::KilonewtonMetre, s::UnitSystem::NewtonMillimetre);
    CHECK(std::get<s::SpringItem>(spring).translational.x() == Catch::Approx(1e-6));
}

// REQ-026-27: one surface group per face with something assigned.
TEST_CASE("the surface groups of the faces assigned", "[setup][solid-faces]")
{
    Parts p;
    CHECK(s::assignedSurfaces(p.document, *p.mesh.map).empty());
    p.support(faces(p.region, {3}), {0});
    p.support(faces(p.solid, {kTop, kX2}), {1});
    p.pressure(faces(p.solid, {kTop, s::kLostFace, 4}));
    const std::vector<s::SurfaceGroup> groups = s::assignedSurfaces(p.document, *p.mesh.map);
    REQUIRE(groups.size() == 3);
    CHECK(groups[0].name == "entity " + text(p.solid) + " face 2");
    CHECK(groups[0].faces == std::vector<c::FaceRef>{{.element = 1, .face = right()}});
    CHECK(groups[1].name == "entity " + text(p.solid) + " face 6");
    CHECK(groups[1].faces ==
          std::vector<c::FaceRef>{{.element = 0, .face = high()}, {.element = 1, .face = high()}});
    CHECK(groups[2].name == "entity " + text(p.region) + " face 4");
    CHECK(groups[2].faces == std::vector<c::FaceRef>{{.element = 2, .face = right()}});
}
