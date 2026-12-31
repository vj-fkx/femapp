#include "frame_document.hpp"

#include <fem/core/mesh_builder.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/solid_record.hpp>
#include <fem/geom/surface.hpp>
#include <fem/setup/build.hpp>
#include <fem/setup/editing.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

// Feature 027, T14 (design §5.9): REQ-027-28. The elements of surfaces and of
// solids meshed as surfaces take no part in the analysis, and the items on
// them are refused; the mesh and its map are made by hand.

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

EntityId add(Drawing& drawing, EntityShape shape)
{
    const EntityId id = drawing.nextId();
    DrawingEdit edit;
    edit.added.push_back(Entity{.id = id, .shape = std::move(shape)});
    drawing.apply(edit);
    return id;
}

fem::geom::SolidEntity box(const Vec3& corner)
{
    auto made = fem::geom::makeBox({}, corner, Vec3(1, 1, 1), 1e-9);
    REQUIRE(made.has_value());
    return *made;
}

// A box without its last face, as a surface: the record of the box made into
// one open shell (the creation commands are not needed here).
fem::geom::SurfaceEntity openBox()
{
    const auto record = fem::geom::solidRecord(box(Vec3(5, 0, 0)));
    REQUIRE(record.has_value());
    fem::geom::SolidRecord open = *record;
    const std::vector<std::int32_t>& shells = record->shells;
    // The orientation of the solid, then the shell: orientation, closed, the
    // face count and the (face, orientation) pairs.
    REQUIRE(shells.size() == 4 + (2 * static_cast<std::size_t>(shells[3])));
    const std::int32_t faces = shells[3] - 1;
    open.shells = {shells[1], 0, 0, faces};
    open.shells.insert(open.shells.end(), shells.begin() + 4,
                       shells.begin() + 4 + (std::ptrdiff_t{2} * faces));
    auto surface = fem::geom::surfaceFromRecord(open);
    REQUIRE(surface.has_value());
    return *surface;
}

std::string text(EntityId id)
{
    return std::to_string(static_cast<std::uint64_t>(id));
}

// The details of the issues of `kind` that `item` gives, all of `severity`.
Strings details(const std::vector<s::BuildIssue>& issues, IssueKind kind,
                std::optional<s::ItemId> item, s::Severity severity)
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

bool noErrors(const std::vector<s::BuildIssue>& issues)
{
    for (const s::BuildIssue& i : issues) {
        if (i.severity == s::Severity::Error) {
            UNSCOPED_INFO(i.detail);
        }
    }
    return std::ranges::none_of(
        issues, [](const s::BuildIssue& i) { return i.severity == s::Severity::Error; });
}

// The origins of the elements by id, in the order of the mesh (by type).
std::vector<m::ElementOrigin> originsOf(const c::Mesh& mesh,
                                        const std::map<c::ExternalId, EntityId>& entities)
{
    std::vector<m::ElementOrigin> out;
    out.reserve(static_cast<std::size_t>(mesh.elementCount()));
    for (c::ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        out.push_back({.entity = entities.at(mesh.elementId(e)), .segment = 0});
    }
    return out;
}

Ids inactiveOf(const s::BuildResult& built)
{
    const auto& ids = built.model.inactive.ids;
    CHECK(Ids(ids.begin(), ids.end()).size() == ids.size()); // each once
    return {ids.begin(), ids.end()};
}

// A box (a solid, one Hex8: element 1, nodes 1 to 8), a surface (a Quad4 and
// a Tri3 on the top of the box: elements 2 and 3, with the group "entity
// <id>") and a solid meshed as a surface (a Quad4 below the box: element 4).
struct Parts
{
    Drawing drawing;
    EntityId solid{};
    EntityId surface{};
    EntityId shellSolid{};
    s::MeshContext mesh;
    s::Document document;
    s::ItemId loadCase{};

    Parts()
    {
        solid = add(drawing, box(Vec3::Zero()));
        surface = add(drawing, openBox());
        fem::geom::SolidEntity meshedAsSurface = box(Vec3(0, 0, -1));
        meshedAsSurface.mesh.kind = fem::geom::SolidMeshKind::Surface;
        shellSolid = add(drawing, meshedAsSurface);

        c::MeshBuilder builder;
        m::LineMeshMap map;
        std::map<c::ExternalId, EntityId> origins;
        const std::vector<Vec3> points{Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0), Vec3(0, 1, 0),
                                       Vec3(0, 0, 1), Vec3(1, 0, 1), Vec3(1, 1, 1), Vec3(0, 1, 1),
                                       Vec3(0, 0, 2), Vec3(1, 0, 2)};
        for (std::size_t k = 0; k < points.size(); ++k) {
            REQUIRE(builder.addNode(static_cast<c::ExternalId>(k + 1), points[k]).has_value());
            map.nodes.push_back({.entities = {solid}, .vertex = {}});
        }
        const auto element = [&](c::ElementType type, c::ExternalId id,
                                 const std::vector<c::ExternalId>& nodes, EntityId of) {
            auto handle = builder.addElement(type, id, nodes);
            REQUIRE(handle.has_value());
            origins[id] = of;
            return *handle;
        };
        element(c::ElementType::Hex8, 1, {1, 2, 3, 4, 5, 6, 7, 8}, solid);
        const auto quad = element(c::ElementType::Quad4, 2, {5, 6, 10, 9}, surface);
        const auto tri = element(c::ElementType::Tri3, 3, {5, 9, 8}, surface);
        element(c::ElementType::Quad4, 4, {1, 2, 3, 4}, shellSolid);
        REQUIRE(builder.addGroup("entity " + text(surface), 2, {quad, tri}).has_value());
        auto built = builder.build();
        REQUIRE(built.has_value());
        mesh.mesh = std::make_shared<const c::Mesh>(std::move(*built));
        map.elements = originsOf(*mesh.mesh, origins);
        mesh.map = std::make_shared<const m::LineMeshMap>(std::move(map));
        mesh.generation = 1;
        mesh.drawingRevision = drawing.revision();

        added(document, s::addItem(document, s::MaterialItem{.id = {},
                                                             .data = {.name = "steel",
                                                                      .youngsModulus = 1000.0,
                                                                      .poissonsRatio = 0.0},
                                                             .standard = {},
                                                             .grade = {},
                                                             .properties = {}}));
        loadCase =
            added(document,
                  s::addItem(document,
                             s::LoadCase{.id = {}, .name = "G", .standard = {}, .category = {}}));
    }

    s::ItemId material(s::Targets targets)
    {
        return added(document,
                     s::assign(document, s::SolidAssignmentItem{
                                             .id = {},
                                             .targets = std::move(targets),
                                             .data = {.elements = {},
                                                      .material = "steel",
                                                      .hex = c::HexFormulation::Standard}}));
    }

    s::ItemId support(s::Targets targets)
    {
        s::SupportItem item{.id = {}, .targets = std::move(targets), .held = {}};
        item.held.at(0) = true;
        return added(document, s::assign(document, item));
    }

    s::ItemId pressure(s::Targets targets)
    {
        return added(document,
                     s::addItem(document, s::LoadItem{.id = {},
                                                      .loadCase = loadCase,
                                                      .targets = std::move(targets),
                                                      .action = s::FaceLoad{
                                                          .kind = c::FaceLoad::Kind::Pressure,
                                                          .value = Vec3(1, 0, 0)}}));
    }

    [[nodiscard]] s::BuildResult build() const
    {
        return s::buildModel(document, drawing, mesh, {.item = loadCase});
    }

    [[nodiscard]] std::vector<s::BuildIssue> check() const
    {
        return s::checkModel(document, drawing, mesh, {.item = loadCase});
    }
};

s::Targets whole(std::vector<EntityId> ids)
{
    s::Targets t;
    t.entities = std::move(ids);
    return t;
}

s::Targets face(EntityId of, int number)
{
    s::Targets t;
    t.solidFaces.push_back({.solid = of, .face = number});
    return t;
}

} // namespace

TEST_CASE("REQ-027-28: the elements of surfaces are inactive in a mesh with 3D elements",
          "[setup][build][surface]")
{
    Parts p;
    p.material(whole({p.solid}));
    const s::BuildResult built = p.build();
    CHECK(inactiveOf(built) == Ids{2, 3, 4});
    CHECK(details(built.issues, IssueKind::IgnoredSurfaces, std::nullopt, s::Severity::Warning) ==
          Strings{"3"});
    // The core takes them as inactive, with no assignment wanted.
    CHECK(noErrors(p.check()));
}

TEST_CASE("REQ-027-28: the elements of surfaces are inactive in a mesh of lines and surfaces",
          "[setup][build][surface]")
{
    s::test::Frame f;
    s::test::drawFrame(f);
    s::test::Setup setup;
    s::test::prepare(setup, f);
    const s::MeshContext lines = s::test::meshOf(f.drawing);
    const EntityId surface = add(f.drawing, openBox());

    // The mesh of the frame, and two elements of the surface away from it.
    const c::Mesh& frame = *lines.mesh;
    c::MeshBuilder builder;
    c::ExternalId lastNode = 0;
    for (c::NodeIndex n = 0; n < frame.nodeCount(); ++n) {
        REQUIRE(builder.addNode(frame.nodeId(n), frame.nodeCoordinates(n)).has_value());
        lastNode = std::max(lastNode, frame.nodeId(n));
    }
    const std::vector<Vec3> points{Vec3(20, 0, 0), Vec3(21, 0, 0), Vec3(21, 1, 0), Vec3(20, 1, 0)};
    m::LineMeshMap map = *lines.map;
    for (std::size_t k = 0; k < points.size(); ++k) {
        REQUIRE(
            builder.addNode(lastNode + 1 + static_cast<c::ExternalId>(k), points[k]).has_value());
        map.nodes.push_back({.entities = {surface}, .vertex = {}});
    }
    c::ExternalId lastElement = 0;
    std::map<c::ExternalId, EntityId> origins;
    for (c::ElementIndex e = 0; e < frame.elementCount(); ++e) {
        origins[frame.elementId(e)] = lines.map->elements[static_cast<std::size_t>(e)].entity;
        std::vector<c::ExternalId> nodes;
        for (const c::NodeIndex n : frame.elementNodes(e)) {
            nodes.push_back(frame.nodeId(n));
        }
        REQUIRE(builder.addElement(frame.elementType(e), frame.elementId(e), nodes).has_value());
        lastElement = std::max(lastElement, frame.elementId(e));
    }
    const c::ExternalId quad = lastElement + 1;
    const c::ExternalId tri = lastElement + 2;
    REQUIRE(builder
                .addElement(c::ElementType::Quad4, quad,
                            std::vector<c::ExternalId>{lastNode + 1, lastNode + 2, lastNode + 3,
                                                       lastNode + 4})
                .has_value());
    REQUIRE(builder
                .addElement(c::ElementType::Tri3, tri,
                            std::vector<c::ExternalId>{lastNode + 1, lastNode + 3, lastNode + 4})
                .has_value());
    origins[quad] = surface;
    origins[tri] = surface;
    auto built = builder.build();
    REQUIRE(built.has_value());
    s::MeshContext context;
    context.mesh = std::make_shared<const c::Mesh>(std::move(*built));
    map.elements = originsOf(*context.mesh, origins);
    context.map = std::make_shared<const m::LineMeshMap>(std::move(map));
    context.generation = 1;
    context.drawingRevision = f.drawing.revision();

    const s::LoadSelection load{.item = setup.loadCase};
    const s::BuildResult result = s::buildModel(setup.document, f.drawing, context, load);
    CHECK(inactiveOf(result) == Ids{quad, tri});
    CHECK(details(result.issues, IssueKind::IgnoredSurfaces, std::nullopt, s::Severity::Warning) ==
          Strings{"2"});
    // Without them inactive, the core would find them without an assignment.
    CHECK(noErrors(s::checkModel(setup.document, f.drawing, context, load)));
}

TEST_CASE("REQ-027-28: the items on surfaces are refused with a warning", "[setup][build][surface]")
{
    Parts p;
    p.material(whole({p.solid}));
    const s::ItemId onEntity = p.material(whole({p.surface}));
    s::Targets group;
    group.groups.push_back({.name = "entity " + text(p.surface), .dimension = 2});
    const s::ItemId onGroup = p.material(group);
    s::Targets picked;
    picked.elements = {1, 3};
    picked.meshGeneration = 1;
    const s::ItemId onPicked = p.material(picked);
    const s::ItemId held = p.support(whole({p.surface}));
    const s::ItemId pressed = p.pressure(face(p.surface, 0));

    const s::BuildResult built = p.build();
    const Strings surface{text(p.surface)};
    for (const s::ItemId item : {onEntity, onGroup, onPicked, held, pressed}) {
        CHECK(details(built.issues, IssueKind::SurfaceTarget, item, s::Severity::Warning) ==
              surface);
    }
    // The picked element of the box is kept; the surfaces stay inactive.
    CHECK(inactiveOf(built) == Ids{2, 3, 4});
    CHECK(details(built.issues, IssueKind::IgnoredSurfaces, std::nullopt, s::Severity::Warning) ==
          Strings{"3"});
    for (const c::SolidAssignment& a : built.model.solidAssignments) {
        const auto& ids = std::get<c::ElementIds>(a.elements).ids;
        CHECK(std::ranges::none_of(ids, [](c::ExternalId id) { return id == 2 || id == 3; }));
    }
}

TEST_CASE("REQ-027-28: a solid meshed as a surface is a solid without mesh",
          "[setup][build][surface]")
{
    Parts p;
    p.material(whole({p.solid}));
    const s::ItemId onSolid = p.material(whole({p.shellSolid}));
    const s::ItemId held = p.support(whole({p.shellSolid}));
    const s::ItemId pressed = p.pressure(face(p.shellSolid, 0));
    s::Targets picked;
    picked.elements = {4};
    picked.meshGeneration = 1;
    const s::ItemId onPicked = p.material(picked);

    const s::BuildResult built = p.build();
    const Strings reason{text(p.shellSolid) + ":surface"};
    for (const s::ItemId item : {onSolid, held, pressed, onPicked}) {
        CHECK(details(built.issues, IssueKind::SolidNotMeshed, item, s::Severity::Error) == reason);
        CHECK(details(built.issues, IssueKind::SurfaceTarget, item, s::Severity::Warning).empty());
    }
    CHECK(inactiveOf(built) == Ids{2, 3, 4});
}
