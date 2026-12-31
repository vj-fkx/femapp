#include "frame_document.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/face_geometry.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
#include <fem/mesher/drawing_mesher.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/build.hpp>
#include <fem/setup/editing.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <variant>
#include <vector>

// Feature 035, T04 (design §4.4 to §4.6): REQ-035-03 to 07, 13. The shells of
// the document, their supports, springs and loads, built on the mesh that
// MESH makes of regions, surfaces and solids meshed as surfaces.

namespace {

namespace s = fem::setup;
namespace c = fem::core;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::EntityShape;
using fem::geom::Vec3;
using fem::setup::test::added;
using fem::setup::test::entities;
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

// A region in quadrilaterals: edges 0 to 3 from the first point on.
fem::geom::RegionEntity quadrangle(const std::vector<Vec3>& p)
{
    fem::geom::RegionEntity region;
    fem::geom::RegionLoop loop;
    for (std::size_t k = 0; k < p.size(); ++k) {
        loop.push_back({.shape = fem::geom::LineEntity{.start = p[k], .end = p[(k + 1) % p.size()]},
                        .reversed = false});
    }
    region.loops.push_back(std::move(loop));
    region.mesh.method = fem::geom::RegionMethod::Structured;
    region.mesh.element = fem::geom::RegionElement::Quad;
    return region;
}

// [0, 2] x [0, 1] at the height z.
fem::geom::RegionEntity rectangle(double z = 0.0)
{
    return quadrangle({Vec3(0, 0, z), Vec3(2, 0, z), Vec3(2, 1, z), Vec3(0, 1, z)});
}

// An L: [0, 1] x [0, 1] at z = 0 and x = 1, z in [0, 1]; two faces, moved by
// `at`.
fem::geom::SurfaceEntity angle(const Vec3& at = Vec3::Zero())
{
    const fem::geom::PolylineEntity line{.vertices = {at, at + Vec3(1, 0, 0), at + Vec3(1, 0, 1)},
                                         .closed = false};
    const auto profile = fem::geom::surfaceProfileOf(line, 1e-9);
    REQUIRE(profile.has_value());
    auto surface = fem::geom::extrudeSurface(*profile, Vec3(0, 1, 0), 1e-9);
    REQUIRE(surface.has_value());
    surface->mesh.element = fem::geom::RegionElement::Quad;
    surface->mesh.method = fem::geom::RegionMethod::Structured;
    REQUIRE(fem::geom::shellTopology(*surface).faces.size() == 2);
    REQUIRE(fem::geom::shellTopology(*surface).edges.size() == 7);
    return *surface;
}

fem::geom::SolidEntity box(const Vec3& corner, fem::geom::SolidMeshKind kind)
{
    auto made = fem::geom::makeBox({}, corner, Vec3(1, 1, 1), 1e-9);
    REQUIRE(made.has_value());
    made->mesh.kind = kind;
    made->mesh.element = fem::geom::RegionElement::Quad;
    made->mesh.method = fem::geom::RegionMethod::Structured;
    return *made;
}

const fem::geom::ShellTopology& shellOf(const Drawing& drawing, EntityId id)
{
    const Entity* entity = drawing.find(id);
    REQUIRE(entity != nullptr);
    return fem::geom::shellTopology(std::get<fem::geom::SurfaceEntity>(entity->shape));
}

Vec3 middleOf(const fem::geom::TopoEdge& e)
{
    return e.curve->point(0.5 * (e.first + e.last));
}

// The edge of a surface with its middle at `middle`.
int edgeAt(const Drawing& drawing, EntityId id, const Vec3& middle)
{
    const auto& edges = shellOf(drawing, id).edges;
    for (std::size_t e = 0; e < edges.size(); ++e) {
        if (!edges[e].degenerate && (middleOf(edges[e]) - middle).norm() < 1e-9) {
            return static_cast<int>(e);
        }
    }
    FAIL("no edge there");
    return -1;
}

std::string text(EntityId id)
{
    return std::to_string(static_cast<std::uint64_t>(id));
}

s::MeshContext meshed(const Drawing& drawing, double size,
                      fem::geom::ElementOrder order = fem::geom::ElementOrder::Linear)
{
    fem::mesher::DrawingMeshOptions options;
    options.lines.defaults.length = size;
    options.order = order;
    auto result = fem::mesher::meshDrawing(drawing, options);
    REQUIRE(result.has_value());
    s::MeshContext context;
    context.mesh = std::make_shared<const c::Mesh>(std::move(result->mesh));
    context.map = std::make_shared<const fem::mesher::LineMeshMap>(std::move(result->map));
    context.generation = 1;
    context.drawingRevision = drawing.revision();
    return context;
}

s::Targets edgesOf(EntityId surface, const std::vector<int>& edges)
{
    s::Targets t;
    for (const int e : edges) {
        t.surfaceEdges.push_back({.surface = surface, .edge = e});
    }
    return t;
}

s::Targets regionEdge(EntityId region, int edge)
{
    s::Targets t;
    t.regionEdges.push_back({.region = region, .loop = 0, .edge = edge});
    return t;
}

s::Targets face(EntityId of, int number)
{
    s::Targets t;
    t.solidFaces.push_back({.solid = of, .face = number});
    return t;
}

s::Targets groupOf(EntityId of)
{
    s::Targets t;
    t.groups.push_back({.name = fem::mesher::entityGroupName(of), .dimension = 2});
    return t;
}

s::Targets picked(const Ids& ids)
{
    s::Targets t;
    t.elements.assign(ids.begin(), ids.end());
    t.meshGeneration = 1;
    return t;
}

struct Scene
{
    Drawing drawing;
    s::Document document;
    s::ItemId loadCase{};
    s::MeshContext mesh;

    Scene()
    {
        added(document, s::addItem(document, s::MaterialItem{.id = {},
                                                             .data = {.name = "steel",
                                                                      .youngsModulus = 2.0e8,
                                                                      .poissonsRatio = 0.3},
                                                             .standard = {},
                                                             .grade = {},
                                                             .properties = {}}));
        loadCase =
            added(document,
                  s::addItem(document,
                             s::LoadCase{.id = {}, .name = "G", .standard = {}, .category = {}}));
    }

    s::ItemId shell(s::Targets targets, double thickness = 0.1)
    {
        return added(document,
                     s::assign(document, s::ShellAssignmentItem{.id = {},
                                                                .targets = std::move(targets),
                                                                .data = {.elements = {},
                                                                         .material = "steel",
                                                                         .thickness = thickness}}));
    }

    s::ItemId solid(s::Targets targets)
    {
        return added(document,
                     s::assign(document, s::SolidAssignmentItem{
                                             .id = {},
                                             .targets = std::move(targets),
                                             .data = {.elements = {},
                                                      .material = "steel",
                                                      .hex = c::HexFormulation::Standard}}));
    }

    s::ItemId plane(s::Targets targets)
    {
        return added(document,
                     s::assign(document, s::PlaneAssignmentItem{
                                             .id = {},
                                             .targets = std::move(targets),
                                             .data = {.elements = {},
                                                      .state = c::PlaneState::PlaneStress,
                                                      .material = "steel",
                                                      .thickness = 0.2,
                                                      .quad = c::QuadFormulation::Standard}}));
    }

    s::ItemId spring(s::Targets targets, const Vec3& k, const Vec3& r = Vec3::Zero(),
                     c::EdgeAxes axes = c::EdgeAxes::Global)
    {
        return added(document, s::assign(document, s::SpringItem{.id = {},
                                                                 .targets = std::move(targets),
                                                                 .axes = axes,
                                                                 .translational = k,
                                                                 .rotational = r}));
    }

    s::ItemId support(s::Targets targets)
    {
        s::SupportItem item{.id = {}, .targets = std::move(targets), .held = {}};
        item.held.at(2) = true;
        return added(document, s::assign(document, item));
    }

    s::ItemId load(s::Targets targets, s::Action action)
    {
        return added(document, s::addItem(document, s::LoadItem{.id = {},
                                                                .loadCase = loadCase,
                                                                .targets = std::move(targets),
                                                                .action = std::move(action)}));
    }

    s::ItemId pressure(s::Targets targets, double p = 3.0)
    {
        return load(std::move(targets),
                    s::FaceLoad{.kind = c::FaceLoad::Kind::Pressure, .value = Vec3(p, 0, 0)});
    }

    void remove(s::ItemId item)
    {
        const auto edit = s::removeItem(document, item);
        REQUIRE(edit.has_value());
        document.apply(*edit);
    }

    [[nodiscard]] s::BuildResult build(double factor = 1.0) const
    {
        return s::buildModel(document, drawing, mesh, {.item = loadCase, .factor = factor});
    }

    // The elements whose centre `keep` takes.
    template <typename F>
    [[nodiscard]] Ids where(F keep) const
    {
        Ids out;
        const c::Mesh& m = *mesh.mesh;
        for (c::ElementIndex e = 0; e < m.elementCount(); ++e) {
            Vec3 centre = Vec3::Zero();
            const auto nodes = m.elementNodes(e);
            for (const c::NodeIndex n : nodes) {
                centre += m.nodeCoordinates(n) / static_cast<double>(nodes.size());
            }
            if (keep(centre)) {
                out.insert(m.elementId(e));
            }
        }
        return out;
    }

    // The nodes whose position `keep` takes.
    template <typename F>
    [[nodiscard]] Ids nodesWhere(F keep) const
    {
        Ids out;
        for (c::NodeIndex n = 0; n < mesh.mesh->nodeCount(); ++n) {
            if (keep(mesh.mesh->nodeCoordinates(n))) {
                out.insert(mesh.mesh->nodeId(n));
            }
        }
        return out;
    }

    [[nodiscard]] Vec3 node(c::ExternalId id) const
    {
        const auto n = mesh.mesh->findNode(id);
        REQUIRE(n.has_value());
        return mesh.mesh->nodeCoordinates(n.value_or(0));
    }

    // The vertices of a side, in its direction.
    [[nodiscard]] std::pair<Vec3, Vec3> ends(const c::ElementSide& side) const
    {
        const auto e = mesh.mesh->findElement(side.element);
        REQUIRE(e.has_value());
        const auto nodes = mesh.mesh->elementNodes(e.value_or(0));
        const auto k = static_cast<std::size_t>(side.side);
        REQUIRE(k < 4);
        return {mesh.mesh->nodeCoordinates(nodes[k]),
                mesh.mesh->nodeCoordinates(nodes[(k + 1) % 4])};
    }
};

Ids idsOf(const c::ElementTarget& target)
{
    const auto* ids = std::get_if<c::ElementIds>(&target);
    REQUIRE(ids != nullptr);
    Ids out(ids->ids.begin(), ids->ids.end());
    CHECK(out.size() == ids->ids.size()); // each once
    return out;
}

Ids nodesOf(const c::NodeTarget& target)
{
    const auto* ids = std::get_if<c::NodeIds>(&target);
    REQUIRE(ids != nullptr);
    return {ids->ids.begin(), ids->ids.end()};
}

Strings details(const s::BuildResult& built, IssueKind kind,
                std::optional<s::ItemId> item = std::nullopt)
{
    Strings out;
    for (const s::BuildIssue& i : built.issues) {
        if (i.kind == kind && (!item || i.item == item)) {
            out.push_back(i.detail);
        }
    }
    return out;
}

bool flat(const Vec3& p)
{
    return std::abs(p.z()) < 1e-9;
}

s::ShellEdgeLoad edgeLoad(const Vec3& force, double moment,
                          c::ShellEdgeAxes axes = c::ShellEdgeAxes::Global)
{
    return {.axes = axes, .force = force, .moment = moment};
}

} // namespace

TEST_CASE("REQ-035-03, 13: shells on surfaces, regions, skins, groups and picked elements",
          "[setup][build][shell]")
{
    Scene m;
    const EntityId region = add(m.drawing, rectangle(5.0));
    const EntityId surface = add(m.drawing, angle());
    const EntityId skin = add(m.drawing, box(Vec3(10, 0, 0), fem::geom::SolidMeshKind::Surface));
    m.mesh = meshed(m.drawing, 0.5);
    const Ids ofRegion = m.where([](const Vec3& p) { return p.z() > 4.0; });
    const Ids ofSurface = m.where([](const Vec3& p) { return p.z() < 4.0 && p.x() < 5.0; });
    const Ids ofSkin = m.where([](const Vec3& p) { return p.x() > 5.0; });
    REQUIRE(ofRegion.size() == 8);
    REQUIRE(ofSurface.size() == 8);
    REQUIRE(ofSkin.size() == 24);

    SECTION("every kind of target")
    {
        m.shell(entities({region, skin}), 0.2);
        m.shell(groupOf(surface), 0.3);
        const s::BuildResult built = m.build();
        CHECK(built.issues.empty()); // nothing ignored: no warning
        CHECK(built.model.inactive.ids.empty());
        REQUIRE(built.model.shellAssignments.size() == 2);
        Ids both = ofRegion;
        both.insert(ofSkin.begin(), ofSkin.end());
        CHECK(idsOf(built.model.shellAssignments[0].elements) == both);
        CHECK(built.model.shellAssignments[0].thickness == 0.2);
        CHECK(built.model.shellAssignments[0].material == "steel");
        CHECK(idsOf(built.model.shellAssignments[1].elements) == ofSurface);
    }
    SECTION("only the elements without a shell are left out")
    {
        m.shell(entities({region}));
        const Ids half = m.where([](const Vec3& p) { return flat(p) && p.x() < 5.0; });
        REQUIRE(half.size() == 4);
        m.shell(picked(half));
        const s::BuildResult built = m.build();
        CHECK(details(built, IssueKind::IgnoredSurfaces) == Strings{"28"});
        CHECK(built.issues.size() == 1);
        CHECK(built.model.inactive.ids.size() == 28);
        for (const c::ExternalId id : built.model.inactive.ids) {
            CHECK((!half.contains(id) && !ofRegion.contains(id)));
        }
    }
    SECTION("a material that is not there")
    {
        const s::ItemId item = m.shell(entities({surface}));
        auto broken = std::get<s::ShellAssignmentItem>(*m.document.find(item));
        broken.data.material = "gold";
        added(m.document, s::changeItem(m.document, broken));
        const s::BuildResult built = m.build();
        CHECK(details(built, IssueKind::UnknownMaterial, item) == Strings{"gold"});
        CHECK(built.model.shellAssignments.empty());
    }
}

TEST_CASE("REQ-035-06: what acts on nodes goes to the edges, faces and shells of a surface",
          "[setup][build][shell]")
{
    Scene m;
    const EntityId surface = add(m.drawing, angle());
    m.mesh = meshed(m.drawing, 0.5);
    const int fold = edgeAt(m.drawing, surface, Vec3(1, 0.5, 0));
    const int end = edgeAt(m.drawing, surface, Vec3(0, 0.5, 0));
    // Made before the shells: the order of the items does not matter.
    m.support(edgesOf(surface, {fold, end}));
    m.shell(entities({surface}));
    m.load(edgesOf(surface, {fold}), s::Settlement{.dof = c::DofType::W, .value = 0.01});
    m.load(edgesOf(surface, {end}), c::NodalForce{.nodes = {}, .force = Vec3(0, 0, -5)});
    m.load(entities({surface}), c::NodalForce{.nodes = {}, .force = Vec3(1, 0, 0)});
    added(m.document, s::assign(m.document, s::NodalMassItem{.id = {},
                                                             .targets = face(surface, 0),
                                                             .data = {.nodes = {}, .mass = 2.0}}));

    const s::BuildResult built = m.build();
    CHECK(built.issues.empty());
    const auto atEnd = [](const Vec3& p) { return std::abs(p.x()) < 1e-9; };
    const auto atFold = [](const Vec3& p) { return std::abs(p.x() - 1) < 1e-9 && flat(p); };
    REQUIRE(m.nodesWhere(atFold).size() == 3);
    REQUIRE(m.nodesWhere(atEnd).size() == 3);
    REQUIRE(built.model.restraints.size() == 2);
    for (const c::Restraint& r : built.model.restraints) {
        CHECK(r.dof == c::DofType::W);
        CHECK(nodesOf(r.nodes) == (r.value == 0.0 ? m.nodesWhere(atEnd) : m.nodesWhere(atFold)));
    }
    REQUIRE(built.model.nodalForces.size() == 2);
    CHECK(nodesOf(built.model.nodalForces[0].nodes) == m.nodesWhere(atEnd));
    CHECK(nodesOf(built.model.nodalForces[1].nodes).size() == 15);
    REQUIRE(built.model.nodalMasses.size() == 1);
    const Ids ofFace = nodesOf(built.model.nodalMasses[0].nodes);
    CHECK((ofFace == m.nodesWhere(flat) ||
           ofFace == m.nodesWhere([](const Vec3& p) { return std::abs(p.x() - 1) < 1e-9; })));

    // A new mesh keeps the edges.
    m.mesh = meshed(m.drawing, 0.25);
    const s::BuildResult finer = m.build();
    CHECK(finer.issues.empty());
    CHECK(nodesOf(finer.model.nodalForces[0].nodes) == m.nodesWhere(atEnd));
    CHECK(m.nodesWhere(atEnd).size() == 5);
}

TEST_CASE("REQ-035-06: edges lost, missing, not meshed or without a shell", "[setup][build][shell]")
{
    Scene m;
    const EntityId surface = add(m.drawing, angle());
    const EntityId bare = add(m.drawing, angle(Vec3(5, 0, 0)));
    const EntityId solid = add(m.drawing, box(Vec3(10, 0, 0), fem::geom::SolidMeshKind::Sweep));
    m.mesh = meshed(m.drawing, 0.5);
    m.shell(entities({surface}));
    m.solid(entities({solid}));
    const s::ItemId lost = m.support(edgesOf(surface, {s::kLostEdge}));
    const s::ItemId missing = m.support(edgesOf(surface, {7, 7}));
    const s::ItemId ofBare = m.support(edgesOf(bare, {0, 1}));
    const s::ItemId ofSolid = m.support(edgesOf(solid, {0}));
    const s::ItemId gone = m.support(edgesOf(EntityId{99}, {0}));
    const s::BuildResult built = m.build();
    CHECK(details(built, IssueKind::UnknownSurfaceEdge, lost) == Strings{text(surface)});
    CHECK(details(built, IssueKind::UnknownSurfaceEdge, missing) == Strings{text(surface) + ":7"});
    CHECK(details(built, IssueKind::SurfaceTarget, ofBare) == Strings{text(bare)});
    CHECK(details(built, IssueKind::UnknownSurfaceEdge, ofSolid) == Strings{text(solid) + ":0"});
    CHECK(details(built, IssueKind::MissingEntity, gone) == Strings{"99"});
    CHECK(built.model.restraints.empty());

    using s::TargetState;
    const auto state = [&](const s::Targets& t) { return s::targetState(t, m.drawing, m.mesh); };
    CHECK(state(edgesOf(surface, {0, 6})) == TargetState::Valid);
    CHECK(state(edgesOf(surface, {0, 7})) == TargetState::UnknownSolidFace);
    CHECK(state(edgesOf(surface, {s::kLostEdge})) == TargetState::UnknownSolidFace);
    CHECK(state(edgesOf(solid, {0})) == TargetState::UnknownSolidFace);
    CHECK(state(edgesOf(EntityId{99}, {0})) == TargetState::MissingEntity);
    CHECK(state(face(surface, 1)) == TargetState::Valid);
    CHECK(state(face(surface, 2)) == TargetState::UnknownSolidFace);

    SECTION("a face of a surface that is not there")
    {
        const s::ItemId item = m.pressure(face(surface, 2));
        CHECK(details(m.build(), IssueKind::UnknownSolidFace, item) ==
              Strings{text(surface) + ":2"});
    }
    SECTION("a surface that is not in the mesh")
    {
        const EntityId late = add(m.drawing, angle());
        const s::ItemId held = m.support(edgesOf(late, {0}));
        const s::ItemId made = m.shell(entities({late}));
        const s::BuildResult now = m.build();
        CHECK(details(now, IssueKind::EntityNotMeshed, held) == Strings{text(late)});
        CHECK(details(now, IssueKind::EntityNotMeshed, made) == Strings{text(late)});
    }
}

TEST_CASE("REQ-035-04: pressures and tractions on the faces of shells", "[setup][build][shell]")
{
    Scene m;
    const EntityId region = add(m.drawing, rectangle(5.0));
    const EntityId surface = add(m.drawing, angle());
    m.mesh = meshed(m.drawing, 0.5);
    m.shell(entities({region, surface}));
    const Ids ofRegion = m.where([](const Vec3& p) { return p.z() > 4.0; });
    const Ids floor = m.where([](const Vec3& p) { return flat(p); });
    const Ids wall = m.where([](const Vec3& p) { return !flat(p) && p.z() < 4.0; });
    const Ids one{*ofRegion.begin()};

    m.pressure(entities({region, surface}));
    m.pressure(face(surface, 0));
    m.pressure(face(surface, 1));
    m.pressure(groupOf(surface));
    m.pressure(picked(one));
    m.load(entities({region}),
           s::FaceLoad{.kind = c::FaceLoad::Kind::Traction, .value = Vec3(1, 2, 3)});
    const s::BuildResult built = m.build(2.0);
    CHECK(built.issues.empty());
    CHECK(built.model.faceLoads.empty());
    REQUIRE(built.model.shellLoads.size() == 6);
    const auto on = [&](std::size_t k) { return idsOf(built.model.shellLoads[k].elements); };
    CHECK(on(0).size() == 16);
    CHECK(built.model.shellLoads[0].kind == c::FaceLoad::Kind::Pressure);
    CHECK(built.model.shellLoads[0].value.x() == 6.0); // times the factor
    CHECK(((on(1) == floor && on(2) == wall) || (on(1) == wall && on(2) == floor)));
    CHECK(on(3).size() == 8);
    CHECK(on(4) == one);
    CHECK(on(5) == ofRegion);
    CHECK(built.model.shellLoads[5].kind == c::FaceLoad::Kind::Traction);
    CHECK(built.model.shellLoads[5].value == Vec3(2, 4, 6));
}

TEST_CASE("REQ-035-04: a load of shells where there is none is told", "[setup][build][shell]")
{
    Scene m;
    const EntityId region = add(m.drawing, rectangle(5.0));
    const EntityId surface = add(m.drawing, angle());
    m.mesh = meshed(m.drawing, 0.5);
    m.plane(entities({region}));
    const c::ExternalId one = *m.where([](const Vec3& p) { return p.z() > 4.0; }).begin();
    const s::ItemId onRegion = m.pressure(entities({region}));
    const s::ItemId onSurface = m.pressure(entities({surface}));
    const s::ItemId onElement = m.pressure(picked({one}));
    const s::ItemId onEdge = m.load(regionEdge(region, 0), edgeLoad(Vec3(1, 0, 0), 0.0));
    const s::BuildResult built = m.build();
    CHECK(details(built, IssueKind::NoShell, onRegion) == Strings{text(region)});
    CHECK(details(built, IssueKind::SurfaceTarget, onSurface) == Strings{text(surface)});
    CHECK(details(built, IssueKind::NoShell, onElement) ==
          Strings{"element:" + std::to_string(one)});
    CHECK(details(built, IssueKind::NoShell, onEdge) == Strings{text(region) + "/0/0"});
    CHECK(built.model.shellLoads.empty());
    CHECK(built.model.shellEdgeLoads.empty());
}

TEST_CASE("REQ-035-04: a load per length on region edges", "[setup][build][shell]")
{
    Scene m;
    const EntityId region = add(m.drawing, rectangle());
    m.mesh = meshed(m.drawing, 0.5);
    m.shell(entities({region}));
    s::Targets twice = regionEdge(region, 0);
    twice.regionEdges.push_back(twice.regionEdges.front());
    m.load(twice, edgeLoad(Vec3(1, 2, 3), 4.0, c::ShellEdgeAxes::Local));
    const s::BuildResult built = m.build(0.5);
    CHECK(built.issues.empty());
    REQUIRE(built.model.shellEdgeLoads.size() == 1);
    const c::ShellEdgeLoad& load = built.model.shellEdgeLoads.front();
    CHECK(load.axes == c::ShellEdgeAxes::Local);
    CHECK(load.sides.size() == 4);
    Vec3 along = Vec3::Zero();
    for (const c::ElementSide& side : load.sides) {
        const auto [a, b] = m.ends(side);
        CHECK_THAT(a.y(), WithinAbs(0.0, 1e-12));
        along += b - a;
    }
    // The whole edge, once.
    CHECK_THAT(along.x(), WithinRel(2.0, 1e-12));
    CHECK(load.moment == 2.0);
    CHECK(load.force == Vec3(0.5, 1.0, 1.5));

    SECTION("a region whose loop runs clockwise: about the edge, not the sides")
    {
        Scene n;
        const EntityId other = add(
            n.drawing, quadrangle({Vec3(0, 0, 0), Vec3(0, 1, 0), Vec3(2, 1, 0), Vec3(2, 0, 0)}));
        n.mesh = meshed(n.drawing, 0.5);
        n.shell(entities({other}));
        n.load(regionEdge(other, 1), edgeLoad(Vec3(0, 0, 1), 1.0)); // along +x
        const s::BuildResult r = n.build();
        CHECK(r.issues.empty());
        double moment = 0.0;
        for (const c::ShellEdgeLoad& e : r.model.shellEdgeLoads) {
            CHECK(e.force == Vec3(0, 0, 1));
            for (const c::ElementSide& side : e.sides) {
                const auto [a, b] = n.ends(side);
                moment += e.moment * (b - a).x();
            }
        }
        CHECK_THAT(moment, WithinRel(2.0, 1e-12)); // about +x, over a length of 2
    }
}

TEST_CASE("REQ-035-04: a load per length on the edges of surfaces", "[setup][build][shell]")
{
    Scene m;
    const EntityId surface = add(m.drawing, angle());
    m.mesh = meshed(m.drawing, 0.5);
    m.shell(entities({surface}));
    const auto& edges = shellOf(m.drawing, surface).edges;
    const int fold = edgeAt(m.drawing, surface, Vec3(1, 0.5, 0));

    SECTION("every edge, with its moment about its own direction")
    {
        std::size_t loads = 0;
        for (std::size_t e = 0; e < edges.size(); ++e) {
            CAPTURE(e);
            const int number = static_cast<int>(e);
            const s::ItemId item = m.load(edgesOf(surface, {number, number}),
                                          edgeLoad(Vec3(0, 1, 0), 3.0, c::ShellEdgeAxes::Local));
            const s::BuildResult built = m.build();
            CHECK(built.issues.empty());
            Vec3 moment = Vec3::Zero();
            Vec3 tangent = Vec3::Zero();
            std::size_t sides = 0;
            for (const c::ShellEdgeLoad& load : built.model.shellEdgeLoads) {
                CHECK(load.force.y() * load.moment == 3.0); // both follow the edge
                for (const c::ElementSide& side : load.sides) {
                    const auto [a, b] = m.ends(side);
                    moment += load.moment * (b - a);
                    tangent += load.force.y() * (b - a);
                    ++sides;
                }
                loads += load.moment < 0.0 ? 1U : 0U;
            }
            CHECK(sides == 2);
            const Vec3 d =
                edges[e].curve->point(edges[e].last) - edges[e].curve->point(edges[e].first);
            CHECK((moment - 3.0 * d).norm() < 1e-12);
            CHECK((tangent - d).norm() < 1e-12);
            m.remove(item);
        }
        CHECK(loads > 0); // some edge runs against its elements
    }
    SECTION("the fold is of two shells: the one of the lower index has it")
    {
        m.load(edgesOf(surface, {fold}), edgeLoad(Vec3(0, 0, 1), 0.0));
        const s::BuildResult built = m.build();
        REQUIRE(built.model.shellEdgeLoads.size() == 1); // global, without a moment
        REQUIRE(built.model.shellEdgeLoads[0].sides.size() == 2);
        for (const c::ElementSide& side : built.model.shellEdgeLoads[0].sides) {
            const auto [a, b] = m.ends(side);
            int sharing = 0;
            for (c::ElementIndex e = 0; e < m.mesh.mesh->elementCount(); ++e) {
                int on = 0;
                for (const c::NodeIndex n : m.mesh.mesh->elementNodes(e)) {
                    const Vec3 p = m.mesh.mesh->nodeCoordinates(n);
                    on += (p - a).norm() < 1e-9 || (p - b).norm() < 1e-9 ? 1 : 0;
                }
                if (on == 2) {
                    ++sharing;
                    CHECK(m.mesh.mesh->findElement(side.element).value_or(-1) <= e);
                }
            }
            CHECK(sharing == 2);
        }
    }
    SECTION("a shell only on one side of the fold")
    {
        Scene n;
        const EntityId half = add(n.drawing, angle());
        n.mesh = meshed(n.drawing, 0.5);
        const Ids wall = n.where([](const Vec3& p) { return !flat(p); });
        n.shell(picked(wall));
        n.load(edgesOf(half, {fold}), edgeLoad(Vec3(0, 0, 1), 0.0));
        n.support(entities({half}));
        const s::BuildResult built = n.build();
        REQUIRE(built.model.shellEdgeLoads.size() == 1);
        CHECK(built.model.shellEdgeLoads[0].sides.size() == 2);
        for (const c::ElementSide& side : built.model.shellEdgeLoads[0].sides) {
            CHECK(wall.contains(side.element));
        }
        // The support only on the nodes of the shells.
        REQUIRE(built.model.restraints.size() == 1);
        CHECK(nodesOf(built.model.restraints[0].nodes) ==
              n.nodesWhere([](const Vec3& p) { return std::abs(p.x() - 1.0) < 1e-9; }));
    }
}

TEST_CASE("REQ-035-04: a traction of 2D elements on the edges of shells is refused",
          "[setup][build][shell]")
{
    Scene m;
    const EntityId region = add(m.drawing, rectangle(5.0));
    const EntityId surface = add(m.drawing, angle());
    m.mesh = meshed(m.drawing, 0.5);
    m.shell(entities({region, surface}));
    s::Targets t = regionEdge(region, 1);
    t.surfaceEdges.push_back({.surface = surface, .edge = 2});
    const s::ItemId item = m.load(
        t, s::EdgeLoad{.kind = s::EdgeLoad::Kind::Pressure, .start = Eigen::Vector2d(1.0, 0.0)});
    const s::BuildResult built = m.build();
    CHECK(details(built, IssueKind::ShellEdgeTraction, item) ==
          Strings{text(region) + "/0/1", text(surface) + ":2"});
    CHECK(built.model.edgeLoads.empty());
    for (const s::BuildIssue& i : built.issues) {
        CHECK(i.severity == s::Severity::Error);
    }
}

TEST_CASE("REQ-035-04: temperatures on shells, and items that surfaces do not take",
          "[setup][build][shell]")
{
    Scene m;
    const EntityId surface = add(m.drawing, angle());
    const EntityId region = add(m.drawing, rectangle(5.0));
    m.mesh = meshed(m.drawing, 0.5);
    m.shell(entities({surface, region}));
    m.load(entities({surface, region}), c::TemperatureChange{.elements = {}, .deltaT = 10.0});
    m.load(groupOf(surface), c::ShellGradient{.elements = {}, .alongNormal = 4.0});
    const s::ItemId strained =
        m.load(entities({surface}), c::InitialStrain{.elements = {}, .strain = 1e-3});
    const s::ItemId flatItem = m.plane(entities({surface}));
    const s::BuildResult built = m.build(3.0);
    REQUIRE(built.model.temperatureChanges.size() == 1);
    CHECK(idsOf(built.model.temperatureChanges[0].elements).size() == 16);
    CHECK(built.model.temperatureChanges[0].deltaT == 30.0);
    REQUIRE(built.model.shellGradients.size() == 1);
    CHECK(idsOf(built.model.shellGradients[0].elements) ==
          m.where([](const Vec3& p) { return p.z() < 4.0; }));
    CHECK(built.model.shellGradients[0].alongNormal == 12.0);
    CHECK(built.model.initialStrains.empty());
    CHECK(built.model.planeAssignments.empty());
    for (const s::ItemId item : {strained, flatItem}) {
        CHECK(details(built, IssueKind::SurfaceTarget, item) == Strings{text(surface)});
    }
    CHECK(built.issues.size() == 2);
}

TEST_CASE("REQ-035-05: springs on the faces and on the edges of shells", "[setup][build][shell]")
{
    Scene m;
    const EntityId region = add(m.drawing, rectangle(5.0));
    const EntityId surface = add(m.drawing, angle());
    m.mesh = meshed(m.drawing, 0.5);
    m.shell(entities({region, surface}));

    SECTION("per area")
    {
        m.spring(groupOf(region), Vec3(1, 2, 3));
        m.spring(face(surface, 0), Vec3(4, 5, 0), Vec3::Zero(), c::EdgeAxes::NormalTangent);
        const s::BuildResult built = m.build();
        CHECK(built.issues.empty());
        CHECK(built.model.nodalSprings.empty());
        REQUIRE(built.model.shellSprings.size() == 2);
        CHECK(idsOf(built.model.shellSprings[0].elements).size() == 8);
        CHECK(built.model.shellSprings[0].stiffness == Vec3(1, 2, 3));
        CHECK(built.model.shellSprings[0].axes == c::FaceAxes::Global);
        CHECK(idsOf(built.model.shellSprings[1].elements).size() == 4);
        CHECK(built.model.shellSprings[1].axes == c::FaceAxes::NormalTangent);
    }
    SECTION("per length, on the nodes of the edge by their share of it")
    {
        s::Targets t = regionEdge(region, 0); // 4 pieces of 0.5
        t.surfaceEdges.push_back(
            {.surface = surface, .edge = edgeAt(m.drawing, surface, Vec3(1, 0.5, 0))});
        m.spring(t, Vec3(10, 20, 30), Vec3(1, 0, 2));
        const s::BuildResult built = m.build();
        CHECK(built.issues.empty());
        CHECK(built.model.edgeSprings.empty());
        CHECK(built.model.shellSprings.empty());
        REQUIRE(built.model.nodalSprings.size() == 5 + 3);
        Vec3 k = Vec3::Zero();
        Vec3 r = Vec3::Zero();
        for (const c::NodalSpring& spring : built.model.nodalSprings) {
            const Ids nodes = nodesOf(spring.nodes);
            REQUIRE(nodes.size() == 1);
            const Vec3 p = m.node(*nodes.begin());
            const bool end =
                p.z() > 4.0 ? std::abs(p.x() - 1.0) > 0.9 : std::abs(p.y() - 0.5) > 0.4;
            CHECK_THAT(spring.translational.x(), WithinRel(end ? 2.5 : 5.0, 1e-12));
            k += spring.translational;
            r += spring.rotational;
        }
        CHECK((k - Vec3(30, 60, 90)).norm() < 1e-12); // a length of 2 + 1
        CHECK((r - Vec3(3, 0, 6)).norm() < 1e-12);
    }
    SECTION("the axes of the edge are refused, unless they change nothing")
    {
        const s::ItemId item = m.spring(regionEdge(region, 0), Vec3(10, 0, 0), Vec3::Zero(),
                                        c::EdgeAxes::NormalTangent);
        m.spring(regionEdge(region, 2), Vec3(10, 10, 10), Vec3::Zero(), c::EdgeAxes::NormalTangent);
        const s::BuildResult built = m.build();
        CHECK(details(built, IssueKind::ShellEdgeSpringAxes, item) ==
              Strings{text(region) + "/0/0"});
        CHECK(built.issues.size() == 1);
        CHECK(built.model.nodalSprings.size() == 5);
    }
}

TEST_CASE("REQ-035-04, 07: shells beside 3D elements are active, each with its own loads",
          "[setup][build][shell]")
{
    Scene m;
    const EntityId solid = add(m.drawing, box(Vec3(0, 0, 0), fem::geom::SolidMeshKind::Sweep));
    const EntityId surface = add(m.drawing, angle(Vec3(5, 0, 0)));
    add(m.drawing, rectangle(5.0));
    m.mesh = meshed(m.drawing, 0.5);
    REQUIRE(m.mesh.mesh->dimension() == 3);
    m.solid(entities({solid}));
    m.shell(entities({surface}));
    s::Targets t = face(solid, 1);
    t.groups = groupOf(surface).groups;
    m.pressure(t);
    m.spring(t, Vec3(1, 1, 1));
    const s::BuildResult built = m.build();
    CHECK(built.issues.empty());
    REQUIRE(built.model.shellAssignments.size() == 1);
    const Ids shells = idsOf(built.model.shellAssignments[0].elements);
    CHECK(shells.size() == 8);
    // Only the 2D elements without a shell are inactive (REQ-025-07).
    CHECK(Ids(built.model.inactive.ids.begin(), built.model.inactive.ids.end()) ==
          m.where([](const Vec3& p) { return p.z() > 4.0; }));
    REQUIRE(built.model.faceLoads.size() == 1);
    CHECK(built.model.faceLoads[0].faces.size() == 4);
    REQUIRE(built.model.shellLoads.size() == 1);
    CHECK(idsOf(built.model.shellLoads[0].elements) == shells);
    CHECK(built.model.faceSprings.size() == 1);
    CHECK(built.model.shellSprings.size() == 1);
}

TEST_CASE("REQ-035-04: a combination scales every load of shells", "[setup][build][shell]")
{
    Scene m;
    const EntityId region = add(m.drawing, rectangle());
    m.mesh = meshed(m.drawing, 0.5);
    m.shell(entities({region}));
    m.pressure(entities({region}), 2.0);
    m.load(regionEdge(region, 0), edgeLoad(Vec3(0, 0, 1), 0.0));
    m.load(entities({region}), c::ShellGradient{.elements = {}, .alongNormal = 5.0});
    const s::ItemId sum =
        added(m.document,
              s::addItem(m.document,
                         s::Combination{.id = {}, .name = "ULS", .terms = {{m.loadCase, 1.5}}}));
    const s::BuildResult built = s::buildModel(m.document, m.drawing, m.mesh, {.item = sum});
    REQUIRE(built.model.shellLoads.size() == 1);
    CHECK(built.model.shellLoads[0].value.x() == 3.0);
    REQUIRE(built.model.shellEdgeLoads.size() == 1);
    CHECK(built.model.shellEdgeLoads[0].force.z() == 1.5);
    REQUIRE(built.model.shellGradients.size() == 1);
    CHECK(built.model.shellGradients[0].alongNormal == 7.5);
}

TEST_CASE("REQ-035-03: a shell on a swept region has no effect, with a warning",
          "[setup][build][shell]")
{
    Scene m;
    fem::geom::RegionEntity swept = rectangle();
    swept.mesh.sweep =
        fem::geom::RegionSweep{.kind = fem::geom::SweepKind::Extrusion, .vector = Vec3(0, 0, 1)};
    const EntityId region = add(m.drawing, swept);
    m.mesh = meshed(m.drawing, 0.5);
    m.solid(entities({region}));
    const s::ItemId item = m.shell(entities({region}));
    const s::BuildResult built = m.build();
    CHECK(details(built, IssueKind::IgnoredBySweep, item) == Strings{text(region)});
    CHECK(built.issues.size() == 1);
    CHECK(built.model.shellAssignments.empty());
}

TEST_CASE("REQ-035-06: the edges of quadratic surfaces keep their middle nodes",
          "[setup][build][shell]")
{
    // The core refuses the quadratic shells: nothing else is told of them.
    Scene m;
    const EntityId surface = add(m.drawing, angle());
    m.mesh = meshed(m.drawing, 0.5, fem::geom::ElementOrder::Quadratic);
    m.shell(entities({surface}));
    const int end = edgeAt(m.drawing, surface, Vec3(0, 0.5, 0));
    m.support(edgesOf(surface, {end}));
    m.load(edgesOf(surface, {end}), edgeLoad(Vec3(0, 0, 1), 0.0));
    const s::BuildResult built = m.build();
    CHECK(built.issues.empty());
    REQUIRE(built.model.restraints.size() == 1);
    CHECK(nodesOf(built.model.restraints[0].nodes).size() == 5);
    REQUIRE(built.model.shellEdgeLoads.size() == 1);
    CHECK(built.model.shellEdgeLoads[0].sides.size() == 2);
}

TEST_CASE("REQ-035-06: surfaces moved, turned, mirrored and saved keep their edges",
          "[setup][build][shell]")
{
    const fem::geom::SurfaceEntity surface = angle();
    Eigen::Affine3d turned = Eigen::Affine3d::Identity();
    turned.translate(Vec3(3, 4, 5));
    turned.rotate(Eigen::AngleAxisd(0.7, Vec3(1, 2, 3).normalized()));
    Eigen::Affine3d mirror = Eigen::Affine3d::Identity();
    mirror.scale(Vec3(-1, 1, 1));
    const auto record = fem::geom::surfaceRecord(surface);
    REQUIRE(record.has_value());
    const auto read = fem::geom::surfaceFromRecord(*record);
    REQUIRE(read.has_value());
    const std::vector<std::pair<fem::geom::SurfaceEntity, Eigen::Affine3d>> cases{
        {fem::geom::transformed(surface, turned), turned},
        {fem::geom::transformed(surface, mirror), mirror},
        {*read, Eigen::Affine3d::Identity()}};
    const auto& before = fem::geom::shellTopology(surface).edges;
    for (std::size_t k = 0; k < cases.size(); ++k) {
        CAPTURE(k);
        const auto& after = fem::geom::shellTopology(cases[k].first).edges;
        REQUIRE(after.size() == before.size());
        for (std::size_t e = 0; e < after.size(); ++e) {
            CAPTURE(e);
            const Vec3 expected = cases[k].second * middleOf(before[e]);
            CHECK((middleOf(after[e]) - expected).norm() < 1e-9);
        }
    }
}

TEST_CASE("REQ-035-13: a line without a bar on the edge of a shell takes no part",
          "[setup][build][shell]")
{
    Scene m;
    const EntityId surface = add(m.drawing, angle());
    // The curve the surface may have been drawn from.
    add(m.drawing, fem::geom::LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(1, 0, 0)});
    m.mesh = meshed(m.drawing, 0.5);
    m.shell(entities({surface}));
    const s::BuildResult built = m.build();
    CHECK(built.issues.empty());
    CHECK(built.model.inactive.ids.size() == 2);
    for (const c::ExternalId id : built.model.inactive.ids) {
        CHECK(
            // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
            c::elementTypeInfo(m.mesh.mesh->elementType(*m.mesh.mesh->findElement(id))).dimension ==
            1);
    }
}

namespace {

c::StaticResult solved(const Scene& m)
{
    const s::CaseOutcome outcome =
        s::runCase(m.document, m.drawing, m.mesh, m.loadCase, c::RunControl{});
    for (const s::BuildIssue& issue : outcome.issues) {
        CAPTURE(issue.detail);
        CHECK(issue.severity != s::Severity::Error);
    }
    REQUIRE(outcome.result.has_value());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    const c::StaticResult* result = s::staticOf(*outcome.result);
    REQUIRE(result != nullptr);
    return *result;
}

double reactionZ(const c::StaticResult& result)
{
    double sum = 0.0;
    for (const Vec3& r : result.reactions) {
        sum += r.z();
    }
    return sum;
}

} // namespace

TEST_CASE("REQ-035-01, 04, 06: a slab, from the drawing to its forces", "[setup][shell][analysis]")
{
    // 2 x 1 strip held on its two short edges: w = 5 q L^4 / (384 E I) with
    // nu = 0, and M = q L^2 / 8 at the middle, the bottom in tension.
    Scene m;
    const EntityId region = add(m.drawing, rectangle());
    m.mesh = meshed(m.drawing, 0.1);
    auto steel = std::get<s::MaterialItem>(m.document.items().front());
    steel.data.poissonsRatio = 0.0;
    added(m.document, s::changeItem(m.document, steel));
    m.shell(entities({region}), 0.05);
    m.support(regionEdge(region, 1));
    m.support(regionEdge(region, 3));
    s::SupportItem corner{.id = {}, .targets = regionEdge(region, 3), .held = {}};
    corner.held.at(0) = true;
    corner.held.at(1) = true;
    added(m.document, s::addItem(m.document, corner));
    m.pressure(entities({region}), 6.0);
    const c::StaticResult result = solved(m);
    CHECK_THAT(reactionZ(result), WithinRel(12.0, 1e-7));
    const double ei = 2.0e8 * std::pow(0.05, 3) / 12.0;
    double lowest = 0.0;
    for (const Vec3& u : result.displacements) {
        lowest = std::min(lowest, u.z());
    }
    CHECK_THAT(lowest, WithinRel(-5.0 * 6.0 * 16.0 / (384.0 * ei), 0.01));
    double moment = 0.0;
    for (const c::ShellTensor& f : result.shells.stress) {
        moment = std::min(moment, f.mxx);
    }
    CHECK_THAT(moment, WithinRel(-6.0 * 4.0 / 8.0, 0.02));
}

TEST_CASE("REQ-035-06, 07: a bent surface with a beam on its edge, solved",
          "[setup][shell][analysis]")
{
    Scene m;
    const EntityId surface = add(m.drawing, angle());
    const EntityId rib =
        add(m.drawing, fem::geom::LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(1, 0, 0)});
    m.mesh = meshed(m.drawing, 0.25);
    m.shell(entities({surface}));
    // The top edge of the wall, held in every direction.
    s::SupportItem held{.id = {},
                        .targets = edgesOf(surface, {edgeAt(m.drawing, surface, Vec3(1, 0.5, 1))}),
                        .held = {}};
    std::fill_n(held.held.begin(), 6, true);
    added(m.document, s::addItem(m.document, held));
    m.pressure(face(surface, 0), 2.0);
    const auto deflection = [&m] {
        const c::StaticResult result = solved(m);
        CHECK_THAT(std::abs(reactionZ(result)), WithinRel(2.0, 1e-7));
        double largest = 0.0;
        for (const Vec3& u : result.displacements) {
            largest = std::max(largest, std::abs(u.z()));
        }
        return largest;
    };
    const double bare = deflection(); // the line takes no part
    added(m.document,
          s::addItem(
              m.document,
              s::SectionItem{.id = {},
                             .data = {.name = "rib", .shape = c::Rectangle{.b = 0.1, .h = 0.4}}}));
    added(m.document,
          s::assign(m.document, s::BarAssignment{.id = {},
                                                 .targets = entities({rib}),
                                                 .data = {.elements = {},
                                                          .kind = c::ElementKind::Beam3D,
                                                          .material = "steel",
                                                          .section = "rib"}}));
    CHECK(deflection() < 0.95 * bare);
}
