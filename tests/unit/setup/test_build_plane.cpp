#include "frame_document.hpp"

#include <fem/core/element_type.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/region.hpp>
#include <fem/mesher/drawing_mesher.hpp>
#include <fem/setup/build.hpp>
#include <fem/setup/convert.hpp>
#include <fem/setup/editing.hpp>
#include <fem/setup/follow_entities.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <set>
#include <utility>
#include <variant>
#include <vector>

// Feature 024, T08 (design §5.4, ADR 0023): REQ-024-06, 08 to 14. The 2D
// items of the document built on a mesh of the drawing: regions to plane
// assignments, region edges to element sides and nodes, springs, the lines
// on region borders inactive, and the units.

namespace {

namespace s = fem::setup;
namespace c = fem::core;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::RegionMethod;
using fem::geom::Vec3;
using fem::setup::test::added;
using fem::setup::test::addLine;
using fem::setup::test::addPoint;
using fem::setup::test::entities;
using s::IssueKind;

template <typename T>
T checked(std::optional<T> value)
{
    REQUIRE(value.has_value());
    return value.value_or(T{});
}

// The rectangle [0, 4] x [0, 2]: edges 0 bottom, 1 right, 2 top, 3 left.
EntityId addRectangle(Drawing& drawing, RegionMethod method)
{
    fem::geom::RegionEntity region;
    const std::vector<Vec3> p{Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 2, 0), Vec3(0, 2, 0)};
    fem::geom::RegionLoop loop;
    for (std::size_t k = 0; k < p.size(); ++k) {
        loop.push_back({.shape = fem::geom::LineEntity{.start = p[k], .end = p[(k + 1) % 4]},
                        .reversed = false});
    }
    region.loops.push_back(std::move(loop));
    region.mesh.method = method;
    region.mesh.element = fem::geom::RegionElement::Quad;
    const EntityId id = drawing.nextId();
    DrawingEdit edit;
    edit.added.push_back(Entity{.id = id, .shape = std::move(region)});
    drawing.apply(edit);
    return id;
}

s::MeshContext meshed(const Drawing& drawing, double size, std::uint64_t generation = 1)
{
    fem::mesher::DrawingMeshOptions options;
    options.lines.defaults.length = size;
    auto result = fem::mesher::meshDrawing(drawing, options);
    REQUIRE(result.has_value());
    s::MeshContext context;
    context.mesh = std::make_shared<const c::Mesh>(std::move(result->mesh));
    context.map = std::make_shared<const fem::mesher::LineMeshMap>(std::move(result->map));
    context.generation = generation;
    context.drawingRevision = drawing.revision();
    return context;
}

s::Targets edgesOf(EntityId region, const std::vector<int>& edges, int loop = 0)
{
    s::Targets t;
    for (const int e : edges) {
        t.regionEdges.push_back({.region = region, .loop = loop, .edge = e});
    }
    return t;
}

// A document with steel, a load case and the region made of it.
struct Plate
{
    Drawing drawing;
    EntityId region{};
    s::Document document;
    s::ItemId loadCase{};
    s::ItemId plane{};

    explicit Plate(RegionMethod method)
    {
        region = addRectangle(drawing, method);
        added(document, s::addItem(document, s::MaterialItem{.id = {},
                                                             .data = {.name = "steel",
                                                                      .youngsModulus = 2.0e8,
                                                                      .poissonsRatio = 0.3},
                                                             .standard = {},
                                                             .grade = {},
                                                             .properties = {}}));
        plane = added(document,
                      s::assign(document, s::PlaneAssignmentItem{
                                              .id = {},
                                              .targets = entities({region}),
                                              .data = {.elements = {},
                                                       .state = c::PlaneState::PlaneStress,
                                                       .material = "steel",
                                                       .thickness = 0.2,
                                                       .quad = c::QuadFormulation::Standard}}));
        loadCase = added(
            document,
            s::addItem(document,
                       s::LoadCase{.id = {}, .name = "edge", .standard = {}, .category = {}}));
    }

    s::ItemId load(s::Targets targets, s::Action action)
    {
        return added(document, s::addItem(document, s::LoadItem{.id = {},
                                                                .loadCase = loadCase,
                                                                .targets = std::move(targets),
                                                                .action = std::move(action)}));
    }

    [[nodiscard]] s::BuildResult build(const s::MeshContext& mesh) const
    {
        return s::buildModel(document, drawing, mesh, {.item = loadCase});
    }
};

bool hasIssue(const std::vector<s::BuildIssue>& issues, IssueKind kind)
{
    return std::ranges::any_of(issues, [kind](const s::BuildIssue& i) { return i.kind == kind; });
}

std::vector<c::ExternalId> idsOf(const c::ElementTarget& target)
{
    const auto* ids = std::get_if<c::ElementIds>(&target);
    REQUIRE(ids != nullptr);
    return ids->ids;
}

// The two vertices of an element side.
std::pair<Vec3, Vec3> sideEnds(const c::Mesh& mesh, const c::ElementSide& side)
{
    const auto e = checked(mesh.findElement(side.element));
    const auto nodes = mesh.elementNodes(e);
    const int n = c::elementTypeInfo(mesh.elementType(e)).vertexCount;
    REQUIRE(side.side >= 0);
    REQUIRE(side.side < n);
    return {mesh.nodeCoordinates(nodes[static_cast<std::size_t>(side.side)]),
            mesh.nodeCoordinates(nodes[static_cast<std::size_t>((side.side + 1) % n)])};
}

// The mesh nodes with coordinate `axis` == `value` (to 1e-9).
int nodesAt(const c::Mesh& mesh, int axis, double value)
{
    int n = 0;
    for (c::NodeIndex k = 0; k < mesh.nodeCount(); ++k) {
        n += std::abs(mesh.nodeCoordinates(k)(axis) - value) < 1e-9 ? 1 : 0;
    }
    return n;
}

int planeElementCount(const c::Mesh& mesh)
{
    int n = 0;
    for (c::ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        n += c::elementTypeInfo(mesh.elementType(e)).dimension == 2 ? 1 : 0;
    }
    return n;
}

constexpr std::array kMethods{RegionMethod::Free, RegionMethod::Structured};

} // namespace

TEST_CASE("a region becomes a plane assignment of its elements", "[plane][build_plane]")
{
    for (const RegionMethod method : kMethods) {
        CAPTURE(method == RegionMethod::Free);
        const Plate plate(method);
        const s::MeshContext mesh = meshed(plate.drawing, 0.5);
        const s::BuildResult built = plate.build(mesh);
        CHECK(built.issues.empty());
        REQUIRE(built.model.planeAssignments.size() == 1);
        const c::PlaneAssignment& a = built.model.planeAssignments.front();
        CHECK(a.material == "steel");
        CHECK(a.thickness == 0.2);
        CHECK(a.quad == c::QuadFormulation::Standard);
        const auto ids = idsOf(a.elements);
        CHECK(static_cast<int>(ids.size()) == planeElementCount(*mesh.mesh));
        CHECK(static_cast<int>(ids.size()) == mesh.mesh->elementCount());
    }

    SECTION("an unknown material")
    {
        Plate plate(RegionMethod::Free);
        auto item = std::get<s::PlaneAssignmentItem>(*plate.document.find(plate.plane));
        item.data.material = "wood";
        const auto edit = s::changeItem(plate.document, item);
        REQUIRE(edit.has_value());
        plate.document.apply(edit.value_or(s::DocumentEdit{}));
        const s::BuildResult built = plate.build(meshed(plate.drawing, 0.5));
        CHECK(hasIssue(built.issues, IssueKind::UnknownMaterial));
        CHECK(built.model.planeAssignments.empty());
    }
    SECTION("picked elements and a group of dimension 2")
    {
        Plate plate(RegionMethod::Structured);
        const s::MeshContext mesh = meshed(plate.drawing, 1.0);
        s::Targets picked;
        picked.elements = {mesh.mesh->elementId(0), mesh.mesh->elementId(1)};
        picked.meshGeneration = mesh.generation;
        const s::ItemId other =
            added(plate.document,
                  s::assign(plate.document, s::PlaneAssignmentItem{.id = {},
                                                                   .targets = picked,
                                                                   .data = {.elements = {},
                                                                            .state = {},
                                                                            .material = "steel",
                                                                            .thickness = 0.1,
                                                                            .quad = {}}}));
        // REQ-024-06: one region takes the elements, a later assignment of
        // the same region takes it away from the first one.
        CHECK(plate.document.find(other) != nullptr);
        const s::BuildResult built = plate.build(mesh);
        REQUIRE(built.model.planeAssignments.size() == 2);
        CHECK(idsOf(built.model.planeAssignments[1].elements) == picked.elements);
        const s::ItemId third = added(
            plate.document,
            s::assign(plate.document, s::PlaneAssignmentItem{.id = {},
                                                             .targets = entities({plate.region}),
                                                             .data = {.elements = {},
                                                                      .state = {},
                                                                      .material = "steel",
                                                                      .thickness = 0.3,
                                                                      .quad = {}}}));
        CHECK(plate.document.find(plate.plane) == nullptr);
        CHECK(plate.document.find(third) != nullptr);
    }
}

TEST_CASE("a pressure on a region edge goes to the element sides on it", "[plane][build_plane]")
{
    for (const RegionMethod method : kMethods) {
        CAPTURE(method == RegionMethod::Free);
        Plate plate(method);
        plate.load(edgesOf(plate.region, {1}), s::EdgeLoad{.kind = s::EdgeLoad::Kind::Pressure,
                                                           .axes = c::EdgeAxes::Global,
                                                           .start = Eigen::Vector2d(5.0, 0.0),
                                                           .end = Eigen::Vector2d::Zero(),
                                                           .linear = false});
        for (const double size : {0.5, 0.25}) {
            CAPTURE(size);
            // REQ-024-10: the load follows every new mesh.
            const s::MeshContext mesh = meshed(plate.drawing, size);
            const s::BuildResult built = plate.build(mesh);
            CHECK(built.issues.empty());
            REQUIRE(built.model.edgeLoads.size() == 1);
            const c::EdgeLoad& load = built.model.edgeLoads.front();
            CHECK(load.axes == c::EdgeAxes::NormalTangent);
            CHECK(static_cast<int>(load.sides.size()) == nodesAt(*mesh.mesh, 0, 4.0) - 1);
            REQUIRE(load.start.size() == load.sides.size());
            REQUIRE(load.end.size() == load.sides.size());
            double covered = 0.0;
            for (std::size_t k = 0; k < load.sides.size(); ++k) {
                const auto [a, b] = sideEnds(*mesh.mesh, load.sides[k]);
                CHECK(std::abs(a.x() - 4.0) < 1e-9);
                CHECK(std::abs(b.x() - 4.0) < 1e-9);
                covered += (b - a).norm();
                // REQ-024-11: a pressure p pushes in: (-p, 0).
                CHECK(load.start[k] == Eigen::Vector2d(-5.0, 0.0));
                CHECK(load.end[k] == Eigen::Vector2d(-5.0, 0.0));
            }
            CHECK(std::abs(covered - 2.0) < 1e-9);
        }
    }
}

TEST_CASE("a linear traction takes its value along the edge", "[plane][build_plane]")
{
    for (const RegionMethod method : kMethods) {
        CAPTURE(method == RegionMethod::Free);
        Plate plate(method);
        // Edge 3 runs from (0, 2) down to (0, 0): s = (2 - y) / 2.
        plate.load(edgesOf(plate.region, {0, 3}), s::EdgeLoad{.kind = s::EdgeLoad::Kind::Traction,
                                                              .axes = c::EdgeAxes::Global,
                                                              .start = Eigen::Vector2d(1.0, 2.0),
                                                              .end = Eigen::Vector2d(3.0, 6.0),
                                                              .linear = true});
        const s::ItemId both =
            added(plate.document,
                  s::addItem(plate.document, s::Combination{.id = {},
                                                            .name = "factored",
                                                            .terms = {{plate.loadCase, 1.5}}}));
        const s::MeshContext mesh = meshed(plate.drawing, 0.5);
        const s::BuildResult built =
            s::buildModel(plate.document, plate.drawing, mesh, {.item = both});
        CHECK(built.issues.empty());
        REQUIRE(built.model.edgeLoads.size() == 1);
        const c::EdgeLoad& load = built.model.edgeLoads.front();
        CHECK(load.axes == c::EdgeAxes::Global);
        CHECK(static_cast<int>(load.sides.size()) ==
              nodesAt(*mesh.mesh, 1, 0.0) - 1 + nodesAt(*mesh.mesh, 0, 0.0) - 1);
        // The corner (0, 0) is the start of edge 0 and the end of edge 3.
        const auto expected = [](const Vec3& p, bool bottom) {
            const double s = bottom ? p.x() / 4.0 : (2.0 - p.y()) / 2.0;
            return Eigen::Vector2d(1.5 * (1.0 + (2.0 * s)), 1.5 * (2.0 + (4.0 * s)));
        };
        for (std::size_t k = 0; k < load.sides.size(); ++k) {
            const auto [a, b] = sideEnds(*mesh.mesh, load.sides[k]);
            CAPTURE(a.x(), a.y(), b.x(), b.y());
            const bool bottom = std::abs(a.y()) < 1e-9 && std::abs(b.y()) < 1e-9;
            CHECK((load.start[k] - expected(a, bottom)).norm() < 1e-9);
            CHECK((load.end[k] - expected(b, bottom)).norm() < 1e-9);
        }
    }
}

TEST_CASE("region edges follow MOVE and MIRROR", "[plane][build_plane]")
{
    Plate plate(RegionMethod::Structured);
    plate.load(edgesOf(plate.region, {1}), s::EdgeLoad{.kind = s::EdgeLoad::Kind::Pressure,
                                                       .axes = {},
                                                       .start = Eigen::Vector2d(1.0, 0.0),
                                                       .end = {},
                                                       .linear = false});
    const auto transform = [&](const fem::geom::Similarity& similarity) {
        const Entity before = *plate.drawing.find(plate.region);
        DrawingEdit edit;
        edit.removed.push_back(before);
        edit.added.push_back(fem::geom::transformed(before, similarity, plate.region));
        fem::geom::noteReversed(edit, before, similarity);
        plate.drawing.apply(edit);
        const s::Followed followed =
            s::followEntities(plate.document, edit.derived, &plate.drawing);
        plate.document.apply(followed.edit);
        return edit.derived.size();
    };
    // The x of every side of the load.
    const auto sidesAt = [&](double x) {
        const s::MeshContext mesh = meshed(plate.drawing, 0.5);
        const s::BuildResult built = plate.build(mesh);
        CHECK(built.issues.empty());
        REQUIRE(built.model.edgeLoads.size() == 1);
        const c::EdgeLoad& load = built.model.edgeLoads.front();
        CHECK(load.sides.size() == 4);
        for (const c::ElementSide& side : load.sides) {
            const auto [a, b] = sideEnds(*mesh.mesh, side);
            CHECK(std::abs(a.x() - x) < 1e-9);
            CHECK(std::abs(b.x() - x) < 1e-9);
        }
    };

    SECTION("MOVE keeps the edge")
    {
        fem::geom::Similarity move;
        move.shift = Vec3(10, 0, 0);
        CHECK(transform(move) == 0);
        sidesAt(14.0);
    }
    SECTION("MIRROR: edge i of n is now n - 1 - i")
    {
        const auto mirror = fem::geom::Similarity::mirror(Vec3::Zero(), Vec3(0, 1, 0), 1e-9);
        REQUIRE(mirror.has_value());
        CHECK(transform(mirror.value_or(fem::geom::Similarity{})) == 1);
        const auto* load = std::get_if<s::LoadItem>(&plate.document.items().back());
        REQUIRE(load != nullptr);
        REQUIRE(load->targets.regionEdges.size() == 1);
        CHECK(load->targets.regionEdges.front().edge == 2);
        sidesAt(-4.0);
    }
}

TEST_CASE("region edges that are not there", "[plane][build_plane]")
{
    Plate plate(RegionMethod::Free);
    const s::ItemId load =
        plate.load(edgesOf(plate.region, {7}), s::EdgeLoad{.kind = s::EdgeLoad::Kind::Pressure,
                                                           .axes = {},
                                                           .start = Eigen::Vector2d(1.0, 0.0),
                                                           .end = {},
                                                           .linear = false});
    const s::MeshContext mesh = meshed(plate.drawing, 0.5);
    const s::BuildResult built = plate.build(mesh);
    REQUIRE(built.issues.size() == 1);
    CHECK(built.issues.front().kind == IssueKind::UnknownEdge);
    CHECK(built.issues.front().item == load);
    CHECK(built.model.edgeLoads.empty());
    CHECK(s::targetState(edgesOf(plate.region, {7}), plate.drawing, mesh) ==
          s::TargetState::UnknownEdge);
    CHECK(s::targetState(edgesOf(plate.region, {1, 2}, 1), plate.drawing, mesh) ==
          s::TargetState::UnknownEdge);
    CHECK(s::targetState(edgesOf(plate.region, {3}), plate.drawing, mesh) == s::TargetState::Valid);
    CHECK(s::targetState(edgesOf(EntityId{999}, {0}), plate.drawing, mesh) ==
          s::TargetState::MissingEntity);

    SECTION("a mesh without the borders")
    {
        s::MeshContext bare = mesh;
        auto map = std::make_shared<fem::mesher::LineMeshMap>(*mesh.map);
        map->borders.clear();
        bare.map = std::move(map);
        Plate other(RegionMethod::Free);
        other.load(edgesOf(other.region, {0}), s::EdgeLoad{.kind = s::EdgeLoad::Kind::Pressure,
                                                           .axes = {},
                                                           .start = Eigen::Vector2d(1.0, 0.0),
                                                           .end = {},
                                                           .linear = false});
        CHECK(hasIssue(other.build(bare).issues, IssueKind::EntityNotMeshed));
    }
}

TEST_CASE("supports, forces and springs on region edges and points", "[plane][build_plane]")
{
    Plate plate(RegionMethod::Structured);
    const EntityId corner = addPoint(plate.drawing, Vec3(4, 2, 0));
    s::SupportItem fixed{.id = {}, .targets = edgesOf(plate.region, {3}), .held = {}};
    fixed.held[static_cast<std::size_t>(c::DofType::U)] = true;
    added(plate.document, s::assign(plate.document, fixed));
    plate.load(edgesOf(plate.region, {1}),
               c::NodalForce{.nodes = {}, .force = Vec3(1.0, 0.0, 0.0)});
    added(plate.document,
          s::assign(plate.document, s::SpringItem{.id = {},
                                                  .targets = edgesOf(plate.region, {0}),
                                                  .axes = c::EdgeAxes::NormalTangent,
                                                  .translational = Vec3(100.0, 5.0, 7.0),
                                                  .rotational = Vec3::Zero()}));
    added(plate.document,
          s::assign(plate.document, s::SpringItem{.id = {},
                                                  .targets = entities({corner}),
                                                  .axes = c::EdgeAxes::Global,
                                                  .translational = Vec3(1.0, 2.0, 0.0),
                                                  .rotational = Vec3(0.0, 0.0, 3.0)}));
    const s::MeshContext mesh = meshed(plate.drawing, 0.5);
    const s::BuildResult built = plate.build(mesh);
    CHECK(built.issues.empty());
    const c::Mesh& m = *mesh.mesh;
    const auto xOf = [&](c::ExternalId id) {
        return m.nodeCoordinates(checked(m.findNode(id))).x();
    };
    // The support on the 5 nodes of the left edge.
    REQUIRE(built.model.restraints.size() == 1);
    const auto& held = std::get<c::NodeIds>(built.model.restraints.front().nodes).ids;
    CHECK(held.size() == 5);
    for (const c::ExternalId id : held) {
        CHECK(std::abs(xOf(id)) < 1e-9);
    }
    REQUIRE(built.model.nodalForces.size() == 1);
    const auto& pushed = std::get<c::NodeIds>(built.model.nodalForces.front().nodes).ids;
    CHECK(pushed.size() == 5);
    for (const c::ExternalId id : pushed) {
        CHECK(std::abs(xOf(id) - 4.0) < 1e-9);
    }
    // REQ-024-14: a spring on an edge, on the sides; on a point, on its node.
    REQUIRE(built.model.edgeSprings.size() == 1);
    const c::EdgeSpring& spring = built.model.edgeSprings.front();
    CHECK(spring.axes == c::EdgeAxes::NormalTangent);
    CHECK(spring.stiffness == Eigen::Vector2d(100.0, 5.0));
    CHECK(spring.sides.size() == 8);
    for (const c::ElementSide& side : spring.sides) {
        const auto [a, b] = sideEnds(m, side);
        CHECK(std::abs(a.y()) < 1e-9);
        CHECK(std::abs(b.y()) < 1e-9);
    }
    REQUIRE(built.model.nodalSprings.size() == 1);
    const c::NodalSpring& nodal = built.model.nodalSprings.front();
    CHECK(nodal.translational == Vec3(1.0, 2.0, 0.0));
    CHECK(nodal.rotational == Vec3(0.0, 0.0, 3.0));
    const auto& at = std::get<c::NodeIds>(nodal.nodes).ids;
    REQUIRE(at.size() == 1);
    CHECK((m.nodeCoordinates(checked(m.findNode(at.front()))) - Vec3(4, 2, 0)).norm() < 1e-9);

    SECTION("a later spring on the same edge takes it")
    {
        const s::ItemId later =
            added(plate.document,
                  s::assign(plate.document, s::SpringItem{.id = {},
                                                          .targets = edgesOf(plate.region, {0, 2}),
                                                          .axes = c::EdgeAxes::Global,
                                                          .translational = Vec3(1.0, 1.0, 0.0),
                                                          .rotational = Vec3::Zero()}));
        int springs = 0;
        for (const s::Item& item : plate.document.items()) {
            if (const auto* one = std::get_if<s::SpringItem>(&item); one != nullptr) {
                ++springs;
                if (one->id != later) {
                    CHECK(one->targets.regionEdges.empty());
                }
            }
        }
        CHECK(springs == 2); // the edge spring before had only edge 0: gone
    }
}

TEST_CASE("unassigned lines on region borders are inactive", "[plane][build_plane]")
{
    Plate plate(RegionMethod::Free);
    const EntityId border = addLine(plate.drawing, Vec3(0, 0, 0), Vec3(4, 0, 0));
    const EntityId away = addLine(plate.drawing, Vec3(6, 0, 0), Vec3(7, 0, 0));
    const s::MeshContext mesh = meshed(plate.drawing, 0.5);
    const s::BuildResult built = plate.build(mesh);
    CHECK(built.issues.empty());
    const std::set<c::ExternalId> inactive(built.model.inactive.ids.begin(),
                                           built.model.inactive.ids.end());
    const auto& map = *mesh.map;
    int onBorder = 0;
    for (std::size_t e = 0; e < map.elements.size(); ++e) {
        const c::ExternalId id = mesh.mesh->elementId(static_cast<c::ElementIndex>(e));
        if (map.elements[e].entity == border) {
            ++onBorder;
            CHECK(inactive.contains(id));
        } else {
            CHECK_FALSE(inactive.contains(id));
        }
    }
    CHECK(onBorder == 8);
    CHECK(inactive.size() == 8);
    // The line away from the region is still an unassigned bar: an error of
    // the core validation.
    const auto issues =
        s::checkModel(plate.document, plate.drawing, mesh, {.item = plate.loadCase});
    CHECK(hasIssue(issues, IssueKind::Core));
    (void)away;

    SECTION("a bar assignment keeps them")
    {
        added(plate.document,
              s::addItem(plate.document,
                         s::SectionItem{
                             .id = {},
                             .data = {.name = "bar", .shape = c::Rectangle{.b = 0.1, .h = 0.1}}}));
        added(plate.document,
              s::assign(plate.document, s::BarAssignment{.id = {},
                                                         .targets = entities({border}),
                                                         .data = {.elements = {},
                                                                  .kind = c::ElementKind::Truss2D,
                                                                  .material = "steel",
                                                                  .section = "bar"}}));
        CHECK(plate.build(mesh).model.inactive.ids.empty());
    }
}

TEST_CASE("temperature and initial strain on a region", "[plane][build_plane]")
{
    Plate plate(RegionMethod::Free);
    plate.load(entities({plate.region}), c::TemperatureChange{.elements = {}, .deltaT = 20.0});
    plate.load(
        entities({plate.region}),
        c::PlaneInitialStrain{.elements = {}, .strain = {.xx = 1e-3, .yy = 0, .xy = 0, .zz = 0}});
    const s::MeshContext mesh = meshed(plate.drawing, 0.5);
    const s::BuildResult built = plate.build(mesh);
    CHECK(built.issues.empty());
    REQUIRE(built.model.temperatureChanges.size() == 1);
    CHECK(static_cast<int>(idsOf(built.model.temperatureChanges.front().elements).size()) ==
          mesh.mesh->elementCount());
    REQUIRE(built.model.planeInitialStrains.size() == 1);
    CHECK(static_cast<int>(idsOf(built.model.planeInitialStrains.front().elements).size()) ==
          mesh.mesh->elementCount());
}

TEST_CASE("the units of the 2D items", "[plane][build_plane]")
{
    using s::UnitSystem;
    s::Item plane = s::PlaneAssignmentItem{
        .id = {},
        .targets = {},
        .data = {.elements = {}, .state = {}, .material = "steel", .thickness = 0.2, .quad = {}}};
    s::Item nodal = s::SpringItem{.id = {},
                                  .targets = {},
                                  .axes = {},
                                  .translational = Vec3(1000.0, 2000.0, 0.0),
                                  .rotational = Vec3(0.0, 0.0, 5.0)};
    s::Item edge = s::SpringItem{.id = {},
                                 .targets = edgesOf(EntityId{1}, {0}),
                                 .axes = {},
                                 .translational = Vec3(1e6, 2e6, 0.0),
                                 .rotational = Vec3::Zero()};
    s::Item load = s::LoadItem{.id = {},
                               .loadCase = {},
                               .targets = {},
                               .action = s::EdgeLoad{.kind = s::EdgeLoad::Kind::Traction,
                                                     .axes = {},
                                                     .start = Eigen::Vector2d(1e6, 3e6),
                                                     .end = Eigen::Vector2d(2e6, 0.0),
                                                     .linear = true}};
    const std::vector<s::Item> before{plane, nodal, edge, load};
    for (s::Item* item : {&plane, &nodal, &edge, &load}) {
        s::convertItem(*item, UnitSystem::NewtonMetre, UnitSystem::NewtonMillimetre);
    }
    CHECK(std::abs(std::get<s::PlaneAssignmentItem>(plane).data.thickness - 200.0) < 1e-9);
    CHECK((std::get<s::SpringItem>(nodal).translational - Vec3(1.0, 2.0, 0.0)).norm() < 1e-12);
    CHECK((std::get<s::SpringItem>(nodal).rotational - Vec3(0.0, 0.0, 5000.0)).norm() < 1e-9);
    CHECK((std::get<s::SpringItem>(edge).translational - Vec3(1.0, 2.0, 0.0)).norm() < 1e-12);
    const auto& traction = std::get<s::EdgeLoad>(std::get<s::LoadItem>(load).action);
    CHECK((traction.start - Eigen::Vector2d(1.0, 3.0)).norm() < 1e-12);
    CHECK((traction.end - Eigen::Vector2d(2.0, 0.0)).norm() < 1e-12);
    for (s::Item* item : {&plane, &nodal, &edge, &load}) {
        s::convertItem(*item, UnitSystem::NewtonMillimetre, UnitSystem::NewtonMetre);
    }
    CHECK(std::abs(std::get<s::PlaneAssignmentItem>(plane).data.thickness - 0.2) < 1e-12);
    CHECK((std::get<s::SpringItem>(nodal).translational -
           std::get<s::SpringItem>(before[1]).translational)
              .norm() < 1e-9);
    CHECK((std::get<s::SpringItem>(edge).translational -
           std::get<s::SpringItem>(before[2]).translational)
              .norm() < 1e-6);
    CHECK((std::get<s::EdgeLoad>(std::get<s::LoadItem>(load).action).start -
           std::get<s::EdgeLoad>(std::get<s::LoadItem>(before[3]).action).start)
              .norm() < 1e-6);
}

TEST_CASE("followEntities reverses the edges of each loop", "[plane][build_plane][follow]")
{
    Drawing drawing;
    fem::geom::RegionEntity region;
    const auto loopOf = [](const std::vector<Vec3>& p) {
        fem::geom::RegionLoop loop;
        for (std::size_t k = 0; k < p.size(); ++k) {
            loop.push_back(
                {.shape = fem::geom::LineEntity{.start = p[k], .end = p[(k + 1) % p.size()]},
                 .reversed = false});
        }
        return loop;
    };
    region.loops.push_back(loopOf({Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 4, 0), Vec3(0, 4, 0)}));
    region.loops.push_back(loopOf({Vec3(1, 1, 0), Vec3(1, 2, 0), Vec3(2, 1, 0)}));
    const EntityId id = drawing.nextId();
    drawing.apply({.removed = {}, .added = {Entity{.id = id, .shape = std::move(region)}}});
    s::Document document;
    s::Targets targets = edgesOf(id, {0, 3});
    targets.regionEdges.push_back({.region = id, .loop = 1, .edge = 0});
    targets.regionEdges.push_back({.region = EntityId{77}, .loop = 0, .edge = 0});
    const s::ItemId spring =
        added(document, s::assign(document, s::SpringItem{.id = {},
                                                          .targets = targets,
                                                          .axes = {},
                                                          .translational = Vec3::Zero(),
                                                          .rotational = Vec3::Zero()}));
    const std::vector<fem::geom::Derivation> derived{
        {.kind = fem::geom::Derivation::Kind::Reversed, .entity = id, .from = {id}}};
    // Without the drawing, nothing to remap.
    CHECK(s::followEntities(document, derived).edit.added.empty());
    const s::Followed followed = s::followEntities(document, derived, &drawing);
    REQUIRE(followed.edit.added.size() == 1);
    const auto& after = std::get<s::SpringItem>(followed.edit.added.front());
    CHECK(after.id == spring);
    REQUIRE(after.targets.regionEdges.size() == 4);
    CHECK(after.targets.regionEdges[0].edge == 3);
    CHECK(after.targets.regionEdges[1].edge == 0);
    CHECK(after.targets.regionEdges[2].edge == 2);
    CHECK(after.targets.regionEdges[3].edge == 0);
}
