#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/mesher/drawing_mesher.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <stop_token>
#include <string>
#include <utility>
#include <vector>

// NOLINTBEGIN(bugprone-unchecked-optional-access): REQUIRE checks them.

namespace {

using fem::core::ElementType;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::LineEntity;
using fem::geom::PointEntity;
using fem::geom::RegionEdge;
using fem::geom::RegionEntity;
using fem::geom::RegionLoop;
using fem::geom::Vec3;
using fem::mesher::DrawingMeshError;
using fem::mesher::DrawingMeshOptions;
using fem::mesher::meshDrawing;

EntityId add(Drawing& drawing, fem::geom::EntityShape shape)
{
    const EntityId id = drawing.nextId();
    DrawingEdit edit;
    edit.added.push_back(Entity{.id = id, .shape = std::move(shape)});
    drawing.apply(edit);
    return id;
}

EntityId addLine(Drawing& drawing, const Vec3& a, const Vec3& b)
{
    return add(drawing, LineEntity{.start = a, .end = b});
}

RegionLoop loopOf(const std::vector<Vec3>& points)
{
    RegionLoop loop;
    for (std::size_t k = 0; k < points.size(); ++k) {
        loop.push_back(RegionEdge{
            .shape = LineEntity{.start = points[k], .end = points[(k + 1) % points.size()]},
            .reversed = false});
    }
    return loop;
}

// The rectangle [x0, x1] x [y0, y1] in z = 0, counterclockwise.
EntityId addRectangle(Drawing& drawing, double x0, double y0, double x1, double y1,
                      fem::geom::RegionElement element = fem::geom::RegionElement::Quad)
{
    RegionEntity region;
    region.loops.push_back(
        loopOf({Vec3(x0, y0, 0), Vec3(x1, y0, 0), Vec3(x1, y1, 0), Vec3(x0, y1, 0)}));
    region.mesh.element = element;
    return add(drawing, std::move(region));
}

DrawingMeshOptions sized(double h)
{
    DrawingMeshOptions options;
    options.lines.defaults.length = h;
    return options;
}

std::string groupName(EntityId id)
{
    return fem::mesher::entityGroupName(id);
}

// The nodes of the group of `id`, sorted.
std::vector<fem::core::NodeIndex> nodesOf(const fem::core::Mesh& mesh, EntityId id)
{
    const fem::core::Group* group = mesh.findGroup(groupName(id), 2);
    if (group == nullptr) {
        group = mesh.findGroup(groupName(id), 1);
    }
    if (group == nullptr) {
        group = mesh.findGroup(groupName(id), 0);
    }
    REQUIRE(group != nullptr);
    return mesh.groupNodes(*group);
}

bool hasNodeAt(const fem::core::Mesh& mesh, const std::vector<fem::core::NodeIndex>& nodes,
               const Vec3& p)
{
    return std::ranges::any_of(
        nodes, [&](fem::core::NodeIndex n) { return (mesh.nodeCoordinates(n) - p).norm() < 1e-9; });
}

} // namespace

// T06 (REQ-021-11, 16, AC-4): a beam on the border of a region is divided at
// the nodes of the region and shares them; a bar ending on a node too.
TEST_CASE("a beam on a region border shares its nodes", "[mesher][drawing]")
{
    Drawing drawing;
    const EntityId region = addRectangle(drawing, 0, 0, 4, 2);
    const EntityId beam = addLine(drawing, Vec3(0, 0, 0), Vec3(4, 0, 0));
    const EntityId hanger = addLine(drawing, Vec3(2, 0, 0), Vec3(2, -3, 0));
    const auto result = meshDrawing(drawing, sized(1.0));
    REQUIRE(result.has_value());
    const fem::core::Mesh& mesh = result->mesh;
    CHECK(mesh.elementCount(ElementType::Quad4) == 8);
    // The beam: one element per division of the side.
    CHECK(mesh.findGroup(groupName(beam), 1)->elements.size() == 4);
    CHECK(mesh.findGroup(groupName(hanger), 1)->elements.size() == 3);
    CHECK(mesh.nodeCount() == 15 + 3);
    const auto regionNodes = nodesOf(mesh, region);
    for (const fem::core::NodeIndex n : nodesOf(mesh, beam)) {
        CHECK(std::ranges::binary_search(regionNodes, n));
    }
    CHECK(hasNodeAt(mesh, regionNodes, Vec3(2, 0, 0)));
    CHECK(result->report.regions.unlinked.empty());
    CHECK(result->report.regions.snapped.empty());
    CHECK_FALSE(result->report.lines.splits.empty()); // the T joint of the hanger
}

// T06 (REQ-021-09): two regions on a common side share its nodes.
TEST_CASE("regions with a common side share its nodes", "[mesher][drawing]")
{
    Drawing drawing;
    addRectangle(drawing, 0, 0, 4, 2);
    addRectangle(drawing, 4, 0, 6, 2);
    const auto result = meshDrawing(drawing, sized(1.0));
    REQUIRE(result.has_value());
    CHECK(result->mesh.elementCount(ElementType::Quad4) == 8 + 4);
    CHECK(result->mesh.nodeCount() == 15 + 9 - 3);
    CHECK(result->report.regions.meshed.size() == 2);
}

// T06 (REQ-021-11): the end of a bar on a border pulls the nearest node of
// the side when it is within half an element; else the mesh is refused.
TEST_CASE("a bar end pulls a border node", "[mesher][drawing]")
{
    Drawing drawing;
    const EntityId region = addRectangle(drawing, 0, 0, 4, 2);

    SECTION("near a node: the node moves")
    {
        const EntityId bar = addLine(drawing, Vec3(2.3, 0, 0), Vec3(2.3, -3, 0));
        const auto result = meshDrawing(drawing, sized(1.0));
        REQUIRE(result.has_value());
        REQUIRE(result->report.regions.snapped.size() == 1);
        CHECK(result->report.regions.snapped.front().first == bar);
        CHECK(result->mesh.nodeCount() == 15 + 3);
        const auto regionNodes = nodesOf(result->mesh, region);
        CHECK(hasNodeAt(result->mesh, regionNodes, Vec3(2.3, 0, 0)));
        CHECK_FALSE(hasNodeAt(result->mesh, regionNodes, Vec3(2, 0, 0)));
    }
    SECTION("too far from a node that can move: refused")
    {
        const EntityId bar = addLine(drawing, Vec3(0.4, 0, 0), Vec3(0.4, -3, 0));
        const auto result = meshDrawing(drawing, sized(1.0));
        REQUIRE_FALSE(result.has_value());
        CHECK(result.error().kind == DrawingMeshError::Kind::BarOffNode);
        REQUIRE(result.error().conflicts.size() == 1);
        CHECK(result.error().conflicts.front().first == bar);
        CHECK(result.error().conflicts.front().second == region);
        CHECK((result.error().conflicts.front().at - Vec3(0.4, 0, 0)).norm() < 1e-9);
    }
}

// T06 (REQ-021-10): two regions touching on part of a side.
TEST_CASE("a partial contact between regions is refused", "[mesher][drawing]")
{
    Drawing drawing;
    const EntityId first = addRectangle(drawing, 0, 0, 4, 2);
    const EntityId second = addRectangle(drawing, 0.3, 2, 2.3, 4);
    const auto result = meshDrawing(drawing, sized(1.0));
    REQUIRE_FALSE(result.has_value());
    CHECK(result.error().kind == DrawingMeshError::Kind::PartialContact);
    REQUIRE(result.error().conflicts.size() == 1);
    CHECK(result.error().conflicts.front().first == first);
    CHECK(result.error().conflicts.front().second == second);
    CHECK(std::abs(result.error().conflicts.front().at.y() - 2.0) < 1e-9);
}

// T06 (REQ-021-12): a bar and a point inside a region are meshed apart and
// reported.
TEST_CASE("a bar and a point inside a region are not linked", "[mesher][drawing]")
{
    Drawing drawing;
    addRectangle(drawing, 0, 0, 4, 2);
    const EntityId bar = addLine(drawing, Vec3(1, 0.5, 0), Vec3(3, 0.5, 0));
    const EntityId point = add(drawing, PointEntity{.position = Vec3(2, 1.5, 0)});
    const EntityId outside = addLine(drawing, Vec3(5, 0, 0), Vec3(6, 0, 0));
    const auto result = meshDrawing(drawing, sized(1.0));
    REQUIRE(result.has_value());
    CHECK(result->report.regions.unlinked == std::vector<EntityId>{bar, point});
    CHECK(result->mesh.nodeCount() == 15 + 3 + 1 + 2);
    CHECK(result->mesh.elementCount() == 8 + 2 + 1 + 1);
    CHECK(result->mesh.findGroup(groupName(outside), 1) != nullptr);
}

// T06 (REQ-021-15, 16): the map, the groups and the report.
TEST_CASE("the map and the report of a drawing mesh", "[mesher][drawing]")
{
    Drawing drawing;
    const EntityId region = addRectangle(drawing, 0, 0, 4, 2);
    const auto result = meshDrawing(drawing, sized(1.0));
    REQUIRE(result.has_value());
    const auto& map = result->map;
    REQUIRE(map.elements.size() == 8);
    for (const auto& origin : map.elements) {
        CHECK(origin.entity == region);
        CHECK(origin.segment == 0);
    }
    REQUIRE(map.nodes.size() == 15);
    REQUIRE(map.borders.size() == 15);
    int onBorder = 0;
    int corners = 0;
    for (std::size_t n = 0; n < 15; ++n) {
        CHECK(map.nodes[n].entities == std::vector<EntityId>{region});
        if (!map.borders[n].empty()) {
            ++onBorder;
        }
        if (map.borders[n].size() == 2) {
            ++corners;
        }
        for (const auto& b : map.borders[n]) {
            CHECK(b.region == region);
            CHECK(b.side >= 0);
            CHECK(b.side < 4);
        }
    }
    CHECK(onBorder == 12);
    CHECK(corners == 4);
    const auto& report = result->report;
    CHECK(report.nodes == 15);
    CHECK(report.elements == 8);
    CHECK(report.elementsByType[static_cast<std::size_t>(ElementType::Quad4)] == 8);
    REQUIRE(report.regions.meshed.size() == 1);
    auto divisions = report.regions.meshed.front().divisions;
    std::ranges::sort(divisions);
    CHECK(divisions == std::array<int, 2>{2, 4});
    CHECK(result->mesh.findGroup(groupName(region), 2) != nullptr);

    SECTION("triangles")
    {
        Drawing tri;
        addRectangle(tri, 0, 0, 4, 2, fem::geom::RegionElement::Tri);
        const auto split = meshDrawing(tri, sized(1.0));
        REQUIRE(split.has_value());
        CHECK(split->mesh.elementCount(ElementType::Tri3) == 16);
        CHECK(split->mesh.nodeCount() == 15);
    }
}

// T06 (REQ-021-17, NFR-021-02): the same mesh with any number of threads.
TEST_CASE("a drawing is meshed alike with 1 and 8 threads", "[mesher][drawing]")
{
    Drawing drawing;
    for (int k = 0; k < 6; ++k) {
        addRectangle(drawing, 2.0 * k, 0, 2.0 * (k + 1), 3);
    }
    addLine(drawing, Vec3(0, 3, 0), Vec3(12, 3, 0));
    addLine(drawing, Vec3(3, 3, 0), Vec3(3, 6, 0));
    DrawingMeshOptions one = sized(0.5);
    one.threads = 1;
    DrawingMeshOptions eight = sized(0.5);
    eight.threads = 8;
    const auto a = meshDrawing(drawing, one);
    const auto b = meshDrawing(drawing, eight);
    REQUIRE(a.has_value());
    REQUIRE(b.has_value());
    REQUIRE(a->mesh.nodeCount() == b->mesh.nodeCount());
    REQUIRE(a->mesh.elementCount() == b->mesh.elementCount());
    for (int n = 0; n < a->mesh.nodeCount(); ++n) {
        CHECK(a->mesh.nodeCoordinates(n) == b->mesh.nodeCoordinates(n));
    }
    for (int e = 0; e < a->mesh.elementCount(); ++e) {
        CHECK(std::ranges::equal(a->mesh.elementNodes(e), b->mesh.elementNodes(e)));
    }
}

// T06 (REQ-021-18): progress and cancellation.
TEST_CASE("a drawing mesh reports progress and can be cancelled", "[mesher][drawing]")
{
    Drawing drawing;
    addRectangle(drawing, 0, 0, 4, 2);
    std::vector<double> steps;
    fem::mesher::MeshProgress progress;
    progress.report = [&](double f) { steps.push_back(f); };
    const auto done = meshDrawing(drawing, sized(1.0), progress);
    REQUIRE(done.has_value());
    REQUIRE_FALSE(steps.empty());
    CHECK(std::ranges::is_sorted(steps));
    CHECK(steps.back() == 1.0);

    std::stop_source source;
    source.request_stop();
    progress.stop = source.get_token();
    const auto cancelled = meshDrawing(drawing, sized(1.0), progress);
    REQUIRE_FALSE(cancelled.has_value());
    CHECK(cancelled.error().kind == DrawingMeshError::Kind::Cancelled);
}

// T06: nothing to mesh.
TEST_CASE("a drawing with nothing to mesh", "[mesher][drawing]")
{
    SECTION("empty")
    {
        const Drawing drawing;
        const auto result = meshDrawing(drawing, sized(1.0));
        REQUIRE_FALSE(result.has_value());
        CHECK(result.error().kind == DrawingMeshError::Kind::Nothing);
    }
    SECTION("only a region with a hole")
    {
        Drawing drawing;
        RegionEntity region;
        region.loops.push_back(
            loopOf({Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 4, 0), Vec3(0, 4, 0)}));
        region.loops.push_back(
            loopOf({Vec3(1, 1, 0), Vec3(1, 2, 0), Vec3(2, 2, 0), Vec3(2, 1, 0)}));
        const EntityId id = add(drawing, std::move(region));
        const auto result = meshDrawing(drawing, sized(1.0));
        REQUIRE_FALSE(result.has_value());
        CHECK(result.error().kind == DrawingMeshError::Kind::Nothing);
        REQUIRE(result.error().leftOut.size() == 1);
        CHECK(result.error().leftOut.front().first == id);
        CHECK(result.error().leftOut.front().second == fem::mesher::RegionLeftOut::Holes);
    }
}

// NOLINTEND(bugprone-unchecked-optional-access)
