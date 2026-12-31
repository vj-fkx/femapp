#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/mesher/drawing_mesher.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <map>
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
using fem::geom::RegionMethod;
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

// The rectangle [x0, x1] x [y0, y1] in z = 0, counterclockwise; structured
// as in 021 unless told otherwise (022 T08: the default is free).
EntityId addRectangle(Drawing& drawing, double x0, double y0, double x1, double y1,
                      fem::geom::RegionElement element = fem::geom::RegionElement::Quad,
                      RegionMethod method = RegionMethod::Structured)
{
    RegionEntity region;
    region.loops.push_back(
        loopOf({Vec3(x0, y0, 0), Vec3(x1, y0, 0), Vec3(x1, y1, 0), Vec3(x0, y1, 0)}));
    region.mesh.element = element;
    region.mesh.method = method;
    return add(drawing, std::move(region));
}

// A free rectangle (022).
EntityId addFree(Drawing& drawing, double x0, double y0, double x1, double y1,
                 fem::geom::RegionElement element = fem::geom::RegionElement::Tri)
{
    return addRectangle(drawing, x0, y0, x1, y1, element, RegionMethod::Free);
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

    // NOLINTNEXTLINE(misc-const-correctness): request_stop() is const only in libstdc++.
    std::stop_source source;
    source.request_stop();
    progress.stop = source.get_token();
    const auto cancelled = meshDrawing(drawing, sized(1.0), progress);
    REQUIRE_FALSE(cancelled.has_value());
    CHECK(cancelled.error().kind == DrawingMeshError::Kind::Cancelled);
}

// 023 T03 (REQ-023-19): the stages: regions k of n as each one ends, then
// the bars; the fraction only grows, on 1 and 8 threads.
TEST_CASE("a drawing mesh reports its stages", "[mesher][drawing]")
{
    Drawing drawing;
    for (int k = 0; k < 6; ++k) {
        addFree(drawing, 2.0 * k, 0, 2.0 * (k + 1), 2);
    }
    addRectangle(drawing, 12, 0, 14, 2);
    addLine(drawing, Vec3(0, 3, 0), Vec3(14, 3, 0));
    for (const int threads : {1, 8}) {
        INFO("threads " << threads);
        struct Step
        {
            fem::mesher::MeshStage stage;
            int done;
            int total;
        };
        std::vector<Step> stages;
        std::vector<double> fractions;
        fem::mesher::MeshProgress progress;
        progress.report = [&](double f) { fractions.push_back(f); };
        progress.stage = [&](fem::mesher::MeshStage s, int done, int total) {
            stages.push_back({.stage = s, .done = done, .total = total});
        };
        DrawingMeshOptions options = sized(0.5);
        options.threads = threads;
        const auto result = meshDrawing(drawing, options, progress);
        REQUIRE(result.has_value());
        CHECK(std::ranges::is_sorted(fractions));
        CHECK(fractions.back() == 1.0);
        // Regions 0 of 7, ..., 7 of 7, then the bars.
        REQUIRE(stages.size() == 9);
        for (int k = 0; k <= 7; ++k) {
            const Step& step = stages[static_cast<std::size_t>(k)];
            CHECK(step.stage == fem::mesher::MeshStage::Regions);
            CHECK(step.done == k);
            CHECK(step.total == 7);
        }
        CHECK(stages.back().stage == fem::mesher::MeshStage::Bars);
        // The fraction moves with the regions, from 0.25 to 0.85.
        const auto inRegions = std::ranges::count_if(
            fractions, [](double f) { return f > 0.25 && f <= 0.85 + 1e-12; });
        CHECK(inRegions >= 7);
    }

    // Bars only: no region stage.
    Drawing bars;
    addLine(bars, Vec3(0, 0, 0), Vec3(1, 0, 0));
    std::vector<fem::mesher::MeshStage> seen;
    fem::mesher::MeshProgress progress;
    progress.stage = [&](fem::mesher::MeshStage s, int, int) { seen.push_back(s); };
    REQUIRE(meshDrawing(bars, sized(0.5), progress).has_value());
    CHECK(seen == std::vector<fem::mesher::MeshStage>{fem::mesher::MeshStage::Bars});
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
}

// NOLINTEND(bugprone-unchecked-optional-access)

// --- 022 (T08): free regions in meshDrawing -------------------------------

namespace {

using fem::mesher::RegionLeftOut;

double elementArea(const fem::core::Mesh& mesh, int e)
{
    const auto nodes = mesh.elementNodes(e);
    Vec3 sum = Vec3::Zero();
    for (std::size_t k = 0; k < nodes.size(); ++k) {
        const Vec3 a = mesh.nodeCoordinates(nodes[k]);
        const Vec3 b = mesh.nodeCoordinates(nodes[(k + 1) % nodes.size()]);
        sum += a.cross(b);
    }
    return 0.5 * sum.z();
}

// The area of the 2D elements; every one counterclockwise (positive).
double regionArea(const fem::core::Mesh& mesh)
{
    double total = 0.0;
    for (int e = 0; e < mesh.elementCount(); ++e) {
        const ElementType type = mesh.elementType(e);
        if (type != ElementType::Tri3 && type != ElementType::Quad4) {
            continue;
        }
        const double area = elementArea(mesh, e);
        CHECK(area > 0.0);
        total += area;
    }
    return total;
}

// The length of the edges of the 2D elements used once (the outline of the
// mesh): a conforming mesh has no other edge used once.
double outlineLength(const fem::core::Mesh& mesh)
{
    std::map<std::pair<fem::core::NodeIndex, fem::core::NodeIndex>, int> count;
    for (int e = 0; e < mesh.elementCount(); ++e) {
        const ElementType type = mesh.elementType(e);
        if (type != ElementType::Tri3 && type != ElementType::Quad4) {
            continue;
        }
        const auto nodes = mesh.elementNodes(e);
        for (std::size_t k = 0; k < nodes.size(); ++k) {
            const auto a = nodes[k];
            const auto b = nodes[(k + 1) % nodes.size()];
            ++count[{std::min(a, b), std::max(a, b)}];
        }
    }
    double length = 0.0;
    for (const auto& [edge, n] : count) {
        CHECK(n <= 2);
        if (n == 1) {
            length += (mesh.nodeCoordinates(edge.first) - mesh.nodeCoordinates(edge.second)).norm();
        }
    }
    return length;
}

bool allOfType(const fem::core::Mesh& mesh, ElementType type)
{
    for (int e = 0; e < mesh.elementCount(); ++e) {
        const ElementType t = mesh.elementType(e);
        if ((t == ElementType::Tri3 || t == ElementType::Quad4) && t != type) {
            return false;
        }
    }
    return true;
}

} // namespace

// T08 (REQ-022-01, 04, 07, 17): a region is free by default; Tri gives
// triangles, the report the method, the elements and the least angle.
TEST_CASE("a free region in meshDrawing", "[mesher][drawing][free]")
{
    Drawing drawing;
    RegionEntity plain;
    plain.loops.push_back(loopOf({Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 2, 0), Vec3(0, 2, 0)}));
    plain.mesh.element = fem::geom::RegionElement::Tri;
    const EntityId region = add(drawing, std::move(plain));
    const auto result = meshDrawing(drawing, sized(0.5));
    REQUIRE(result.has_value());
    const fem::core::Mesh& mesh = result->mesh;
    CHECK(allOfType(mesh, ElementType::Tri3));
    CHECK(std::abs(regionArea(mesh) - 8.0) < 1e-9);
    CHECK(std::abs(outlineLength(mesh) - 12.0) < 1e-9);
    REQUIRE(result->report.regions.meshed.size() == 1);
    const auto& summary = result->report.regions.meshed.front();
    CHECK(summary.region == region);
    CHECK(summary.method == RegionMethod::Free);
    CHECK(summary.elements == mesh.elementCount());
    CHECK(summary.minAngle >= 20.0);
    CHECK(result->report.regions.fellBack.empty());
    // REQ-022-19: the border nodes on their loop and edge.
    int corners = 0;
    for (const auto& border : result->map.borders) {
        for (const auto& b : border) {
            CHECK(b.region == region);
            CHECK(b.side == -1);
            CHECK(b.loop == 0);
            CHECK(b.edge >= 0);
            CHECK(b.edge < 4);
        }
        if (border.size() == 2) {
            ++corners;
        }
    }
    CHECK(corners == 4);

    SECTION("Quad: all quadrilaterals")
    {
        Drawing quads;
        addFree(quads, 0, 0, 4, 2, fem::geom::RegionElement::Quad);
        const auto split = meshDrawing(quads, sized(0.5));
        REQUIRE(split.has_value());
        CHECK(allOfType(split->mesh, ElementType::Quad4));
        CHECK(std::abs(regionArea(split->mesh) - 8.0) < 1e-9);
        CHECK(std::abs(outlineLength(split->mesh) - 12.0) < 1e-9);
    }
    SECTION("the size of the region wins over the size of the MESH")
    {
        Drawing finer;
        RegionEntity small;
        small.loops.push_back(loopOf({Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 2, 0), Vec3(0, 2, 0)}));
        small.mesh.element = fem::geom::RegionElement::Tri;
        small.mesh.size = 0.25;
        add(finer, std::move(small));
        const auto fine = meshDrawing(finer, sized(0.5));
        REQUIRE(fine.has_value());
        CHECK(fine->mesh.elementCount() > 2 * mesh.elementCount());
    }
}

// T08 (REQ-022-03): a structured region that cannot be (a hole) is meshed
// free, and the report says why.
TEST_CASE("a structured region with a hole falls back to free", "[mesher][drawing][free]")
{
    Drawing drawing;
    RegionEntity region;
    region.loops.push_back(loopOf({Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 4, 0), Vec3(0, 4, 0)}));
    region.loops.push_back(loopOf({Vec3(1, 1, 0), Vec3(1, 2, 0), Vec3(2, 2, 0), Vec3(2, 1, 0)}));
    region.mesh.method = RegionMethod::Structured;
    region.mesh.element = fem::geom::RegionElement::Tri;
    const EntityId id = add(drawing, std::move(region));
    const auto result = meshDrawing(drawing, sized(0.5));
    REQUIRE(result.has_value());
    REQUIRE(result->report.regions.fellBack.size() == 1);
    CHECK(result->report.regions.fellBack.front().first == id);
    CHECK(result->report.regions.fellBack.front().second == RegionLeftOut::Holes);
    REQUIRE(result->report.regions.meshed.size() == 1);
    CHECK(result->report.regions.meshed.front().method == RegionMethod::Free);
    CHECK(std::abs(regionArea(result->mesh) - 15.0) < 1e-9);
    CHECK(std::abs(outlineLength(result->mesh) - 20.0) < 1e-9);
    // The nodes of the hole on loop 1.
    bool hole = false;
    for (const auto& list : result->map.borders) {
        for (const auto& b : list) {
            hole = hole || b.loop == 1;
        }
    }
    CHECK(hole);
}

// T08 (REQ-022-11): two free regions divide their common side once.
TEST_CASE("free regions with a common side share its nodes", "[mesher][drawing][free]")
{
    Drawing drawing;
    const EntityId left = addFree(drawing, 0, 0, 4, 2);
    const EntityId right = addFree(drawing, 4, 0, 6, 2, fem::geom::RegionElement::Quad);
    const auto result = meshDrawing(drawing, sized(0.5));
    REQUIRE(result.has_value());
    CHECK(std::abs(regionArea(result->mesh) - 12.0) < 1e-9);
    CHECK(std::abs(outlineLength(result->mesh) - 16.0) < 1e-9);
    const auto a = nodesOf(result->mesh, left);
    const auto b = nodesOf(result->mesh, right);
    std::vector<fem::core::NodeIndex> common;
    std::ranges::set_intersection(a, b, std::back_inserter(common));
    CHECK(common.size() >= 3);
    for (const auto n : common) {
        CHECK(std::abs(result->mesh.nodeCoordinates(n).x() - 4.0) < 1e-9);
    }
    // The common side of the Quad region: an even number of segments.
    CHECK((common.size() - 1) % 2 == 0);
}

// T08 (REQ-022-11, design §5.7.4): a free region uses the nodes of the side
// of a structured neighbour; a free Quad neighbour makes it even.
TEST_CASE("a free region next to a structured one", "[mesher][drawing][free]")
{
    Drawing drawing;
    const EntityId grid = addRectangle(drawing, 0, 0, 3, 3);
    const EntityId free = addFree(drawing, 3, 0, 5, 3, fem::geom::RegionElement::Quad);
    const auto result = meshDrawing(drawing, sized(1.0));
    REQUIRE(result.has_value());
    CHECK(std::abs(regionArea(result->mesh) - 15.0) < 1e-9);
    CHECK(std::abs(outlineLength(result->mesh) - 16.0) < 1e-9);
    REQUIRE(result->report.regions.meshed.size() == 2);
    const auto& structured = result->report.regions.meshed.front();
    CHECK(structured.region == grid);
    CHECK(structured.method == RegionMethod::Structured);
    // 3 divisions raised to 4 along the common side.
    CHECK(std::ranges::find(structured.divisions, 4) != structured.divisions.end());
    CHECK(result->report.regions.meshed.back().method == RegionMethod::Free);
    const auto a = nodesOf(result->mesh, grid);
    const auto b = nodesOf(result->mesh, free);
    std::vector<fem::core::NodeIndex> common;
    std::ranges::set_intersection(a, b, std::back_inserter(common));
    CHECK(common.size() == 5);

    SECTION("an own odd division on that side is a conflict")
    {
        Drawing odd;
        RegionEntity region;
        region.loops.push_back(
            loopOf({Vec3(0, 0, 0), Vec3(3, 0, 0), Vec3(3, 3, 0), Vec3(0, 3, 0)}));
        region.mesh.method = RegionMethod::Structured;
        region.mesh.divisions = std::array<int, 2>{3, 3};
        add(odd, std::move(region));
        addFree(odd, 3, 0, 5, 3, fem::geom::RegionElement::Quad);
        const auto refused = meshDrawing(odd, sized(1.0));
        REQUIRE_FALSE(refused.has_value());
        CHECK(refused.error().kind == DrawingMeshError::Kind::DivisionConflict);
    }
}

// T08 (REQ-022-12, 13): bars on the border and inside a free region, and a
// point inside, are edges and nodes of its mesh.
TEST_CASE("bars and points in a free region", "[mesher][drawing][free]")
{
    Drawing drawing;
    const EntityId region = addFree(drawing, 0, 0, 4, 2);
    const EntityId beam = addLine(drawing, Vec3(0, 0, 0), Vec3(4, 0, 0));
    const EntityId inside = addLine(drawing, Vec3(1, 1, 0), Vec3(3, 1, 0));
    const EntityId hanger = addLine(drawing, Vec3(2, 2, 0), Vec3(2, 4, 0));
    const EntityId point = add(drawing, PointEntity{.position = Vec3(0.5, 1.5, 0)});
    const auto result = meshDrawing(drawing, sized(0.5));
    REQUIRE(result.has_value());
    const fem::core::Mesh& mesh = result->mesh;
    CHECK(std::abs(regionArea(mesh) - 8.0) < 1e-9);
    CHECK(std::abs(outlineLength(mesh) - 12.0) < 1e-9);
    CHECK(result->report.regions.unlinked.empty());
    const auto regionNodes = nodesOf(mesh, region);
    for (const EntityId bar : {beam, inside}) {
        const auto barNodes = nodesOf(mesh, bar);
        CHECK(barNodes.size() >= 3);
        for (const auto n : barNodes) {
            CHECK(std::ranges::binary_search(regionNodes, n));
        }
    }
    // The bar inside: its elements are edges of the triangles.
    const fem::core::Group* group = mesh.findGroup(groupName(inside), 1);
    REQUIRE(group != nullptr);
    double length = 0.0;
    for (const fem::core::ElementIndex element : group->elements) {
        const auto nodes = mesh.elementNodes(element);
        length += (mesh.nodeCoordinates(nodes[0]) - mesh.nodeCoordinates(nodes[1])).norm();
        CHECK(std::abs(mesh.nodeCoordinates(nodes[0]).y() - 1.0) < 1e-9);
    }
    CHECK(std::abs(length - 2.0) < 1e-9);
    CHECK(hasNodeAt(mesh, regionNodes, Vec3(0.5, 1.5, 0)));
    CHECK(hasNodeAt(mesh, regionNodes, Vec3(2, 2, 0))); // the end of the hanger
    CHECK(hasNodeAt(mesh, nodesOf(mesh, point), Vec3(0.5, 1.5, 0)));
    CHECK(hasNodeAt(mesh, nodesOf(mesh, hanger), Vec3(2, 2, 0)));
}

// T08 (REQ-022-14): overlapping regions are refused.
TEST_CASE("overlapping regions are refused", "[mesher][drawing][free]")
{
    Drawing drawing;
    const EntityId first = addFree(drawing, 0, 0, 4, 2);

    SECTION("crossing")
    {
        const EntityId second = addFree(drawing, 2, 1, 6, 3);
        const auto result = meshDrawing(drawing, sized(1.0));
        REQUIRE_FALSE(result.has_value());
        CHECK(result.error().kind == DrawingMeshError::Kind::Overlap);
        REQUIRE(result.error().conflicts.size() == 1);
        CHECK(result.error().conflicts.front().first == first);
        CHECK(result.error().conflicts.front().second == second);
    }
    SECTION("one inside the other")
    {
        addRectangle(drawing, 1, 0.5, 2, 1.5);
        const auto result = meshDrawing(drawing, sized(1.0));
        REQUIRE_FALSE(result.has_value());
        CHECK(result.error().kind == DrawingMeshError::Kind::Overlap);
    }
    SECTION("touching along a side is no overlap")
    {
        addFree(drawing, 0, 2, 4, 3);
        CHECK(meshDrawing(drawing, sized(1.0)).has_value());
    }
}

// T08 (REQ-022-18): free regions meshed alike with 1 and 8 threads.
TEST_CASE("free regions are meshed alike with 1 and 8 threads", "[mesher][drawing][free]")
{
    Drawing drawing;
    for (int k = 0; k < 5; ++k) {
        addFree(drawing, 2.0 * k, 0, 2.0 * (k + 1), 3,
                k % 2 == 0 ? fem::geom::RegionElement::Tri : fem::geom::RegionElement::Quad);
    }
    addRectangle(drawing, 10, 0, 12, 3);
    addLine(drawing, Vec3(1, 1, 0), Vec3(9, 2, 0));
    DrawingMeshOptions one = sized(0.4);
    one.threads = 1;
    DrawingMeshOptions eight = sized(0.4);
    eight.threads = 8;
    const auto a = meshDrawing(drawing, one);
    const auto b = meshDrawing(drawing, eight);
    REQUIRE(a.has_value());
    REQUIRE(b.has_value());
    CHECK(std::abs(regionArea(a->mesh) - 36.0) < 1e-9);
    CHECK(std::abs(outlineLength(a->mesh) - 30.0) < 1e-9);
    REQUIRE(a->mesh.nodeCount() == b->mesh.nodeCount());
    REQUIRE(a->mesh.elementCount() == b->mesh.elementCount());
    for (int n = 0; n < a->mesh.nodeCount(); ++n) {
        CHECK(a->mesh.nodeCoordinates(n) == b->mesh.nodeCoordinates(n));
    }
    for (int e = 0; e < a->mesh.elementCount(); ++e) {
        CHECK(std::ranges::equal(a->mesh.elementNodes(e), b->mesh.elementNodes(e)));
    }
}

// Feature 024, T07 (REQ-024-10, design §5.4): the border nodes of a
// structured mesh carry the edges of the outer loop they lie on, besides
// their side; a node at a vertex of the loop carries both edges.
TEST_CASE("the structured mesh tags its border nodes with the loop edges",
          "[plane][mesher][drawing]")
{
    // The edges of the outer loop through (x, y) of [0, 4] x [0, 2], the
    // bottom split at (2, 0) when `split` (edges 0 and 1), in loop order.
    const auto expected = [](const Vec3& p, bool split) {
        std::vector<int> out;
        const double eps = 1e-9;
        const int shift = split ? 1 : 0;
        if (std::abs(p.y()) < eps) {
            if (!split) {
                out.push_back(0);
            } else {
                if (p.x() <= 2 + eps) {
                    out.push_back(0);
                }
                if (p.x() >= 2 - eps) {
                    out.push_back(1);
                }
            }
        }
        if (std::abs(p.x() - 4) < eps) {
            out.push_back(1 + shift);
        }
        if (std::abs(p.y() - 2) < eps) {
            out.push_back(2 + shift);
        }
        if (std::abs(p.x()) < eps) {
            out.push_back(3 + shift);
        }
        std::ranges::sort(out);
        return out;
    };
    for (const bool split : {false, true}) {
        CAPTURE(split);
        Drawing drawing;
        EntityId region{};
        if (split) {
            RegionEntity five;
            five.loops.push_back(loopOf(
                {Vec3(0, 0, 0), Vec3(2, 0, 0), Vec3(4, 0, 0), Vec3(4, 2, 0), Vec3(0, 2, 0)}));
            five.mesh.method = RegionMethod::Structured;
            region = add(drawing, std::move(five));
        } else {
            region = addRectangle(drawing, 0, 0, 4, 2);
        }
        const auto result = meshDrawing(drawing, sized(0.5));
        REQUIRE(result.has_value());
        REQUIRE(result->report.regions.meshed.size() == 1);
        REQUIRE(result->report.regions.meshed.front().method == RegionMethod::Structured);
        const fem::core::Mesh& mesh = result->mesh;
        const auto& borders = result->map.borders;
        REQUIRE(borders.size() == static_cast<std::size_t>(mesh.nodeCount()));
        int tagged = 0;
        for (int n = 0; n < mesh.nodeCount(); ++n) {
            const Vec3 p = mesh.nodeCoordinates(n);
            std::vector<int> edges;
            for (const auto& b : borders[static_cast<std::size_t>(n)]) {
                CHECK(b.region == region);
                CHECK(b.loop == 0);
                CHECK(b.side >= 0);
                CHECK(b.edge >= 0);
                edges.push_back(b.edge);
            }
            std::ranges::sort(edges);
            const auto [first, last] = std::ranges::unique(edges);
            edges.erase(first, last);
            CAPTURE(p.x(), p.y());
            CHECK(edges == expected(p, split));
            tagged += edges.empty() ? 0 : 1;
        }
        CHECK(tagged == 2 * (8 + 4));
    }
}
