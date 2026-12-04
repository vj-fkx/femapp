#include <fem/core/mesh_builder.hpp>
#include <fem/core/model.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/mesher/line_mesher.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <memory>
#include <optional>
#include <ostream>
#include <random>
#include <span>
#include <utility>
#include <vector>

namespace {

// The value of an optional the test requires: REQUIRE, then value_or, so
// that static analysis sees the check (clang-tidy 19 on Linux).
template <typename T>
T required(const std::optional<T>& value)
{
    REQUIRE(value.has_value());
    return value.value_or(T{});
}

using fem::core::ElementType;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::LineEntity;
using fem::geom::PointEntity;
using fem::geom::PolylineEntity;
using fem::geom::Vec3;
using fem::mesher::LineMeshError;
using fem::mesher::meshLines;

EntityId addLine(Drawing& drawing, const Vec3& a, const Vec3& b)
{
    const EntityId id = drawing.nextId();
    DrawingEdit edit;
    edit.added.push_back(Entity{.id = id, .shape = LineEntity{.start = a, .end = b}});
    drawing.apply(edit);
    return id;
}

EntityId addPolyline(Drawing& drawing, std::vector<Vec3> vertices, bool closed)
{
    const EntityId id = drawing.nextId();
    DrawingEdit edit;
    edit.added.push_back(Entity{
        .id = id, .shape = PolylineEntity{.vertices = std::move(vertices), .closed = closed}});
    drawing.apply(edit);
    return id;
}

EntityId addPoint(Drawing& drawing, const Vec3& p)
{
    const EntityId id = drawing.nextId();
    DrawingEdit edit;
    edit.added.push_back(Entity{.id = id, .shape = PointEntity{.position = p}});
    drawing.apply(edit);
    return id;
}

// The node with external id `id`, by its coordinates.
Vec3 nodeAt(const fem::core::Mesh& mesh, fem::core::ExternalId id)
{
    const auto node = mesh.findNode(id);
    REQUIRE(node.has_value());
    return mesh.nodeCoordinates(required(node));
}

// The external ids of the nodes of the element with external id `id`.
std::vector<fem::core::ExternalId> elementNodeIds(const fem::core::Mesh& mesh,
                                                  fem::core::ExternalId id)
{
    const auto element = mesh.findElement(id);
    REQUIRE(element.has_value());
    std::vector<fem::core::ExternalId> ids;
    for (const fem::core::NodeIndex n : mesh.elementNodes(required(element))) {
        ids.push_back(mesh.nodeId(n));
    }
    return ids;
}

// A plane frame of two bays (4 wide) and two storeys (3 high), each column
// and each beam one line, touching at the ends: columns first, then the
// beams. The upper end of the first column is off by less than the
// tolerance from the start of the column above it.
struct Frame
{
    Drawing drawing;
    std::vector<EntityId> columns;
    std::vector<EntityId> beams;
};

void drawFrame(Frame& f)
{
    for (int c = 0; c < 3; ++c) {
        const double x = 4.0 * c;
        for (int s = 0; s < 2; ++s) {
            const Vec3 bottom(x, 3.0 * s, 0.0);
            Vec3 top(x, 3.0 * (s + 1), 0.0);
            if (c == 0 && s == 0) {
                top.x() += 1e-9; // within the tolerance (about 1e-8 here)
            }
            f.columns.push_back(addLine(f.drawing, bottom, top));
        }
    }
    for (int s = 1; s <= 2; ++s) {
        for (int b = 0; b < 2; ++b) {
            f.beams.push_back(
                addLine(f.drawing, Vec3(4.0 * b, 3.0 * s, 0.0), Vec3(4.0 * (b + 1), 3.0 * s, 0.0)));
        }
    }
}

} // namespace

// REQ-009-09 (REQ-001-10: the module is linked and callable).
TEST_CASE("the group of an entity is named by its id", "[mesher][line]")
{
    CHECK(fem::mesher::entityGroupName(EntityId{42}) == "entity 42");
    CHECK(fem::mesher::entityGroupName(EntityId{1}) == "entity 1");
}

// T05 (AC-1, AC-5): REQ-009-01, 02, 05, 08, 09, 10, 11.
TEST_CASE("a frame of lines touching at their ends", "[mesher][line]")
{
    Frame f;
    drawFrame(f);
    const auto result = meshLines(f.drawing);
    REQUIRE(result.has_value());
    const fem::core::Mesh& mesh = result->mesh;

    // 3 x 3 nodes, one element per line; 20 ends, 11 of them merged.
    CHECK(mesh.nodeCount() == 9);
    CHECK(mesh.elementCount() == 10);
    CHECK(mesh.elementCount(ElementType::Line2) == 10);
    CHECK(result->report.nodes == 9);
    CHECK(result->report.elements == 10);
    CHECK(result->report.mergedNodes == 11);
    CHECK(result->report.splits.empty());
    CHECK(result->report.ignored.empty());

    // REQ-009-08: ids along the entities in drawing order; a merged node
    // keeps the first position drawn.
    CHECK(nodeAt(mesh, 1) == Vec3(0, 0, 0));
    CHECK(nodeAt(mesh, 2) == Vec3(1e-9, 3, 0));
    CHECK(nodeAt(mesh, 3) == Vec3(0, 6, 0));
    CHECK(nodeAt(mesh, 4) == Vec3(4, 0, 0));
    CHECK(nodeAt(mesh, 9) == Vec3(8, 6, 0));
    CHECK(elementNodeIds(mesh, 1) == std::vector<fem::core::ExternalId>{1, 2});
    CHECK(elementNodeIds(mesh, 2) == std::vector<fem::core::ExternalId>{2, 3});
    // The first beam, from (0, 3) to (4, 3).
    CHECK(elementNodeIds(mesh, 7) == std::vector<fem::core::ExternalId>{2, 5});

    // REQ-009-09: one group of dimension 1 per line.
    for (const EntityId id : f.columns) {
        const auto* group = mesh.findGroup(fem::mesher::entityGroupName(id), 1);
        REQUIRE(group != nullptr);
        CHECK(group->elements.size() == 1);
    }
    CHECK(mesh.groups().size() == 10);

    // REQ-009-10: the map.
    REQUIRE(result->map.elements.size() == 10);
    REQUIRE(result->map.nodes.size() == 9);
    const auto first = mesh.findElement(1);
    REQUIRE(first.has_value());
    CHECK(result->map.elements[static_cast<std::size_t>(required(first))].entity == f.columns[0]);
    CHECK(result->map.elements[static_cast<std::size_t>(required(first))].segment == 0);
    const auto corner = mesh.findNode(2);
    REQUIRE(corner.has_value());
    const auto& origin = result->map.nodes[static_cast<std::size_t>(required(corner))];
    // Through (0, 3): both columns of the first line and the first beam.
    CHECK(origin.entities == std::vector<EntityId>{f.columns[0], f.columns[1], f.beams[0]});
    const auto vertex = origin.vertex.value_or(std::pair{EntityId{}, -1});
    CHECK(vertex.first == f.columns[0]);
    CHECK(vertex.second == 1);
}

TEST_CASE("polylines, open and closed, and points", "[mesher][line]")
{
    Drawing drawing;
    const EntityId open =
        addPolyline(drawing, {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0)}, false);
    const EntityId closed =
        addPolyline(drawing, {Vec3(3, 0, 0), Vec3(4, 0, 0), Vec3(4, 1, 0), Vec3(3, 1, 0)}, true);
    const EntityId point = addPoint(drawing, Vec3(5, 5, 5));
    const auto result = meshLines(drawing);
    REQUIRE(result.has_value());
    const fem::core::Mesh& mesh = result->mesh;
    CHECK(mesh.nodeCount() == 3 + 4 + 1);
    CHECK(mesh.elementCount(ElementType::Line2) == 2 + 4);
    CHECK(mesh.elementCount(ElementType::Point1) == 1);
    // The closing segment of the closed polyline ends on its first vertex.
    CHECK(elementNodeIds(mesh, 6) == std::vector<fem::core::ExternalId>{7, 4});
    // The point: the last node and the last element, in a group of
    // dimension 0.
    CHECK(nodeAt(mesh, 8) == Vec3(5, 5, 5));
    CHECK(elementNodeIds(mesh, 7) == std::vector<fem::core::ExternalId>{8});
    const auto* group = mesh.findGroup(fem::mesher::entityGroupName(point), 0);
    REQUIRE(group != nullptr);
    CHECK(group->elements.size() == 1);
    CHECK(mesh.findGroup(fem::mesher::entityGroupName(open), 1)->elements.size() == 2);
    CHECK(mesh.findGroup(fem::mesher::entityGroupName(closed), 1)->elements.size() == 4);
    // The map of the last segment of the closed polyline, and of the point.
    const auto closing = mesh.findElement(6);
    REQUIRE(closing.has_value());
    CHECK(result->map.elements[static_cast<std::size_t>(required(closing))].entity == closed);
    CHECK(result->map.elements[static_cast<std::size_t>(required(closing))].segment == 3);
    const auto pointNode = mesh.findNode(8);
    REQUIRE(pointNode.has_value());
    const auto& origin = result->map.nodes[static_cast<std::size_t>(required(pointNode))];
    CHECK(origin.entities == std::vector<EntityId>{point});
    const auto vertex = origin.vertex.value_or(std::pair{EntityId{}, -1});
    CHECK(vertex.first == point);
    CHECK(vertex.second == 0);
}

TEST_CASE("a subset of the entities", "[mesher][line]")
{
    Frame f;
    drawFrame(f);
    // Given out of drawing order: meshed in drawing order.
    fem::mesher::LineMeshOptions options;
    options.entities = {f.beams[0], f.columns[0]};
    const auto result = meshLines(f.drawing, options);
    REQUIRE(result.has_value());
    CHECK(result->mesh.nodeCount() == 3);
    CHECK(result->mesh.elementCount() == 2);
    CHECK(elementNodeIds(result->mesh, 1) == std::vector<fem::core::ExternalId>{1, 2});
    CHECK(result->mesh.groups().size() == 2);
}

TEST_CASE("pieces shorter than the tolerance are ignored", "[mesher][line]")
{
    Drawing drawing;
    // A repeated vertex: the middle segment has no length.
    const EntityId id =
        addPolyline(drawing, {Vec3(0, 0, 0), Vec3(2, 0, 0), Vec3(2, 0, 0), Vec3(2, 2, 0)}, false);
    const auto result = meshLines(drawing);
    REQUIRE(result.has_value());
    CHECK(result->mesh.elementCount() == 2);
    CHECK(result->mesh.nodeCount() == 3);
    REQUIRE(result->report.ignored.size() == 1);
    CHECK(result->report.ignored[0].first == id);
    CHECK(result->report.ignored[0].second == 1);
}

// REQ-009-14
TEST_CASE("drawings that cannot be meshed", "[mesher][line]")
{
    SECTION("empty")
    {
        const Drawing drawing;
        const auto result = meshLines(drawing);
        REQUIRE_FALSE(result.has_value());
        CHECK(result.error().kind == LineMeshError::Kind::NoLines);
    }
    SECTION("only points")
    {
        Drawing drawing;
        addPoint(drawing, Vec3(0, 0, 0));
        addPoint(drawing, Vec3(1, 0, 0));
        const auto result = meshLines(drawing);
        REQUIRE_FALSE(result.has_value());
        CHECK(result.error().kind == LineMeshError::Kind::NoLines);
    }
    SECTION("only a line of no length")
    {
        Drawing drawing;
        addLine(drawing, Vec3(1, 1, 1), Vec3(1, 1, 1));
        const auto result = meshLines(drawing);
        REQUIRE_FALSE(result.has_value());
        CHECK(result.error().kind == LineMeshError::Kind::NoLines);
    }
    SECTION("an unknown entity")
    {
        Drawing drawing;
        const EntityId line = addLine(drawing, Vec3(0, 0, 0), Vec3(1, 0, 0));
        fem::mesher::LineMeshOptions options;
        options.entities = {line, EntityId{99}};
        const auto result = meshLines(drawing, options);
        REQUIRE_FALSE(result.has_value());
        CHECK(result.error().kind == LineMeshError::Kind::UnknownEntity);
        CHECK(result.error().items == std::vector<EntityId>{EntityId{99}});
    }
}

namespace {

using fem::mesher::SplitKind;

// The positions of the nodes of a mesh, sorted, for comparisons that do not
// depend on the numbering.
std::vector<std::array<double, 3>> sortedNodes(const fem::core::Mesh& mesh)
{
    std::vector<std::array<double, 3>> out;
    for (fem::core::NodeIndex n = 0; n < mesh.nodeCount(); ++n) {
        const Vec3 p = mesh.nodeCoordinates(n);
        out.push_back({p.x(), p.y(), p.z()});
    }
    std::ranges::sort(out);
    return out;
}

bool hasNode(const fem::core::Mesh& mesh, const Vec3& p, double tolerance = 1e-12)
{
    for (fem::core::NodeIndex n = 0; n < mesh.nodeCount(); ++n) {
        if ((mesh.nodeCoordinates(n) - p).norm() <= tolerance) {
            return true;
        }
    }
    return false;
}

std::size_t groupSize(const fem::core::Mesh& mesh, EntityId id)
{
    const auto* group = mesh.findGroup(fem::mesher::entityGroupName(id), 1);
    return group == nullptr ? 0 : group->elements.size();
}

} // namespace

// T07 (AC-2): REQ-009-03, 11.
TEST_CASE("a beam ending on the middle of a column", "[mesher][line][contact]")
{
    Drawing drawing;
    const EntityId column = addLine(drawing, Vec3(0, 0, 0), Vec3(0, 6, 0));
    const EntityId beam = addLine(drawing, Vec3(0, 3, 0), Vec3(4, 3, 0));
    const auto result = meshLines(drawing);
    REQUIRE(result.has_value());
    const auto& mesh = result->mesh;
    CHECK(mesh.nodeCount() == 4);
    CHECK(mesh.elementCount() == 3);
    // The column in two, through the node of the beam.
    CHECK(elementNodeIds(mesh, 1) == std::vector<fem::core::ExternalId>{1, 2});
    CHECK(elementNodeIds(mesh, 2) == std::vector<fem::core::ExternalId>{2, 3});
    CHECK(elementNodeIds(mesh, 3) == std::vector<fem::core::ExternalId>{2, 4});
    CHECK(nodeAt(mesh, 2) == Vec3(0, 3, 0));
    CHECK(groupSize(mesh, column) == 2);
    // Both elements of the column come from its only segment.
    for (const auto& origin : result->map.elements) {
        CHECK(origin.segment == 0);
    }
    REQUIRE(result->report.splits.size() == 1);
    const auto& split = result->report.splits[0];
    CHECK(split.kind == SplitKind::TJoint);
    CHECK(split.position == Vec3(0, 3, 0));
    CHECK(split.entities == std::vector<EntityId>{column, beam});
}

TEST_CASE("two bracing diagonals that cross", "[mesher][line][contact]")
{
    Drawing drawing;
    const EntityId first = addLine(drawing, Vec3(0, 0, 0), Vec3(4, 4, 0));
    const EntityId second = addLine(drawing, Vec3(4, 0, 0), Vec3(0, 4, 0));
    const auto result = meshLines(drawing);
    REQUIRE(result.has_value());
    CHECK(result->mesh.nodeCount() == 5);
    CHECK(result->mesh.elementCount() == 4);
    CHECK(nodeAt(result->mesh, 2) == Vec3(2, 2, 0));
    CHECK(elementNodeIds(result->mesh, 3) == std::vector<fem::core::ExternalId>{4, 2});
    REQUIRE(result->report.splits.size() == 1);
    CHECK(result->report.splits[0].kind == SplitKind::Crossing);
    CHECK(result->report.splits[0].entities == std::vector<EntityId>{first, second});
}

TEST_CASE("a line through a vertex of a polyline", "[mesher][line][contact]")
{
    Drawing drawing;
    const EntityId roof =
        addPolyline(drawing, {Vec3(0, 0, 0), Vec3(2, 2, 0), Vec3(4, 0, 0)}, false);
    const EntityId post = addLine(drawing, Vec3(2, 0, 0), Vec3(2, 4, 0));
    const auto result = meshLines(drawing);
    REQUIRE(result.has_value());
    // The vertex is a node of both; only the line is split, once.
    CHECK(result->mesh.nodeCount() == 5);
    CHECK(result->mesh.elementCount() == 4);
    CHECK(groupSize(result->mesh, post) == 2);
    REQUIRE(result->report.splits.size() == 1);
    CHECK(result->report.splits[0].kind == SplitKind::TJoint);
    CHECK(result->report.splits[0].entities == std::vector<EntityId>{post, roof});
}

TEST_CASE("a point on a beam", "[mesher][line][contact]")
{
    Drawing drawing;
    const EntityId beam = addLine(drawing, Vec3(0, 0, 0), Vec3(4, 0, 0));
    const EntityId point = addPoint(drawing, Vec3(1, 0, 0));
    const auto result = meshLines(drawing);
    REQUIRE(result.has_value());
    CHECK(result->mesh.nodeCount() == 3);
    CHECK(result->mesh.elementCount(ElementType::Line2) == 2);
    CHECK(result->mesh.elementCount(ElementType::Point1) == 1);
    CHECK(nodeAt(result->mesh, 2) == Vec3(1, 0, 0));
    REQUIRE(result->report.splits.size() == 1);
    CHECK(result->report.splits[0].kind == SplitKind::PointOnLine);
    CHECK(result->report.splits[0].entities == std::vector<EntityId>{beam, point});
    // The node of the point lies on the beam, and comes from the point.
    const auto node = result->mesh.findNode(2);
    REQUIRE(node.has_value());
    const auto& origin = result->map.nodes[static_cast<std::size_t>(required(node))];
    CHECK(origin.entities == std::vector<EntityId>{beam, point});
    CHECK(origin.vertex.value_or(std::pair{EntityId{}, -1}).first == point);
}

TEST_CASE("crossings in space, and lines that pass by", "[mesher][line][contact]")
{
    Drawing drawing;
    addLine(drawing, Vec3(0, 0, 0), Vec3(2, 2, 2));
    addLine(drawing, Vec3(2, 0, 0), Vec3(0, 2, 2));
    // Skew, 2 apart.
    addLine(drawing, Vec3(10, 0, 0), Vec3(14, 0, 0));
    addLine(drawing, Vec3(11, -1, 2), Vec3(11, 1, 2));
    const auto result = meshLines(drawing);
    REQUIRE(result.has_value());
    CHECK(result->mesh.nodeCount() == 5 + 4);
    CHECK(result->mesh.elementCount() == 4 + 2);
    CHECK(hasNode(result->mesh, Vec3(1, 1, 1)));
    REQUIRE(result->report.splits.size() == 1);
    CHECK(result->report.splits[0].kind == SplitKind::Crossing);
}

TEST_CASE("many bars at one node", "[mesher][line][contact]")
{
    Drawing drawing;
    addLine(drawing, Vec3(-2, 0, 0), Vec3(2, 0, 0));
    addLine(drawing, Vec3(0, -2, 0), Vec3(0, 2, 0));
    addLine(drawing, Vec3(1, 1, 0), Vec3(0, 0, 0)); // ends on both
    const auto result = meshLines(drawing);
    REQUIRE(result.has_value());
    CHECK(result->mesh.nodeCount() == 6);
    CHECK(result->mesh.elementCount() == 5);
    const std::vector<std::array<double, 3>> expected{{-2, 0, 0}, {0, -2, 0}, {0, 0, 0},
                                                      {0, 2, 0},  {1, 1, 0},  {2, 0, 0}};
    CHECK(sortedNodes(result->mesh) == expected);
}

TEST_CASE("a beam ending within the tolerance of a column", "[mesher][line][contact]")
{
    Drawing drawing;
    addLine(drawing, Vec3(0, 0, 0), Vec3(0, 6, 0));
    // The tolerance is about 1e-8 here: 3e-9 away from the column.
    addLine(drawing, Vec3(3e-9, 3, 0), Vec3(4, 3, 0));
    const auto result = meshLines(drawing);
    REQUIRE(result.has_value());
    CHECK(result->mesh.nodeCount() == 4);
    CHECK(result->mesh.elementCount() == 3);
    // The node is the end of the beam, where it was drawn.
    CHECK(nodeAt(result->mesh, 2) == Vec3(3e-9, 3, 0));
}

// REQ-009-04
TEST_CASE("overlapping bars are refused", "[mesher][line][contact]")
{
    SECTION("two lines")
    {
        Drawing drawing;
        const EntityId first = addLine(drawing, Vec3(0, 0, 0), Vec3(3, 0, 0));
        const EntityId second = addLine(drawing, Vec3(2, 0, 0), Vec3(5, 0, 0));
        const auto result = meshLines(drawing);
        REQUIRE_FALSE(result.has_value());
        CHECK(result.error().kind == LineMeshError::Kind::Overlaps);
        REQUIRE(result.error().overlaps.size() == 1);
        const auto& overlap = result.error().overlaps[0];
        CHECK(overlap.first == first);
        CHECK(overlap.second == second);
        CHECK(overlap.from == Vec3(2, 0, 0));
        CHECK(overlap.to == Vec3(3, 0, 0));
    }
    SECTION("a polyline folding back on itself")
    {
        Drawing drawing;
        const EntityId id =
            addPolyline(drawing, {Vec3(0, 0, 0), Vec3(3, 0, 0), Vec3(1, 0, 0)}, false);
        const auto result = meshLines(drawing);
        REQUIRE_FALSE(result.has_value());
        REQUIRE(result.error().overlaps.size() == 1);
        CHECK(result.error().overlaps[0].first == id);
        CHECK(result.error().overlaps[0].second == id);
    }
}

namespace {

using fem::mesher::Grading;
using fem::mesher::LineMeshOptions;
using fem::mesher::LineSizing;

// The x of the nodes of a mesh along the x axis, sorted.
std::vector<double> nodeXs(const fem::core::Mesh& mesh)
{
    std::vector<double> xs;
    xs.reserve(static_cast<std::size_t>(mesh.nodeCount()));
    for (fem::core::NodeIndex n = 0; n < mesh.nodeCount(); ++n) {
        xs.push_back(mesh.nodeCoordinates(n).x());
    }
    std::ranges::sort(xs);
    return xs;
}

// The lengths of consecutive elements along x.
std::vector<double> lengthsOf(const std::vector<double>& xs)
{
    std::vector<double> out;
    for (std::size_t i = 1; i < xs.size(); ++i) {
        out.push_back(xs[i] - xs[i - 1]);
    }
    return out;
}

bool close(double a, double b)
{
    return std::abs(a - b) <= 1e-12 * std::max(1.0, std::abs(b));
}

fem::core::Mesh meshOf(const Drawing& drawing, const LineMeshOptions& options)
{
    auto result = meshLines(drawing, options);
    REQUIRE(result.has_value());
    return std::move(result->mesh);
}

} // namespace

// T09 (AC-4): REQ-009-05, 06, 07.
TEST_CASE("divisions and target lengths", "[mesher][line][sizing]")
{
    Drawing drawing;
    addLine(drawing, Vec3(0, 0, 0), Vec3(8, 0, 0));
    LineMeshOptions options;

    SECTION("a number of divisions")
    {
        options.defaults.divisions = 4;
        const auto mesh = meshOf(drawing, options);
        CHECK(mesh.elementCount() == 4);
        CHECK(nodeXs(mesh) == std::vector<double>{0, 2, 4, 6, 8});
        // Numbered along the line.
        CHECK(nodeAt(mesh, 2) == Vec3(2, 0, 0));
        CHECK(elementNodeIds(mesh, 4) == std::vector<fem::core::ExternalId>{4, 5});
    }
    SECTION("a target length: ceil(L / h)")
    {
        options.defaults.length = 3.0;
        CHECK(meshOf(drawing, options).elementCount() == 3);
        options.defaults.length = 8.0;
        CHECK(meshOf(drawing, options).elementCount() == 1);
        options.defaults.length = 100.0;
        CHECK(meshOf(drawing, options).elementCount() == 1);
    }
    SECTION("divisions win over a length")
    {
        options.defaults.divisions = 2;
        options.defaults.length = 1.0;
        CHECK(meshOf(drawing, options).elementCount() == 2);
    }
}

TEST_CASE("a target length that divides the piece exactly", "[mesher][line][sizing]")
{
    LineMeshOptions options;
    options.defaults.length = 3.0;
    Drawing exact;
    addLine(exact, Vec3(0, 0, 0), Vec3(9, 0, 0));
    CHECK(meshOf(exact, options).elementCount() == 3);
    // L / h = 3 + 1e-12: still 3.
    Drawing nearly;
    addLine(nearly, Vec3(0, 0, 0), Vec3(9 + 3e-12, 0, 0));
    CHECK(meshOf(nearly, options).elementCount() == 3);
    // Clearly more: 4.
    Drawing more;
    addLine(more, Vec3(0, 0, 0), Vec3(9.1, 0, 0));
    CHECK(meshOf(more, options).elementCount() == 4);
}

TEST_CASE("graded divisions", "[mesher][line][sizing]")
{
    Drawing drawing;
    addLine(drawing, Vec3(0, 0, 0), Vec3(15, 0, 0));
    LineMeshOptions options;

    SECTION("toward the end: 1, 2, 4, 8")
    {
        options.defaults.divisions = 4;
        options.defaults.ratio = 8.0;
        const auto lengths = lengthsOf(nodeXs(meshOf(drawing, options)));
        REQUIRE(lengths.size() == 4);
        CHECK(close(lengths[0], 1.0));
        CHECK(close(lengths[1], 2.0));
        CHECK(close(lengths[2], 4.0));
        CHECK(close(lengths[3], 8.0));
        CHECK(close(lengths[3] / lengths[0], 8.0));
    }
    SECTION("toward both ends, even: 1, 3, 3, 1")
    {
        options.defaults.divisions = 4;
        options.defaults.ratio = 3.0;
        options.defaults.grading = Grading::TowardBoth;
        const auto lengths = lengthsOf(nodeXs(meshOf(drawing, options)));
        REQUIRE(lengths.size() == 4);
        const double unit = 15.0 / 8.0;
        CHECK(close(lengths[0], unit));
        CHECK(close(lengths[1], 3 * unit));
        CHECK(close(lengths[2], 3 * unit));
        CHECK(close(lengths[3], unit));
    }
    SECTION("toward both ends, odd: 1, 2, 4, 2, 1")
    {
        options.defaults.divisions = 5;
        options.defaults.ratio = 4.0;
        options.defaults.grading = Grading::TowardBoth;
        const auto xs = nodeXs(meshOf(drawing, options));
        const auto lengths = lengthsOf(xs);
        REQUIRE(lengths.size() == 5);
        const double unit = 15.0 / 10.0;
        CHECK(close(lengths[0], unit));
        CHECK(close(lengths[1], 2 * unit));
        CHECK(close(lengths[2], 4 * unit));
        CHECK(close(lengths[3], 2 * unit));
        CHECK(close(lengths[4], unit));
        CHECK(xs.back() == 15.0);
    }
    SECTION("the sum is the piece")
    {
        options.defaults.divisions = 7;
        options.defaults.ratio = 0.37;
        const auto xs = nodeXs(meshOf(drawing, options));
        CHECK(xs.front() == 0.0);
        CHECK(xs.back() == 15.0);
        double sum = 0.0;
        for (const double l : lengthsOf(xs)) {
            sum += l;
        }
        CHECK(close(sum, 15.0));
    }
}

TEST_CASE("the grading follows the entity through a split", "[mesher][line][sizing]")
{
    Drawing drawing;
    const EntityId beam = addLine(drawing, Vec3(0, 0, 0), Vec3(8, 0, 0));
    addLine(drawing, Vec3(4, 0, 0), Vec3(4, 5, 0)); // a T at x = 4
    LineMeshOptions options;
    options.sizing[static_cast<std::uint64_t>(beam)] = {.divisions = 2, .ratio = 2.0};
    const auto mesh = meshOf(drawing, options);
    std::vector<double> xs;
    for (fem::core::NodeIndex n = 0; n < mesh.nodeCount(); ++n) {
        if (mesh.nodeCoordinates(n).y() == 0.0) {
            xs.push_back(mesh.nodeCoordinates(n).x());
        }
    }
    std::ranges::sort(xs);
    const auto lengths = lengthsOf(xs);
    REQUIRE(lengths.size() == 4);
    // Each half: 4/3 then 8/3, growing toward the end of the beam.
    CHECK(close(lengths[0], 4.0 / 3.0));
    CHECK(close(lengths[1], 8.0 / 3.0));
    CHECK(close(lengths[2], 4.0 / 3.0));
    CHECK(close(lengths[3], 8.0 / 3.0));
}

TEST_CASE("sizing per entity over the defaults", "[mesher][line][sizing]")
{
    Drawing drawing;
    addLine(drawing, Vec3(0, 0, 0), Vec3(6, 0, 0));
    const EntityId second = addLine(drawing, Vec3(0, 5, 0), Vec3(6, 5, 0));
    LineMeshOptions options;
    options.defaults.divisions = 2;
    options.sizing[static_cast<std::uint64_t>(second)] = {.divisions = 3};
    const auto result = meshLines(drawing, options);
    REQUIRE(result.has_value());
    CHECK(result->mesh.elementCount() == 5);
    CHECK(result->mesh.findGroup(fem::mesher::entityGroupName(second), 1)->elements.size() == 3);
}

TEST_CASE("quadratic elements", "[mesher][line][sizing]")
{
    Drawing drawing;
    addLine(drawing, Vec3(0, 0, 0), Vec3(4, 2, 0));
    LineMeshOptions options;
    options.defaults.divisions = 2;
    options.defaults.quadratic = true;
    const auto mesh = meshOf(drawing, options);
    CHECK(mesh.elementCount(ElementType::Line3) == 2);
    CHECK(mesh.elementCount(ElementType::Line2) == 0);
    CHECK(mesh.nodeCount() == 5);
    // Numbered along the line: start, middle, end; the middle node is the
    // midpoint of its element, and comes last in the element.
    CHECK(nodeAt(mesh, 2) == Vec3(1, 0.5, 0));
    CHECK(elementNodeIds(mesh, 1) == std::vector<fem::core::ExternalId>{1, 3, 2});
    CHECK(elementNodeIds(mesh, 2) == std::vector<fem::core::ExternalId>{3, 5, 4});
    CHECK(nodeAt(mesh, 4) == Vec3(3, 1.5, 0));
}

TEST_CASE("invalid sizing is refused", "[mesher][line][sizing]")
{
    Drawing drawing;
    const EntityId line = addLine(drawing, Vec3(0, 0, 0), Vec3(1, 0, 0));
    SECTION("per entity")
    {
        LineMeshOptions options;
        options.sizing[static_cast<std::uint64_t>(line)] = {.divisions = 0};
        const auto result = meshLines(drawing, options);
        REQUIRE_FALSE(result.has_value());
        CHECK(result.error().kind == LineMeshError::Kind::InvalidSizing);
        CHECK(result.error().items == std::vector<EntityId>{line});
    }
    SECTION("the defaults")
    {
        for (const LineSizing& sizing :
             {LineSizing{.length = 0.0}, LineSizing{.length = -1.0}, LineSizing{.ratio = 0.0},
              LineSizing{.ratio = std::numeric_limits<double>::infinity()}}) {
            LineMeshOptions options;
            options.defaults = sizing;
            const auto result = meshLines(drawing, options);
            REQUIRE_FALSE(result.has_value());
            CHECK(result.error().kind == LineMeshError::Kind::InvalidSizing);
            CHECK(result.error().items.empty());
        }
    }
}

namespace {

using fem::core::ExternalId;

// The 2 x 2 frame of the tests above, exact (no offset), with points at
// the three bases and at the top corner: columns, beams, then the points.
struct ExactFrame
{
    Drawing drawing;
    std::vector<EntityId> bars;
    std::vector<EntityId> bases;
    EntityId top{};
};

void drawExactFrame(ExactFrame& f)
{
    for (int c = 0; c < 3; ++c) {
        for (int s = 0; s < 2; ++s) {
            f.bars.push_back(
                addLine(f.drawing, Vec3(4.0 * c, 3.0 * s, 0.0), Vec3(4.0 * c, 3.0 * (s + 1), 0.0)));
        }
    }
    for (int s = 1; s <= 2; ++s) {
        for (int b = 0; b < 2; ++b) {
            f.bars.push_back(
                addLine(f.drawing, Vec3(4.0 * b, 3.0 * s, 0.0), Vec3(4.0 * (b + 1), 3.0 * s, 0.0)));
        }
    }
    for (int c = 0; c < 3; ++c) {
        f.bases.push_back(addPoint(f.drawing, Vec3(4.0 * c, 0.0, 0.0)));
    }
    f.top = addPoint(f.drawing, Vec3(0.0, 6.0, 0.0));
}

void addMaterials(fem::core::Model& model)
{
    model.materials.push_back({.name = "steel", .youngsModulus = 2.0e8, .poissonsRatio = 0.3});
    model.sections.push_back({.name = "bar", .shape = fem::core::Rectangle{.b = 0.3, .h = 0.5}});
}

void fix(fem::core::Model& model, const fem::core::NodeTarget& nodes)
{
    for (const auto dof : {fem::core::DofType::U, fem::core::DofType::V, fem::core::DofType::RZ}) {
        model.restraints.push_back({.nodes = nodes, .dof = dof, .value = 0.0});
    }
}

// The same frame built by hand: nodes numbered backwards from 109, targets
// by ids.
fem::core::Model handFrame()
{
    fem::core::MeshBuilder builder;
    std::vector<Vec3> positions;
    for (int c = 0; c < 3; ++c) {
        for (int s = 0; s <= 2; ++s) {
            positions.emplace_back(4.0 * c, 3.0 * s, 0.0);
        }
    }
    const auto idOf = [&](const Vec3& p) {
        const auto it = std::ranges::find(positions, p);
        return static_cast<ExternalId>(109 - (it - positions.begin()));
    };
    for (const Vec3& p : positions) {
        REQUIRE(builder.addNode(idOf(p), p).has_value());
    }
    std::vector<fem::core::ElementHandle> bars;
    ExternalId next = 500;
    const auto bar = [&](const Vec3& a, const Vec3& b) {
        const std::array<ExternalId, 2> nodes{idOf(a), idOf(b)};
        const auto handle = builder.addElement(ElementType::Line2, next++, nodes);
        REQUIRE(handle.has_value());
        bars.push_back(*handle);
    };
    for (int c = 0; c < 3; ++c) {
        for (int s = 0; s < 2; ++s) {
            bar(Vec3(4.0 * c, 3.0 * s, 0.0), Vec3(4.0 * c, 3.0 * (s + 1), 0.0));
        }
    }
    for (int s = 1; s <= 2; ++s) {
        for (int b = 0; b < 2; ++b) {
            bar(Vec3(4.0 * b, 3.0 * s, 0.0), Vec3(4.0 * (b + 1), 3.0 * s, 0.0));
        }
    }
    REQUIRE(builder.addGroup("bars", 1, bars).has_value());
    auto mesh = builder.build();
    REQUIRE(mesh.has_value());
    fem::core::Model model;
    model.mesh = std::make_shared<const fem::core::Mesh>(std::move(*mesh));
    addMaterials(model);
    model.assignments.push_back({.elements = fem::core::GroupRef{"bars"},
                                 .kind = fem::core::ElementKind::Beam2D,
                                 .material = "steel",
                                 .section = "bar"});
    fix(model, fem::core::NodeIds{{idOf(Vec3(0, 0, 0)), idOf(Vec3(4, 0, 0)), idOf(Vec3(8, 0, 0))}});
    model.nodalForces.push_back(
        {.nodes = fem::core::NodeIds{{idOf(Vec3(0, 6, 0))}}, .force = Vec3(10.0, -20.0, 0.0)});
    return model;
}

// The meshed frame, with every target by the group of an entity.
fem::core::Model meshedFrame(const ExactFrame& f)
{
    auto result = meshLines(f.drawing);
    REQUIRE(result.has_value());
    fem::core::Model model;
    model.mesh = std::make_shared<const fem::core::Mesh>(std::move(result->mesh));
    addMaterials(model);
    for (const EntityId id : f.bars) {
        model.assignments.push_back(
            {.elements = fem::core::GroupRef{fem::mesher::entityGroupName(id)},
             .kind = fem::core::ElementKind::Beam2D,
             .material = "steel",
             .section = "bar"});
    }
    for (const EntityId id : f.bases) {
        fix(model, fem::core::GroupRef{fem::mesher::entityGroupName(id)});
    }
    model.nodalForces.push_back({.nodes = fem::core::GroupRef{fem::mesher::entityGroupName(f.top)},
                                 .force = Vec3(10.0, -20.0, 0.0)});
    return model;
}

// A drawing of crossing lines in the plane z = 0, from a fixed seed.
void drawCrossingLines(Drawing& drawing, int count)
{
    std::mt19937 random(5U);
    std::uniform_real_distribution<double> place(0.0, 10.0);
    for (int i = 0; i < count; ++i) {
        addLine(drawing, Vec3(place(random), place(random), 0.0),
                Vec3(place(random), place(random), 0.0));
    }
}

// A frame with every kind of connection, scaled and moved: a column, a
// beam ending on it (T), two diagonals crossing each other and the beam at
// one point, and a point on the beam.
void drawConnected(Drawing& drawing, double scale, const Vec3& shift)
{
    const auto at = [&](double x, double y) { return Vec3(scale * Vec3(x, y, 0.0) + shift); };
    addLine(drawing, at(0, 0), at(0, 6));
    addLine(drawing, at(0, 3), at(4, 3));
    addLine(drawing, at(0, 0), at(4, 6));
    addLine(drawing, at(4, 0), at(0, 6));
    addPoint(drawing, at(1, 3));
}

} // namespace

// T10 (AC-1): REQ-009-01, 02, 08, 09 — the meshed frame analyses like the
// same frame built by hand.
TEST_CASE("a meshed frame analyses like the frame built by hand", "[mesher][line][verify]")
{
    ExactFrame f;
    drawExactFrame(f);
    const fem::core::Model meshed = meshedFrame(f);
    const fem::core::Model hand = handFrame();
    const auto a = fem::core::runLinearStatic(meshed);
    const auto b = fem::core::runLinearStatic(hand);
    REQUIRE(a.has_value());
    REQUIRE(b.has_value());
    double largest = 0.0;
    for (const Vec3& d : b->displacements) {
        largest = std::max(largest, d.norm());
    }
    REQUIRE(largest > 0.0);
    const fem::core::Mesh& ma = *meshed.mesh;
    const fem::core::Mesh& mb = *hand.mesh;
    REQUIRE(ma.nodeCount() == mb.nodeCount());
    for (fem::core::NodeIndex n = 0; n < ma.nodeCount(); ++n) {
        const Vec3 p = ma.nodeCoordinates(n);
        fem::core::NodeIndex m = 0;
        while (m < mb.nodeCount() && (mb.nodeCoordinates(m) - p).norm() > 1e-12) {
            ++m;
        }
        REQUIRE(m < mb.nodeCount());
        INFO("node at " << p.transpose());
        const auto i = static_cast<std::size_t>(n);
        const auto j = static_cast<std::size_t>(m);
        CHECK((a->displacements[i] - b->displacements[j]).norm() <= 1e-12 * largest);
        CHECK(std::abs(a->rotations[i].z() - b->rotations[j].z()) <=
              1e-12 * std::max(1.0, std::abs(b->rotations[j].z())));
    }
}

// REQ-009-08
TEST_CASE("the mesh does not depend on the threads", "[mesher][line][verify]")
{
    Drawing drawing;
    drawCrossingLines(drawing, 300);
    fem::mesher::LineMeshOptions one;
    one.threads = 1;
    fem::mesher::LineMeshOptions all;
    all.threads = 0;
    const auto a = meshLines(drawing, one);
    const auto b = meshLines(drawing, all);
    REQUIRE(a.has_value());
    REQUIRE(b.has_value());
    // Plenty of crossings to order.
    CHECK(a->report.splits.size() > 1000);
    REQUIRE(a->mesh.nodeCount() == b->mesh.nodeCount());
    REQUIRE(a->mesh.elementCount() == b->mesh.elementCount());
    for (fem::core::NodeIndex n = 0; n < a->mesh.nodeCount(); ++n) {
        CHECK(a->mesh.nodeId(n) == b->mesh.nodeId(n));
        CHECK(a->mesh.nodeCoordinates(n) == b->mesh.nodeCoordinates(n));
    }
    for (fem::core::ElementIndex e = 0; e < a->mesh.elementCount(); ++e) {
        CHECK(a->mesh.elementId(e) == b->mesh.elementId(e));
        CHECK(std::ranges::equal(a->mesh.elementNodes(e), b->mesh.elementNodes(e)));
    }
    REQUIRE(a->report.splits.size() == b->report.splits.size());
    for (std::size_t i = 0; i < a->report.splits.size(); ++i) {
        CHECK(a->report.splits[i].position == b->report.splits[i].position);
        CHECK(a->report.splits[i].entities == b->report.splits[i].entities);
    }
}

// AC-5: REQ-009-09
TEST_CASE("a moved entity keeps the name of its group", "[mesher][line][verify]")
{
    ExactFrame f;
    drawExactFrame(f);
    const EntityId beam = f.bars.back();
    const Entity* old = f.drawing.find(beam);
    REQUIRE(old != nullptr);
    DrawingEdit move;
    move.removed.push_back(*old);
    move.added.push_back(fem::geom::translated(*old, Vec3(0.0, 1.0, 0.0), beam));
    f.drawing.apply(move);
    const auto result = meshLines(f.drawing);
    REQUIRE(result.has_value());
    const auto* group = result->mesh.findGroup(fem::mesher::entityGroupName(beam), 1);
    REQUIRE(group != nullptr);
    CHECK(group->elements.size() == 1);
    const auto element = group->elements.front();
    CHECK(result->map.elements[static_cast<std::size_t>(element)].entity == beam);
}

// NFR-009-02: the frame with every connection, moved far and scaled.
TEST_CASE("the mesh does not depend on the place or the scale", "[mesher][line][verify]")
{
    Drawing original;
    drawConnected(original, 1.0, Vec3::Zero());
    const auto base = meshLines(original);
    REQUIRE(base.has_value());
    // Six ends, the triple crossing at (2, 3) and the point at (1, 3); the
    // column in 2 (the T), the beam in 3, each diagonal in 2.
    CHECK(base->mesh.nodeCount() == 8);
    CHECK(base->mesh.elementCount(ElementType::Line2) == 9);
    for (const double scale : {1.0, 1e3, 1e6}) {
        for (const Vec3& shift : {Vec3(Vec3::Zero()), Vec3(1e6, -1e6, 1e6)}) {
            INFO("scale " << scale << ", shift " << shift.x());
            Drawing drawing;
            drawConnected(drawing, scale, shift);
            const auto moved = meshLines(drawing);
            REQUIRE(moved.has_value());
            REQUIRE(moved->mesh.nodeCount() == base->mesh.nodeCount());
            REQUIRE(moved->mesh.elementCount() == base->mesh.elementCount());
            CHECK(moved->report.splits.size() == base->report.splits.size());
            for (fem::core::NodeIndex n = 0; n < base->mesh.nodeCount(); ++n) {
                const Vec3 back = (moved->mesh.nodeCoordinates(n) - shift) / scale;
                CHECK((back - base->mesh.nodeCoordinates(n)).norm() <= 1e-8);
            }
            for (fem::core::ElementIndex e = 0; e < base->mesh.elementCount(); ++e) {
                CHECK(std::ranges::equal(moved->mesh.elementNodes(e), base->mesh.elementNodes(e)));
            }
        }
    }
}

namespace {

// A digest of a mesh and its report, for the meshes recorded before 015
// (design §8): the counts; a hash of the ids, the element types and nodes,
// the groups and the report; and the sum of the coordinates (node and split
// positions) in units of the tolerance of the drawing, equal within one
// tolerance. The sum, not each coordinate rounded: a coordinate a bit away
// from the edge of its rounding would change the hash from one compiler to
// another.
struct Fingerprint
{
    std::int64_t nodes = 0;
    std::int64_t elements = 0;
    std::int64_t groups = 0;
    std::int64_t splits = 0;
    std::uint64_t hash = 0;
    double sum = 0.0; // in tolerances

    bool operator==(const Fingerprint& other) const
    {
        return nodes == other.nodes && elements == other.elements && groups == other.groups &&
               splits == other.splits && hash == other.hash && std::abs(sum - other.sum) <= 1.0;
    }
};

std::ostream& operator<<(std::ostream& out, const Fingerprint& f)
{
    return out << "Fingerprint{" << f.nodes << ", " << f.elements << ", " << f.groups << ", "
               << f.splits << ", 0x" << std::hex << std::uppercase << f.hash << std::dec << "ULL, "
               << std::setprecision(17) << f.sum << "}";
}

class Digest
{
public:
    void add(std::int64_t value)
    {
        auto bits = static_cast<std::uint64_t>(value);
        for (int i = 0; i < 8; ++i) {
            m_hash ^= bits & 0xFFU;
            m_hash *= 0x100000001B3ULL; // FNV-1a
            bits >>= 8U;
        }
    }
    [[nodiscard]] std::uint64_t value() const { return m_hash; }

private:
    std::uint64_t m_hash = 0xCBF29CE484222325ULL;
};

Fingerprint fingerprintOf(const Drawing& drawing, const fem::mesher::LineMeshOptions& options = {})
{
    const auto result = meshLines(drawing, options);
    REQUIRE(result.has_value());
    const fem::core::Mesh& mesh = result->mesh;
    const double tolerance = drawing.tolerance();
    Digest digest;
    double sum = 0.0;
    for (fem::core::NodeIndex n = 0; n < mesh.nodeCount(); ++n) {
        digest.add(mesh.nodeId(n));
        sum += mesh.nodeCoordinates(n).sum();
    }
    for (fem::core::ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        digest.add(mesh.elementId(e));
        digest.add(static_cast<std::int64_t>(mesh.elementType(e)));
        for (const fem::core::NodeIndex n : mesh.elementNodes(e)) {
            digest.add(mesh.nodeId(n));
        }
    }
    for (const fem::core::Group& group : mesh.groups()) {
        for (const char c : group.name) {
            digest.add(c);
        }
        digest.add(group.dimension);
        for (const fem::core::ElementIndex e : group.elements) {
            digest.add(mesh.elementId(e));
        }
    }
    for (const fem::mesher::Split& split : result->report.splits) {
        digest.add(static_cast<std::int64_t>(split.kind));
        sum += split.position.sum();
        for (const EntityId id : split.entities) {
            digest.add(static_cast<std::int64_t>(id));
        }
    }
    digest.add(result->report.mergedNodes);
    for (const auto& [id, segment] : result->report.ignored) {
        digest.add(static_cast<std::int64_t>(id));
        digest.add(segment);
    }
    return {.nodes = mesh.nodeCount(),
            .elements = mesh.elementCount(),
            .groups = static_cast<std::int64_t>(mesh.groups().size()),
            .splits = static_cast<std::int64_t>(result->report.splits.size()),
            .hash = digest.value(),
            .sum = sum / tolerance};
}

} // namespace

// 015 T01: REQ-015-13 — the meshes of the drawings of 009, recorded with
// the code before the curves of 015; moving the code to the curves must
// not change them. The hashes and sums were recorded again at 015 T92,
// with MSVC, when the first digests (each coordinate rounded) were still
// those of before the feature; clang gave the crossing lines another hash
// with the same counts.
TEST_CASE("the meshes of 009 are unchanged", "[mesher][line][verify]")
{

    SECTION("the frame with a column end off by less than the tolerance")
    {
        Frame f;
        drawFrame(f);
        CHECK(fingerprintOf(f.drawing) ==
              Fingerprint{9, 10, 10, 0, 0xFC625E5B964EB311ULL, 6300000000.1000004});
    }
    SECTION("the exact frame with its points")
    {
        ExactFrame f;
        drawExactFrame(f);
        CHECK(fingerprintOf(f.drawing) ==
              Fingerprint{9, 14, 14, 0, 0x43474AA20D7EFAB0ULL, 6300000000.0});
    }
    SECTION("polylines, open and closed, and a point")
    {
        Drawing drawing;
        addPolyline(drawing, {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0)}, false);
        addPolyline(drawing, {Vec3(3, 0, 0), Vec3(4, 0, 0), Vec3(4, 1, 0), Vec3(3, 1, 0)}, true);
        addPoint(drawing, Vec3(5, 5, 5));
        CHECK(fingerprintOf(drawing) ==
              Fingerprint{8, 7, 3, 0, 0x7F011549A4DA19CCULL, 3925981830.4894547});
    }
    SECTION("300 crossing lines")
    {
        Drawing drawing;
        drawCrossingLines(drawing, 300);
        // Clang (Linux and macOS) numbers or joins these nodes another way
        // than MSVC and GCC, with the same counts and coordinates; both were
        // recorded with the code before 015 (base 572741d, CI run 47418523859).
#if defined(__clang__)
        constexpr std::uint64_t kHash = 0x43C248D4177048A2ULL;
#else
        constexpr std::uint64_t kHash = 0x8B0FD9860B5071B6ULL;
#endif
        CHECK(fingerprintOf(drawing) ==
              Fingerprint{10743, 20586, 300, 10143, kHash, 14910849846909.15});
    }
    SECTION("every connection, moved far and scaled")
    {
        Drawing drawing;
        drawConnected(drawing, 1e3, Vec3(1e6, -1e6, 1e6));
        CHECK(fingerprintOf(drawing) ==
              Fingerprint{8, 10, 5, 3, 0xBF2F30EB4A0AABE9ULL, 1532497967121.2517});
    }
    SECTION("a polyline in space through a vertex, and a line through it")
    {
        Drawing drawing;
        addPolyline(drawing, {Vec3(0, 0, 0), Vec3(2, 0, 1), Vec3(2, 3, 1), Vec3(-1, 3, 2)}, false);
        addLine(drawing, Vec3(1, -1, 1), Vec3(3, 1, 1));
        addLine(drawing, Vec3(0, 2, 1), Vec3(3, 2, 1));
        CHECK(fingerprintOf(drawing) ==
              Fingerprint{9, 8, 3, 2, 0x51DE39E5D24FC76AULL, 6833333333.3333321});
    }
    SECTION("graded, per entity, through a T")
    {
        Drawing drawing;
        const EntityId beam = addLine(drawing, Vec3(0, 0, 0), Vec3(8, 0, 0));
        addLine(drawing, Vec3(4, 0, 0), Vec3(4, 5, 0));
        LineMeshOptions options;
        options.defaults.length = 0.7;
        options.defaults.ratio = 3.0;
        options.defaults.grading = Grading::TowardBoth;
        options.sizing[static_cast<std::uint64_t>(beam)] = {.divisions = 5, .ratio = 2.0};
        CHECK(fingerprintOf(drawing, options) ==
              Fingerprint{19, 18, 2, 1, 0x788B5454CD226DAULL, 10574841480.381804});
    }
    SECTION("quadratic, with a piece shorter than the tolerance")
    {
        Drawing drawing;
        addLine(drawing, Vec3(0, 0, 0), Vec3(4, 2, 0));
        addPolyline(drawing, {Vec3(4, 2, 0), Vec3(4, 2 + 1e-12, 0), Vec3(6, 5, 0)}, false);
        LineMeshOptions options;
        options.defaults.divisions = 3;
        options.defaults.quadratic = true;
        CHECK(fingerprintOf(drawing, options) ==
              Fingerprint{13, 6, 2, 0, 0x730CDB9C7D288925ULL, 9538747555.0007496});
    }
}
