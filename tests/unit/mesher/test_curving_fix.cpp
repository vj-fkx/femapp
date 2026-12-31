// Feature 029, T07 (design §5.2 to 5.4): the smoothing of the inner
// higher-order nodes, the check and fix of the curved elements, the fall
// back to the chord and the report (REQ-029-05 to 07, 09, 11).

#include "detail/curving_fix.hpp"
#include "detail/order_elevator.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/mesher/line_mesher.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <stop_token>
#include <utility>
#include <vector>

// NOLINTBEGIN(bugprone-unchecked-optional-access): REQUIRE checks them.

namespace {

using fem::core::ElementType;
using fem::core::NodeIndex;
using fem::geom::ElementFamily;
using fem::geom::EntityId;
using fem::geom::Vec3;
using fem::mesher::detail::applyCurving;
using fem::mesher::detail::curvedScaledJacobian;
using fem::mesher::detail::CurvingReport;
using fem::mesher::detail::elevateToQuadratic;
using fem::mesher::detail::elevationEdges;
using fem::mesher::detail::elevationFaces;
using fem::mesher::detail::PlacementTargets;
using fem::mesher::detail::smoothedDisplacements;

constexpr EntityId kCurve{11};
constexpr EntityId kStraight{12};

fem::core::Mesh meshOf(const std::vector<Vec3>& nodes, ElementType type,
                       const std::vector<std::vector<int>>& elements)
{
    fem::core::MeshBuilder builder;
    for (std::size_t n = 0; n < nodes.size(); ++n) {
        REQUIRE(builder.addNode(static_cast<fem::core::ExternalId>(n + 1), nodes[n]).has_value());
    }
    for (std::size_t e = 0; e < elements.size(); ++e) {
        std::vector<fem::core::ExternalId> ids;
        for (const int n : elements[e]) {
            ids.push_back(static_cast<fem::core::ExternalId>(n + 1));
        }
        REQUIRE(
            builder.addElement(type, static_cast<fem::core::ExternalId>(e + 1), ids).has_value());
    }
    auto mesh = builder.build();
    REQUIRE(mesh.has_value());
    return std::move(*mesh);
}

void elevate(fem::core::Mesh& mesh, ElementFamily family)
{
    fem::mesher::LineMeshMap map;
    const auto report = elevateToQuadratic(mesh, map, family, std::stop_token{}, 1);
    REQUIRE_FALSE(report.cancelled);
}

std::optional<ElementType> linearOf(ElementType type)
{
    switch (type) {
    case ElementType::Tri6:
        return ElementType::Tri3;
    case ElementType::Quad8:
    case ElementType::Quad9:
        return ElementType::Quad4;
    case ElementType::Hex20:
    case ElementType::Hex27:
        return ElementType::Hex8;
    default:
        return std::nullopt;
    }
}

// The mid node of the edge (a, b) of the elevated mesh.
std::optional<NodeIndex> midNode(const fem::core::Mesh& mesh, NodeIndex a, NodeIndex b)
{
    for (int e = 0; e < mesh.elementCount(); ++e) {
        const auto linear = linearOf(mesh.elementType(e));
        if (!linear) {
            continue;
        }
        const auto nodes = mesh.elementNodes(e);
        const auto vertices =
            static_cast<std::size_t>(fem::core::elementTypeInfo(*linear).vertexCount);
        const auto edges = elevationEdges(*linear);
        for (std::size_t k = 0; k < edges.size(); ++k) {
            const NodeIndex p = nodes[edges[k][0]];
            const NodeIndex q = nodes[edges[k][1]];
            if ((p == a && q == b) || (p == b && q == a)) {
                return nodes[vertices + k];
            }
        }
    }
    return std::nullopt;
}

std::vector<Vec3> positions(const fem::core::Mesh& mesh)
{
    std::vector<Vec3> out;
    out.reserve(static_cast<std::size_t>(mesh.nodeCount()));
    for (int n = 0; n < mesh.nodeCount(); ++n) {
        out.emplace_back(mesh.nodeCoordinates(n));
    }
    return out;
}

double worstScaledJacobian(const fem::core::Mesh& mesh)
{
    double worst = 1.0;
    for (int e = 0; e < mesh.elementCount(); ++e) {
        std::vector<Vec3> x;
        for (const NodeIndex n : mesh.elementNodes(e)) {
            x.emplace_back(mesh.nodeCoordinates(n));
        }
        worst = std::min(worst, curvedScaledJacobian(mesh.elementType(e), x));
    }
    return worst;
}

void addTarget(PlacementTargets& targets, NodeIndex node, const Vec3& position, EntityId item)
{
    targets.node.push_back(node);
    targets.position.push_back(position);
    targets.item.push_back(item);
}

// A coarse mesh round a small circular hole of radius 0.5 at the origin:
// `segments` quadrilaterals (or twice as many triangles) in each of two
// rings, the outer border a polygon of radius 3. Node k + ring * segments.
struct Hole
{
    fem::core::Mesh mesh;
    PlacementTargets targets;
    int segments = 0;
};

Hole holeMesh(int segments, ElementType type, ElementFamily family)
{
    constexpr std::array<double, 3> kRadii = {0.5, 1.2, 3.0};
    const double step = 2.0 * std::numbers::pi / segments;
    std::vector<Vec3> nodes;
    for (const double r : kRadii) {
        for (int k = 0; k < segments; ++k) {
            nodes.emplace_back(r * std::cos(k * step), r * std::sin(k * step), 0.0);
        }
    }
    std::vector<std::vector<int>> elements;
    for (int ring = 0; ring < 2; ++ring) {
        for (int k = 0; k < segments; ++k) {
            const int a = (ring * segments) + k;
            const int b = (ring * segments) + ((k + 1) % segments);
            const int c = b + segments;
            const int d = a + segments;
            if (type == ElementType::Quad4) {
                elements.push_back({a, b, c, d});
            } else {
                elements.push_back({a, b, c});
                elements.push_back({a, c, d});
            }
        }
    }
    Hole hole{.mesh = meshOf(nodes, type, elements), .targets = {}, .segments = segments};
    elevate(hole.mesh, family);
    // The hole on the circle, at the middle in arc length; the outer border
    // straight (its targets at the chord).
    for (int k = 0; k < segments; ++k) {
        const auto inner = midNode(hole.mesh, k, (k + 1) % segments);
        REQUIRE(inner.has_value());
        const double angle = (k + 0.5) * step;
        addTarget(hole.targets, *inner, Vec3(0.5 * std::cos(angle), 0.5 * std::sin(angle), 0.0),
                  kCurve);
        const auto outer =
            midNode(hole.mesh, (2 * segments) + k, (2 * segments) + ((k + 1) % segments));
        REQUIRE(outer.has_value());
        addTarget(hole.targets, *outer, hole.mesh.nodeCoordinates(*outer), kStraight);
    }
    return hole;
}

// A column of Quad8 over [0, 1]: a thin element (height 0.25) under three
// of height 1. The bottom mid node of the thin one is pulled up by `lift`
// (item kCurve); the other border mid nodes stay (kStraight).
struct Column
{
    fem::core::Mesh mesh;
    PlacementTargets targets;
    NodeIndex shared = 0; // the mid node between the thin element and the next
};

Column columnMesh(double lift)
{
    constexpr std::array<double, 5> kHeights = {0.0, 0.25, 1.25, 2.25, 3.25};
    std::vector<Vec3> nodes;
    for (const double y : kHeights) {
        nodes.emplace_back(0.0, y, 0.0);
        nodes.emplace_back(1.0, y, 0.0);
    }
    std::vector<std::vector<int>> elements;
    elements.reserve(4);
    for (int k = 0; k < 4; ++k) {
        elements.push_back({2 * k, (2 * k) + 1, (2 * k) + 3, (2 * k) + 2});
    }
    Column column{.mesh = meshOf(nodes, ElementType::Quad4, elements), .targets = {}};
    elevate(column.mesh, ElementFamily::Serendipity);
    const auto bottom = midNode(column.mesh, 0, 1);
    REQUIRE(bottom.has_value());
    addTarget(column.targets, *bottom, Vec3(0.5, lift, 0.0), kCurve);
    for (int k = 0; k < 4; ++k) {
        for (const int side : {0, 1}) {
            const auto mid = midNode(column.mesh, (2 * k) + side, (2 * k) + side + 2);
            REQUIRE(mid.has_value());
            addTarget(column.targets, *mid, column.mesh.nodeCoordinates(*mid), kStraight);
        }
    }
    const auto top = midNode(column.mesh, 8, 9);
    REQUIRE(top.has_value());
    addTarget(column.targets, *top, column.mesh.nodeCoordinates(*top), kStraight);
    const auto shared = midNode(column.mesh, 2, 3);
    REQUIRE(shared.has_value());
    column.shared = *shared;
    return column;
}

} // namespace

TEST_CASE("REQ-029-05: a small hole in a coarse mesh curves with no inverted element",
          "[mesher][curving]")
{
    // Four quadrilaterals round the hole; triangles need eight (with four,
    // their corners of 22 degrees on the hole cannot take the curvature).
    for (const ElementType type : {ElementType::Quad4, ElementType::Tri3}) {
        CAPTURE(type);
        Hole hole = holeMesh(type == ElementType::Quad4 ? 4 : 8, type, ElementFamily::Serendipity);
        const std::vector<Vec3> before = positions(hole.mesh);
        const CurvingReport report = applyCurving(hole.mesh, hole.targets, std::stop_token{}, 2);
        REQUIRE_FALSE(report.cancelled);
        CHECK(report.straightened == 0);
        CHECK(report.straightItems.empty());
        CHECK(report.onGeometry == 2 * hole.segments);
        CHECK(worstScaledJacobian(hole.mesh) >= 0.2);
        // The targets reached; the vertices did not move.
        for (std::size_t k = 0; k < hole.targets.node.size(); ++k) {
            CHECK(hole.mesh.nodeCoordinates(hole.targets.node[k]) == hole.targets.position[k]);
        }
        for (int n = 0; n < 3 * hole.segments; ++n) {
            CHECK(hole.mesh.nodeCoordinates(n) == before[static_cast<std::size_t>(n)]);
        }
        // The inner mid nodes of the first ring follow the hole outwards.
        for (int k = 0; k < hole.segments; ++k) {
            const auto radial = midNode(hole.mesh, k, k + hole.segments);
            const auto ring =
                midNode(hole.mesh, k + hole.segments, ((k + 1) % hole.segments) + hole.segments);
            REQUIRE(radial.has_value());
            REQUIRE(ring.has_value());
            for (const NodeIndex n : {*radial, *ring}) {
                const Vec3 chord = before[static_cast<std::size_t>(n)];
                const Vec3 moved = hole.mesh.nodeCoordinates(n) - chord;
                CHECK(moved.dot(chord.normalized()) > 1e-4);
                CHECK(moved.z() == 0.0);
            }
        }
    }
}

TEST_CASE("REQ-029-06: an element that only passes thanks to the pattern search",
          "[mesher][curving]")
{
    Column column = columnMesh(0.27);
    // The smoothing alone leaves the thin element below 0.2.
    const auto delta = smoothedDisplacements(column.mesh, column.targets, std::stop_token{}, 1);
    REQUIRE(delta.size() == static_cast<std::size_t>(column.mesh.nodeCount()));
    std::vector<Vec3> thin;
    for (const NodeIndex n : column.mesh.elementNodes(0)) {
        thin.emplace_back(column.mesh.nodeCoordinates(n) + delta[static_cast<std::size_t>(n)]);
    }
    CHECK(curvedScaledJacobian(ElementType::Quad8, thin) < 0.2);
    CHECK(delta[static_cast<std::size_t>(column.shared)].y() > 0.0);

    const Vec3 shared = column.mesh.nodeCoordinates(column.shared);
    const CurvingReport report = applyCurving(column.mesh, column.targets, std::stop_token{}, 1);
    REQUIRE_FALSE(report.cancelled);
    CHECK(report.straightened == 0);
    CHECK(report.straightItems.empty());
    CHECK(report.onGeometry == static_cast<std::int32_t>(column.targets.node.size()));
    CHECK(worstScaledJacobian(column.mesh) >= 0.2);
    CHECK(column.mesh.nodeCoordinates(column.targets.node[0]) == column.targets.position[0]);
    // The search lifted the shared mid node beyond what the smoothing gave.
    CHECK(column.mesh.nodeCoordinates(column.shared).y() - shared.y() >
          delta[static_cast<std::size_t>(column.shared)].y() + 1e-3);
}

TEST_CASE("REQ-029-06: an element that cannot be fixed goes back to the chord", "[mesher][curving]")
{
    Column column = columnMesh(0.9);
    const std::vector<Vec3> before = positions(column.mesh);
    const CurvingReport report = applyCurving(column.mesh, column.targets, std::stop_token{}, 1);
    REQUIRE_FALSE(report.cancelled);
    // REQ-029-07: one curved edge straight, its item named.
    CHECK(report.straightened == 1);
    REQUIRE(report.straightItems.size() == 1);
    CHECK(report.straightItems[0] == kCurve);
    CHECK(report.onGeometry == static_cast<std::int32_t>(column.targets.node.size()) - 1);
    CHECK(worstScaledJacobian(column.mesh) >= 0.2);
    // The thin element is its chord again.
    for (const NodeIndex n : column.mesh.elementNodes(0)) {
        CHECK(column.mesh.nodeCoordinates(n) == before[static_cast<std::size_t>(n)]);
    }
}

TEST_CASE("REQ-029-07: the report of a curving that changes nothing", "[mesher][curving]")
{
    Column column = columnMesh(0.0);
    const std::vector<Vec3> before = positions(column.mesh);
    const CurvingReport report = applyCurving(column.mesh, column.targets, std::stop_token{}, 1);
    CHECK_FALSE(report.cancelled);
    CHECK(report.onGeometry == static_cast<std::int32_t>(column.targets.node.size()));
    CHECK(report.straightened == 0);
    CHECK(report.straightItems.empty());
    CHECK(positions(column.mesh) == before);
}

TEST_CASE("REQ-029-09: the same curving with 1 and 8 threads; a stop changes nothing",
          "[mesher][curving]")
{
    for (const ElementType type : {ElementType::Quad4, ElementType::Tri3}) {
        Hole one = holeMesh(6, type, ElementFamily::Lagrange);
        Hole eight = holeMesh(6, type, ElementFamily::Lagrange);
        const CurvingReport a = applyCurving(one.mesh, one.targets, std::stop_token{}, 1);
        const CurvingReport b = applyCurving(eight.mesh, eight.targets, std::stop_token{}, 8);
        CHECK(positions(one.mesh) == positions(eight.mesh));
        CHECK(a.onGeometry == b.onGeometry);
        CHECK(a.straightened == b.straightened);
        CHECK(a.straightItems == b.straightItems);
    }
    {
        Column one = columnMesh(0.9);
        Column eight = columnMesh(0.9);
        const CurvingReport a = applyCurving(one.mesh, one.targets, std::stop_token{}, 1);
        const CurvingReport b = applyCurving(eight.mesh, eight.targets, std::stop_token{}, 8);
        CHECK(positions(one.mesh) == positions(eight.mesh));
        CHECK(a.straightItems == b.straightItems);
        CHECK(a.straightened == b.straightened);
    }
    Hole hole = holeMesh(4, ElementType::Quad4, ElementFamily::Serendipity);
    const std::vector<Vec3> before = positions(hole.mesh);
    // NOLINTNEXTLINE(misc-const-correctness): request_stop() is const only in libstdc++.
    std::stop_source source;
    source.request_stop();
    const CurvingReport report = applyCurving(hole.mesh, hole.targets, source.get_token(), 2);
    CHECK(report.cancelled);
    CHECK(report.onGeometry == 0);
    CHECK(positions(hole.mesh) == before);
    CHECK(smoothedDisplacements(hole.mesh, hole.targets, source.get_token(), 2).empty());
}

TEST_CASE("REQ-029-11: the centres without a target follow the curved mid nodes",
          "[mesher][curving]")
{
    // Quad9: the centre at -1/4 of the corners plus 1/2 of the mid nodes.
    Hole hole = holeMesh(4, ElementType::Quad4, ElementFamily::Lagrange);
    const std::vector<Vec3> before = positions(hole.mesh);
    const CurvingReport report = applyCurving(hole.mesh, hole.targets, std::stop_token{}, 2);
    REQUIRE_FALSE(report.cancelled);
    CHECK(report.straightened == 0);
    for (int e = 0; e < hole.mesh.elementCount(); ++e) {
        REQUIRE(hole.mesh.elementType(e) == ElementType::Quad9);
        const auto nodes = hole.mesh.elementNodes(e);
        Vec3 expected = Vec3::Zero();
        for (std::size_t i = 0; i < 4; ++i) {
            expected += (-0.25 * hole.mesh.nodeCoordinates(nodes[i])) +
                        (0.5 * hole.mesh.nodeCoordinates(nodes[4 + i]));
        }
        CHECK((hole.mesh.nodeCoordinates(nodes[8]) - expected).norm() < 1e-12);
        if (e < hole.segments) {
            CHECK(hole.mesh.nodeCoordinates(nodes[8]) !=
                  before[static_cast<std::size_t>(nodes[8])]);
        }
    }

    // Hex27: the face centres as their Quad9, the centre at -1/4 of the
    // corners plus 1/4 of the 12 mid nodes.
    std::vector<Vec3> nodes;
    for (int z = 0; z < 2; ++z) {
        for (int y = 0; y < 2; ++y) {
            for (int x = 0; x < 3; ++x) {
                nodes.emplace_back(x, y, z);
            }
        }
    }
    const auto at = [](int x, int y, int z) { return (z * 6) + (y * 3) + x; };
    std::vector<std::vector<int>> hexes;
    hexes.reserve(2);
    for (int x = 0; x < 2; ++x) {
        hexes.push_back({at(x, 0, 0), at(x + 1, 0, 0), at(x + 1, 1, 0), at(x, 1, 0), at(x, 0, 1),
                         at(x + 1, 0, 1), at(x + 1, 1, 1), at(x, 1, 1)});
    }
    fem::core::Mesh mesh = meshOf(nodes, ElementType::Hex8, hexes);
    elevate(mesh, ElementFamily::Lagrange);
    PlacementTargets targets;
    const auto bulge = midNode(mesh, at(0, 0, 0), at(1, 0, 0));
    REQUIRE(bulge.has_value());
    addTarget(targets, *bulge, Vec3(0.5, -0.15, 0.0), kCurve);
    const CurvingReport solid = applyCurving(mesh, targets, std::stop_token{}, 2);
    REQUIRE_FALSE(solid.cancelled);
    CHECK(solid.straightened == 0);
    CHECK(solid.onGeometry == 1);
    CHECK(worstScaledJacobian(mesh) >= 0.2);
    const auto faces = elevationFaces(ElementType::Hex8);
    const auto edges = elevationEdges(ElementType::Hex8);
    for (int e = 0; e < mesh.elementCount(); ++e) {
        REQUIRE(mesh.elementType(e) == ElementType::Hex27);
        const auto element = mesh.elementNodes(e);
        const auto x = [&](std::size_t i) { return Vec3(mesh.nodeCoordinates(element[i])); };
        for (std::size_t k = 0; k < faces.size(); ++k) {
            Vec3 expected = Vec3::Zero();
            for (std::size_t j = 0; j < 4; ++j) {
                const std::uint8_t a = faces[k][j];
                const std::uint8_t b = faces[k][(j + 1) % 4];
                std::size_t m = 0;
                while ((edges[m][0] != a || edges[m][1] != b) &&
                       (edges[m][0] != b || edges[m][1] != a)) {
                    ++m;
                }
                expected += (-0.25 * x(a)) + (0.5 * x(8 + m));
            }
            CHECK((x(20 + k) - expected).norm() < 1e-12);
        }
        Vec3 centre = Vec3::Zero();
        for (std::size_t i = 0; i < 8; ++i) {
            centre += -0.25 * x(i);
        }
        for (std::size_t i = 8; i < 20; ++i) {
            centre += 0.25 * x(i);
        }
        CHECK((x(26) - centre).norm() < 1e-12);
    }
}

// NOLINTEND(bugprone-unchecked-optional-access)
