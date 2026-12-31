// Feature 028, T05 (design §5.5): the elevation of the linear mesh to
// quadratic elements, alone and as the last step of meshDrawing
// (REQ-028-13 to 17). Feature 029, T03 and T04: the Lagrange family
// (REQ-029-10, 11) and the sweep of the swept elements (REQ-029-03).

#include "detail/order_elevator.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/shape_functions.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
#include <fem/geom/sweep.hpp>
#include <fem/mesher/drawing_mesher.hpp>
#include <fem/mesher/mesh_quality.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
#include <numbers>
#include <set>
#include <stdexcept>
#include <stop_token>
#include <utility>
#include <vector>

// NOLINTBEGIN(bugprone-unchecked-optional-access): REQUIRE checks them.

namespace {

using fem::core::ElementType;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::ElementFamily;
using fem::geom::ElementOrder;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::LineEntity;
using fem::geom::RegionEdge;
using fem::geom::RegionElement;
using fem::geom::RegionEntity;
using fem::geom::RegionLoop;
using fem::geom::RegionMethod;
using fem::geom::SolidEntity;
using fem::geom::SolidMeshKind;
using fem::geom::Vec3;
using fem::geom::WorkPlane;
using fem::mesher::DrawingMeshError;
using fem::mesher::DrawingMeshOptions;
using fem::mesher::DrawingMeshResult;
using fem::mesher::meshDrawing;
using fem::mesher::MeshProgress;
using fem::mesher::MeshStage;
using fem::mesher::detail::elevatedType;
using fem::mesher::detail::elevateToQuadratic;
using fem::mesher::detail::elevationEdges;
using fem::mesher::detail::elevationFaces;

constexpr ElementFamily kSerendipity = ElementFamily::Serendipity;
constexpr ElementFamily kLagrange = ElementFamily::Lagrange;

constexpr std::array kLinearTypes = {ElementType::Tri3, ElementType::Quad4,  ElementType::Tet4,
                                     ElementType::Hex8, ElementType::Wedge6, ElementType::Pyramid5};

EntityId add(Drawing& drawing, fem::geom::EntityShape shape)
{
    const EntityId id = drawing.nextId();
    DrawingEdit edit;
    edit.added.push_back(Entity{.id = id, .shape = std::move(shape)});
    drawing.apply(edit);
    return id;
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

EntityId addRectangle(Drawing& drawing, double x0, double y0, double x1, double y1,
                      RegionElement element = RegionElement::Quad,
                      RegionMethod method = RegionMethod::Structured)
{
    RegionEntity region;
    region.loops.push_back(
        loopOf({Vec3(x0, y0, 0), Vec3(x1, y0, 0), Vec3(x1, y1, 0), Vec3(x0, y1, 0)}));
    region.mesh.element = element;
    region.mesh.method = method;
    return add(drawing, std::move(region));
}

SolidEntity box(const Vec3& corner, const Vec3& size)
{
    auto solid = fem::geom::makeBox(WorkPlane{}, corner, size, 1e-9);
    REQUIRE(solid.has_value());
    solid->mesh.method = RegionMethod::Structured;
    return *solid;
}

SolidEntity skin(const Vec3& corner, const Vec3& size)
{
    SolidEntity s = box(corner, size);
    s.mesh.kind = SolidMeshKind::Surface;
    s.mesh.element = RegionElement::Quad;
    s.mesh.method = RegionMethod::Free;
    return s;
}

DrawingMeshOptions options(double h, ElementOrder order, int threads = 0)
{
    DrawingMeshOptions o;
    o.lines.defaults.length = h;
    o.order = order;
    o.threads = threads;
    return o;
}

DrawingMeshResult meshed(const Drawing& drawing, const DrawingMeshOptions& o)
{
    auto r = meshDrawing(drawing, o);
    REQUIRE(r.has_value());
    return std::move(*r);
}

// The linear mesh of `drawing` elevated alone, without the curving of 029
// that meshDrawing does next (the mid nodes stay on the chords).
fem::core::Mesh elevatedChord(const Drawing& drawing, double h, ElementFamily family)
{
    DrawingMeshResult linear = meshed(drawing, options(h, ElementOrder::Linear));
    const auto report = elevateToQuadratic(linear.mesh, linear.map, family, {}, 2);
    REQUIRE_FALSE(report.cancelled);
    return std::move(linear.mesh);
}

// The unique vertex pairs of the edges of the elements that are elevated.
std::size_t uniqueEdges(const fem::core::Mesh& mesh)
{
    std::set<std::pair<int, int>> edges;
    for (int e = 0; e < mesh.elementCount(); ++e) {
        const auto nodes = mesh.elementNodes(e);
        for (const auto& edge : elevationEdges(mesh.elementType(e))) {
            const int a = nodes[edge[0]];
            const int b = nodes[edge[1]];
            edges.emplace(std::min(a, b), std::max(a, b));
        }
    }
    return edges.size();
}

Vec3 at(const fem::core::Mesh& mesh, int node)
{
    return mesh.nodeCoordinates(node);
}

// Every mid-edge node of every quadratic element is the middle of its edge.
void checkMidNodes(const fem::core::Mesh& mesh)
{
    for (int e = 0; e < mesh.elementCount(); ++e) {
        const ElementType type = mesh.elementType(e);
        const fem::core::ElementTypeInfo& info = fem::core::elementTypeInfo(type);
        if (info.order != 2) {
            continue;
        }
        const auto nodes = mesh.elementNodes(e);
        const auto linear = std::ranges::find_if(
            kLinearTypes, [type](ElementType t) { return elevatedType(t, kSerendipity) == type; });
        REQUIRE(linear != kLinearTypes.end());
        const auto edges = elevationEdges(*linear);
        REQUIRE(nodes.size() == static_cast<std::size_t>(info.vertexCount) + edges.size());
        for (std::size_t k = 0; k < edges.size(); ++k) {
            const Vec3 mid = 0.5 * (at(mesh, nodes[edges[k][0]]) + at(mesh, nodes[edges[k][1]]));
            CHECK((at(mesh, nodes[static_cast<std::size_t>(info.vertexCount) + k]) - mid).norm() <
                  1e-12);
        }
    }
}

// No two nodes at one place.
void checkDistinctNodes(const fem::core::Mesh& mesh)
{
    std::set<std::array<long long, 3>> seen;
    for (int n = 0; n < mesh.nodeCount(); ++n) {
        const Vec3 p = at(mesh, n) * 1e6;
        CHECK(seen.insert({std::llround(p.x()), std::llround(p.y()), std::llround(p.z())}).second);
    }
}

// The determinant of the Jacobian at every node of a 3D (or, with
// `normal`, 2D) element, scaled; its least value.
double leastNodalJacobian(const fem::core::Mesh& mesh, int element,
                          const Vec3& normal = Vec3::UnitZ())
{
    const ElementType type = mesh.elementType(element);
    const fem::core::ElementTypeInfo& info = fem::core::elementTypeInfo(type);
    const auto nodes = mesh.elementNodes(element);
    fem::core::ShapeValues values;
    double least = 1e300;
    for (const auto& xi : fem::core::referenceNodeCoordinates(type)) {
        fem::core::evaluateShape(type, xi, values);
        std::array<Vec3, 3> d = {Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};
        for (int i = 0; i < values.count; ++i) {
            const auto node = static_cast<std::size_t>(i);
            for (std::size_t k = 0; k < 3; ++k) {
                d.at(k) += values.dn.at(node).at(k) * at(mesh, nodes[node]);
            }
        }
        const double det =
            info.dimension == 2 ? d[0].cross(d[1]).dot(normal) : d[0].dot(d[1].cross(d[2]));
        least = std::min(least, det);
    }
    return least;
}

// One element of `type` at the nodes of its reference element, turned and
// moved (positive), a Line2 and a Point1 on its first nodes, and a group.
fem::core::Mesh oneElement(ElementType type)
{
    const Eigen::Matrix3d turn =
        Eigen::AngleAxisd(0.3, Vec3(1, 2, 3).normalized()).toRotationMatrix() * 2.0;
    const bool flat = fem::core::elementTypeInfo(type).dimension == 2;
    fem::core::MeshBuilder builder;
    const auto reference = fem::core::referenceNodeCoordinates(type);
    std::vector<fem::core::ExternalId> ids;
    for (std::size_t k = 0; k < reference.size(); ++k) {
        const Vec3 xi(reference[k][0], reference[k][1], reference[k][2]);
        const Vec3 p = flat ? Vec3(2.0 * xi + Vec3(1, 2, 0)) : Vec3(turn * xi + Vec3(1, 2, 3));
        ids.push_back(static_cast<fem::core::ExternalId>(10 + k));
        REQUIRE(builder.addNode(ids.back(), p).has_value());
    }
    const auto element = builder.addElement(type, 7, ids);
    REQUIRE(element.has_value());
    const std::array<fem::core::ExternalId, 2> line = {ids[0], ids[1]};
    const auto bar = builder.addElement(ElementType::Line2, 3, line);
    REQUIRE(bar.has_value());
    const std::array<fem::core::ExternalId, 1> point = {ids[0]};
    const auto dot = builder.addElement(ElementType::Point1, 5, point);
    REQUIRE(dot.has_value());
    REQUIRE(builder.addGroup("all", flat ? 2 : 3, {*element}).has_value());
    REQUIRE(builder.addGroup("bar", 1, {*bar}).has_value());
    auto mesh = builder.build();
    REQUIRE(mesh.has_value());
    return std::move(*mesh);
}

} // namespace

TEST_CASE("REQ-028-14: the mid-edge nodes follow Gmsh's node order", "[mesher][elevation]")
{
    for (const ElementType linear : kLinearTypes) {
        const auto quadratic = elevatedType(linear, kSerendipity);
        REQUIRE(quadratic.has_value());
        const auto& info = fem::core::elementTypeInfo(*quadratic);
        CHECK(info.order == 2);
        const auto edges = elevationEdges(linear);
        REQUIRE(static_cast<std::size_t>(info.nodeCount) ==
                static_cast<std::size_t>(info.vertexCount) + edges.size());
        const auto lin = fem::core::referenceNodeCoordinates(linear);
        const auto quad = fem::core::referenceNodeCoordinates(*quadratic);
        for (std::size_t v = 0; v < lin.size(); ++v) {
            CHECK(lin[v] == quad[v]);
        }
        for (std::size_t k = 0; k < edges.size(); ++k) {
            const auto& a = quad[edges[k][0]];
            const auto& b = quad[edges[k][1]];
            const auto& m = quad[static_cast<std::size_t>(info.vertexCount) + k];
            for (std::size_t c = 0; c < 3; ++c) {
                CHECK(std::abs(0.5 * (a.at(c) + b.at(c)) - m.at(c)) < 1e-12);
            }
        }
    }
    CHECK_FALSE(elevatedType(ElementType::Line2, kSerendipity).has_value());
    CHECK_FALSE(elevatedType(ElementType::Point1, kSerendipity).has_value());
    CHECK_FALSE(elevatedType(ElementType::Tri6, kSerendipity).has_value());
    CHECK(elevationEdges(ElementType::Line2).empty());
}

TEST_CASE("REQ-028-14, 17: every linear type elevated, positive at all its nodes",
          "[mesher][elevation]")
{
    for (const ElementType linear : kLinearTypes) {
        CAPTURE(fem::core::elementTypeInfo(linear).name);
        fem::core::Mesh mesh = oneElement(linear);
        const int vertices = mesh.nodeCount();
        fem::mesher::LineMeshMap map;
        const auto report = elevateToQuadratic(mesh, map, kSerendipity, {}, 2);
        CHECK_FALSE(report.cancelled);
        const auto edges = elevationEdges(linear);
        CHECK(report.midNodes == static_cast<int>(edges.size()));
        REQUIRE(mesh.nodeCount() == vertices + static_cast<int>(edges.size()));
        REQUIRE(mesh.elementCount() == 3);
        const ElementType quadratic = *elevatedType(linear, kSerendipity);
        int element = -1;
        for (int e = 0; e < 3; ++e) {
            const ElementType t = mesh.elementType(e);
            CHECK((t == quadratic || t == ElementType::Line2 || t == ElementType::Point1));
            if (t == quadratic) {
                element = e;
                CHECK(mesh.elementId(e) == 7);
            }
        }
        REQUIRE(element >= 0);
        // The new nodes come after the old, with fresh ids.
        for (int n = vertices; n < mesh.nodeCount(); ++n) {
            CHECK(mesh.nodeId(n) > 10 + vertices - 1);
        }
        checkMidNodes(mesh);
        // The groups and the bar stay.
        const fem::core::Group* bar = mesh.findGroup("bar", 1);
        REQUIRE(bar != nullptr);
        REQUIRE(bar->elements.size() == 1);
        CHECK(mesh.elementType(bar->elements[0]) == ElementType::Line2);
        CHECK(mesh.elementNodes(bar->elements[0]).size() == 2);
        const fem::core::Group* all = mesh.findGroup(
            "all", linear == ElementType::Tri3 || linear == ElementType::Quad4 ? 2 : 3);
        REQUIRE(all != nullptr);
        CHECK(all->elements == std::vector{element});
        // Gmsh's orientation: a positive Jacobian at every node. Pyramid13
        // is left out until core has its shape functions (another task).
        if (fem::core::hasShapeFunctions(quadratic)) {
            CHECK(leastNodalJacobian(mesh, element) > 0.0);
        }
        const auto quality = fem::mesher::elementQuality(mesh, element);
        CHECK(quality.scaledJacobian > 0.0F);
        CHECK_FALSE(fem::mesher::isInverted(quality));
    }
}

TEST_CASE("REQ-028-16: with quadratic elements already, the elements keep their indices",
          "[mesher][elevation]")
{
    // A Tri6 (kept) and a Tri3 (elevated, first in the Tri6 block as it was
    // before the Tri6).
    fem::core::MeshBuilder builder;
    const std::array<Vec3, 9> points = {Vec3(0, 0, 0),   Vec3(1, 0, 0),     Vec3(0, 1, 0),
                                        Vec3(0.5, 0, 0), Vec3(0.5, 0.5, 0), Vec3(0, 0.5, 0),
                                        Vec3(2, 0, 0),   Vec3(3, 0, 0),     Vec3(2, 1, 0)};
    for (std::size_t k = 0; k < points.size(); ++k) {
        REQUIRE(builder.addNode(static_cast<fem::core::ExternalId>(k + 1), points[k]).has_value());
    }
    const std::array<fem::core::ExternalId, 6> six = {1, 2, 3, 4, 5, 6};
    const std::array<fem::core::ExternalId, 3> three = {7, 8, 9};
    REQUIRE(builder.addElement(ElementType::Tri6, 1, six).has_value());
    REQUIRE(builder.addElement(ElementType::Tri3, 2, three).has_value());
    auto built = builder.build();
    REQUIRE(built.has_value());
    fem::core::Mesh mesh = std::move(*built);
    REQUIRE(mesh.elementType(0) == ElementType::Tri3);
    fem::mesher::LineMeshMap map;
    const auto report = elevateToQuadratic(mesh, map, kSerendipity, {}, 1);
    CHECK(report.midNodes == 3);
    REQUIRE(mesh.elementCount(ElementType::Tri6) == 2);
    CHECK(mesh.elementId(0) == 2);
    CHECK(mesh.elementId(1) == 1);
    CHECK(mesh.elementNodes(1).size() == 6);
    CHECK(mesh.nodeCount() == 12);
}

TEST_CASE("REQ-028-14: a stop leaves the mesh as it was", "[mesher][elevation]")
{
    fem::core::Mesh mesh = oneElement(ElementType::Hex8);
    fem::mesher::LineMeshMap map;
    map.nodes.resize(static_cast<std::size_t>(mesh.nodeCount()));
    // NOLINTNEXTLINE(misc-const-correctness): request_stop() is const only in libstdc++.
    std::stop_source stop;
    stop.request_stop();
    const auto report = elevateToQuadratic(mesh, map, kSerendipity, stop.get_token(), 0);
    CHECK(report.cancelled);
    CHECK(mesh.nodeCount() == 8);
    CHECK(mesh.elementCount(ElementType::Hex8) == 1);
    CHECK(map.nodes.size() == 8);
}

TEST_CASE("REQ-028-13, 14: the order Linear is the default and leaves the mesh linear",
          "[mesher][elevation]")
{
    CHECK(DrawingMeshOptions{}.order == ElementOrder::Linear);
    Drawing drawing;
    addRectangle(drawing, 0, 0, 2, 1);
    const DrawingMeshResult r = meshed(drawing, options(0.5, ElementOrder::Linear));
    CHECK(r.report.order == ElementOrder::Linear);
    CHECK(r.report.midNodes == 0);
    CHECK(r.mesh.elementCount(ElementType::Quad4) == 8);
}

TEST_CASE("REQ-028-15, 16: two regions with a common side share its mid nodes",
          "[mesher][elevation]")
{
    Drawing drawing;
    const EntityId a = addRectangle(drawing, 0, 0, 4, 2);
    const EntityId b = addRectangle(drawing, 4, 0, 6, 2, RegionElement::Tri, RegionMethod::Free);
    const EntityId bar = add(drawing, LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(4, 0, 0)});
    const DrawingMeshResult linear = meshed(drawing, options(0.5, ElementOrder::Linear));
    const DrawingMeshResult r = meshed(drawing, options(0.5, ElementOrder::Quadratic));
    const fem::core::Mesh& mesh = r.mesh;
    const int vertices = linear.mesh.nodeCount();

    // REQ-028-14: the types, one node per unique edge, after the others.
    CHECK(r.report.order == ElementOrder::Quadratic);
    CHECK(mesh.elementCount(ElementType::Quad8) == linear.mesh.elementCount(ElementType::Quad4));
    CHECK(mesh.elementCount(ElementType::Tri6) == linear.mesh.elementCount(ElementType::Tri3));
    CHECK(mesh.elementCount(ElementType::Quad4) == 0);
    CHECK(mesh.elementCount(ElementType::Tri3) == 0);
    CHECK(mesh.elementCount(ElementType::Line2) == linear.mesh.elementCount(ElementType::Line2));
    const auto edges = static_cast<int>(uniqueEdges(linear.mesh));
    CHECK(mesh.nodeCount() == vertices + edges);
    CHECK(r.report.midNodes == edges);
    CHECK(r.report.nodes == mesh.nodeCount());
    CHECK(r.report.elementsByType[static_cast<std::size_t>(ElementType::Quad8)] ==
          mesh.elementCount(ElementType::Quad8));
    for (int n = 0; n < vertices; ++n) {
        CHECK(at(mesh, n) == at(linear.mesh, n));
    }
    CHECK(r.map.elements.size() == linear.map.elements.size());
    for (std::size_t e = 0; e < r.map.elements.size(); ++e) {
        CHECK(r.map.elements[e].entity == linear.map.elements[e].entity);
    }
    checkMidNodes(mesh);
    // REQ-028-15: one node per place, so the common side shares them.
    checkDistinctNodes(mesh);
    // The bar stays Line2 on the corners.
    const fem::core::Group* barGroup = mesh.findGroup(fem::mesher::entityGroupName(bar), 1);
    REQUIRE(barGroup != nullptr);
    for (const int e : barGroup->elements) {
        CHECK(mesh.elementType(e) == ElementType::Line2);
    }

    // REQ-028-16: the map of the new nodes.
    REQUIRE(r.map.nodes.size() == static_cast<std::size_t>(mesh.nodeCount()));
    REQUIRE(r.map.borders.size() == static_cast<std::size_t>(mesh.nodeCount()));
    int common = 0;
    int bottom = 0;
    for (int n = vertices; n < mesh.nodeCount(); ++n) {
        const Vec3 p = at(mesh, n);
        const auto& origin = r.map.nodes[static_cast<std::size_t>(n)];
        const auto& borders = r.map.borders[static_cast<std::size_t>(n)];
        CHECK_FALSE(origin.vertex.has_value());
        const bool onA = p.x() < 4.0 + 1e-9;
        const bool outer = std::abs(p.x()) < 1e-9 || std::abs(p.x() - 6.0) < 1e-9 ||
                           std::abs(p.y()) < 1e-9 || std::abs(p.y() - 2.0) < 1e-9;
        const bool middle = std::abs(p.x() - 4.0) < 1e-9;
        // Only the outer edges and the common side are borders: an edge
        // inside a region (even with both ends on its border) is not.
        CHECK(!borders.empty() == (outer || middle));
        for (const auto& border : borders) {
            CHECK((border.region == a || border.region == b));
        }
        if (middle) {
            ++common;
            CHECK(origin.entities == std::vector{a, b});
            CHECK(std::ranges::count(borders, a, &fem::mesher::BorderOrigin::region) == 1);
            CHECK(std::ranges::count(borders, b, &fem::mesher::BorderOrigin::region) == 1);
        } else if (std::abs(p.y()) < 1e-9 && onA) {
            ++bottom;
            CHECK(origin.entities == std::vector{a, bar});
            REQUIRE(borders.size() == 1);
            CHECK(borders[0].region == a);
            CHECK(borders[0].edge == 0);
            CHECK(borders[0].loop == 0);
        } else {
            CHECK(origin.entities == std::vector{onA ? a : b});
        }
    }
    CHECK(common == 4);
    CHECK(bottom == 8);
}

TEST_CASE("REQ-028-15: two swept boxes side by side share the mid nodes of the face",
          "[mesher][elevation]")
{
    Drawing drawing;
    const EntityId a = add(drawing, box(Vec3::Zero(), Vec3(1, 1, 1)));
    const EntityId b = add(drawing, box(Vec3(1, 0, 0), Vec3(1, 1, 1)));
    const DrawingMeshResult linear = meshed(drawing, options(0.5, ElementOrder::Linear));
    const DrawingMeshResult r = meshed(drawing, options(0.5, ElementOrder::Quadratic));
    CHECK(r.mesh.elementCount(ElementType::Hex20) == 16);
    CHECK(r.mesh.nodeCount() ==
          linear.mesh.nodeCount() + static_cast<int>(uniqueEdges(linear.mesh)));
    // REQ-029-03: meshDrawing then moves the mid nodes onto the sphere and
    // the arcs of the revolution; the elevation alone keeps them on the chords.
    checkMidNodes(elevatedChord(drawing, 0.4, kSerendipity));
    checkDistinctNodes(r.mesh);
    // The faces point at the same elements, which reach the new nodes.
    CHECK(r.map.solidFaces == linear.map.solidFaces);
    for (int e = 0; e < r.mesh.elementCount(); ++e) {
        CHECK(leastNodalJacobian(r.mesh, e) > 0.0);
    }
    int common = 0;
    for (int n = linear.mesh.nodeCount(); n < r.mesh.nodeCount(); ++n) {
        const double x = at(r.mesh, n).x();
        const auto& entities = r.map.nodes[static_cast<std::size_t>(n)].entities;
        if (std::abs(x - 1.0) < 1e-9) {
            CHECK(entities == std::vector{a, b});
            ++common;
        } else {
            CHECK(entities == std::vector{x < 1.0 ? a : b});
        }
    }
    CHECK(common == 12); // the 12 edges of the 2 x 2 face
}

TEST_CASE("REQ-028-15, 16: a skin on the face of a swept box shares its mid nodes",
          "[mesher][elevation]")
{
    Drawing drawing;
    const EntityId swept = add(drawing, box(Vec3::Zero(), Vec3(1, 1, 1)));
    const EntityId surface = add(drawing, skin(Vec3(1, 0, 0), Vec3(1, 1, 1)));
    const DrawingMeshResult linear = meshed(drawing, options(0.5, ElementOrder::Linear));
    const DrawingMeshResult r = meshed(drawing, options(0.5, ElementOrder::Quadratic));
    CHECK(r.mesh.elementCount(ElementType::Hex20) == 8);
    CHECK(r.mesh.elementCount(ElementType::Quad4) == 0);
    CHECK(r.mesh.elementCount(ElementType::Tri3) == 0);
    CHECK(r.mesh.nodeCount() ==
          linear.mesh.nodeCount() + static_cast<int>(uniqueEdges(linear.mesh)));
    CHECK(r.map.surfaceFaces == linear.map.surfaceFaces);
    checkMidNodes(r.mesh);
    checkDistinctNodes(r.mesh);
    std::set<int> hexNodes;
    for (int e = 0; e < r.mesh.elementCount(); ++e) {
        if (r.mesh.elementType(e) == ElementType::Hex20) {
            for (const int n : r.mesh.elementNodes(e)) {
                hexNodes.insert(n);
            }
        }
    }
    int onFace = 0;
    for (const auto& origin : r.map.surfaceFaces) {
        for (const int e : origin.elements) {
            const auto nodes = r.mesh.elementNodes(e);
            CHECK(nodes.size() > 4);
            if (std::ranges::all_of(
                    nodes, [&](int n) { return std::abs(at(r.mesh, n).x() - 1.0) < 1e-9; })) {
                ++onFace;
                for (const int n : nodes) {
                    CHECK(hexNodes.contains(n));
                    CHECK(r.map.nodes[static_cast<std::size_t>(n)].entities ==
                          std::vector{swept, surface});
                }
            }
        }
    }
    CHECK(onFace == 4);
}

TEST_CASE("REQ-028-14, 17: revolutions in Tet10, Wedge15, Pyramid13 and Hex20, valid",
          "[mesher][elevation]")
{
    Drawing drawing;
    auto sphere = fem::geom::makeSphere(WorkPlane{}, Vec3(5, 0, 0), 1.0, 1e-9);
    REQUIRE(sphere.has_value());
    add(drawing, *sphere);
    // A free triangulated square on the axis, turned about it: the triangles
    // with a side on the axis give Tet4, with a corner Pyramid5.
    RegionEntity region;
    region.loops.push_back(loopOf({Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0), Vec3(0, 1, 0)}));
    region.mesh.element = RegionElement::Tri;
    region.mesh.method = RegionMethod::Free;
    region.mesh.sweep = fem::geom::RegionSweep{.kind = fem::geom::SweepKind::Revolution,
                                               .axisPoint = Vec3::Zero(),
                                               .axisDirection = Vec3::UnitY(),
                                               .angle = 2.0 * std::numbers::pi};
    region.mesh.sweep->layers.count = 12;
    add(drawing, std::move(region));
    const DrawingMeshResult linear = meshed(drawing, options(0.4, ElementOrder::Linear));
    const DrawingMeshResult r = meshed(drawing, options(0.4, ElementOrder::Quadratic));
    for (const ElementType t :
         {ElementType::Tet4, ElementType::Hex8, ElementType::Wedge6, ElementType::Pyramid5}) {
        CHECK(linear.mesh.elementCount(t) > 0);
    }
    for (const ElementType t : kLinearTypes) {
        CHECK(r.mesh.elementCount(t) == 0);
        CHECK(r.mesh.elementCount(*elevatedType(t, kSerendipity)) == linear.mesh.elementCount(t));
    }
    CHECK(r.mesh.nodeCount() ==
          linear.mesh.nodeCount() + static_cast<int>(uniqueEdges(linear.mesh)));
    // REQ-029-03: meshDrawing then moves the mid nodes onto the sphere and
    // the arcs of the revolution; the elevation alone keeps them on the chords.
    checkMidNodes(elevatedChord(drawing, 0.4, kSerendipity));
    checkDistinctNodes(r.mesh);
    // Gmsh's orientation at every node of the types core has the shape
    // functions of (Pyramid13 is left out until it has them).
    int checked = 0;
    for (int e = 0; e < r.mesh.elementCount(); ++e) {
        if (fem::core::hasShapeFunctions(r.mesh.elementType(e))) {
            CHECK(leastNodalJacobian(r.mesh, e) > 0.0);
            ++checked;
        }
    }
    CHECK(checked > 0);
    // REQ-028-17: the quality measures them, none inverted.
    const auto quality = fem::mesher::computeQuality(r.mesh);
    REQUIRE(quality.has_value());
    const auto stats = fem::mesher::qualityStats(
        r.mesh, *quality, fem::mesher::QualityMetric::ScaledJacobian, fem::mesher::QualityLimits{});
    CHECK(stats.volume == r.mesh.elementCount());
    CHECK(stats.inverted == 0);
    CHECK(stats.min > 0.0);
}

TEST_CASE("REQ-028-14: the stage Elevation, the progress and the cancellation",
          "[mesher][elevation]")
{
    Drawing drawing;
    addRectangle(drawing, 0, 0, 2, 1);
    add(drawing, box(Vec3(5, 0, 0), Vec3(1, 1, 1)));
    std::mutex lock;
    std::vector<double> fractions;
    std::vector<MeshStage> stages;
    std::stop_source stop;
    bool stopAtElevation = false;
    MeshProgress progress;
    progress.stop = stop.get_token();
    progress.report = [&](double f) {
        const std::scoped_lock hold(lock);
        fractions.push_back(f);
    };
    progress.stage = [&](MeshStage stage, int, int) {
        const std::scoped_lock hold(lock);
        stages.push_back(stage);
        if (stage == MeshStage::Elevation && stopAtElevation) {
            stop.request_stop();
        }
    };
    const auto done = meshDrawing(drawing, options(0.5, ElementOrder::Quadratic), progress);
    REQUIRE(done.has_value());
    // REQ-029-07: the Curving stage (029) follows the elevation.
    CHECK(stages.back() == MeshStage::Curving);
    CHECK(std::ranges::find(stages, MeshStage::Elevation) != stages.end());
    CHECK(std::ranges::is_sorted(fractions));
    CHECK(fractions.back() == 1.0);

    stopAtElevation = true;
    const auto cancelled = meshDrawing(drawing, options(0.5, ElementOrder::Quadratic), progress);
    REQUIRE_FALSE(cancelled.has_value());
    CHECK(cancelled.error().kind == DrawingMeshError::Kind::Cancelled);
}

TEST_CASE("REQ-028-14: the same elevation with one thread and with many", "[mesher][elevation]")
{
    Drawing drawing;
    addRectangle(drawing, 0, 0, 3, 2, RegionElement::Tri, RegionMethod::Free);
    addRectangle(drawing, 3, 0, 5, 2);
    auto sphere = fem::geom::makeSphere(WorkPlane{}, Vec3(0, 0, 5), 1.0, 1e-9);
    REQUIRE(sphere.has_value());
    add(drawing, *sphere);
    add(drawing, box(Vec3(5, 0, 0), Vec3(1, 1, 1)));
    add(drawing, skin(Vec3(6, 0, 0), Vec3(1, 1, 1)));
    const DrawingMeshResult one = meshed(drawing, options(0.3, ElementOrder::Quadratic, 1));
    for (const int threads : {3, 8}) {
        const DrawingMeshResult many =
            meshed(drawing, options(0.3, ElementOrder::Quadratic, threads));
        REQUIRE(many.mesh.nodeCount() == one.mesh.nodeCount());
        REQUIRE(many.mesh.elementCount() == one.mesh.elementCount());
        bool same = true;
        for (int n = 0; n < one.mesh.nodeCount(); ++n) {
            same = same && one.mesh.nodeCoordinates(n) == many.mesh.nodeCoordinates(n) &&
                   one.mesh.nodeId(n) == many.mesh.nodeId(n) &&
                   one.map.nodes[static_cast<std::size_t>(n)].entities ==
                       many.map.nodes[static_cast<std::size_t>(n)].entities &&
                   one.map.borders[static_cast<std::size_t>(n)] ==
                       many.map.borders[static_cast<std::size_t>(n)];
        }
        for (int e = 0; e < one.mesh.elementCount(); ++e) {
            same = same && one.mesh.elementType(e) == many.mesh.elementType(e) &&
                   std::ranges::equal(one.mesh.elementNodes(e), many.mesh.elementNodes(e));
        }
        CHECK(same);
    }
}

namespace {

// The linear type a quadratic one of `family` comes from.
ElementType linearOf(ElementType quadratic, ElementFamily family)
{
    const auto linear = std::ranges::find_if(
        kLinearTypes, [&](ElementType t) { return elevatedType(t, family) == quadratic; });
    REQUIRE(linear != kLinearTypes.end());
    return *linear;
}

bool isLagrange(ElementType type)
{
    return type == ElementType::Quad9 || type == ElementType::Hex27 ||
           type == ElementType::Wedge18 || type == ElementType::Pyramid14;
}

using FaceKey = std::array<int, 4>;

FaceKey keyOf(std::span<const int> nodes, const std::array<std::uint8_t, 4>& face)
{
    FaceKey key{};
    for (std::size_t c = 0; c < 4; ++c) {
        key.at(c) = nodes[face.at(c)];
    }
    std::ranges::sort(key);
    return key;
}

// The unique quadrilateral faces of the linear 3D elements.
std::size_t uniqueQuadFaces(const fem::core::Mesh& mesh)
{
    std::set<FaceKey> faces;
    for (int e = 0; e < mesh.elementCount(); ++e) {
        for (const auto& face : elevationFaces(mesh.elementType(e))) {
            faces.insert(keyOf(mesh.elementNodes(e), face));
        }
    }
    return faces.size();
}

// The Quad4 and Hex8: one centre node each.
int centreElements(const fem::core::Mesh& mesh)
{
    return mesh.elementCount(ElementType::Quad4) + mesh.elementCount(ElementType::Hex8);
}

// The mid node of the edge (a, b) of the element, by its local vertices.
int midOf(std::span<const int> nodes, ElementType linear, std::uint8_t a, std::uint8_t b)
{
    const auto edges = elevationEdges(linear);
    for (std::size_t k = 0; k < edges.size(); ++k) {
        if ((edges[k][0] == a && edges[k][1] == b) || (edges[k][0] == b && edges[k][1] == a)) {
            return nodes[static_cast<std::size_t>(fem::core::elementTypeInfo(linear).vertexCount) +
                         k];
        }
    }
    FAIL_CHECK("no such edge");
    return -1;
}

// Every node of every Lagrange element: the mid nodes in the middle of their
// edges; one node per quadrilateral face (by its corners), shared by all
// the elements that have the face, at -1/4 of its corners plus 1/2 of its
// mid nodes; the centre of a Quad9 the same, of a Hex27 -1/4 of its corners
// plus 1/4 of its mid nodes; no node on two faces or on a face and a centre.
// The number of face nodes.
std::size_t checkLagrangeNodes(const fem::core::Mesh& mesh)
{
    std::map<FaceKey, int> nodeOfFace;
    std::map<int, FaceKey> faceOfNode;
    std::set<int> centres;
    for (int e = 0; e < mesh.elementCount(); ++e) {
        const ElementType type = mesh.elementType(e);
        if (!isLagrange(type)) {
            continue;
        }
        const ElementType linear = linearOf(type, kLagrange);
        const auto nodes = mesh.elementNodes(e);
        const auto edges = elevationEdges(linear);
        const auto faces = elevationFaces(linear);
        const auto vertices =
            static_cast<std::size_t>(fem::core::elementTypeInfo(linear).nodeCount);
        const bool centre = type == ElementType::Quad9 || type == ElementType::Hex27;
        REQUIRE(nodes.size() == vertices + edges.size() + faces.size() + (centre ? 1U : 0U));
        for (std::size_t k = 0; k < edges.size(); ++k) {
            const Vec3 mid = 0.5 * (at(mesh, nodes[edges[k][0]]) + at(mesh, nodes[edges[k][1]]));
            CHECK((at(mesh, nodes[vertices + k]) - mid).norm() < 1e-12);
        }
        const auto serendipityCentre = [&](const std::array<std::uint8_t, 4>& face) {
            Vec3 sum = Vec3::Zero();
            for (std::size_t c = 0; c < 4; ++c) {
                sum += -0.25 * at(mesh, nodes[face.at(c)]);
                sum += 0.5 * at(mesh, midOf(nodes, linear, face.at(c), face.at((c + 1) % 4)));
            }
            return sum;
        };
        for (std::size_t k = 0; k < faces.size(); ++k) {
            const int node = nodes[vertices + edges.size() + k];
            const FaceKey key = keyOf(nodes, faces[k]);
            const auto [it, fresh] = nodeOfFace.emplace(key, node);
            CHECK(it->second == node);
            const auto [back, freshNode] = faceOfNode.emplace(node, key);
            CHECK(back->second == key);
            CHECK((at(mesh, node) - serendipityCentre(faces[k])).norm() < 1e-12);
            CHECK_FALSE(centres.contains(node));
        }
        if (centre) {
            const int node = nodes.back();
            CHECK(centres.insert(node).second);
            CHECK_FALSE(faceOfNode.contains(node));
            Vec3 expected = Vec3::Zero();
            if (type == ElementType::Quad9) {
                expected = serendipityCentre({0, 1, 2, 3});
            } else {
                for (std::size_t c = 0; c < 8; ++c) {
                    expected -= 0.25 * at(mesh, nodes[c]);
                }
                for (std::size_t k = 0; k < edges.size(); ++k) {
                    expected += 0.25 * at(mesh, nodes[vertices + k]);
                }
            }
            CHECK((at(mesh, node) - expected).norm() < 1e-12);
        }
    }
    return nodeOfFace.size();
}

// A mesh of `nodes` and of `elements` (type, nodes by index), ids from 1.
fem::core::Mesh meshOf(const std::vector<Vec3>& nodes,
                       const std::vector<std::pair<ElementType, std::vector<int>>>& elements)
{
    fem::core::MeshBuilder builder;
    for (std::size_t n = 0; n < nodes.size(); ++n) {
        REQUIRE(builder.addNode(static_cast<fem::core::ExternalId>(n + 1), nodes[n]).has_value());
    }
    for (std::size_t e = 0; e < elements.size(); ++e) {
        std::vector<fem::core::ExternalId> ids;
        for (const int n : elements[e].second) {
            ids.push_back(static_cast<fem::core::ExternalId>(n + 1));
        }
        REQUIRE(
            builder.addElement(elements[e].first, static_cast<fem::core::ExternalId>(e + 1), ids)
                .has_value());
    }
    auto mesh = builder.build();
    REQUIRE(mesh.has_value());
    return std::move(*mesh);
}

// Two Hex8 side by side, a Wedge6 and a Pyramid5 on faces of the first,
// and a Tet4 on a triangle of the Pyramid5: every kind of shared face.
fem::core::Mesh mixedMesh()
{
    const std::vector<Vec3> nodes = {
        Vec3(0, 0, 0),       Vec3(1, 0, 0),   Vec3(1, 1, 0), Vec3(0, 1, 0),
        Vec3(0, 0, 1),       Vec3(1, 0, 1),   Vec3(1, 1, 1), Vec3(0, 1, 1), // 0..7
        Vec3(0, 2, 0),       Vec3(1, 2, 0),   Vec3(1, 2, 1), Vec3(0, 2, 1), // 8..11
        Vec3(2, 0.5, 0),     Vec3(2, 0.5, 1),                               // 12, 13
        Vec3(0.5, 0.5, 1.5),                                                // 14
        Vec3(1.5, 0.5, 1.6)};                                               // 15
    // The Tet4 (5, 6, 14, 15), turned positive.
    std::vector<int> tet = {5, 6, 14, 15};
    const Vec3 a = nodes[5];
    if ((nodes[6] - a).cross(nodes[14] - a).dot(nodes[15] - a) < 0.0) {
        std::swap(tet[0], tet[1]);
    }
    return meshOf(nodes, {{ElementType::Hex8, {0, 1, 2, 3, 4, 5, 6, 7}},
                          {ElementType::Hex8, {3, 2, 9, 8, 7, 6, 10, 11}},
                          {ElementType::Wedge6, {1, 12, 2, 5, 13, 6}},
                          {ElementType::Pyramid5, {4, 5, 6, 7, 14}},
                          {ElementType::Tet4, tet}});
}

} // namespace

TEST_CASE("REQ-029-10: the Lagrange types, and the face nodes in Gmsh's order",
          "[mesher][elevation][lagrange]")
{
    CHECK(elevatedType(ElementType::Tri3, kLagrange) == ElementType::Tri6);
    CHECK(elevatedType(ElementType::Quad4, kLagrange) == ElementType::Quad9);
    CHECK(elevatedType(ElementType::Tet4, kLagrange) == ElementType::Tet10);
    CHECK(elevatedType(ElementType::Hex8, kLagrange) == ElementType::Hex27);
    CHECK(elevatedType(ElementType::Wedge6, kLagrange) == ElementType::Wedge18);
    CHECK(elevatedType(ElementType::Pyramid5, kLagrange) == ElementType::Pyramid14);
    CHECK_FALSE(elevatedType(ElementType::Line2, kLagrange).has_value());
    CHECK_FALSE(elevatedType(ElementType::Quad8, kLagrange).has_value());
    CHECK(elevationFaces(ElementType::Tri3).empty());
    CHECK(elevationFaces(ElementType::Quad4).empty());
    CHECK(elevationFaces(ElementType::Tet4).empty());
    for (const ElementType linear : kLinearTypes) {
        CAPTURE(fem::core::elementTypeInfo(linear).name);
        const ElementType quadratic = *elevatedType(linear, kLagrange);
        const auto& info = fem::core::elementTypeInfo(quadratic);
        const auto edges = elevationEdges(linear);
        const auto faces = elevationFaces(linear);
        const bool centre = quadratic == ElementType::Quad9 || quadratic == ElementType::Hex27;
        REQUIRE(static_cast<std::size_t>(info.nodeCount) ==
                static_cast<std::size_t>(info.vertexCount) + edges.size() + faces.size() +
                    (centre ? 1U : 0U));
        const auto reference = fem::core::referenceNodeCoordinates(quadratic);
        for (std::size_t k = 0; k < faces.size(); ++k) {
            const auto& node =
                reference[static_cast<std::size_t>(info.vertexCount) + edges.size() + k];
            for (std::size_t c = 0; c < 3; ++c) {
                double mean = 0.0;
                for (const std::uint8_t v : faces[k]) {
                    mean += 0.25 * reference[v].at(c);
                }
                CHECK(std::abs(node.at(c) - mean) < 1e-12);
            }
            // A cycle: consecutive corners make an edge of the element.
            for (std::size_t c = 0; c < 4; ++c) {
                const std::uint8_t a = faces[k].at(c);
                const std::uint8_t b = faces[k].at((c + 1) % 4);
                CHECK(std::ranges::any_of(edges, [&](const auto& edge) {
                    return (edge[0] == a && edge[1] == b) || (edge[0] == b && edge[1] == a);
                }));
            }
        }
    }
}

TEST_CASE("REQ-029-11: every linear type elevated to Lagrange, positive at all its nodes",
          "[mesher][elevation][lagrange]")
{
    for (const ElementType linear : kLinearTypes) {
        CAPTURE(fem::core::elementTypeInfo(linear).name);
        fem::core::Mesh mesh = oneElement(linear);
        const int vertices = mesh.nodeCount();
        fem::mesher::LineMeshMap map;
        const auto report = elevateToQuadratic(mesh, map, kLagrange, {}, 2);
        CHECK_FALSE(report.cancelled);
        const auto edges = static_cast<int>(elevationEdges(linear).size());
        const auto faces = static_cast<int>(elevationFaces(linear).size());
        const int centre = linear == ElementType::Quad4 || linear == ElementType::Hex8 ? 1 : 0;
        CHECK(report.midNodes == edges);
        CHECK(report.centreNodes == faces + centre);
        CHECK(mesh.nodeCount() == vertices + edges + faces + centre);
        const ElementType quadratic = *elevatedType(linear, kLagrange);
        REQUIRE(mesh.elementCount(quadratic) == 1);
        CHECK(mesh.elementCount() == 3);
        CHECK(checkLagrangeNodes(mesh) == static_cast<std::size_t>(faces));
        for (int e = 0; e < mesh.elementCount(); ++e) {
            if (mesh.elementType(e) == quadratic) {
                CHECK(mesh.elementId(e) == 7);
                if (fem::core::hasShapeFunctions(quadratic)) {
                    CHECK(leastNodalJacobian(mesh, e) > 0.0);
                }
            }
        }
    }
}

TEST_CASE("REQ-029-11: a mixed mesh: one node per unique face, shared, V + E + F + C",
          "[mesher][elevation][lagrange]")
{
    const fem::core::Mesh linear = mixedMesh();
    for (int e = 0; e < linear.elementCount(); ++e) {
        CHECK(fem::mesher::elementQuality(linear, e).scaledJacobian > 0.0F);
    }
    const auto vertices = static_cast<std::size_t>(linear.nodeCount());
    const std::size_t edges = uniqueEdges(linear);
    const std::size_t faces = uniqueQuadFaces(linear);
    CHECK(faces == 6 + 5 + 2 + 0); // the shared faces once: hex 6, hex 5, wedge 2, pyramid 0
    const auto centres = static_cast<std::size_t>(centreElements(linear));
    CHECK(centres == 2);

    fem::core::Mesh mesh = linear;
    fem::mesher::LineMeshMap map;
    map.nodes.resize(vertices);
    map.borders.resize(vertices);
    map.elements.resize(static_cast<std::size_t>(linear.elementCount()));
    const EntityId a{1};
    const EntityId b{2};
    // The second Hex8 (nodes 2, 3, 6, 7 and 8 to 11) is item b, the rest a.
    for (std::size_t n = 0; n < vertices; ++n) {
        const bool inB = n == 2 || n == 3 || n == 6 || n == 7 || (n >= 8 && n <= 11);
        const bool inA = n < 8 || n > 11;
        if (inA) {
            map.nodes[n].entities.push_back(a);
        }
        if (inB) {
            map.nodes[n].entities.push_back(b);
        }
    }
    for (int e = 0; e < linear.elementCount(); ++e) {
        const bool second = linear.elementType(e) == ElementType::Hex8 &&
                            std::ranges::any_of(linear.elementNodes(e), [&](int n) {
                                return linear.nodeCoordinates(n).y() > 1.5;
                            });
        map.elements[static_cast<std::size_t>(e)].entity = second ? b : a;
    }
    const auto report = elevateToQuadratic(mesh, map, kLagrange, {}, 3);
    CHECK(report.midNodes == static_cast<int>(edges));
    CHECK(report.centreNodes == static_cast<int>(faces + centres));
    CHECK(static_cast<std::size_t>(mesh.nodeCount()) == vertices + edges + faces + centres);
    CHECK(mesh.elementCount(ElementType::Hex27) == 2);
    CHECK(mesh.elementCount(ElementType::Wedge18) == 1);
    CHECK(mesh.elementCount(ElementType::Pyramid14) == 1);
    CHECK(mesh.elementCount(ElementType::Tet10) == 1);
    for (int e = 0; e < mesh.elementCount(); ++e) {
        CHECK(mesh.elementId(e) == linear.elementId(e));
        if (fem::core::hasShapeFunctions(mesh.elementType(e))) {
            CHECK(leastNodalJacobian(mesh, e) > 0.0);
        }
    }
    CHECK(checkLagrangeNodes(mesh) == faces);
    // Each face shared by two elements has one node that both use.
    std::map<int, int> uses;
    for (int e = 0; e < mesh.elementCount(); ++e) {
        const ElementType type = mesh.elementType(e);
        if (!isLagrange(type)) {
            continue;
        }
        const ElementType lin = linearOf(type, kLagrange);
        const auto nodes = mesh.elementNodes(e);
        const std::size_t first =
            static_cast<std::size_t>(fem::core::elementTypeInfo(lin).nodeCount) +
            elevationEdges(lin).size();
        for (std::size_t k = 0; k < elevationFaces(lin).size(); ++k) {
            ++uses[nodes[first + k]];
        }
    }
    CHECK(std::ranges::count_if(uses, [](const auto& u) { return u.second == 2; }) == 3);
    // The new nodes: the faces after the mid nodes, then the centres, with
    // their entities and no borders.
    const std::size_t firstFace = vertices + edges;
    const std::size_t firstCentre = firstFace + faces;
    REQUIRE(map.nodes.size() == static_cast<std::size_t>(mesh.nodeCount()));
    REQUIRE(map.borders.size() == static_cast<std::size_t>(mesh.nodeCount()));
    for (std::size_t n = firstFace; n < map.nodes.size(); ++n) {
        CHECK_FALSE(map.nodes[n].vertex.has_value());
        CHECK(map.borders[n].empty());
        const Vec3 p = at(mesh, static_cast<int>(n));
        if (n < firstCentre) {
            CHECK(uses.contains(static_cast<int>(n)));
            const bool common = std::abs(p.y() - 1.0) < 1e-9 && p.z() < 1.0;
            CHECK(map.nodes[n].entities ==
                  (common ? std::vector{a, b} : std::vector{p.y() > 1.0 ? b : a}));
        } else {
            CHECK(map.nodes[n].entities == std::vector{p.y() > 1.0 ? b : a});
        }
    }
}

TEST_CASE("REQ-029-11: the face and centre nodes of a distorted Hex8 and Quad4",
          "[mesher][elevation][lagrange]")
{
    const std::vector<Vec3> nodes = {
        Vec3(0, 0, 0),        Vec3(1.3, 0.1, -0.2), Vec3(1.1, 1.4, 0.1), Vec3(-0.2, 0.9, 0.3),
        Vec3(0.1, -0.1, 1.2), Vec3(1.0, 0.2, 0.9),  Vec3(1.4, 1.2, 1.3), Vec3(0.2, 1.1, 1.0),
        Vec3(5, 0, 0),        Vec3(7, 0.5, 0),      Vec3(6.5, 2, 0),     Vec3(4.8, 1.2, 0)};
    fem::core::Mesh mesh = meshOf(nodes, {{ElementType::Hex8, {0, 1, 2, 3, 4, 5, 6, 7}},
                                          {ElementType::Quad4, {8, 9, 10, 11}}});
    fem::mesher::LineMeshMap map;
    const auto report = elevateToQuadratic(mesh, map, kLagrange, {}, 1);
    CHECK(report.midNodes == 12 + 4);
    CHECK(report.centreNodes == 6 + 2);
    CHECK(mesh.nodeCount() == 12 + 16 + 8);
    CHECK(checkLagrangeNodes(mesh) == 6);
    // With the mid nodes on the chords: the mean of the corners.
    for (int e = 0; e < mesh.elementCount(); ++e) {
        const auto element = mesh.elementNodes(e);
        const std::size_t corners = mesh.elementType(e) == ElementType::Hex27 ? 8 : 4;
        Vec3 mean = Vec3::Zero();
        for (std::size_t c = 0; c < corners; ++c) {
            mean += at(mesh, element[c]) / static_cast<double>(corners);
        }
        CHECK((at(mesh, element.back()) - mean).norm() < 1e-12);
        if (corners == 8) {
            CHECK(leastNodalJacobian(mesh, e) > 0.0);
        }
    }
}

TEST_CASE("REQ-029-10: Serendipity stays 028's; Lagrange refuses to renumber elements",
          "[mesher][elevation][lagrange]")
{
    fem::core::Mesh serendipity = mixedMesh();
    fem::mesher::LineMeshMap map;
    const auto report = elevateToQuadratic(serendipity, map, kSerendipity, {}, 2);
    CHECK(report.centreNodes == 0);
    CHECK(serendipity.elementCount(ElementType::Hex20) == 2);
    CHECK(serendipity.elementCount(ElementType::Wedge15) == 1);
    CHECK(serendipity.elementCount(ElementType::Pyramid13) == 1);
    checkMidNodes(serendipity);

    // A Quad4 beside a Quad8: the Quad9 block would come after the Quad8.
    fem::core::Mesh both = meshOf(
        {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0), Vec3(0, 1, 0), Vec3(0.5, 0, 0),
         Vec3(1, 0.5, 0), Vec3(0.5, 1, 0), Vec3(0, 0.5, 0), Vec3(2, 0, 0), Vec3(3, 0, 0),
         Vec3(3, 1, 0), Vec3(2, 1, 0)},
        {{ElementType::Quad8, {0, 1, 2, 3, 4, 5, 6, 7}}, {ElementType::Quad4, {8, 9, 10, 11}}});
    fem::mesher::LineMeshMap none;
    CHECK_THROWS_AS(elevateToQuadratic(both, none, kLagrange, {}, 1), std::invalid_argument);
    CHECK(both.nodeCount() == 12);
    CHECK(elevateToQuadratic(both, none, kSerendipity, {}, 1).midNodes == 4);
}

TEST_CASE("REQ-029-11: a stop leaves the mesh as it was (Lagrange)",
          "[mesher][elevation][lagrange]")
{
    fem::core::Mesh mesh = mixedMesh();
    fem::mesher::LineMeshMap map;
    map.nodes.resize(static_cast<std::size_t>(mesh.nodeCount()));
    map.borders.resize(static_cast<std::size_t>(mesh.nodeCount()));
    // NOLINTNEXTLINE(misc-const-correctness): request_stop() is const only in libstdc++.
    std::stop_source stop;
    stop.request_stop();
    const auto report = elevateToQuadratic(mesh, map, kLagrange, stop.get_token(), 0);
    CHECK(report.cancelled);
    CHECK(report.centreNodes == 0);
    CHECK(mesh.nodeCount() == 16);
    CHECK(mesh.elementCount(ElementType::Hex8) == 2);
    CHECK(map.nodes.size() == 16);
    CHECK(map.borders.size() == 16);
}

TEST_CASE("REQ-029-10, 11: two swept boxes in Hex27 share the nodes of their face",
          "[mesher][elevation][lagrange]")
{
    Drawing drawing;
    const EntityId a = add(drawing, box(Vec3::Zero(), Vec3(1, 1, 1)));
    const EntityId b = add(drawing, box(Vec3(1, 0, 0), Vec3(1, 1, 1)));
    const DrawingMeshResult linear = meshed(drawing, options(0.5, ElementOrder::Linear));
    DrawingMeshOptions o = options(0.5, ElementOrder::Quadratic);
    o.family = ElementFamily::Lagrange;
    const DrawingMeshResult r = meshed(drawing, o);
    CHECK(DrawingMeshOptions{}.family == ElementFamily::Serendipity);
    CHECK(r.mesh.elementCount(ElementType::Hex27) == 16);
    const auto vertices = static_cast<std::size_t>(linear.mesh.nodeCount());
    const std::size_t edges = uniqueEdges(linear.mesh);
    const std::size_t faces = uniqueQuadFaces(linear.mesh);
    CHECK(faces == 2 * (3 * 2 * 2 * 3) - 4); // 36 per box, the 4 of the common face once
    CHECK(static_cast<std::size_t>(r.mesh.nodeCount()) == vertices + edges + faces + 16);
    CHECK(r.report.midNodes == static_cast<int>(edges));
    CHECK(r.report.centreNodes == static_cast<int>(faces + 16));
    CHECK(r.report.nodes == r.mesh.nodeCount());
    CHECK(checkLagrangeNodes(r.mesh) == faces);
    checkDistinctNodes(r.mesh);
    CHECK(r.map.solidFaces == linear.map.solidFaces);
    for (int e = 0; e < r.mesh.elementCount(); ++e) {
        CHECK(leastNodalJacobian(r.mesh, e) > 0.0);
    }
    int common = 0;
    for (std::size_t n = vertices + edges; n < static_cast<std::size_t>(r.mesh.nodeCount()); ++n) {
        const double x = at(r.mesh, static_cast<int>(n)).x();
        const auto& entities = r.map.nodes[n].entities;
        CHECK(r.map.borders[n].empty());
        if (std::abs(x - 1.0) < 1e-9) {
            CHECK(n < vertices + edges + faces);
            CHECK(entities == std::vector{a, b});
            ++common;
        } else {
            CHECK(entities == std::vector{x < 1.0 ? a : b});
        }
    }
    CHECK(common == 4); // the 4 faces of the 2 x 2 common face
}

TEST_CASE("REQ-029-10, 11: two regions in Quad9, one centre node per element",
          "[mesher][elevation][lagrange]")
{
    Drawing drawing;
    const EntityId a = addRectangle(drawing, 0, 0, 2, 1);
    const EntityId b = addRectangle(drawing, 2, 0, 3, 1);
    const EntityId c = addRectangle(drawing, 3, 0, 4, 1, RegionElement::Tri, RegionMethod::Free);
    const DrawingMeshResult linear = meshed(drawing, options(0.5, ElementOrder::Linear));
    DrawingMeshOptions o = options(0.5, ElementOrder::Quadratic, 2);
    o.family = ElementFamily::Lagrange;
    const DrawingMeshResult r = meshed(drawing, o);
    const int quads = linear.mesh.elementCount(ElementType::Quad4);
    CHECK(quads == 8 + 4);
    CHECK(r.mesh.elementCount(ElementType::Quad9) == quads);
    CHECK(r.mesh.elementCount(ElementType::Tri6) == linear.mesh.elementCount(ElementType::Tri3));
    const auto vertices = static_cast<std::size_t>(linear.mesh.nodeCount());
    const std::size_t edges = uniqueEdges(linear.mesh);
    CHECK(static_cast<std::size_t>(r.mesh.nodeCount()) ==
          vertices + edges + static_cast<std::size_t>(quads));
    CHECK(r.report.centreNodes == quads);
    CHECK(checkLagrangeNodes(r.mesh) == 0);
    checkDistinctNodes(r.mesh);
    for (int e = 0; e < r.mesh.elementCount(); ++e) {
        if (r.mesh.elementType(e) == ElementType::Quad9) {
            CHECK(leastNodalJacobian(r.mesh, e) > 0.0);
        }
    }
    int shared = 0;
    for (std::size_t n = vertices; n < static_cast<std::size_t>(r.mesh.nodeCount()); ++n) {
        const Vec3 p = at(r.mesh, static_cast<int>(n));
        const auto& entities = r.map.nodes[n].entities;
        if (n >= vertices + edges) {
            CHECK(entities == std::vector{p.x() < 2.0 ? a : b});
            CHECK(r.map.borders[n].empty());
        } else if (std::abs(p.x() - 2.0) < 1e-9) {
            CHECK(entities == std::vector{a, b});
            ++shared;
        } else if (std::abs(p.x() - 3.0) < 1e-9) {
            CHECK(entities == std::vector{b, c});
            ++shared;
        }
    }
    CHECK(shared == 4);
}

TEST_CASE("REQ-029-11: revolutions in Hex27, Wedge18, Pyramid14 and Tet10, conforming, the "
          "same with any threads",
          "[mesher][elevation][lagrange]")
{
    Drawing drawing;
    auto sphere = fem::geom::makeSphere(WorkPlane{}, Vec3(5, 0, 0), 1.0, 1e-9);
    REQUIRE(sphere.has_value());
    add(drawing, *sphere);
    RegionEntity region;
    region.loops.push_back(loopOf({Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0), Vec3(0, 1, 0)}));
    region.mesh.element = RegionElement::Tri;
    region.mesh.method = RegionMethod::Free;
    region.mesh.sweep = fem::geom::RegionSweep{.kind = fem::geom::SweepKind::Revolution,
                                               .axisPoint = Vec3::Zero(),
                                               .axisDirection = Vec3::UnitY(),
                                               .angle = 2.0 * std::numbers::pi};
    region.mesh.sweep->layers.count = 12;
    add(drawing, std::move(region));
    add(drawing, box(Vec3(5, 3, 0), Vec3(1, 1, 1)));
    const DrawingMeshResult linear = meshed(drawing, options(0.4, ElementOrder::Linear));
    DrawingMeshOptions o = options(0.4, ElementOrder::Quadratic, 1);
    o.family = ElementFamily::Lagrange;
    const DrawingMeshResult one = meshed(drawing, o);
    for (const ElementType t : kLinearTypes) {
        CHECK(one.mesh.elementCount(t) == 0);
        CHECK(one.mesh.elementCount(*elevatedType(t, kLagrange)) == linear.mesh.elementCount(t));
    }
    for (const ElementType t :
         {ElementType::Hex27, ElementType::Wedge18, ElementType::Pyramid14, ElementType::Tet10}) {
        CHECK(one.mesh.elementCount(t) > 0);
    }
    const std::size_t faces = uniqueQuadFaces(linear.mesh);
    CHECK(static_cast<std::size_t>(one.mesh.nodeCount()) ==
          static_cast<std::size_t>(linear.mesh.nodeCount()) + uniqueEdges(linear.mesh) + faces +
              static_cast<std::size_t>(centreElements(linear.mesh)));
    // REQ-029-03: on the chords before the curving that meshDrawing does next.
    CHECK(checkLagrangeNodes(elevatedChord(drawing, 0.4, kLagrange)) == faces);
    checkDistinctNodes(one.mesh);
    for (int e = 0; e < one.mesh.elementCount(); ++e) {
        if (fem::core::hasShapeFunctions(one.mesh.elementType(e))) {
            CHECK(leastNodalJacobian(one.mesh, e) > 0.0);
        }
    }
    for (const int threads : {3, 8}) {
        o.threads = threads;
        const DrawingMeshResult many = meshed(drawing, o);
        REQUIRE(many.mesh.nodeCount() == one.mesh.nodeCount());
        REQUIRE(many.mesh.elementCount() == one.mesh.elementCount());
        CHECK(many.report.centreNodes == one.report.centreNodes);
        bool same = true;
        for (int n = 0; n < one.mesh.nodeCount(); ++n) {
            same = same && one.mesh.nodeCoordinates(n) == many.mesh.nodeCoordinates(n) &&
                   one.mesh.nodeId(n) == many.mesh.nodeId(n) &&
                   one.map.nodes[static_cast<std::size_t>(n)].entities ==
                       many.map.nodes[static_cast<std::size_t>(n)].entities &&
                   one.map.borders[static_cast<std::size_t>(n)] ==
                       many.map.borders[static_cast<std::size_t>(n)];
        }
        for (int e = 0; e < one.mesh.elementCount(); ++e) {
            same = same && one.mesh.elementType(e) == many.mesh.elementType(e) &&
                   std::ranges::equal(one.mesh.elementNodes(e), many.mesh.elementNodes(e));
        }
        CHECK(same);
    }
}

TEST_CASE("REQ-029-03: the elements of a swept solid know the sweep they were meshed by",
          "[mesher][elevation][sweep]")
{
    // A square on its corner in the plane y = 0, turned by 90 degrees about
    // z through that corner; and the same square pushed 2 along -y. The
    // second can be swept three ways (two along its sides of sqrt(2), then
    // along y), and only the last joins the first on their common face.
    const std::vector<Vec3> diamond{Vec3(0, 0, 0), Vec3(1, 0, 1), Vec3(2, 0, 0), Vec3(1, 0, -1)};
    RegionEntity profile;
    profile.normal = Vec3::UnitY(); // the loop is counterclockwise about +y
    profile.loops.push_back(loopOf(diamond));
    auto turned =
        fem::geom::revolve(profile, Vec3::Zero(), Vec3::UnitZ(), std::numbers::pi / 2.0, 1e-9);
    REQUIRE(turned.has_value());
    auto pushed = fem::geom::extrude(profile, Vec3(0, -2, 0), 1e-9);
    REQUIRE(pushed.has_value());
    Drawing drawing;
    const EntityId first = add(drawing, *turned);
    const EntityId second = add(drawing, *pushed);
    const auto modes = fem::geom::allowedSweeps(*pushed);
    REQUIRE(modes.has_value());
    REQUIRE(modes->size() == 3);
    CHECK(modes->back().kind == fem::geom::SweepKind::Extrusion);
    CHECK(std::abs(std::abs(modes->back().vector.y()) - 2.0) < 1e-6);

    const DrawingMeshResult r = meshed(drawing, options(0.5, ElementOrder::Linear));
    std::map<EntityId, int> modeOf;
    for (const auto& summary : r.report.sweeps.meshed) {
        modeOf[summary.id] = static_cast<int>(summary.mode);
    }
    REQUIRE(modeOf.contains(first));
    REQUIRE(modeOf.contains(second));
    CHECK(modeOf[first] == 0);
    CHECK(modeOf[second] == 2);
    int counted = 0;
    for (const auto& origin : r.map.elements) {
        if (origin.entity == first || origin.entity == second) {
            CHECK(origin.segment == modeOf[origin.entity]);
            ++counted;
        }
    }
    CHECK(counted == r.mesh.elementCount());
    // The elevation keeps them.
    DrawingMeshOptions o = options(0.5, ElementOrder::Quadratic);
    o.family = ElementFamily::Lagrange;
    const DrawingMeshResult q = meshed(drawing, o);
    REQUIRE(q.map.elements.size() == r.map.elements.size());
    for (std::size_t e = 0; e < r.map.elements.size(); ++e) {
        CHECK(q.map.elements[e].segment == r.map.elements[e].segment);
    }
}

// NOLINTEND(bugprone-unchecked-optional-access)

TEST_CASE("REQ-035-06: the edges of surfaces take their middle nodes in order",
          "[mesher][elevation][shell]")
{
    Drawing drawing;
    add(drawing, box(Vec3::Zero(), Vec3(1, 1, 1)));
    add(drawing, skin(Vec3(1, 0, 0), Vec3(1, 1, 1)));
    const DrawingMeshResult linear = meshed(drawing, options(0.5, ElementOrder::Linear));
    const DrawingMeshResult r = meshed(drawing, options(0.5, ElementOrder::Quadratic));
    REQUIRE(linear.map.surfaceEdges.size() == 12);
    REQUIRE(r.map.surfaceEdges.size() == 12);
    for (std::size_t e = 0; e < 12; ++e) {
        const auto& before = linear.map.surfaceEdges[e];
        const auto& after = r.map.surfaceEdges[e];
        CHECK(after.entity == before.entity);
        CHECK(after.edge == before.edge);
        REQUIRE(after.nodes.size() == (2 * before.nodes.size()) - 1);
        for (std::size_t k = 0; k < before.nodes.size(); ++k) {
            CHECK(after.nodes[2 * k] == before.nodes[k]);
            if (k > 0) {
                const Vec3 middle =
                    0.5 * (at(r.mesh, before.nodes[k - 1]) + at(r.mesh, before.nodes[k]));
                CHECK((at(r.mesh, after.nodes[(2 * k) - 1]) - middle).norm() < 1e-9);
            }
        }
    }
}
