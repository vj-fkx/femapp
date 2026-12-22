// Feature 028, T05 (design §5.5): the elevation of the linear mesh to
// quadratic elements, alone and as the last step of meshDrawing
// (REQ-028-13 to 17).

#include "detail/order_elevator.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/shape_functions.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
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
#include <stop_token>
#include <utility>
#include <vector>

// NOLINTBEGIN(bugprone-unchecked-optional-access): REQUIRE checks them.

namespace {

using fem::core::ElementType;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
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
            kLinearTypes, [type](ElementType t) { return elevatedType(t) == type; });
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
        const auto quadratic = elevatedType(linear);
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
    CHECK_FALSE(elevatedType(ElementType::Line2).has_value());
    CHECK_FALSE(elevatedType(ElementType::Point1).has_value());
    CHECK_FALSE(elevatedType(ElementType::Tri6).has_value());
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
        const auto report = elevateToQuadratic(mesh, map, {}, 2);
        CHECK_FALSE(report.cancelled);
        const auto edges = elevationEdges(linear);
        CHECK(report.midNodes == static_cast<int>(edges.size()));
        REQUIRE(mesh.nodeCount() == vertices + static_cast<int>(edges.size()));
        REQUIRE(mesh.elementCount() == 3);
        const ElementType quadratic = *elevatedType(linear);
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
    const auto report = elevateToQuadratic(mesh, map, {}, 1);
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
    std::stop_source stop;
    stop.request_stop();
    const auto report = elevateToQuadratic(mesh, map, stop.get_token(), 0);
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
    checkMidNodes(r.mesh);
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
        CHECK(r.mesh.elementCount(*elevatedType(t)) == linear.mesh.elementCount(t));
    }
    CHECK(r.mesh.nodeCount() ==
          linear.mesh.nodeCount() + static_cast<int>(uniqueEdges(linear.mesh)));
    checkMidNodes(r.mesh);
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
    CHECK(stages.back() == MeshStage::Elevation);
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

// NOLINTEND(bugprone-unchecked-optional-access)
