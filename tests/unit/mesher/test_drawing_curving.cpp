// Feature 029, T08 (design §4, §6; ADR 0028): the higher-order nodes moved
// onto the geometry as a step of meshDrawing, end to end, with a region, a
// surface and a swept solid in the same drawing (REQ-029-04, 07, 10).

#include "detail/curved_placement.hpp"
#include "detail/curving_fix.hpp"
#include "detail/geometry_lookup.hpp"
#include "detail/order_elevator.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
#include <fem/mesher/drawing_mesher.hpp>
#include <fem/mesher/mesh_progress.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <numbers>
#include <set>
#include <stop_token>
#include <tuple>
#include <utility>
#include <vector>

// NOLINTBEGIN(bugprone-unchecked-optional-access): REQUIRE checks them.

namespace {

using fem::core::ElementType;
using fem::core::NodeIndex;
using fem::geom::CircleEntity;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::ElementFamily;
using fem::geom::ElementOrder;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::LineEntity;
using fem::geom::RegionEntity;
using fem::geom::RegionLoop;
using fem::geom::Vec3;
using fem::mesher::DrawingMeshError;
using fem::mesher::DrawingMeshOptions;
using fem::mesher::DrawingMeshResult;
using fem::mesher::MeshProgress;
using fem::mesher::MeshStage;

constexpr double kPi = std::numbers::pi;
constexpr double kTol = 1e-9;

// The pieces of the drawing: a plate with a hole of radius 1 at the origin
// and the disc that fills it; a cylinder surface of radius 1 about the axis
// x = 10, y = 0; a torus (a disc of radius 1 at 3 from the axis turned a
// full turn about the axis x = 20, along y).
const Vec3 kSurfaceAxis(10, 0, 0);
const Vec3 kTorusAxis(20, 0, 0);
constexpr double kTorusRadius = 3.0;
constexpr double kTubeRadius = 1.0;

EntityId add(Drawing& drawing, fem::geom::EntityShape shape)
{
    const EntityId id = drawing.nextId();
    DrawingEdit edit;
    edit.added.push_back(Entity{.id = id, .shape = std::move(shape)});
    drawing.apply(edit);
    return id;
}

struct Items
{
    EntityId plate{};
    EntityId disc{};
    EntityId surface{};
    EntityId torus{};
};

Items build(Drawing& drawing)
{
    Items items;
    RegionEntity plate;
    const std::array<Vec3, 4> p{Vec3(-2, -2, 0), Vec3(2, -2, 0), Vec3(2, 2, 0), Vec3(-2, 2, 0)};
    RegionLoop& outer = plate.loops.emplace_back();
    for (std::size_t k = 0; k < 4; ++k) {
        outer.push_back({.shape = LineEntity{.start = p[k], .end = p[(k + 1) % 4]}});
    }
    plate.loops.push_back(
        {{.shape = CircleEntity{.center = Vec3::Zero(), .radius = 1.0}, .reversed = true}});
    items.plate = add(drawing, plate);
    RegionEntity disc;
    disc.loops.push_back({{.shape = CircleEntity{.center = Vec3::Zero(), .radius = 1.0}}});
    disc.mesh.element = fem::geom::RegionElement::Tri;
    items.disc = add(drawing, disc);

    auto profile =
        fem::geom::surfaceProfileOf(CircleEntity{.center = kSurfaceAxis, .radius = 1.0}, 1e-9);
    REQUIRE(profile.has_value());
    auto surface = fem::geom::extrudeSurface(*profile, Vec3(0, 0, 2), 1e-9);
    REQUIRE(surface.has_value());
    surface->mesh.element = fem::geom::RegionElement::Quad;
    items.surface = add(drawing, *surface);

    RegionEntity section;
    section.loops.push_back({{.shape = CircleEntity{.center = kTorusAxis + Vec3(kTorusRadius, 0, 0),
                                                    .radius = kTubeRadius}}});
    auto torus = fem::geom::revolve(section, kTorusAxis, Vec3::UnitY(), 2.0 * kPi, 1e-9);
    REQUIRE(torus.has_value());
    torus->mesh.mode = fem::geom::SweepKind::Revolution;
    items.torus = add(drawing, *torus);
    return items;
}

DrawingMeshOptions options(ElementOrder order, ElementFamily family, int threads)
{
    DrawingMeshOptions o;
    o.lines.defaults.length = 0.3;
    o.threads = threads;
    o.order = order;
    o.family = family;
    return o;
}

DrawingMeshResult meshed(const Drawing& drawing, const DrawingMeshOptions& o)
{
    auto r = fem::mesher::meshDrawing(drawing, o);
    REQUIRE(r.has_value());
    return std::move(*r);
}

// The distances to the analytic geometry.
double toCircle(const Vec3& x)
{
    return std::abs(std::hypot(x.x(), x.y()) - 1.0) + std::abs(x.z());
}

double toCylinder(const Vec3& x)
{
    return std::abs(std::hypot(x.x() - kSurfaceAxis.x(), x.y()) - 1.0);
}

double toTorus(const Vec3& x)
{
    const double r = std::hypot(x.x() - kTorusAxis.x(), x.z());
    return std::abs(std::hypot(r - kTorusRadius, x.y()) - kTubeRadius);
}

// The higher-order nodes of the outer faces of the 3D elements (the faces
// of one element only).
std::set<NodeIndex> outerFaceNodes(const fem::core::Mesh& mesh)
{
    std::map<std::vector<NodeIndex>, std::pair<int, std::vector<NodeIndex>>> faces;
    for (int e = 0; e < mesh.elementCount(); ++e) {
        const ElementType type = mesh.elementType(e);
        const auto& info = fem::core::elementTypeInfo(type);
        if (info.dimension != 3) {
            continue;
        }
        const auto nodes = mesh.elementNodes(e);
        const auto locals = fem::core::elementFaces(info.family);
        for (std::size_t f = 0; f < locals.size(); ++f) {
            const auto faceNodes = fem::core::localFaceNodes(type, f);
            const std::size_t corners = locals[f].vertexCount;
            std::vector<NodeIndex> key;
            std::vector<NodeIndex> higher;
            for (std::size_t j = 0; j < faceNodes.size(); ++j) {
                (j < corners ? key : higher).push_back(nodes[faceNodes[j]]);
            }
            std::ranges::sort(key);
            auto& entry = faces[key];
            ++entry.first;
            entry.second = std::move(higher);
        }
    }
    std::set<NodeIndex> out;
    for (const auto& [key, entry] : faces) {
        if (entry.first == 1) {
            out.insert(entry.second.begin(), entry.second.end());
        }
    }
    return out;
}

bool isVertex(const fem::core::Mesh& mesh, int e, std::size_t local)
{
    const auto linear = fem::mesher::detail::linearTypeOf(mesh.elementType(e));
    return !linear || static_cast<int>(local) < fem::core::elementTypeInfo(*linear).vertexCount;
}

// REQ-029-01 to 04, 06: every higher-order node on the curved geometry where
// it belongs, within 1e-9 of the size; no element with det J <= 0.
void checkOnGeometry(const DrawingMeshResult& r)
{
    const fem::core::Mesh& mesh = r.mesh;
    int onCircle = 0;
    int onCylinder = 0;
    int onTorus = 0;
    for (int e = 0; e < mesh.elementCount(); ++e) {
        const ElementType type = mesh.elementType(e);
        const auto& info = fem::core::elementTypeInfo(type);
        REQUIRE(info.order == 2);
        const auto nodes = mesh.elementNodes(e);
        std::vector<Vec3> x;
        x.reserve(nodes.size());
        for (const NodeIndex n : nodes) {
            x.emplace_back(mesh.nodeCoordinates(n));
        }
        CHECK(fem::mesher::detail::curvedScaledJacobian(type, x) > 0.0);
        if (info.dimension != 2) {
            continue;
        }
        const bool cylinder = toCylinder(x[0]) < 1.0;
        for (std::size_t k = 0; k < x.size(); ++k) {
            if (cylinder) {
                // The whole surface is curved: every node on it.
                CHECK(toCylinder(x[k]) < kTol);
                onCylinder += isVertex(mesh, e, k) ? 0 : 1;
            }
        }
    }
    // The mid nodes of the edges whose corners lie on the circle of the hole
    // and that are a side of a region element: on the circle.
    for (int e = 0; e < mesh.elementCount(); ++e) {
        const ElementType type = mesh.elementType(e);
        const auto linear = fem::mesher::detail::linearTypeOf(type);
        if (fem::core::elementTypeInfo(type).dimension != 2 || !linear) {
            continue;
        }
        const auto nodes = mesh.elementNodes(e);
        if (toCylinder(mesh.nodeCoordinates(nodes[0])) < 1.0) {
            continue;
        }
        const auto edges = fem::mesher::detail::elevationEdges(*linear);
        const auto v = static_cast<std::size_t>(fem::core::elementTypeInfo(*linear).vertexCount);
        for (std::size_t k = 0; k < edges.size(); ++k) {
            const Vec3 a = mesh.nodeCoordinates(nodes[edges[k][0]]);
            const Vec3 b = mesh.nodeCoordinates(nodes[edges[k][1]]);
            if (toCircle(a) < kTol && toCircle(b) < kTol &&
                r.map.borders[static_cast<std::size_t>(nodes[v + k])].size() > 0) {
                CHECK(toCircle(mesh.nodeCoordinates(nodes[v + k])) < kTol);
                ++onCircle;
            }
        }
    }
    for (const NodeIndex n : outerFaceNodes(mesh)) {
        CHECK(toTorus(mesh.nodeCoordinates(n)) < kTol);
        ++onTorus;
    }
    CHECK(onCircle > 20);
    CHECK(onCylinder > 50);
    CHECK(onTorus > 100);
}

// REQ-029-04: no two nodes at one point (the curving never splits a node).
void checkNodesOnce(const fem::core::Mesh& mesh)
{
    std::set<std::tuple<long long, long long, long long>> seen;
    for (int n = 0; n < mesh.nodeCount(); ++n) {
        const Vec3 x = mesh.nodeCoordinates(n);
        const auto key = std::make_tuple(std::llround(x.x() * 1e7), std::llround(x.y() * 1e7),
                                         std::llround(x.z() * 1e7));
        CHECK(seen.insert(key).second);
    }
}

} // namespace

TEST_CASE("REQ-029-04, 07, 10: meshDrawing curves a region, a surface and a swept solid",
          "[mesher][curving]")
{
    Drawing drawing;
    const Items items = build(drawing);
    for (const ElementFamily family : {ElementFamily::Serendipity, ElementFamily::Lagrange}) {
        CAPTURE(family == ElementFamily::Lagrange);
        const DrawingMeshResult r = meshed(drawing, options(ElementOrder::Quadratic, family, 3));
        const auto& report = r.report;
        CHECK(report.order == ElementOrder::Quadratic);
        CHECK(report.midNodes > 0);
        CHECK((report.centreNodes > 0) == (family == ElementFamily::Lagrange));
        CHECK(report.onGeometry > 300);
        CHECK(report.onGeometry <= report.midNodes + report.centreNodes);
        CHECK(report.straightened == 0);
        CHECK(report.straightItems.empty());
        if (family == ElementFamily::Lagrange) {
            CHECK(r.mesh.elementCount(ElementType::Quad9) > 0);
            CHECK(r.mesh.elementCount(ElementType::Hex27) > 0);
        } else {
            CHECK(r.mesh.elementCount(ElementType::Quad8) > 0);
            CHECK(r.mesh.elementCount(ElementType::Hex20) > 0);
        }
        CHECK(r.mesh.elementCount(ElementType::Tri6) > 0);
        checkOnGeometry(r);
        checkNodesOnce(r.mesh);

        // REQ-029-04: the circle shared by the plate and the disc, one mid
        // node per edge, in the elements of both.
        std::map<NodeIndex, std::pair<bool, bool>> uses;
        for (int e = 0; e < r.mesh.elementCount(); ++e) {
            const auto origin = r.map.elements[static_cast<std::size_t>(e)].entity;
            for (const NodeIndex n : r.mesh.elementNodes(e)) {
                if (toCircle(r.mesh.nodeCoordinates(n)) < kTol) {
                    uses[n].first = uses[n].first || origin == items.plate;
                    uses[n].second = uses[n].second || origin == items.disc;
                }
            }
        }
        const int shared = static_cast<int>(std::ranges::count_if(
            uses, [](const auto& u) { return u.second.first && u.second.second; }));
        CHECK(shared > 40);
    }
}

TEST_CASE("REQ-029-04: the linear corners stay where the linear mesh has them; Linear unchanged",
          "[mesher][curving]")
{
    Drawing drawing;
    build(drawing);
    const DrawingMeshResult linear =
        meshed(drawing, options(ElementOrder::Linear, ElementFamily::Serendipity, 2));
    CHECK(linear.report.order == ElementOrder::Linear);
    CHECK(linear.report.onGeometry == 0);
    CHECK(linear.report.straightened == 0);
    CHECK(linear.report.midNodes == 0);
    for (int e = 0; e < linear.mesh.elementCount(); ++e) {
        CHECK(fem::core::elementTypeInfo(linear.mesh.elementType(e)).order == 1);
    }
    const DrawingMeshResult quadratic =
        meshed(drawing, options(ElementOrder::Quadratic, ElementFamily::Serendipity, 2));
    REQUIRE(quadratic.mesh.nodeCount() > linear.mesh.nodeCount());
    bool same = true;
    for (int n = 0; n < linear.mesh.nodeCount(); ++n) {
        same = same && linear.mesh.nodeCoordinates(n) == quadratic.mesh.nodeCoordinates(n);
    }
    CHECK(same);
}

TEST_CASE("REQ-029-07, 09: the same curved mesh with 1 and many threads; stopped while curving",
          "[mesher][curving]")
{
    Drawing drawing;
    build(drawing);
    const DrawingMeshResult one =
        meshed(drawing, options(ElementOrder::Quadratic, ElementFamily::Lagrange, 1));
    const DrawingMeshResult many =
        meshed(drawing, options(ElementOrder::Quadratic, ElementFamily::Lagrange, 8));
    REQUIRE(one.mesh.nodeCount() == many.mesh.nodeCount());
    REQUIRE(one.mesh.elementCount() == many.mesh.elementCount());
    bool same = true;
    for (int n = 0; n < one.mesh.nodeCount(); ++n) {
        same = same && one.mesh.nodeCoordinates(n) == many.mesh.nodeCoordinates(n);
    }
    for (int e = 0; e < one.mesh.elementCount(); ++e) {
        same = same && std::ranges::equal(one.mesh.elementNodes(e), many.mesh.elementNodes(e));
    }
    CHECK(same);
    CHECK(one.report.onGeometry == many.report.onGeometry);
    CHECK(one.report.straightened == many.report.straightened);
    CHECK(one.report.straightItems == many.report.straightItems);

    // The stop requested when the Curving stage starts.
    std::mutex lock;
    std::vector<MeshStage> stages;
    std::stop_source stop;
    MeshProgress progress;
    progress.stop = stop.get_token();
    progress.stage = [&](MeshStage stage, int, int) {
        const std::scoped_lock hold(lock);
        stages.push_back(stage);
        if (stage == MeshStage::Curving) {
            stop.request_stop();
        }
    };
    const auto cancelled = fem::mesher::meshDrawing(
        drawing, options(ElementOrder::Quadratic, ElementFamily::Serendipity, 2), progress);
    REQUIRE_FALSE(cancelled.has_value());
    CHECK(cancelled.error().kind == DrawingMeshError::Kind::Cancelled);
    REQUIRE(stages.size() >= 2);
    CHECK(stages[stages.size() - 2] == MeshStage::Elevation);
    CHECK(stages.back() == MeshStage::Curving);
}

TEST_CASE("REQ-029-08, 09: curveToGeometry: no map moves nothing; stopped changes nothing",
          "[mesher][curving]")
{
    Drawing drawing;
    build(drawing);
    DrawingMeshResult linear =
        meshed(drawing, options(ElementOrder::Linear, ElementFamily::Serendipity, 2));
    const auto elevation = fem::mesher::detail::elevateToQuadratic(
        linear.mesh, linear.map, ElementFamily::Serendipity, std::stop_token{}, 2);
    REQUIRE_FALSE(elevation.cancelled);
    const fem::core::Mesh chord = linear.mesh;
    const auto same = [&](const fem::core::Mesh& mesh) {
        bool equal = mesh.nodeCount() == chord.nodeCount();
        for (int n = 0; equal && n < mesh.nodeCount(); ++n) {
            equal = mesh.nodeCoordinates(n) == chord.nodeCoordinates(n);
        }
        return equal;
    };

    const fem::mesher::LineMeshMap none;
    const auto imported =
        fem::mesher::detail::curveToGeometry(drawing, linear.mesh, none, std::stop_token{}, 2);
    CHECK_FALSE(imported.cancelled);
    CHECK(imported.onGeometry == 0);
    CHECK(same(linear.mesh));

    // NOLINTNEXTLINE(misc-const-correctness): request_stop() is const only in libstdc++.
    std::stop_source stop;
    stop.request_stop();
    const auto stopped =
        fem::mesher::detail::curveToGeometry(drawing, linear.mesh, linear.map, stop.get_token(), 2);
    CHECK(stopped.cancelled);
    CHECK(same(linear.mesh));

    const auto curved = fem::mesher::detail::curveToGeometry(drawing, linear.mesh, linear.map,
                                                             std::stop_token{}, 2);
    CHECK_FALSE(curved.cancelled);
    CHECK(curved.onGeometry > 300);
    CHECK_FALSE(same(linear.mesh));
}

namespace {

// The angle of x about the axis y through the origin, and its radius.
double sweepAngle(const Vec3& x)
{
    return std::atan2(-x.z(), x.x());
}

double sweepRadius(const Vec3& x)
{
    return std::hypot(x.x(), x.z());
}

// A quarter turn about the axis y through the origin of `section`.
EntityId addQuarterTurn(Drawing& drawing, const RegionEntity& section)
{
    auto solid = fem::geom::revolve(section, Vec3::Zero(), Vec3::UnitY(), 0.5 * kPi, 1e-9);
    REQUIRE(solid.has_value());
    solid->mesh.mode = fem::geom::SweepKind::Revolution;
    return add(drawing, *solid);
}

// Every mid-edge node with its corners and the elements that have it.
struct MidEdge
{
    NodeIndex a = 0;
    NodeIndex b = 0;
    std::vector<int> elements;
};

std::map<NodeIndex, MidEdge> midEdgesOf(const fem::core::Mesh& mesh)
{
    std::map<NodeIndex, MidEdge> out;
    for (int e = 0; e < mesh.elementCount(); ++e) {
        const auto linear = fem::mesher::detail::linearTypeOf(mesh.elementType(e));
        if (!linear) {
            continue;
        }
        const auto nodes = mesh.elementNodes(e);
        const auto edges = fem::mesher::detail::elevationEdges(*linear);
        const auto v = static_cast<std::size_t>(fem::core::elementTypeInfo(*linear).vertexCount);
        for (std::size_t k = 0; k < edges.size(); ++k) {
            MidEdge& m = out[nodes[v + k]];
            m.a = nodes[edges[k][0]];
            m.b = nodes[edges[k][1]];
            m.elements.push_back(e);
        }
    }
    return out;
}

} // namespace

TEST_CASE("REQ-029-03/05: a revolved rectangle in Hex20: every mid node exact, in-layer ones at "
          "the chord",
          "[mesher][curving]")
{
    // Lame's section: 1 <= r <= 2, 0 <= y <= 1, a quarter turn.
    Drawing drawing;
    RegionEntity section;
    const std::array<Vec3, 4> p{Vec3(1, 0, 0), Vec3(2, 0, 0), Vec3(2, 1, 0), Vec3(1, 1, 0)};
    RegionLoop& loop = section.loops.emplace_back();
    for (std::size_t k = 0; k < 4; ++k) {
        loop.push_back({.shape = LineEntity{.start = p[k], .end = p[(k + 1) % 4]}});
    }
    addQuarterTurn(drawing, section);
    DrawingMeshOptions o = options(ElementOrder::Quadratic, ElementFamily::Serendipity, 2);
    o.lines.defaults.length = 0.25;
    const DrawingMeshResult r = meshed(drawing, o);
    REQUIRE(r.mesh.elementCount(ElementType::Hex20) == r.mesh.elementCount());
    // Exact within 1e-12 of the outer radius.
    constexpr double kExact = 2.0e-12;
    const auto onWall = [](const Vec3& x) {
        return std::abs(sweepRadius(x) - 1) < kTol || std::abs(sweepRadius(x) - 2) < kTol ||
               std::abs(x.y()) < kTol || std::abs(x.y() - 1) < kTol;
    };
    int along = 0;
    int inLayer = 0;
    int interior = 0;
    int onGeometry = 0;
    for (const auto& [mid, edge] : midEdgesOf(r.mesh)) {
        const Vec3 a = r.mesh.nodeCoordinates(edge.a);
        const Vec3 b = r.mesh.nodeCoordinates(edge.b);
        const Vec3 x = r.mesh.nodeCoordinates(mid);
        if (std::abs(sweepAngle(a) - sweepAngle(b)) < kTol) {
            // In a layer: a rigid copy of an edge of the section.
            CHECK((x - (0.5 * (a + b))).norm() < kExact);
            ++inLayer;
            // On a wall: on the section curve (counted); inside: held.
            const bool wall =
                (std::abs(sweepRadius(a) - 1) < kTol && std::abs(sweepRadius(b) - 1) < kTol) ||
                (std::abs(sweepRadius(a) - 2) < kTol && std::abs(sweepRadius(b) - 2) < kTol) ||
                (std::abs(a.y()) < kTol && std::abs(b.y()) < kTol) ||
                (std::abs(a.y() - 1) < kTol && std::abs(b.y() - 1) < kTol);
            onGeometry += wall ? 1 : 0;
            interior += onWall(a) && onWall(b) ? 0 : 1;
        } else {
            // Along the turn: on the arc, halfway.
            REQUIRE(std::abs(sweepRadius(a) - sweepRadius(b)) < kTol);
            REQUIRE(std::abs(a.y() - b.y()) < kTol);
            CHECK(std::abs(sweepRadius(x) - sweepRadius(a)) < kExact);
            CHECK(std::abs(x.y() - a.y()) < kExact);
            CHECK(std::abs(sweepAngle(x) - (0.5 * (sweepAngle(a) + sweepAngle(b)))) *
                      sweepRadius(a) <
                  kExact);
            ++along;
            ++onGeometry;
        }
    }
    CHECK(along > 50);
    CHECK(interior > 20);
    // The nodes held at the chord are not reported as moved onto the geometry.
    CHECK(r.report.onGeometry == onGeometry);
    CHECK(r.report.onGeometry < r.report.midNodes);
    CHECK(r.report.straightened == 0);
    CHECK(inLayer + along == r.report.midNodes);
}

TEST_CASE("REQ-029-03/05: a revolved disc: in-layer edges next to the curved wall are smoothed",
          "[mesher][curving]")
{
    // A quarter of a torus: a disc of radius 1 at 3 from the axis.
    Drawing drawing;
    RegionEntity section;
    section.loops.push_back({{.shape = CircleEntity{.center = Vec3(3, 0, 0), .radius = 1.0}}});
    addQuarterTurn(drawing, section);
    DrawingMeshOptions o = options(ElementOrder::Quadratic, ElementFamily::Serendipity, 2);
    o.lines.defaults.length = 0.25;
    const DrawingMeshResult r = meshed(drawing, o);
    const auto toTube = [](const Vec3& x) {
        return std::abs(std::hypot(sweepRadius(x) - 3.0, x.y()) - 1.0);
    };
    // The targets: corner charts only, so the curved mesh gives the same
    // nodes and flags (a held node's position is where it is).
    const auto targets = fem::mesher::detail::placementTargets(drawing, r.mesh, r.map, {}, 2);
    REQUIRE_FALSE(targets.cancelled);
    REQUIRE(targets.chord.size() == targets.node.size());
    std::map<NodeIndex, bool> held; // node -> held at its chord
    for (std::size_t k = 0; k < targets.node.size(); ++k) {
        held[targets.node[k]] = targets.chord[k] != 0;
    }
    const auto mids = midEdgesOf(r.mesh);
    // Whether an element has an edge in the layer at `angle` on the tube.
    const auto touchesTube = [&](int e, double angle) {
        const auto nodes = r.mesh.elementNodes(e);
        const auto linear = fem::mesher::detail::linearTypeOf(r.mesh.elementType(e));
        for (const auto& edge : fem::mesher::detail::elevationEdges(*linear)) {
            const Vec3 u = r.mesh.nodeCoordinates(nodes[edge[0]]);
            const Vec3 v = r.mesh.nodeCoordinates(nodes[edge[1]]);
            if (toTube(u) < kTol && toTube(v) < kTol && std::abs(sweepAngle(u) - angle) < kTol &&
                std::abs(sweepAngle(v) - angle) < kTol) {
                return true;
            }
        }
        return false;
    };
    int heldCount = 0;
    int smoothed = 0;
    int moved = 0;
    for (const auto& [mid, edge] : mids) {
        const Vec3 a = r.mesh.nodeCoordinates(edge.a);
        const Vec3 b = r.mesh.nodeCoordinates(edge.b);
        const double angle = sweepAngle(a);
        if (std::abs(angle - sweepAngle(b)) > kTol || (toTube(a) < kTol && toTube(b) < kTol)) {
            continue;
        }
        // In a layer, off the curved wall.
        const bool nearWall =
            std::ranges::any_of(edge.elements, [&](int e) { return touchesTube(e, angle); });
        const auto it = held.find(mid);
        const Vec3 x = r.mesh.nodeCoordinates(mid);
        if (nearWall) {
            CHECK(it == held.end());
            ++smoothed;
            moved += (x - (0.5 * (a + b))).norm() > 1e-9 ? 1 : 0;
        } else {
            REQUIRE(it != held.end());
            CHECK(it->second);
            CHECK((x - (0.5 * (a + b))).norm() < 1e-12);
            ++heldCount;
        }
    }
    CHECK(heldCount > 20);
    CHECK(smoothed > 20);
    CHECK(moved > 10);
    // Only the targets off the chord are reported.
    const auto heldTargets = std::ranges::count_if(held, [](const auto& h) { return h.second; });
    CHECK(r.report.straightened == 0);
    CHECK(r.report.onGeometry == static_cast<int>(targets.node.size() - heldTargets));
}

// NOLINTEND(bugprone-unchecked-optional-access)
