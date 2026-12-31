// Feature 029, T06 (design §5.1): the targets of the higher-order nodes of
// an elevated mesh on the geometry (REQ-029-01 to 04, 08, 09, 11).

#include "detail/curved_placement.hpp"
#include "detail/geometry_lookup.hpp"
#include "detail/order_elevator.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/face_geometry.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
#include <fem/mesher/drawing_mesher.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <map>
#include <numbers>
#include <optional>
#include <stop_token>
#include <utility>
#include <vector>

// NOLINTBEGIN(bugprone-unchecked-optional-access): REQUIRE checks them.

namespace {

using fem::core::NodeIndex;
using fem::geom::ArcEntity;
using fem::geom::CircleEntity;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::ElementFamily;
using fem::geom::ElementOrder;
using fem::geom::EllipseEntity;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::LineEntity;
using fem::geom::RegionEntity;
using fem::geom::RegionLoop;
using fem::geom::SolidEntity;
using fem::geom::SplineEntity;
using fem::geom::SurfaceEntity;
using fem::geom::Vec2;
using fem::geom::Vec3;
using fem::mesher::DrawingMeshOptions;
using fem::mesher::DrawingMeshResult;
using fem::mesher::detail::arcMidParameter;
using fem::mesher::detail::meanUv;
using fem::mesher::detail::PlacementTargets;
using fem::mesher::detail::placementTargets;

constexpr double kPi = std::numbers::pi;

EntityId add(Drawing& drawing, fem::geom::EntityShape shape)
{
    const EntityId id = drawing.nextId();
    DrawingEdit edit;
    edit.added.push_back(Entity{.id = id, .shape = std::move(shape)});
    drawing.apply(edit);
    return id;
}

DrawingMeshResult meshed(const Drawing& drawing, double h,
                         ElementFamily family = ElementFamily::Serendipity)
{
    DrawingMeshOptions options;
    options.lines.defaults.length = h;
    options.threads = 2;
    options.order = ElementOrder::Quadratic;
    options.family = family;
    auto r = fem::mesher::meshDrawing(drawing, options);
    REQUIRE(r.has_value());
    return std::move(*r);
}

// The corners of every mid-edge node, and of every face or centre node.
struct HigherOrder
{
    std::map<NodeIndex, std::pair<NodeIndex, NodeIndex>> edges;
    std::map<NodeIndex, std::array<NodeIndex, 4>> centres;
};

HigherOrder higherOrderOf(const fem::core::Mesh& mesh)
{
    HigherOrder out;
    for (int e = 0; e < mesh.elementCount(); ++e) {
        const auto type = mesh.elementType(e);
        const auto& info = fem::core::elementTypeInfo(type);
        const auto linear = fem::mesher::detail::linearTypeOf(type);
        if (info.order != 2 || !linear) {
            continue;
        }
        const auto nodes = mesh.elementNodes(e);
        const auto edges = fem::mesher::detail::elevationEdges(*linear);
        const auto v = static_cast<std::size_t>(info.vertexCount);
        for (std::size_t k = 0; k < edges.size(); ++k) {
            out.edges[nodes[v + k]] = {nodes[edges[k][0]], nodes[edges[k][1]]};
        }
        const std::size_t after = v + edges.size();
        if (info.dimension == 2 && nodes.size() > after) {
            out.centres[nodes[after]] = {nodes[0], nodes[1], nodes[2], nodes[3]};
        } else if (info.dimension == 3 && nodes.size() > after) {
            const auto faces = fem::mesher::detail::elevationFaces(*linear);
            for (std::size_t k = 0; k < faces.size(); ++k) {
                out.centres[nodes[after + k]] = {nodes[faces[k][0]], nodes[faces[k][1]],
                                                 nodes[faces[k][2]], nodes[faces[k][3]]};
            }
        }
    }
    return out;
}

// The targets by node; the node list strictly increasing (one target each).
std::map<NodeIndex, Vec3> byNode(const PlacementTargets& t)
{
    REQUIRE_FALSE(t.cancelled);
    REQUIRE(t.node.size() == t.position.size());
    REQUIRE(t.node.size() == t.item.size());
    REQUIRE(std::ranges::adjacent_find(t.node, std::greater_equal<>()) == t.node.end());
    std::map<NodeIndex, Vec3> out;
    for (std::size_t i = 0; i < t.node.size(); ++i) {
        out[t.node[i]] = t.position[i];
    }
    return out;
}

// The arc length between two parameters; on a closed curve, the shorter way.
double arcBetween(const fem::geom::Curve& curve, double t1, double t2)
{
    const double direct = fem::geom::length(curve, t1, t2);
    if (!curve.closed()) {
        return direct;
    }
    return std::min(direct, fem::geom::length(curve) - direct);
}

// REQ-029-01: every mid node of a border edge of `region` on its curve,
// halfway along it within 1e-9 of the length; the count checked.
int checkBorderMids(const Drawing& drawing, const DrawingMeshResult& r, EntityId region)
{
    const auto& entity = std::get<RegionEntity>(drawing.find(region)->shape);
    const auto curves = fem::geom::regionCurves(entity);
    std::vector<int> loopStart;
    int start = 0;
    for (const auto& loop : entity.loops) {
        loopStart.push_back(start);
        start += static_cast<int>(loop.size());
    }
    const PlacementTargets targets = placementTargets(drawing, r.mesh, r.map, {}, 2);
    const auto at = byNode(targets);
    const HigherOrder ho = higherOrderOf(r.mesh);
    int checked = 0;
    for (const auto& [mid, ends] : ho.edges) {
        const auto& borders = r.map.borders[static_cast<std::size_t>(mid)];
        const auto b = std::ranges::find_if(
            borders, [&](const auto& x) { return x.region == region && x.edge >= 0; });
        if (b == borders.end()) {
            continue;
        }
        const auto& curve =
            *curves[static_cast<std::size_t>(loopStart[static_cast<std::size_t>(b->loop)]) +
                    static_cast<std::size_t>(b->edge)];
        REQUIRE(at.contains(mid));
        const Vec3 target = at.at(mid);
        const auto pa = fem::geom::closestPoint(curve, r.mesh.nodeCoordinates(ends.first), 1e-12);
        const auto pb = fem::geom::closestPoint(curve, r.mesh.nodeCoordinates(ends.second), 1e-12);
        const auto pm = fem::geom::closestPoint(curve, target, 1e-12);
        CHECK(pm.distance < 1e-9);
        const double la = arcBetween(curve, pa.t, pm.t);
        const double lb = arcBetween(curve, pm.t, pb.t);
        CHECK(std::abs(la - lb) <= 1e-9 * (la + lb));
        // Not on the far arc of a closed curve.
        CHECK((target -
               (0.5 * (r.mesh.nodeCoordinates(ends.first) + r.mesh.nodeCoordinates(ends.second))))
                  .norm() < la + lb);
        ++checked;
    }
    return checked;
}

RegionEntity regionOf(std::vector<fem::geom::RegionEdge> edges)
{
    RegionEntity region;
    region.loops.push_back(std::move(edges));
    return region;
}

SurfaceEntity cylinderSurface(double radius, double height)
{
    auto profile =
        fem::geom::surfaceProfileOf(CircleEntity{.center = Vec3::Zero(), .radius = radius}, 1e-9);
    REQUIRE(profile.has_value());
    auto surface = fem::geom::extrudeSurface(*profile, Vec3(0, 0, height), 1e-9);
    REQUIRE(surface.has_value());
    return *surface;
}

SolidEntity cylinderSolid(double radius, double height)
{
    auto solid =
        fem::geom::makeCylinder(Vec3::Zero(), Vec3(0, 0, height), radius, Vec3::UnitX(), 1e-9);
    REQUIRE(solid.has_value());
    return *solid;
}

SolidEntity boxSolid()
{
    auto solid = fem::geom::makeBox(fem::geom::WorkPlane{}, Vec3::Zero(), Vec3(2, 1, 1), 1e-9);
    REQUIRE(solid.has_value());
    return *solid;
}

double angleOf(const Vec3& p)
{
    return std::atan2(p.y(), p.x());
}

// The angle halfway between two angles, the shorter way.
double meanAngle(double a, double b)
{
    double d = b - a;
    d -= 2.0 * kPi * std::round(d / (2.0 * kPi));
    return a + (0.5 * d);
}

bool sameAngle(double a, double b, double tol)
{
    double d = a - b;
    d -= 2.0 * kPi * std::round(d / (2.0 * kPi));
    return std::abs(d) <= tol;
}

// REQ-029-08: every target at the middle of its chord (or none).
void checkAllOnChord(const DrawingMeshResult& r, const PlacementTargets& targets)
{
    const auto at = byNode(targets);
    const HigherOrder ho = higherOrderOf(r.mesh);
    for (const auto& [node, target] : at) {
        const auto e = ho.edges.find(node);
        if (e != ho.edges.end()) {
            const Vec3 middle = 0.5 * (r.mesh.nodeCoordinates(e->second.first) +
                                       r.mesh.nodeCoordinates(e->second.second));
            CHECK((target - middle).norm() < 1e-9);
        }
    }
}

} // namespace

TEST_CASE("REQ-029-01: the middle of an arc by arc length, across the seam of a circle",
          "[mesher][curving]")
{
    const fem::geom::ArcCurve circle(Vec3(1, 2, 0), 2.0, Vec3::UnitZ(), 0.0, 2.0 * kPi);
    const auto mid = [&](double ta, double tb) {
        const Vec3 chord = 0.5 * (circle.point(ta) + circle.point(tb));
        return arcMidParameter(circle, ta, tb, true, 0.0, 2.0 * kPi, chord);
    };
    CHECK(std::abs(mid(0.2, 0.6) - 0.4) < 1e-12);
    // Across the seam: 2 pi - 0.1 to 0.3, and from the seam itself.
    CHECK(sameAngle(mid(2.0 * kPi - 0.1, 0.3), 0.1, 1e-12));
    CHECK(sameAngle(mid(0.3, 2.0 * kPi - 0.1), 0.1, 1e-12));
    CHECK(sameAngle(mid(2.0 * kPi, 0.4), 0.2, 1e-12));
    CHECK(sameAngle(mid(0.0, 2.0 * kPi - 0.4), -0.2, 1e-12));
    // An open curve takes [ta, tb].
    const fem::geom::ArcCurve arc(Vec3::Zero(), 1.0, Vec3::UnitZ(), 0.0, kPi);
    CHECK(std::abs(arcMidParameter(arc, 0.0, kPi, false, 0.0, kPi, Vec3::Zero()) - 0.5 * kPi) <
          1e-12);
    // The mean (u, v) across a period.
    const std::array<Vec2, 2> uvs{Vec2(2.0 * kPi - 0.2, 1.0), Vec2(0.4, 2.0)};
    const Vec2 m = meanUv(uvs, {2.0 * kPi, std::nullopt});
    CHECK(sameAngle(m.x(), 0.1, 1e-12));
    CHECK(std::abs(m.y() - 1.5) < 1e-12);
}

TEST_CASE("REQ-029-01, 08: mid nodes on region borders of every kind of curve", "[mesher][curving]")
{
    Drawing drawing;
    SECTION("line: the middle of the chord")
    {
        const EntityId id =
            add(drawing, regionOf({
                             {.shape = LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(3, 0, 0)}},
                             {.shape = LineEntity{.start = Vec3(3, 0, 0), .end = Vec3(3, 2, 0)}},
                             {.shape = LineEntity{.start = Vec3(3, 2, 0), .end = Vec3(0, 2, 0)}},
                             {.shape = LineEntity{.start = Vec3(0, 2, 0), .end = Vec3(0, 0, 0)}},
                         }));
        const DrawingMeshResult r = meshed(drawing, 0.5);
        CHECK(checkBorderMids(drawing, r, id) > 10);
        checkAllOnChord(r, placementTargets(drawing, r.mesh, r.map, {}, 2));
    }
    SECTION("arc")
    {
        const EntityId id =
            add(drawing, regionOf({
                             {.shape = ArcEntity{.center = Vec3::Zero(),
                                                 .radius = 2.0,
                                                 .startAngle = 0.0,
                                                 .endAngle = kPi}},
                             {.shape = LineEntity{.start = Vec3(-2, 0, 0), .end = Vec3(2, 0, 0)}},
                         }));
        CHECK(checkBorderMids(drawing, meshed(drawing, 0.5), id) > 10);
    }
    SECTION("circle, with an edge across its seam")
    {
        const EntityId id =
            add(drawing,
                regionOf({{.shape = CircleEntity{.center = Vec3(0.3, 0.2, 0), .radius = 1.5}}}));
        const DrawingMeshResult r = meshed(drawing, 0.4);
        CHECK(checkBorderMids(drawing, r, id) > 10);
        // An edge with a corner at the start of the circle (its seam).
        const Vec3 seam(1.8, 0.2, 0.0);
        const HigherOrder ho = higherOrderOf(r.mesh);
        const bool across = std::ranges::any_of(ho.edges, [&](const auto& e) {
            return (r.mesh.nodeCoordinates(e.second.first) - seam).norm() < 1e-9 ||
                   (r.mesh.nodeCoordinates(e.second.second) - seam).norm() < 1e-9;
        });
        CHECK(across);
    }
    SECTION("ellipse")
    {
        const EntityId id = add(
            drawing,
            regionOf({{.shape = EllipseEntity{
                           .center = Vec3::Zero(), .majorAxis = Vec3(2, 0, 0), .ratio = 0.5}}}));
        CHECK(checkBorderMids(drawing, meshed(drawing, 0.3), id) > 10);
    }
    SECTION("spline")
    {
        const SplineEntity spline{
            .degree = 3,
            .controlPoints = {Vec3(0, 0, 0), Vec3(1, 2, 0), Vec3(3, 2, 0), Vec3(4, 0, 0)},
            .knots = {0, 0, 0, 0, 1, 1, 1, 1}};
        const EntityId id =
            add(drawing, regionOf({
                             {.shape = LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(4, 0, 0)}},
                             {.shape = spline, .reversed = true},
                         }));
        CHECK(checkBorderMids(drawing, meshed(drawing, 0.3), id) > 10);
    }
    SECTION("polyline with an arc")
    {
        const fem::geom::PolylineEntity polyline{
            .vertices = {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 2, 0), Vec3(0, 2, 0)},
            .closed = true,
            .bulges = {0.0, 0.0, 0.5, 0.0}};
        auto region = fem::geom::profileOf(polyline, 1e-9);
        REQUIRE(region.has_value());
        const EntityId id = add(drawing, *region);
        CHECK(checkBorderMids(drawing, meshed(drawing, 0.4), id) > 10);
    }
}

TEST_CASE("REQ-029-02: surfaces and skins: (u, v) middles inside, curve middles on the edges",
          "[mesher][curving]")
{
    Drawing drawing;
    SECTION("a cylinder surface, periodic across its seam")
    {
        const EntityId id = add(drawing, cylinderSurface(1.0, 2.0));
        const DrawingMeshResult r = meshed(drawing, 0.3);
        const PlacementTargets targets = placementTargets(drawing, r.mesh, r.map, {}, 2);
        const auto at = byNode(targets);
        CHECK(std::ranges::all_of(targets.item, [&](EntityId x) { return x == id; }));
        const auto& surface =
            *fem::geom::shellTopology(std::get<SurfaceEntity>(drawing.find(id)->shape))
                 .faces.front()
                 .surface;
        const HigherOrder ho = higherOrderOf(r.mesh);
        int inside = 0;
        int rim = 0;
        for (const auto& [mid, ends] : ho.edges) {
            const Vec3 a = r.mesh.nodeCoordinates(ends.first);
            const Vec3 b = r.mesh.nodeCoordinates(ends.second);
            REQUIRE(at.contains(mid));
            const Vec3 t = at.at(mid);
            CHECK(std::abs(t.head<2>().norm() - 1.0) < 1e-9);
            CHECK((t - (0.5 * (a + b))).norm() < (a - b).norm());
            const bool onRim = (std::abs(a.z()) < 1e-9 && std::abs(b.z()) < 1e-9) ||
                               (std::abs(a.z() - 2) < 1e-9 && std::abs(b.z() - 2) < 1e-9);
            if (onRim) {
                CHECK(std::abs(t.z() - a.z()) < 1e-9);
                CHECK(sameAngle(angleOf(t), meanAngle(angleOf(a), angleOf(b)), 1e-9));
                ++rim;
                continue;
            }
            const auto ua = surface.project(a);
            const auto ub = surface.project(b);
            REQUIRE(ua.has_value());
            REQUIRE(ub.has_value());
            const std::array<Vec2, 2> uvs{*ua, *ub};
            CHECK((surface.point(meanUv(uvs, surface.period())) - t).norm() < 1e-9);
            ++inside;
        }
        CHECK(inside > 20);
        CHECK(rim > 10);
    }
    SECTION("the skin of a cylinder")
    {
        SolidEntity skin = cylinderSolid(1.0, 2.0);
        skin.mesh.kind = fem::geom::SolidMeshKind::Surface;
        add(drawing, skin);
        const DrawingMeshResult r = meshed(drawing, 0.3);
        const auto at = byNode(placementTargets(drawing, r.mesh, r.map, {}, 2));
        const HigherOrder ho = higherOrderOf(r.mesh);
        int wall = 0;
        for (const auto& [mid, ends] : ho.edges) {
            REQUIRE(at.contains(mid));
            const Vec3 a = r.mesh.nodeCoordinates(ends.first);
            const Vec3 b = r.mesh.nodeCoordinates(ends.second);
            const Vec3 t = at.at(mid);
            const bool cap = (std::abs(a.z()) < 1e-9 && std::abs(b.z()) < 1e-9) ||
                             (std::abs(a.z() - 2) < 1e-9 && std::abs(b.z() - 2) < 1e-9);
            const bool rim = cap && std::abs(a.head<2>().norm() - 1) < 1e-9 &&
                             std::abs(b.head<2>().norm() - 1) < 1e-9;
            if (cap && !rim) {
                // REQ-029-08: a flat cap.
                CHECK((t - (0.5 * (a + b))).norm() < 1e-9);
            } else {
                CHECK(std::abs(t.head<2>().norm() - 1.0) < 1e-9);
                ++wall;
            }
        }
        CHECK(wall > 20);
    }
    SECTION("REQ-029-08: the skin of a box stays on the chords")
    {
        SolidEntity skin = boxSolid();
        skin.mesh.kind = fem::geom::SolidMeshKind::Surface;
        add(drawing, skin);
        const DrawingMeshResult r = meshed(drawing, 0.3);
        checkAllOnChord(r, placementTargets(drawing, r.mesh, r.map, {}, 2));
    }
}

TEST_CASE("REQ-029-03: swept solids: curved wall, revolution arcs inside, straight extrusion",
          "[mesher][curving]")
{
    Drawing drawing;
    SECTION("the curved wall of an extruded cylinder")
    {
        add(drawing, cylinderSolid(1.0, 2.0));
        const DrawingMeshResult r = meshed(drawing, 0.35);
        const auto at = byNode(placementTargets(drawing, r.mesh, r.map, {}, 2));
        const HigherOrder ho = higherOrderOf(r.mesh);
        int wall = 0;
        int along = 0;
        for (const auto& [mid, ends] : ho.edges) {
            const Vec3 a = r.mesh.nodeCoordinates(ends.first);
            const Vec3 b = r.mesh.nodeCoordinates(ends.second);
            const Vec3 middle = 0.5 * (a + b);
            const auto it = at.find(mid);
            if (std::abs(a.z() - b.z()) > 1e-9) {
                // Along the extrusion: straight.
                REQUIRE(it != at.end());
                CHECK((it->second - middle).norm() < 1e-9);
                ++along;
            } else if (std::abs(a.head<2>().norm() - 1) < 1e-9 &&
                       std::abs(b.head<2>().norm() - 1) < 1e-9 && it != at.end() &&
                       (it->second - middle).norm() > 1e-6) {
                CHECK(std::abs(it->second.head<2>().norm() - 1.0) < 1e-9);
                CHECK(std::abs(it->second.z() - a.z()) < 1e-9);
                CHECK(sameAngle(angleOf(it->second), meanAngle(angleOf(a), angleOf(b)), 1e-9));
                ++wall;
            } else if (it != at.end()) {
                // Inside the layer: straight.
                CHECK((it->second - middle).norm() < 1e-9);
            }
        }
        CHECK(wall > 20);
        CHECK(along > 20);
    }
    SECTION("a revolution: arcs, also inside the solid")
    {
        RegionEntity section;
        const std::array<Vec3, 4> p{Vec3(1, 0, 0), Vec3(2, 0, 0), Vec3(2, 1, 0), Vec3(1, 1, 0)};
        RegionLoop& loop = section.loops.emplace_back();
        for (std::size_t k = 0; k < 4; ++k) {
            loop.push_back({.shape = LineEntity{.start = p[k], .end = p[(k + 1) % 4]}});
        }
        auto solid = fem::geom::revolve(section, Vec3::Zero(), Vec3::UnitY(), 0.5 * kPi, 1e-9);
        REQUIRE(solid.has_value());
        solid->mesh.mode = fem::geom::SweepKind::Revolution;
        add(drawing, *solid);
        const DrawingMeshResult r = meshed(drawing, 0.25);
        const auto at = byNode(placementTargets(drawing, r.mesh, r.map, {}, 2));
        const HigherOrder ho = higherOrderOf(r.mesh);
        const auto radius = [](const Vec3& x) { return std::hypot(x.x(), x.z()); };
        const auto angle = [](const Vec3& x) { return std::atan2(-x.z(), x.x()); };
        int arcs = 0;
        int inside = 0;
        for (const auto& [mid, ends] : ho.edges) {
            const Vec3 a = r.mesh.nodeCoordinates(ends.first);
            const Vec3 b = r.mesh.nodeCoordinates(ends.second);
            if (std::abs(a.y() - b.y()) > 1e-9 || std::abs(radius(a) - radius(b)) > 1e-9 ||
                std::abs(angle(a) - angle(b)) < 1e-9) {
                continue;
            }
            REQUIRE(at.contains(mid));
            const Vec3 t = at.at(mid);
            CHECK(std::abs(radius(t) - radius(a)) < 1e-9);
            CHECK(std::abs(t.y() - a.y()) < 1e-9);
            CHECK(std::abs(angle(t) - (0.5 * (angle(a) + angle(b)))) < 1e-9);
            ++arcs;
            const bool onFace = std::abs(radius(a) - 1) < 1e-9 || std::abs(radius(a) - 2) < 1e-9 ||
                                std::abs(a.y()) < 1e-9 || std::abs(a.y() - 1) < 1e-9;
            inside += onFace ? 0 : 1;
        }
        CHECK(arcs > 20);
        CHECK(inside > 0);
    }
    SECTION("REQ-029-08: an extruded box stays straight")
    {
        add(drawing, boxSolid());
        const DrawingMeshResult r = meshed(drawing, 0.3);
        checkAllOnChord(r, placementTargets(drawing, r.mesh, r.map, {}, 2));
    }
}

TEST_CASE("REQ-029-04: a curved border shared by two regions, one node one target",
          "[mesher][curving]")
{
    Drawing drawing;
    RegionEntity plate;
    const std::array<Vec3, 4> p{Vec3(-2, -2, 0), Vec3(2, -2, 0), Vec3(2, 2, 0), Vec3(-2, 2, 0)};
    RegionLoop& outer = plate.loops.emplace_back();
    for (std::size_t k = 0; k < 4; ++k) {
        outer.push_back({.shape = LineEntity{.start = p[k], .end = p[(k + 1) % 4]}});
    }
    plate.loops.push_back(
        {{.shape = CircleEntity{.center = Vec3::Zero(), .radius = 1.0}, .reversed = true}});
    const EntityId a = add(drawing, plate);
    const EntityId b =
        add(drawing, regionOf({{.shape = CircleEntity{.center = Vec3::Zero(), .radius = 1.0}}}));
    const DrawingMeshResult r = meshed(drawing, 0.35);
    const auto at = byNode(placementTargets(drawing, r.mesh, r.map, {}, 3));
    int shared = 0;
    for (const auto& [mid, ends] : higherOrderOf(r.mesh).edges) {
        const auto& borders = r.map.borders[static_cast<std::size_t>(mid)];
        const bool inA = std::ranges::any_of(borders, [&](const auto& x) { return x.region == a; });
        const bool inB = std::ranges::any_of(borders, [&](const auto& x) { return x.region == b; });
        if (!inA || !inB) {
            continue;
        }
        REQUIRE(at.contains(mid));
        CHECK(std::abs(at.at(mid).norm() - 1.0) < 1e-9);
        ++shared;
    }
    CHECK(shared > 10);
    CHECK(checkBorderMids(drawing, r, a) > shared);
    CHECK(checkBorderMids(drawing, r, b) == shared);
}

TEST_CASE("REQ-029-04: a surface on the wall of a swept solid, one node one target",
          "[mesher][curving]")
{
    Drawing drawing;
    add(drawing, cylinderSolid(1.0, 2.0));
    // A quarter of the wall of the cylinder, as a surface.
    auto profile = fem::geom::surfaceProfileOf(
        ArcEntity{.center = Vec3::Zero(), .radius = 1.0, .startAngle = 0.0, .endAngle = 0.5 * kPi},
        1e-9);
    REQUIRE(profile.has_value());
    auto surface = fem::geom::extrudeSurface(*profile, Vec3(0, 0, 2), 1e-9);
    REQUIRE(surface.has_value());
    add(drawing, *surface);
    const DrawingMeshResult r = meshed(drawing, 0.35);
    const auto at = byNode(placementTargets(drawing, r.mesh, r.map, {}, 2));
    // The mid nodes of the edges of both a Tri6 of the surface and a 3D element.
    std::map<NodeIndex, std::pair<bool, bool>> uses;
    const HigherOrder ho = higherOrderOf(r.mesh);
    for (int e = 0; e < r.mesh.elementCount(); ++e) {
        const auto& info = fem::core::elementTypeInfo(r.mesh.elementType(e));
        for (const NodeIndex n : r.mesh.elementNodes(e)) {
            if (ho.edges.contains(n)) {
                (info.dimension == 2 ? uses[n].first : uses[n].second) = true;
            }
        }
    }
    int shared = 0;
    for (const auto& [mid, both] : uses) {
        if (!both.first || !both.second) {
            continue;
        }
        const auto& ends = ho.edges.at(mid);
        REQUIRE(at.contains(mid));
        const Vec3 t = at.at(mid);
        CHECK(std::abs(t.head<2>().norm() - 1.0) < 1e-9);
        const Vec3 a = r.mesh.nodeCoordinates(ends.first);
        const Vec3 b = r.mesh.nodeCoordinates(ends.second);
        if (std::abs(a.z() - b.z()) < 1e-9) {
            CHECK(sameAngle(angleOf(t), meanAngle(angleOf(a), angleOf(b)), 1e-9));
        }
        ++shared;
    }
    CHECK(shared > 10);
}

TEST_CASE("REQ-029-08: an imported mesh (no map) gets no targets", "[mesher][curving]")
{
    Drawing drawing;
    add(drawing, cylinderSolid(1.0, 2.0));
    const DrawingMeshResult r = meshed(drawing, 0.5);
    const fem::mesher::LineMeshMap none;
    const PlacementTargets targets = placementTargets(drawing, r.mesh, none, {}, 2);
    CHECK_FALSE(targets.cancelled);
    CHECK(targets.node.empty());
}

TEST_CASE("REQ-029-09: the same targets with 1 and 8 threads; stopped", "[mesher][curving]")
{
    Drawing drawing;
    add(drawing, regionOf({{.shape = CircleEntity{.center = Vec3(5, 0, 0), .radius = 1.0}}}));
    add(drawing, cylinderSolid(1.0, 2.0));
    add(drawing, cylinderSurface(1.5, 1.0));
    const DrawingMeshResult r = meshed(drawing, 0.3, ElementFamily::Lagrange);
    const PlacementTargets one = placementTargets(drawing, r.mesh, r.map, {}, 1);
    const PlacementTargets eight = placementTargets(drawing, r.mesh, r.map, {}, 8);
    REQUIRE(one.node.size() > 100);
    CHECK(one.node == eight.node);
    CHECK(one.item == eight.item);
    CHECK(one.position == eight.position);

    // NOLINTNEXTLINE(misc-const-correctness): request_stop() is const only in libstdc++.
    std::stop_source stop;
    stop.request_stop();
    const PlacementTargets stopped = placementTargets(drawing, r.mesh, r.map, stop.get_token(), 2);
    CHECK(stopped.cancelled);
    CHECK(stopped.node.empty());
}

TEST_CASE("REQ-029-11: Lagrange centres on a shell face and on the wall of a sweep",
          "[mesher][curving]")
{
    Drawing drawing;
    SECTION("Quad9 centres on a cylinder surface")
    {
        SurfaceEntity surface = cylinderSurface(1.0, 2.0);
        surface.mesh.element = fem::geom::RegionElement::Quad;
        const EntityId id = add(drawing, surface);
        const DrawingMeshResult r = meshed(drawing, 0.3, ElementFamily::Lagrange);
        REQUIRE(r.mesh.elementCount(fem::core::ElementType::Quad9) > 0);
        const auto at = byNode(placementTargets(drawing, r.mesh, r.map, {}, 2));
        const auto& face =
            *fem::geom::shellTopology(std::get<SurfaceEntity>(drawing.find(id)->shape))
                 .faces.front()
                 .surface;
        int centres = 0;
        for (const auto& [node, corners] : higherOrderOf(r.mesh).centres) {
            REQUIRE(at.contains(node));
            const Vec3 t = at.at(node);
            CHECK(std::abs(t.head<2>().norm() - 1.0) < 1e-9);
            std::array<Vec2, 4> uvs{};
            const auto first = face.project(r.mesh.nodeCoordinates(corners[0]));
            REQUIRE(first.has_value());
            for (std::size_t k = 0; k < 4; ++k) {
                const auto uv = face.project(r.mesh.nodeCoordinates(corners[k]), &*first);
                REQUIRE(uv.has_value());
                uvs[k] = *uv;
            }
            CHECK((face.point(meanUv(uvs, face.period())) - t).norm() < 1e-9);
            ++centres;
        }
        CHECK(centres > 20);
    }
    SECTION("Hex27 face centres on the wall of a cylinder")
    {
        add(drawing, cylinderSolid(1.0, 2.0));
        const DrawingMeshResult r = meshed(drawing, 0.35, ElementFamily::Lagrange);
        const auto at = byNode(placementTargets(drawing, r.mesh, r.map, {}, 2));
        int onWall = 0;
        for (const auto& [node, corners] : higherOrderOf(r.mesh).centres) {
            const bool wall = std::ranges::all_of(corners, [&](NodeIndex n) {
                return std::abs(r.mesh.nodeCoordinates(n).head<2>().norm() - 1.0) < 1e-9;
            });
            if (!wall) {
                continue;
            }
            REQUIRE(at.contains(node));
            const Vec3 t = at.at(node);
            CHECK(std::abs(t.head<2>().norm() - 1.0) < 1e-9);
            double z = 0.0;
            for (const NodeIndex n : corners) {
                z += 0.25 * r.mesh.nodeCoordinates(n).z();
            }
            CHECK(std::abs(t.z() - z) < 1e-9);
            ++onWall;
        }
        CHECK(onWall > 10);
    }
}

// NOLINTEND(bugprone-unchecked-optional-access)
