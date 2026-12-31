// Feature 029, T05: the three sources of geometry of the higher-order nodes
// (region border curves, shell faces, sweep charts) and the cache per corner
// node (REQ-029-01 to 03).

#include "detail/geometry_lookup.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/face_geometry.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
#include <fem/geom/sweep.hpp>
#include <fem/mesher/drawing_mesher.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <numbers>
#include <stop_token>
#include <utility>
#include <vector>

// NOLINTBEGIN(bugprone-unchecked-optional-access): REQUIRE checks them.

namespace {

using fem::geom::CircleEntity;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::LineEntity;
using fem::geom::RegionEntity;
using fem::geom::RegionLoop;
using fem::geom::SolidEntity;
using fem::geom::SurfaceEntity;
using fem::geom::Vec3;
using fem::mesher::DrawingMeshOptions;
using fem::mesher::DrawingMeshResult;
using fem::mesher::detail::GeometryLookup;

constexpr double kPi = std::numbers::pi;

EntityId add(Drawing& drawing, fem::geom::EntityShape shape)
{
    const EntityId id = drawing.nextId();
    DrawingEdit edit;
    edit.added.push_back(Entity{.id = id, .shape = std::move(shape)});
    drawing.apply(edit);
    return id;
}

DrawingMeshResult meshed(const Drawing& drawing, double h)
{
    DrawingMeshOptions options;
    options.lines.defaults.length = h;
    options.threads = 2;
    auto r = fem::mesher::meshDrawing(drawing, options);
    REQUIRE(r.has_value());
    return std::move(*r);
}

// A square with a round hole: the loops (4 lines) and (1 circle, clockwise).
RegionEntity squareWithHole()
{
    RegionEntity region;
    const std::array<Vec3, 4> p{Vec3(-2, -2, 0), Vec3(2, -2, 0), Vec3(2, 2, 0), Vec3(-2, 2, 0)};
    RegionLoop& outer = region.loops.emplace_back();
    for (std::size_t k = 0; k < 4; ++k) {
        outer.push_back({.shape = LineEntity{.start = p[k], .end = p[(k + 1) % 4]}});
    }
    region.loops.push_back(
        {{.shape = CircleEntity{.center = Vec3::Zero(), .radius = 1.0}, .reversed = true}});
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

} // namespace

TEST_CASE("REQ-029-01: the region border curves by (loop, edge) and the corner parameters",
          "[mesher][curving]")
{
    Drawing drawing;
    const EntityId id = add(drawing, squareWithHole());
    const DrawingMeshResult r = meshed(drawing, 0.5);
    const GeometryLookup lookup(drawing, r.mesh, r.map, {}, 2);
    REQUIRE_FALSE(lookup.cancelled());
    const auto* curves = lookup.regionCurves(id);
    REQUIRE(curves != nullptr);
    REQUIRE(curves->curves.size() == 5);
    CHECK(curves->flatIndex(0, 3) == 3);
    CHECK(curves->flatIndex(1, 0) == 4);
    CHECK(curves->flatIndex(1, 1) == -1);
    CHECK(curves->flatIndex(2, 0) == -1);
    REQUIRE(curves->curve(1, 0) != nullptr);
    CHECK(curves->curve(1, 0)->kind() == fem::geom::CurveKind::Arc);
    CHECK(curves->curve(0, 0)->kind() == fem::geom::CurveKind::Line);
    CHECK(lookup.regionCurves(EntityId{999}) == nullptr);

    int onHole = 0;
    for (int n = 0; n < r.mesh.nodeCount(); ++n) {
        const auto& borders = r.map.borders[static_cast<std::size_t>(n)];
        for (std::size_t k = 0; k < borders.size(); ++k) {
            const auto t = lookup.borderParameter(n, k);
            REQUIRE(t.has_value());
            const auto* curve = curves->curve(borders[k].loop, borders[k].edge);
            REQUIRE(curve != nullptr);
            CHECK((curve->point(*t) - r.mesh.nodeCoordinates(n)).norm() < 1e-9);
            onHole += borders[k].loop == 1 ? 1 : 0;
        }
    }
    CHECK(onHole >= 8);
}

TEST_CASE("REQ-029-02: the shell faces, the (u, v) of the corners and their edge parameters",
          "[mesher][curving]")
{
    Drawing drawing;
    const EntityId id = add(drawing, cylinderSurface(1.0, 2.0));
    const DrawingMeshResult r = meshed(drawing, 0.4);
    const GeometryLookup lookup(drawing, r.mesh, r.map, {}, 2);
    REQUIRE(lookup.shellFaces().size() == r.map.surfaceFaces.size());
    REQUIRE_FALSE(lookup.shellFaces().empty());
    int boundary = 0;
    for (std::size_t f = 0; f < lookup.shellFaces().size(); ++f) {
        const auto& source = lookup.shellFaces()[f];
        CHECK(source.entity == id);
        REQUIRE(source.surface != nullptr);
        CHECK_FALSE(source.edges.empty());
        CHECK(source.surface->period()[0].has_value());
        for (const auto e : r.map.surfaceFaces[f].elements) {
            CHECK(lookup.shellFaceOf(e) == static_cast<int>(f));
            const auto nodes = r.mesh.elementNodes(e);
            for (std::size_t k = 0; k < 3; ++k) {
                const Vec3 p = r.mesh.nodeCoordinates(nodes[k]);
                const auto uv = lookup.faceUv(static_cast<int>(f), nodes[k]);
                REQUIRE(uv.has_value());
                CHECK((source.surface->point(*uv) - p).norm() < 1e-7);
                const auto onEdges = lookup.shellEdgeParameters(static_cast<int>(f), nodes[k]);
                const bool onRim = std::abs(p.z()) < 1e-9 || std::abs(p.z() - 2.0) < 1e-9;
                if (!onRim) {
                    CHECK(onEdges.empty());
                    continue;
                }
                REQUIRE_FALSE(onEdges.empty());
                ++boundary;
                for (const auto& cp : onEdges) {
                    const auto& edge = source.topology->edges[static_cast<std::size_t>(cp.curve)];
                    CHECK((edge.curve->point(cp.t) - p).norm() < 1e-7);
                }
            }
        }
    }
    CHECK(boundary > 0);
}

TEST_CASE("REQ-029-03: the sweep of the swept elements, the charts and the walls",
          "[mesher][curving]")
{
    Drawing drawing;
    const EntityId id = add(drawing, cylinderSolid(1.0, 2.0));
    const DrawingMeshResult r = meshed(drawing, 0.4);
    const GeometryLookup lookup(drawing, r.mesh, r.map, {}, 2);
    REQUIRE(lookup.sweeps().size() == 1);
    const auto& source = lookup.sweeps().front();
    CHECK(source.entity == id);
    CHECK(source.section.curves.size() == 1); // the circle
    int walls = 0;
    for (int e = 0; e < r.mesh.elementCount(); ++e) {
        REQUIRE(lookup.sweepOf(e) == 0);
        const auto nodes = r.mesh.elementNodes(e);
        const int corners = fem::core::elementTypeInfo(r.mesh.elementType(e)).vertexCount;
        for (int k = 0; k < corners; ++k) {
            const auto n = nodes[static_cast<std::size_t>(k)];
            const auto c = lookup.sweepCorner(0, n);
            REQUIRE(c.has_value());
            CHECK((fem::geom::sweepPoint(source.shape, c->coordinates.section,
                                         c->coordinates.fraction) -
                   r.mesh.nodeCoordinates(n))
                      .norm() < 1e-9);
            for (int j = k + 1; j < corners; ++j) {
                const auto m = nodes[static_cast<std::size_t>(j)];
                const auto wall = lookup.wallCurve(0, n, m);
                if (!wall) {
                    continue;
                }
                ++walls;
                const auto t = lookup.sectionParameter(0, *wall, n);
                REQUIRE(t.has_value());
                CHECK((source.section.curves[static_cast<std::size_t>(*wall)]->point(*t) -
                       c->coordinates.section)
                          .norm() < 1e-9);
                CHECK(std::abs(r.mesh.nodeCoordinates(n).head<2>().norm() - 1.0) < 1e-9);
            }
        }
    }
    CHECK(walls > 0);
    CHECK(lookup.shellFaces().empty());
}

TEST_CASE("REQ-029-03: a revolution and the corners on its axis", "[mesher][curving]")
{
    // A rectangle touching the y axis, a quarter turn about it.
    RegionEntity section;
    const std::array<Vec3, 4> p{Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0), Vec3(0, 1, 0)};
    RegionLoop& loop = section.loops.emplace_back();
    for (std::size_t k = 0; k < 4; ++k) {
        loop.push_back({.shape = LineEntity{.start = p[k], .end = p[(k + 1) % 4]}});
    }
    auto solid = fem::geom::revolve(section, Vec3::Zero(), Vec3::UnitY(), 0.5 * kPi, 1e-9);
    REQUIRE(solid.has_value());
    solid->mesh.mode = fem::geom::SweepKind::Revolution;
    Drawing drawing;
    add(drawing, *solid);
    const DrawingMeshResult r = meshed(drawing, 0.3);
    const GeometryLookup lookup(drawing, r.mesh, r.map, {}, 1);
    REQUIRE(lookup.sweeps().size() == 1);
    REQUIRE(lookup.sweeps().front().shape.kind == fem::geom::SweepKind::Revolution);
    int axis = 0;
    for (int n = 0; n < r.mesh.nodeCount(); ++n) {
        const auto c = lookup.sweepCorner(0, n);
        REQUIRE(c.has_value());
        const Vec3 x = r.mesh.nodeCoordinates(n);
        const bool onAxis = std::hypot(x.x(), x.z()) < 1e-9;
        CHECK(c->onAxis == onAxis);
        axis += onAxis ? 1 : 0;
        CHECK((fem::geom::sweepPoint(lookup.sweeps().front().shape, c->coordinates.section,
                                     c->coordinates.fraction) -
               x)
                  .norm() < 1e-9);
    }
    CHECK(axis > 0);
}

TEST_CASE("REQ-029-08: an imported mesh has no geometry to look up", "[mesher][curving]")
{
    Drawing drawing;
    add(drawing, squareWithHole());
    const DrawingMeshResult r = meshed(drawing, 0.5);
    const fem::mesher::LineMeshMap none;
    const GeometryLookup lookup(drawing, r.mesh, none, {}, 1);
    CHECK_FALSE(GeometryLookup::mapCovers(r.mesh, none));
    CHECK(lookup.shellFaces().empty());
    CHECK(lookup.sweeps().empty());
    CHECK_FALSE(lookup.borderParameter(0, 0).has_value());
    CHECK(lookup.shellFaceOf(0) == -1);
    CHECK(lookup.sweepOf(0) == -1);
}

TEST_CASE("REQ-029-09: the lookup stops when asked", "[mesher][curving]")
{
    Drawing drawing;
    add(drawing, cylinderSolid(1.0, 2.0));
    const DrawingMeshResult r = meshed(drawing, 0.5);
    // NOLINTNEXTLINE(misc-const-correctness): request_stop() is const only in libstdc++.
    std::stop_source stop;
    stop.request_stop();
    const GeometryLookup lookup(drawing, r.mesh, r.map, stop.get_token(), 2);
    CHECK(lookup.cancelled());
}

// NOLINTEND(bugprone-unchecked-optional-access)
