// Feature 027, T13 (design §5.7, §5.8): the surfaces and the skins of the
// solids of kind Surface in the mesh of a drawing, with real entities (the
// shell topology of geom): the stage, the map, the groups, the report, the
// ties with the bars and with a swept solid (REQ-027-13, 21 to 26, 30).

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/face_geometry.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
#include <fem/mesher/drawing_mesher.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <numbers>
#include <set>
#include <stop_token>
#include <utility>
#include <vector>

// NOLINTBEGIN(bugprone-unchecked-optional-access): REQUIRE checks them.

namespace {

using Catch::Matchers::WithinRel;
using fem::core::ElementType;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::LineEntity;
using fem::geom::RegionElement;
using fem::geom::RegionMethod;
using fem::geom::SolidEntity;
using fem::geom::SolidMeshKind;
using fem::geom::SurfaceEntity;
using fem::geom::Vec3;
using fem::geom::WorkPlane;
using fem::mesher::DrawingMeshError;
using fem::mesher::DrawingMeshOptions;
using fem::mesher::DrawingMeshResult;
using fem::mesher::entityGroupName;
using fem::mesher::meshDrawing;
using fem::mesher::MeshProgress;
using fem::mesher::MeshStage;
using fem::mesher::SurfaceFaceOrigin;
using fem::mesher::SweepLeftOut;

EntityId add(Drawing& drawing, fem::geom::EntityShape shape)
{
    const EntityId id = drawing.nextId();
    DrawingEdit edit;
    edit.added.push_back(Entity{.id = id, .shape = std::move(shape)});
    drawing.apply(edit);
    return id;
}

SolidEntity box(const Vec3& corner, const Vec3& size)
{
    auto solid = fem::geom::makeBox(WorkPlane{}, corner, size, 1e-9);
    REQUIRE(solid.has_value());
    solid->mesh.method = RegionMethod::Structured;
    return *solid;
}

// A box meshed as its skin.
SolidEntity skin(const Vec3& corner, const Vec3& size, RegionElement element = RegionElement::Tri)
{
    SolidEntity s = box(corner, size);
    s.mesh.kind = SolidMeshKind::Surface;
    s.mesh.element = element;
    s.mesh.method = RegionMethod::Free;
    REQUIRE(fem::geom::shellTopology(s).faces.size() == 6);
    return s;
}

DrawingMeshOptions sized(double h, int threads = 0)
{
    DrawingMeshOptions options;
    options.lines.defaults.length = h;
    options.threads = threads;
    return options;
}

DrawingMeshResult meshed(const Drawing& drawing, const DrawingMeshOptions& options)
{
    auto r = meshDrawing(drawing, options);
    REQUIRE(r.has_value());
    return std::move(*r);
}

bool isSurfaceType(ElementType t)
{
    return t == ElementType::Tri3 || t == ElementType::Quad4;
}

// The element edges of the 2D elements and how many use each.
std::map<std::pair<int, int>, int> edgeUses(const fem::core::Mesh& mesh)
{
    std::map<std::pair<int, int>, int> uses;
    for (int e = 0; e < mesh.elementCount(); ++e) {
        if (!isSurfaceType(mesh.elementType(e))) {
            continue;
        }
        const auto nodes = mesh.elementNodes(e);
        for (std::size_t k = 0; k < nodes.size(); ++k) {
            const int a = nodes[k];
            const int b = nodes[(k + 1) % nodes.size()];
            ++uses[{std::min(a, b), std::max(a, b)}];
        }
    }
    return uses;
}

double area2d(const fem::core::Mesh& mesh, const std::vector<fem::core::ElementIndex>& elements)
{
    double a = 0.0;
    for (const auto e : elements) {
        const auto nodes = mesh.elementNodes(e);
        const Vec3 p = mesh.nodeCoordinates(nodes[0]);
        for (std::size_t k = 1; k + 1 < nodes.size(); ++k) {
            a += 0.5 * (mesh.nodeCoordinates(nodes[k]) - p)
                           .cross(mesh.nodeCoordinates(nodes[k + 1]) - p)
                           .norm();
        }
    }
    return a;
}

} // namespace

TEST_CASE("REQ-027-13, 30: the skin of a solid of kind Surface", "[mesher][surface]")
{
    Drawing drawing;
    const EntityId id = add(drawing, skin(Vec3(0, 0, 0), Vec3(1, 2, 3)));
    const DrawingMeshResult r = meshed(drawing, sized(0.4));
    CHECK(r.mesh.dimension() == 2);
    CHECK(r.mesh.elementCount() == r.mesh.elementCount(ElementType::Tri3));
    CHECK(r.report.elementsByType[static_cast<std::size_t>(ElementType::Tri3)] ==
          r.mesh.elementCount());
    // One group of dimension 2.
    const fem::core::Group* group = r.mesh.findGroup(entityGroupName(id), 2);
    REQUIRE(group != nullptr);
    CHECK(static_cast<int>(group->elements.size()) == r.mesh.elementCount());
    // The map: the six faces, every element once.
    REQUIRE(r.map.surfaceFaces.size() == 6);
    std::set<fem::core::ElementIndex> seen;
    double area = 0.0;
    for (std::size_t f = 0; f < 6; ++f) {
        const SurfaceFaceOrigin& origin = r.map.surfaceFaces[f];
        CHECK(origin.entity == id);
        CHECK(origin.face == static_cast<int>(f));
        seen.insert(origin.elements.begin(), origin.elements.end());
        area += area2d(r.mesh, origin.elements);
    }
    CHECK(static_cast<int>(seen.size()) == r.mesh.elementCount());
    CHECK_THAT(area, WithinRel(22.0, 1e-9));
    for (const auto& origin : r.map.elements) {
        CHECK(origin.entity == id);
    }
    // A closed skin: every edge in two elements.
    for (const auto& [edge, count] : edgeUses(r.mesh)) {
        CHECK(count == 2);
    }
    // REQ-027-28: no 3D mesh, said so.
    REQUIRE(r.map.solidsLeftOut.size() == 1);
    CHECK(r.map.solidsLeftOut[0] == std::pair{id, SweepLeftOut::SurfaceOnly});
    CHECK(r.report.sweeps.leftOut.empty());
    REQUIRE(r.report.surfaces.meshed.size() == 1);
    CHECK(r.report.surfaces.meshed[0].id == id);
    CHECK(r.report.surfaces.meshed[0].minAngle >= 20.0 - 1e-6);
    CHECK(r.report.surfaces.leftOut.empty());
    CHECK(r.map.nodes.size() == static_cast<std::size_t>(r.mesh.nodeCount()));
    for (const auto& node : r.map.nodes) {
        CHECK(node.entities == std::vector{id});
    }
}

TEST_CASE("REQ-027-12, 18: a surface entity in Quad4", "[mesher][surface]")
{
    Drawing drawing;
    const SolidEntity solid = box(Vec3(0, 0, 0), Vec3(2, 1, 1));
    SurfaceEntity surface{.shape = solid.shape, .mesh = {}};
    surface.mesh.size = 0.25;
    surface.mesh.element = RegionElement::Quad;
    REQUIRE(!fem::geom::shellTopology(surface).faces.empty());
    const EntityId id = add(drawing, surface);
    const DrawingMeshResult r = meshed(drawing, sized(1.0));
    CHECK(r.mesh.elementCount() == r.mesh.elementCount(ElementType::Quad4));
    CHECK(r.mesh.elementCount() > 0);
    CHECK(r.mesh.findGroup(entityGroupName(id), 2) != nullptr);
    CHECK(r.map.solidsLeftOut.empty());
    for (const auto& [edge, count] : edgeUses(r.mesh)) {
        CHECK(count == 2);
    }
    REQUIRE(r.report.surfaces.meshed.size() == 1);
}

TEST_CASE("REQ-027-24: a skin on the face of a swept box takes its mesh", "[mesher][surface]")
{
    Drawing drawing;
    const EntityId swept = add(drawing, box(Vec3(0, 0, 0), Vec3(1, 1, 1)));
    const EntityId surface = add(drawing, skin(Vec3(1, 0, 0), Vec3(1, 1, 1)));
    const auto run = [&](int threads) { return meshed(drawing, sized(0.25, threads)); };
    const DrawingMeshResult r = run(0);
    CHECK(r.mesh.elementCount(ElementType::Hex8) == 64);
    REQUIRE(r.report.surfaces.meshed.size() == 1);
    CHECK(r.report.surfaces.meshed[0].id == surface);
    CHECK(r.report.surfaces.meshed[0].sweptFaces == 1);
    // The face at x = 1 is the hexahedra's faces: 16 Quad4 on their nodes.
    std::set<int> hexNodes;
    for (int e = 0; e < r.mesh.elementCount(); ++e) {
        if (r.mesh.elementType(e) == ElementType::Hex8) {
            for (const int n : r.mesh.elementNodes(e)) {
                hexNodes.insert(n);
            }
        }
    }
    int quads = 0;
    for (const SurfaceFaceOrigin& origin : r.map.surfaceFaces) {
        CHECK(origin.entity == surface);
        for (const auto e : origin.elements) {
            if (r.mesh.elementType(e) != ElementType::Quad4) {
                continue;
            }
            ++quads;
            for (const int n : r.mesh.elementNodes(e)) {
                CHECK(hexNodes.contains(n));
                CHECK(std::abs(r.mesh.nodeCoordinates(n).x() - 1.0) < 1e-9);
            }
        }
    }
    CHECK(quads == 16);
    // The skin is closed over the shared face.
    for (const auto& [edge, count] : edgeUses(r.mesh)) {
        CHECK(count == 2);
    }
    // The nodes of the shared face carry both entities, in drawing order.
    int both = 0;
    for (const auto& node : r.map.nodes) {
        if (node.entities.size() == 2) {
            CHECK(node.entities == std::vector{swept, surface});
            ++both;
        }
    }
    CHECK(both == 25);
    // The same with one thread.
    const DrawingMeshResult one = run(1);
    REQUIRE(one.mesh.elementCount() == r.mesh.elementCount());
    REQUIRE(one.mesh.nodeCount() == r.mesh.nodeCount());
    for (int n = 0; n < r.mesh.nodeCount(); ++n) {
        CHECK(one.mesh.nodeCoordinates(n) == r.mesh.nodeCoordinates(n));
    }
    for (int e = 0; e < r.mesh.elementCount(); ++e) {
        const auto a = one.mesh.elementNodes(e);
        const auto b = r.mesh.elementNodes(e);
        CHECK(std::ranges::equal(a, b));
    }
}

TEST_CASE("REQ-027-23: bars on an edge and on a face of a skin", "[mesher][surface]")
{
    Drawing drawing;
    const EntityId solid = add(drawing, skin(Vec3(0, 0, 0), Vec3(1, 1, 1)));
    const EntityId edgeBar = add(drawing, LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(1, 0, 0)});
    const EntityId faceBar =
        add(drawing, LineEntity{.start = Vec3(0.2, 0.5, 0), .end = Vec3(0.8, 0.5, 0)});
    const EntityId loose =
        add(drawing, LineEntity{.start = Vec3(0.5, 0.5, -1), .end = Vec3(0.5, 0.5, 0.5)});
    const DrawingMeshResult r = meshed(drawing, sized(0.2));
    const auto uses = edgeUses(r.mesh);
    int bars = 0;
    for (int e = 0; e < r.mesh.elementCount(); ++e) {
        const EntityId owner = r.map.elements[static_cast<std::size_t>(e)].entity;
        if (owner != edgeBar && owner != faceBar) {
            continue;
        }
        ++bars;
        const auto nodes = r.mesh.elementNodes(e);
        CHECK(uses.contains({std::min(nodes[0], nodes[1]), std::max(nodes[0], nodes[1])}));
    }
    CHECK(bars >= 8);
    for (const auto& [edge, count] : uses) {
        CHECK(count == 2);
    }
    // The bar through the bottom face is told (it ends inside the box).
    bool told = false;
    for (const auto& w : r.report.surfaces.warnings) {
        told = told || (w.first == solid && w.second == loose &&
                        w.kind == fem::mesher::SurfaceWarning::Kind::BarCrossing);
        CHECK(w.second != edgeBar);
        CHECK(w.second != faceBar);
    }
    CHECK(told);
}

TEST_CASE("REQ-027-21: the stage Surfaces and the cancellation", "[mesher][surface]")
{
    Drawing drawing;
    add(drawing, skin(Vec3(0, 0, 0), Vec3(1, 1, 1)));
    {
        // NOLINTNEXTLINE(misc-const-correctness): request_stop() is const only in libstdc++.
        std::stop_source source;
        source.request_stop();
        MeshProgress progress;
        progress.stop = source.get_token();
        const auto r = meshDrawing(drawing, sized(0.2), progress);
        REQUIRE(!r.has_value());
        CHECK(r.error().kind == DrawingMeshError::Kind::Cancelled);
    }
    bool surfaces = false;
    double last = 0.0;
    MeshProgress progress;
    progress.stage = [&](MeshStage stage, int, int) {
        surfaces = surfaces || stage == MeshStage::Surfaces;
    };
    progress.report = [&](double f) { last = f; };
    const auto r = meshDrawing(drawing, sized(0.2), progress);
    REQUIRE(r.has_value());
    CHECK(surfaces);
    CHECK(last == 1.0);
}

// NOLINTEND(bugprone-unchecked-optional-access)

namespace {

// REQ-035-06: every edge of the shell of `id` (the poles apart) is in the
// map once, with its nodes in order along its curve, each next to the other
// by a side of an element; and no node on the curve is missing.
void checkSurfaceEdges(const DrawingMeshResult& r, EntityId id,
                       const fem::geom::ShellTopology& shell)
{
    const auto uses = edgeUses(r.mesh);
    std::size_t next = 0;
    std::vector<const fem::mesher::SurfaceEdgeOrigin*> own;
    for (const auto& origin : r.map.surfaceEdges) {
        if (origin.entity == id) {
            own.push_back(&origin);
        }
    }
    for (std::size_t e = 0; e < shell.edges.size(); ++e) {
        const fem::geom::TopoEdge& edge = shell.edges[e];
        if (edge.degenerate) {
            continue;
        }
        CAPTURE(e);
        REQUIRE(next < own.size());
        const fem::mesher::SurfaceEdgeOrigin& origin = *own[next++];
        CHECK(origin.edge == static_cast<int>(e));
        const std::vector<fem::core::NodeIndex>& nodes = origin.nodes;
        REQUIRE(nodes.size() >= 2);
        const auto at = [&](std::size_t k) { return r.mesh.nodeCoordinates(nodes[k]); };
        CHECK((at(0) - edge.curve->point(edge.first)).norm() < 1e-7);
        CHECK((at(nodes.size() - 1) - edge.curve->point(edge.last)).norm() < 1e-7);
        const std::set<fem::core::NodeIndex> distinct(nodes.begin(), nodes.end());
        const bool closed =
            (edge.curve->point(edge.first) - edge.curve->point(edge.last)).norm() < 1e-9;
        CHECK((nodes.front() == nodes.back()) == closed);
        CHECK(distinct.size() == nodes.size() - (closed ? 1 : 0));
        for (std::size_t k = 0; k + 1 < nodes.size(); ++k) {
            CHECK(uses.contains(std::minmax(nodes[k], nodes[k + 1])));
        }
        // Along the curve: against a fine sampling of it.
        constexpr int kSamples = 4000;
        std::vector<int> nearest;
        for (std::size_t k = 1; k + 1 < nodes.size(); ++k) {
            double best = 1e9;
            int where = 0;
            for (int i = 0; i <= kSamples; ++i) {
                const double t = edge.first + ((edge.last - edge.first) * i / kSamples);
                const double d = (edge.curve->point(t) - at(k)).norm();
                if (d < best) {
                    best = d;
                    where = i;
                }
            }
            CHECK(best < 5e-3);
            nearest.push_back(where);
        }
        CHECK(std::ranges::is_sorted(nearest));
    }
    CHECK(next == own.size());
}

} // namespace

TEST_CASE("REQ-035-06: the nodes of the edges of surfaces, in order", "[mesher][surface][shell]")
{
    for (const RegionElement element : {RegionElement::Tri, RegionElement::Quad}) {
        for (const RegionMethod method : {RegionMethod::Free, RegionMethod::Structured}) {
            CAPTURE(static_cast<int>(element), static_cast<int>(method));
            Drawing drawing;
            // A bar on an edge of the skin, whose nodes the edge takes; a
            // cylinder without its ends (two closed edges and a seam); half
            // of a sphere (a pole); and a solid that the mesh numbers first.
            add(drawing, LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(1, 0, 0)});
            const SolidEntity cube = skin(Vec3(0, 0, 0), Vec3(1, 1, 1), element);
            const EntityId cubeId = add(drawing, cube);
            const auto turned = [&](const fem::geom::EntityShape& shape) {
                const auto profile = fem::geom::surfaceProfileOf(shape, 1e-9);
                REQUIRE(profile.has_value());
                auto surface = fem::geom::revolveSurface(*profile, Vec3(5, 0, 0), Vec3(0, 0, 1),
                                                         2.0 * std::numbers::pi, 1e-9);
                REQUIRE(surface.has_value());
                surface->mesh.element = element;
                surface->mesh.method = method;
                return *surface;
            };
            const SurfaceEntity tube =
                turned(LineEntity{.start = Vec3(6, 0, 0), .end = Vec3(6, 0, 1)});
            const EntityId tubeId = add(drawing, tube);
            const SurfaceEntity cone =
                turned(LineEntity{.start = Vec3(6, 0, 3), .end = Vec3(5, 0, 4)});
            const EntityId coneId = add(drawing, cone);
            const EntityId solid = add(drawing, box(Vec3(10, 0, 0), Vec3(1, 1, 1)));

            const DrawingMeshResult r = meshed(drawing, sized(0.3));
            CHECK(r.map.surfaceEdges.size() >= 12 + 3 + 2);
            checkSurfaceEdges(r, cubeId, fem::geom::shellTopology(cube));
            checkSurfaceEdges(r, tubeId, fem::geom::shellTopology(tube));
            checkSurfaceEdges(r, coneId, fem::geom::shellTopology(cone));
            CHECK(std::ranges::none_of(r.map.surfaceEdges,
                                       [&](const auto& e) { return e.entity == solid; }));
            // The same for any number of threads.
            CHECK(meshed(drawing, sized(0.3, 1)).map.surfaceEdges == r.map.surfaceEdges);
        }
    }
}

TEST_CASE("REQ-035-06: the edges on the face of a swept box take its nodes",
          "[mesher][surface][shell]")
{
    Drawing drawing;
    add(drawing, box(Vec3::Zero(), Vec3(1, 1, 1)));
    const SolidEntity beside = skin(Vec3(1, 0, 0), Vec3(1, 1, 1));
    const EntityId id = add(drawing, beside);
    const DrawingMeshResult r = meshed(drawing, sized(0.25));
    checkSurfaceEdges(r, id, fem::geom::shellTopology(beside));
}
