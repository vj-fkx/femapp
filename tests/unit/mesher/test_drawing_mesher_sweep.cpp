// Feature 026: the solids and the swept regions of a drawing in its mesh
// (REQ-026-04, 05, 12, 13, 15, 16, 19, 22, 27).

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/solid.hpp>
#include <fem/mesher/drawing_mesher.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
#include <numbers>
#include <span>
#include <stop_token>
#include <string>
#include <utility>
#include <vector>

// NOLINTBEGIN(bugprone-unchecked-optional-access): REQUIRE checks them.

namespace {

using Catch::Matchers::WithinRel;
using fem::core::ElementType;
using fem::geom::CircleEntity;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::LineEntity;
using fem::geom::PointEntity;
using fem::geom::RegionEntity;
using fem::geom::RegionLoop;
using fem::geom::RegionMethod;
using fem::geom::RegionSweep;
using fem::geom::SolidEntity;
using fem::geom::SweepKind;
using fem::geom::Vec3;
using fem::geom::WorkPlane;
using fem::mesher::DrawingMeshError;
using fem::mesher::DrawingMeshOptions;
using fem::mesher::DrawingMeshResult;
using fem::mesher::entityGroupName;
using fem::mesher::meshDrawing;
using fem::mesher::MeshProgress;
using fem::mesher::SolidFaceOrigin;
using fem::mesher::SweepConflict;
using fem::mesher::SweepLeftOut;

EntityId add(Drawing& drawing, fem::geom::EntityShape shape)
{
    const EntityId id = drawing.nextId();
    DrawingEdit edit;
    edit.added.push_back(Entity{.id = id, .shape = std::move(shape)});
    drawing.apply(edit);
    return id;
}

// With a structured section, so that the counts are known.
SolidEntity box(const Vec3& corner, const Vec3& size)
{
    auto solid = fem::geom::makeBox(WorkPlane{}, corner, size, 1e-9);
    REQUIRE(solid.has_value());
    solid->mesh.method = RegionMethod::Structured;
    return *solid;
}

SolidEntity sphere(const Vec3& centre, double radius)
{
    auto solid = fem::geom::makeSphere(WorkPlane{}, centre, radius, 1e-9);
    REQUIRE(solid.has_value());
    return *solid;
}

// A box with a hole along x and one along z: neither an extrusion nor a
// revolution.
SolidEntity unsweepable(const Vec3& corner)
{
    const Vec3 middle = corner + Vec3(1, 1, 1);
    const auto drill = [&](const Vec3& along, double radius) {
        auto pin = fem::geom::makeCylinder(middle - 2 * along, middle + 2 * along, radius,
                                           Vec3(along.y(), along.z(), along.x()), 1e-9);
        REQUIRE(pin.has_value());
        return *pin;
    };
    const std::vector<SolidEntity> first{box(corner, Vec3(2, 2, 2))};
    const std::vector<SolidEntity> second{drill(Vec3::UnitX(), 0.3), drill(Vec3::UnitZ(), 0.4)};
    auto cut = fem::geom::solidBoolean(fem::geom::RegionBoolean::Subtract, first, second, 1e-9);
    REQUIRE(cut.has_value());
    REQUIRE(cut->size() == 1);
    return cut->front();
}

RegionEntity rectangle(double x0, double y0, double x1, double y1, double z = 0.0)
{
    const std::array<Vec3, 4> p{Vec3(x0, y0, z), Vec3(x1, y0, z), Vec3(x1, y1, z), Vec3(x0, y1, z)};
    RegionEntity region;
    RegionLoop& loop = region.loops.emplace_back();
    for (std::size_t k = 0; k < 4; ++k) {
        loop.push_back({.shape = LineEntity{.start = p[k], .end = p[(k + 1) % 4]}});
    }
    region.mesh.method = RegionMethod::Structured;
    return region;
}

DrawingMeshOptions sized(double h, int threads = 0)
{
    DrawingMeshOptions options;
    options.lines.defaults.length = h;
    options.threads = threads;
    return options;
}

int count(const DrawingMeshResult& r, ElementType type)
{
    return r.mesh.elementCount(type);
}

const std::vector<std::array<int, 4>>& hexFaces()
{
    static const std::vector<std::array<int, 4>> faces = [] {
        std::vector<std::array<int, 4>> out;
        for (const auto& f :
             fem::core::elementFaces(fem::core::elementTypeInfo(ElementType::Hex8).family)) {
            out.push_back({f.vertices[0], f.vertices[1], f.vertices[2], f.vertices[3]});
        }
        return out;
    }();
    return faces;
}

// The volume inside the faces of a 3D element with flat faces, by the
// divergence theorem.
double volumeOf(const fem::core::Mesh& mesh, int element)
{
    const auto nodes = mesh.elementNodes(element);
    const auto at = [&](std::size_t k) { return mesh.nodeCoordinates(nodes[k]); };
    double six = 0.0;
    for (const auto& f :
         fem::core::elementFaces(fem::core::elementTypeInfo(mesh.elementType(element)).family)) {
        const Vec3 a = at(f.vertices[0]);
        for (std::size_t k = 1; k + 1 < f.vertexCount; ++k) {
            six += a.dot(at(f.vertices[k]).cross(at(f.vertices[k + 1])));
        }
    }
    return six / 6.0;
}

double totalVolume(const DrawingMeshResult& r)
{
    double sum = 0.0;
    for (int e = 0; e < r.mesh.elementCount(); ++e) {
        if (fem::core::elementTypeInfo(r.mesh.elementType(e)).dimension == 3) {
            const double v = volumeOf(r.mesh, e);
            CHECK(v > 0.0);
            sum += v;
        }
    }
    return sum;
}

// The area and the outward unit normal (area weighted) of some element faces.
std::pair<double, Vec3> areaOf(const DrawingMeshResult& r, const SolidFaceOrigin& origin)
{
    double area = 0.0;
    Vec3 sum = Vec3::Zero();
    for (const auto& ref : origin.faces) {
        const auto nodes = fem::core::faceNodes(r.mesh, ref);
        REQUIRE(nodes.size() >= 3);
        for (std::size_t k = 1; k + 1 < nodes.size(); ++k) {
            const Vec3 a = r.mesh.nodeCoordinates(nodes[0]);
            const Vec3 n = 0.5 * (r.mesh.nodeCoordinates(nodes[k]) - a)
                                     .cross(r.mesh.nodeCoordinates(nodes[k + 1]) - a);
            area += n.norm();
            sum += n;
        }
    }
    return {area, sum.normalized()};
}

// How many hexahedra have each face, by its sorted nodes.
std::map<std::array<int, 4>, int> hexFaceCounts(const fem::core::Mesh& mesh)
{
    std::map<std::array<int, 4>, int> out;
    for (int e = 0; e < mesh.elementCount(); ++e) {
        if (mesh.elementType(e) != ElementType::Hex8) {
            continue;
        }
        const auto nodes = mesh.elementNodes(e);
        for (const auto& f : hexFaces()) {
            std::array<int, 4> key{};
            for (std::size_t k = 0; k < 4; ++k) {
                key[k] = nodes[static_cast<std::size_t>(f[k])];
            }
            std::ranges::sort(key);
            ++out[key];
        }
    }
    return out;
}

// The area of the faces of only one 3D element: the outside, and what two
// pieces that touch do not share.
double outsideArea(const fem::core::Mesh& mesh)
{
    std::map<std::vector<int>, std::pair<int, double>> faces;
    for (int e = 0; e < mesh.elementCount(); ++e) {
        const auto nodes = mesh.elementNodes(e);
        const auto family = fem::core::elementTypeInfo(mesh.elementType(e)).family;
        for (const auto& f : fem::core::elementFaces(family)) {
            std::vector<int> key;
            Vec3 twice = Vec3::Zero();
            const Vec3 a = mesh.nodeCoordinates(nodes[f.vertices[0]]);
            for (std::size_t k = 0; k < f.vertexCount; ++k) {
                key.push_back(nodes[f.vertices[k]]);
                if (k + 1 < f.vertexCount) {
                    twice += (mesh.nodeCoordinates(nodes[f.vertices[k]]) - a)
                                 .cross(mesh.nodeCoordinates(nodes[f.vertices[k + 1]]) - a);
                }
            }
            std::ranges::sort(key);
            auto& [uses, area] = faces[key];
            ++uses;
            area = twice.norm() / 2.0;
        }
    }
    double outside = 0.0;
    for (const auto& [key, face] : faces) {
        CHECK(face.first <= 2);
        outside += face.first == 1 ? face.second : 0.0;
    }
    return outside;
}

} // namespace

TEST_CASE("REQ-026-16, 22, 27: a box in hexahedra, its group, map and faces",
          "[mesher][drawing_sweep]")
{
    Drawing d;
    const EntityId id = add(d, box(Vec3(1, 1, 1), Vec3(2, 3, 4)));
    const auto r = meshDrawing(d, sized(0.5));
    REQUIRE(r.has_value());
    CHECK(count(*r, ElementType::Hex8) == 4 * 6 * 8);
    CHECK(r->mesh.elementCount() == 4 * 6 * 8);
    CHECK(r->mesh.nodeCount() == 5 * 7 * 9);
    CHECK_THAT(totalVolume(*r), WithinRel(24.0, 1e-12));
    CHECK(r->report.nodes == r->mesh.nodeCount());
    CHECK(r->report.elements == r->mesh.elementCount());
    CHECK(r->report.elementsByType[static_cast<std::size_t>(ElementType::Hex8)] == 192);

    REQUIRE(r->mesh.groups().size() == 1);
    CHECK(r->mesh.groups()[0].name == entityGroupName(id));
    CHECK(r->mesh.groups()[0].dimension == 3);
    CHECK(r->mesh.groups()[0].elements.size() == 192);
    REQUIRE(r->map.elements.size() == 192);
    CHECK(std::ranges::all_of(r->map.elements,
                              [&](const auto& o) { return o.entity == id && o.segment == 0; }));
    REQUIRE(r->map.nodes.size() == 315);
    REQUIRE(r->map.borders.size() == 315);
    CHECK(std::ranges::all_of(
        r->map.nodes, [&](const auto& o) { return o.entities == std::vector{id} && !o.vertex; }));
    CHECK(std::ranges::all_of(r->map.borders, [](const auto& b) { return b.empty(); }));

    // The six faces: numbers in order, areas 2 x 3, 2 x 4 and 3 x 4 twice, on
    // their planes and outward, against the triangles of the same face.
    REQUIRE(r->map.solidFaces.size() == 6);
    const auto& solid = std::get<SolidEntity>(d.find(id)->shape);
    const fem::geom::SolidMesh& shown = fem::geom::solidMesh(solid);
    std::vector<double> areas;
    for (std::size_t f = 0; f < 6; ++f) {
        const SolidFaceOrigin& origin = r->map.solidFaces[f];
        CHECK(origin.solid == id);
        CHECK(origin.face == static_cast<int>(f));
        const auto [area, normal] = areaOf(*r, origin);
        areas.push_back(area);
        const std::uint32_t vertex = shown.indices[shown.faceStart[f]];
        const Vec3 on = shown.positions[vertex];
        CHECK((normal - shown.normals[vertex]).norm() < 1e-9);
        for (const auto& ref : origin.faces) {
            for (const int n : fem::core::faceNodes(r->mesh, ref)) {
                CHECK(std::abs((r->mesh.nodeCoordinates(n) - on).dot(normal)) < 1e-12);
            }
        }
    }
    std::ranges::sort(areas);
    for (std::size_t k = 0; k < 6; ++k) {
        CHECK_THAT(areas[k], WithinRel(std::array{6.0, 6.0, 8.0, 8.0, 12.0, 12.0}[k], 1e-12));
    }

    REQUIRE(r->report.sweeps.meshed.size() == 1);
    CHECK(r->report.sweeps.meshed[0].id == id);
    CHECK(r->report.sweeps.meshed[0].kind == SweepKind::Extrusion);
    CHECK_THAT(r->report.sweeps.meshed[0].minQuality, WithinRel(1.0, 1e-9));
    CHECK(r->report.sweeps.leftOut.empty());
    CHECK(r->report.sweeps.touching.empty());
}

TEST_CASE("REQ-026-17: the size of a solid, of the MESH, or 1/20 of the box",
          "[mesher][drawing_sweep]")
{
    Drawing d;
    SolidEntity cube = box(Vec3::Zero(), Vec3(1, 1, 1));
    add(d, cube);
    // The diagonal over 20 is 0.0866: 12 divisions.
    const auto automatic = meshDrawing(d, {});
    REQUIRE(automatic.has_value());
    CHECK(automatic->mesh.elementCount() == 12 * 12 * 12);

    Drawing own;
    cube.mesh.size = 0.5;
    cube.mesh.layers.count = 3;
    add(own, cube);
    const auto r = meshDrawing(own, sized(0.1));
    REQUIRE(r.has_value());
    CHECK(r->mesh.elementCount() == 2 * 2 * 3);
    CHECK(r->report.sweeps.meshed[0].layers == 3);
}

TEST_CASE("REQ-026-16: a box, bars and a region in one mesh, not tied", "[mesher][drawing_sweep]")
{
    Drawing d;
    const EntityId bar = add(d, LineEntity{.start = Vec3(5, 0, 0), .end = Vec3(7, 0, 0)});
    const EntityId solid = add(d, box(Vec3::Zero(), Vec3(1, 1, 1)));
    const EntityId region = add(d, rectangle(10, 0, 12, 1));
    const EntityId touching = add(d, LineEntity{.start = Vec3(1, 1, 1), .end = Vec3(3, 1, 1)});
    const EntityId resting = add(d, rectangle(0, 0, 1, 1, 1.0));
    const auto r = meshDrawing(d, sized(0.5));
    REQUIRE(r.has_value());
    CHECK(count(*r, ElementType::Line2) == 4 + 4);
    CHECK(count(*r, ElementType::Quad4) == 8 + 4);
    CHECK(count(*r, ElementType::Hex8) == 8);
    // The bar at the corner and the region on the top have their own nodes
    // (one of them common to the two).
    CHECK(r->mesh.nodeCount() == 5 + 15 + (5 + 9 - 1) + 27);
    CHECK(r->report.sweeps.touching == std::vector{touching, resting});
    CHECK(r->report.regions.meshed.size() == 2);

    // One group per entity, in the order of the drawing.
    const std::vector<std::pair<EntityId, int>> expected{
        {bar, 1}, {solid, 3}, {region, 2}, {touching, 1}, {resting, 2}};
    REQUIRE(r->mesh.groups().size() == expected.size());
    for (std::size_t g = 0; g < expected.size(); ++g) {
        const fem::core::Group& group = r->mesh.groups()[g];
        CHECK(group.name == entityGroupName(expected[g].first));
        CHECK(group.dimension == expected[g].second);
        for (const int e : group.elements) {
            CHECK(r->map.elements[static_cast<std::size_t>(e)].entity == expected[g].first);
        }
    }
    // Every node of an element has its entity, and only the common ones two.
    for (int e = 0; e < r->mesh.elementCount(); ++e) {
        const EntityId entity = r->map.elements[static_cast<std::size_t>(e)].entity;
        for (const int n : r->mesh.elementNodes(e)) {
            CHECK(std::ranges::count(r->map.nodes[static_cast<std::size_t>(n)].entities, entity) ==
                  1);
        }
    }
    CHECK(std::ranges::count_if(r->map.nodes,
                                [](const auto& o) { return o.entities.size() > 1; }) == 1);
    // The borders of the regions are kept on their own nodes.
    for (std::size_t n = 0; n < r->map.nodes.size(); ++n) {
        const bool swept = std::ranges::count(r->map.nodes[n].entities, solid) > 0;
        CHECK((swept ? r->map.borders[n].empty() : true));
    }
    CHECK(std::ranges::any_of(r->map.borders, [](const auto& b) { return !b.empty(); }));

    // Without the solids, the mesh is the one of before.
    auto options = sized(0.5);
    options.entities = {touching, bar, resting, region};
    const auto flat = meshDrawing(d, options);
    REQUIRE(flat.has_value());
    CHECK(flat->mesh.nodeCount() == r->mesh.nodeCount() - 27);
    for (int n = 0; n < flat->mesh.nodeCount(); ++n) {
        CHECK(flat->mesh.nodeCoordinates(n) == r->mesh.nodeCoordinates(n));
    }
    CHECK(flat->map.solidFaces.empty());
    // Only the solid.
    options.entities = {solid};
    const auto alone = meshDrawing(d, options);
    REQUIRE(alone.has_value());
    CHECK(alone->mesh.elementCount() == 8);
    CHECK(alone->report.sweeps.touching.empty());
}

// REQ-037-02: only when a sweep was asked for; else tetrahedra
// (test_drawing_mesher_tetra.cpp).
TEST_CASE("REQ-026-04: a solid that cannot be swept as asked stays out", "[mesher][drawing_sweep]")
{
    const auto asked = [](const Vec3& corner) {
        SolidEntity solid = unsweepable(corner);
        solid.mesh.mode = fem::geom::SweepKind::Extrusion;
        return solid;
    };
    Drawing d;
    const EntityId bad = add(d, asked(Vec3(5, 0, 0)));
    const auto nothing = meshDrawing(d, sized(0.5));
    REQUIRE_FALSE(nothing.has_value());
    CHECK(nothing.error().kind == DrawingMeshError::Kind::Nothing);
    const std::vector<std::pair<EntityId, SweepLeftOut>> reason{{bad, SweepLeftOut::NotSweepable}};
    CHECK(nothing.error().sweepsLeftOut == reason);

    const EntityId good = add(d, box(Vec3::Zero(), Vec3(1, 1, 1)));
    const auto r = meshDrawing(d, sized(0.5));
    REQUIRE(r.has_value());
    CHECK(r->mesh.elementCount() == 8);
    CHECK(r->report.sweeps.leftOut == reason);
    CHECK(r->map.solidsLeftOut == reason);
    REQUIRE(r->report.sweeps.meshed.size() == 1);
    CHECK(r->report.sweeps.meshed[0].id == good);

    // With a bar only: the bar, and the reason.
    Drawing bars;
    const EntityId again = add(bars, asked(Vec3::Zero()));
    add(bars, LineEntity{.start = Vec3(5, 0, 0), .end = Vec3(6, 0, 0)});
    const auto lines = meshDrawing(bars, sized(0.5));
    REQUIRE(lines.has_value());
    CHECK(lines->mesh.elementCount() == 2);
    REQUIRE(lines->map.solidsLeftOut.size() == 1);
    CHECK(lines->map.solidsLeftOut[0].first == again);
}

TEST_CASE("REQ-026-13, 15: an L bracket cut with SLICE", "[mesher][drawing_sweep]")
{
    // A base with a hole along z and an upright with a hole along x.
    const auto pin = [](const Vec3& from, const Vec3& to, const Vec3& hint) {
        auto made = fem::geom::makeCylinder(from, to, 0.7, hint, 1e-9);
        REQUIRE(made.has_value());
        return *made;
    };
    const auto one = [](fem::geom::RegionBoolean op, const SolidEntity& first,
                        const std::vector<SolidEntity>& second) {
        const std::vector<SolidEntity> of{first};
        auto made = fem::geom::solidBoolean(op, of, second, 1e-9);
        REQUIRE(made.has_value());
        REQUIRE(made->size() == 1);
        return made->front();
    };
    const auto cut = [](const SolidEntity& solid, const Vec3& at, const Vec3& normal) {
        auto pieces = fem::geom::slice(solid, at, normal, fem::geom::SliceKeep::Both, 1e-9);
        REQUIRE(pieces.has_value());
        REQUIRE(pieces->has_value());
        REQUIRE((*pieces)->size() == 2);
        return **pieces;
    };
    const SolidEntity whole =
        one(fem::geom::RegionBoolean::Subtract,
            one(fem::geom::RegionBoolean::Union, box(Vec3::Zero(), Vec3(6, 4, 1)),
                {box(Vec3::Zero(), Vec3(1, 4, 5))}),
            {pin(Vec3(4, 2, -1), Vec3(4, 2, 2), Vec3::UnitX()),
             pin(Vec3(-1, 2, 3), Vec3(2, 2, 3), Vec3::UnitY())});

    Drawing uncut;
    add(uncut, whole);
    const auto filled = meshDrawing(uncut, sized(0.5));
    REQUIRE(filled.has_value());
    CHECK(filled->report.sweeps.meshed.empty());
    CHECK(filled->report.sweeps.tetrahedra.size() == 1); // REQ-037-02

    // An L of area 10 and perimeter 22, 4 wide, less and plus the two holes.
    const double volume = 40.0 - (2.0 * std::numbers::pi * 0.49);
    const double surface = 20.0 + 88.0 + (4.0 * std::numbers::pi * (0.7 - 0.49));

    // One cut: the base is meshed, but SLICE divides the side of the upright
    // in two faces, so it has no whole end face (REQ-026-01): tetrahedra.
    const std::vector<SolidEntity> halves = cut(whole, Vec3(1, 0, 0), Vec3::UnitX());
    Drawing two;
    for (const SolidEntity& piece : halves) {
        add(two, piece);
    }
    const auto once = meshDrawing(two, sized(0.5));
    REQUIRE(once.has_value());
    CHECK(once->report.sweeps.meshed.size() == 1);
    REQUIRE(once->report.sweeps.tetrahedra.size() == 1);
    CHECK(once->report.sweeps.tetrahedra[0].automatic);

    // A second cut along the contact, and the three share their nodes.
    Drawing d;
    for (const SolidEntity& piece : halves) {
        auto parts =
            fem::geom::slice(piece, Vec3(0, 0, 1), Vec3::UnitZ(), fem::geom::SliceKeep::Both, 1e-9);
        REQUIRE(parts.has_value());
        if (parts->has_value()) {
            for (const SolidEntity& part : **parts) {
                add(d, part);
            }
        } else {
            add(d, piece); // the plane is its top
        }
    }
    REQUIRE(d.entities().size() == 3);
    const auto r = meshDrawing(d, sized(0.5));
    REQUIRE(r.has_value());
    CHECK(r->report.sweeps.meshed.size() == 3);
    CHECK(r->report.sweeps.leftOut.empty());
    CHECK_THAT(totalVolume(*r), WithinRel(volume, 0.01));
    CHECK_THAT(outsideArea(r->mesh), WithinRel(surface, 0.01));
}

TEST_CASE("REQ-026-05: a region with a sweep gives 3D elements only", "[mesher][drawing_sweep]")
{
    Drawing d;
    RegionEntity region = rectangle(0, 0, 2, 1);
    region.mesh.sweep = RegionSweep{.kind = SweepKind::Extrusion, .vector = Vec3(0, 0, -1.5)};
    region.mesh.sweep->layers.count = 5;
    const EntityId id = add(d, region);
    const auto r = meshDrawing(d, sized(0.5));
    REQUIRE(r.has_value());
    CHECK(r->mesh.elementCount() == 4 * 2 * 5);
    CHECK(count(*r, ElementType::Hex8) == 4 * 2 * 5);
    CHECK_THAT(totalVolume(*r), WithinRel(3.0, 1e-12));
    CHECK(r->report.regions.meshed.empty());
    CHECK(r->report.sweeps.meshed.size() == 1);
    // The virtual faces: the start, the end, and the walls of the edges as
    // the region has them.
    REQUIRE(r->map.solidFaces.size() == 6);
    const std::array<std::pair<double, Vec3>, 6> expected{{{2.0, Vec3::UnitZ()},
                                                           {2.0, -Vec3::UnitZ()},
                                                           {3.0, -Vec3::UnitY()},
                                                           {1.5, Vec3::UnitX()},
                                                           {3.0, Vec3::UnitY()},
                                                           {1.5, -Vec3::UnitX()}}};
    for (std::size_t f = 0; f < 6; ++f) {
        CHECK(r->map.solidFaces[f].solid == id);
        CHECK(r->map.solidFaces[f].face == static_cast<int>(f));
        const auto [area, normal] = areaOf(*r, r->map.solidFaces[f]);
        CHECK_THAT(area, WithinRel(expected[f].first, 1e-12));
        CHECK((normal - expected[f].second).norm() < 1e-9);
    }

    // The refusals of EXTRUDE and REVOLVE are reasons.
    Drawing bad;
    region.mesh.sweep = RegionSweep{.kind = SweepKind::Extrusion, .vector = Vec3(1, 0, 0)};
    const EntityId flat = add(bad, region);
    region.mesh.sweep = RegionSweep{.kind = SweepKind::Revolution,
                                    .axisPoint = Vec3(1, 0, 0),
                                    .axisDirection = Vec3::UnitY(),
                                    .angle = 1.0};
    const EntityId crossed = add(bad, region);
    const auto refused = meshDrawing(bad, sized(0.5));
    REQUIRE_FALSE(refused.has_value());
    CHECK(refused.error().sweepsLeftOut ==
          std::vector<std::pair<EntityId, SweepLeftOut>>{{flat, SweepLeftOut::DirectionInPlane},
                                                         {crossed, SweepLeftOut::AxisCrosses}});
}

TEST_CASE("REQ-026-05: a region turned about an axis", "[mesher][drawing_sweep]")
{
    Drawing d;
    RegionEntity region = rectangle(1, 0, 2, 1);
    region.mesh.sweep = RegionSweep{.kind = SweepKind::Revolution,
                                    .axisPoint = Vec3::Zero(),
                                    .axisDirection = Vec3::UnitY(),
                                    .angle = 2 * std::numbers::pi};
    region.mesh.sweep->layers.count = 24;
    add(d, region);
    const auto r = meshDrawing(d, sized(0.5));
    REQUIRE(r.has_value());
    CHECK(count(*r, ElementType::Hex8) == 2 * 2 * 24);
    CHECK(r->mesh.nodeCount() == 3 * 3 * 24); // the last layer ends on the first nodes
    // A prism of 24 sides about the axis: its area is 12 sin(15 degrees) r^2.
    CHECK_THAT(totalVolume(*r),
               WithinRel(12.0 * std::sin(std::numbers::pi / 12) * (4.0 - 1.0), 1e-12));
    CHECK(r->map.solidFaces.size() == 4); // no caps
}

TEST_CASE("REQ-026-13: two boxes side by side share the nodes of the face",
          "[mesher][drawing_sweep]")
{
    Drawing d;
    const EntityId a = add(d, box(Vec3::Zero(), Vec3(1, 1, 1)));
    const EntityId b = add(d, box(Vec3(1, 0, 0), Vec3(2, 1, 1)));
    const auto r = meshDrawing(d, sized(0.25));
    REQUIRE(r.has_value());
    CHECK(r->mesh.elementCount() == 12 * 4 * 4);
    CHECK(r->mesh.nodeCount() == 13 * 5 * 5);
    CHECK_THAT(totalVolume(*r), WithinRel(3.0, 1e-12));
    // Every face inside in two elements, every one on the surface in one.
    for (const auto& [nodes, times] : hexFaceCounts(r->mesh)) {
        Vec3 centre = Vec3::Zero();
        for (const int n : nodes) {
            centre += 0.25 * r->mesh.nodeCoordinates(n);
        }
        const bool outside = std::min({centre.x(), centre.y(), centre.z(), 3.0 - centre.x(),
                                       1.0 - centre.y(), 1.0 - centre.z()}) < 1e-9;
        CHECK(times == (outside ? 1 : 2));
    }
    int common = 0;
    for (std::size_t n = 0; n < r->map.nodes.size(); ++n) {
        const auto& entities = r->map.nodes[n].entities;
        const double x = r->mesh.nodeCoordinates(static_cast<int>(n)).x();
        if (std::abs(x - 1.0) < 1e-9) {
            CHECK(entities == std::vector{a, b});
            ++common;
        } else {
            CHECK(entities == std::vector{x < 1.0 ? a : b});
        }
    }
    CHECK(common == 25);
    // The common face is a face of both.
    CHECK(r->map.solidFaces.size() == 12);
}

TEST_CASE("REQ-026-15: a partial contact and an overlap refuse the mesh", "[mesher][drawing_sweep]")
{
    Drawing d;
    const EntityId a = add(d, box(Vec3::Zero(), Vec3(2, 2, 1)));
    const EntityId b = add(d, box(Vec3(0.5, 0.5, 1), Vec3(1, 1, 1)));
    const auto partial = meshDrawing(d, sized(0.25));
    REQUIRE_FALSE(partial.has_value());
    CHECK(partial.error().kind == DrawingMeshError::Kind::Sweeps);
    REQUIRE(partial.error().sweepConflicts.size() == 1);
    const SweepConflict& contact = partial.error().sweepConflicts[0];
    CHECK(contact.kind == SweepConflict::Kind::PartialContact);
    CHECK(contact.first == a);
    CHECK(contact.second == b);
    CHECK(std::abs(contact.at.z() - 1.0) < 1e-9);
    CHECK((contact.at.x() >= 0.5 && contact.at.x() <= 1.5));
    CHECK((contact.at.y() >= 0.5 && contact.at.y() <= 1.5));

    Drawing e;
    const EntityId first = add(e, box(Vec3::Zero(), Vec3(1, 1, 1)));
    const EntityId second = add(e, box(Vec3(0.5, 0.5, 0.5), Vec3(1, 1, 1)));
    const auto overlap = meshDrawing(e, sized(0.25));
    REQUIRE_FALSE(overlap.has_value());
    REQUIRE(overlap.error().sweepConflicts.size() == 1);
    const SweepConflict& crossing = overlap.error().sweepConflicts[0];
    CHECK(crossing.kind == SweepConflict::Kind::Overlap);
    CHECK(crossing.first == first);
    CHECK(crossing.second == second);
    CHECK((crossing.at.array() >= 0.5 - 1e-9).all());
    CHECK((crossing.at.array() <= 1.0 + 1e-9).all());

    // The same solid twice.
    Drawing twice;
    add(twice, box(Vec3::Zero(), Vec3(1, 1, 1)));
    add(twice, box(Vec3::Zero(), Vec3(1, 1, 1)));
    const auto same = meshDrawing(twice, sized(0.5));
    REQUIRE_FALSE(same.has_value());
    CHECK(same.error().kind == DrawingMeshError::Kind::Sweeps);
}

TEST_CASE("REQ-026-12: cancelled, and the progress only grows", "[mesher][drawing_sweep]")
{
    Drawing d;
    add(d, box(Vec3::Zero(), Vec3(1, 1, 1)));
    add(d, sphere(Vec3(5, 0, 0), 1));
    add(d, rectangle(10, 0, 12, 1));
    add(d, LineEntity{.start = Vec3(0, 5, 0), .end = Vec3(1, 5, 0)});
    std::mutex lock;
    std::vector<double> fractions;
    std::stop_source stop;
    double stopAt = 2.0;
    MeshProgress progress;
    progress.stop = stop.get_token();
    progress.report = [&](double f) {
        const std::scoped_lock hold(lock);
        fractions.push_back(f);
        if (f >= stopAt) {
            stop.request_stop();
        }
    };
    int solids = 0;
    progress.stage = [&](fem::mesher::MeshStage stage, int, int total) {
        const std::scoped_lock hold(lock);
        solids = stage == fem::mesher::MeshStage::Solids ? std::max(solids, total) : solids;
    };
    REQUIRE(meshDrawing(d, sized(0.2), progress).has_value());
    CHECK(solids == 2);
    CHECK(std::ranges::is_sorted(fractions));
    CHECK(fractions.back() == 1.0);

    for (const double at : {0.0, 0.2, 0.4, 0.9}) {
        stop = std::stop_source();
        progress.stop = stop.get_token();
        stopAt = at;
        const auto cancelled = meshDrawing(d, sized(0.2), progress);
        REQUIRE_FALSE(cancelled.has_value());
        CHECK(cancelled.error().kind == DrawingMeshError::Kind::Cancelled);
    }
}

TEST_CASE("REQ-026-12: the same mesh with one thread and with many", "[mesher][drawing_sweep]")
{
    Drawing d;
    add(d, sphere(Vec3(0, 0, 5), 1));
    add(d, LineEntity{.start = Vec3(0, 5, 0), .end = Vec3(1, 5, 0)});
    for (int k = 0; k < 6; ++k) {
        add(d, box(Vec3(k, 0, 0), Vec3(1, 1, 1)));
    }
    auto disc = fem::geom::makeCylinder(Vec3(0, -5, 0), Vec3(0, -5, 1), 1.0, Vec3::UnitX(), 1e-9);
    REQUIRE(disc.has_value());
    add(d, *disc);
    const auto one = meshDrawing(d, sized(0.2, 1));
    REQUIRE(one.has_value());
    for (const int threads : {3, 8}) {
        const auto many = meshDrawing(d, sized(0.2, threads));
        REQUIRE(many.has_value());
        REQUIRE(many->mesh.nodeCount() == one->mesh.nodeCount());
        REQUIRE(many->mesh.elementCount() == one->mesh.elementCount());
        bool same = true;
        for (int n = 0; n < one->mesh.nodeCount(); ++n) {
            same = same && one->mesh.nodeCoordinates(n) == many->mesh.nodeCoordinates(n);
        }
        for (int e = 0; e < one->mesh.elementCount(); ++e) {
            same =
                same && std::ranges::equal(one->mesh.elementNodes(e), many->mesh.elementNodes(e));
        }
        CHECK(same);
        CHECK(many->map.solidFaces == one->map.solidFaces);
    }
}

// NOLINTEND(bugprone-unchecked-optional-access)
