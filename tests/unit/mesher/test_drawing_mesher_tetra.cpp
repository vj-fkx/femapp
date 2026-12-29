// Feature 037, T05, T06 (design §4.5): the solids of tetrahedra in the mesh of
// a drawing: alone, beside each other, surfaces, swept solids and bars; the
// ones no sweep makes; the walls too thin; the quadratic order on the geometry.

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/face_geometry.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
#include <fem/mesher/drawing_mesher.hpp>
#include <fem/mesher/mesh_quality.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <numbers>
#include <set>
#include <stop_token>
#include <string>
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
using fem::geom::SolidEntity;
using fem::geom::SolidMeshKind;
using fem::geom::Vec3;
using fem::geom::WorkPlane;
using fem::mesher::DrawingMeshError;
using fem::mesher::DrawingMeshOptions;
using fem::mesher::DrawingMeshResult;
using fem::mesher::meshDrawing;
using fem::mesher::SweepLeftOut;

EntityId add(Drawing& drawing, fem::geom::EntityShape shape)
{
    const EntityId id = drawing.nextId();
    DrawingEdit edit;
    edit.added.push_back(Entity{.id = id, .shape = std::move(shape)});
    drawing.apply(edit);
    return id;
}

SolidEntity made(fem::geom::SolidResult<SolidEntity> solid, SolidMeshKind kind)
{
    REQUIRE(solid.has_value());
    solid->mesh.kind = kind;
    return *solid;
}

SolidEntity box(const Vec3& corner, const Vec3& size,
                SolidMeshKind kind = SolidMeshKind::Tetrahedra)
{
    return made(fem::geom::makeBox(WorkPlane{}, corner, size, 1e-9), kind);
}

SolidEntity cut(const SolidEntity& from, const std::vector<SolidEntity>& tools)
{
    const std::vector<SolidEntity> first{from};
    auto out = fem::geom::solidBoolean(fem::geom::RegionBoolean::Subtract, first, tools, 1e-9);
    REQUIRE(out.has_value());
    REQUIRE(out->size() == 1);
    out->front().mesh = from.mesh;
    return out->front();
}

// A box with two holes across each other: no sweep makes it.
SolidEntity drilled(const Vec3& corner)
{
    const Vec3 middle = corner + Vec3(1, 1, 1);
    const auto pin = [&](const Vec3& along, double radius) {
        return made(fem::geom::makeCylinder(middle - 2 * along, middle + 2 * along, radius,
                                            Vec3(along.y(), along.z(), along.x()), 1e-9),
                    SolidMeshKind::Sweep);
    };
    return cut(box(corner, Vec3(2, 2, 2), SolidMeshKind::Sweep),
               {pin(Vec3::UnitX(), 0.3), pin(Vec3::UnitZ(), 0.4)});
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

using Face = std::vector<int>; // sorted

Face faceOf(const fem::core::Mesh& mesh, const fem::core::FaceRef& ref)
{
    const auto& local = fem::core::elementFaces(
        fem::core::elementTypeInfo(mesh.elementType(ref.element)).family)[ref.face];
    Face face;
    for (std::size_t k = 0; k < local.vertexCount; ++k) {
        face.push_back(mesh.elementNodes(ref.element)[local.vertices[k]]);
    }
    std::ranges::sort(face);
    return face;
}

// Every face of the 3D elements and how many have it.
std::map<Face, int> facesOf(const fem::core::Mesh& mesh)
{
    std::map<Face, int> faces;
    for (int e = 0; e < mesh.elementCount(); ++e) {
        const auto family = fem::core::elementTypeInfo(mesh.elementType(e)).family;
        for (std::size_t f = 0; f < fem::core::elementFaces(family).size(); ++f) {
            ++faces[faceOf(mesh, {.element = e, .face = static_cast<std::uint8_t>(f)})];
        }
    }
    return faces;
}

// The faces of the map are those of the outside, but the ones two solids share.
void checkConforming(const DrawingMeshResult& r, int shared = 0, float leastQuality = 0.05F)
{
    const auto faces = facesOf(r.mesh);
    std::map<Face, int> named;
    for (const auto& origin : r.map.solidFaces) {
        for (const auto& ref : origin.faces) {
            REQUIRE(r.map.elements[static_cast<std::size_t>(ref.element)].entity == origin.solid);
            ++named[faceOf(r.mesh, ref)];
        }
    }
    int single = 0;
    int common = 0;
    int wrong = 0;
    for (const auto& [face, uses] : faces) {
        const auto found = named.find(face);
        const int names = found == named.end() ? 0 : found->second;
        single += uses == 1 ? 1 : 0;
        common += uses == 2 && names == 2 ? 1 : 0;
        wrong += (uses == 1 && names != 1) || uses > 2 || (uses == 2 && names == 1) ? 1 : 0;
    }
    CHECK(wrong == 0);
    CHECK(single + (2 * common) == static_cast<int>([&] {
              std::size_t n = 0;
              for (const auto& origin : r.map.solidFaces) {
                  n += origin.faces.size();
              }
              return n;
          }()));
    CHECK((shared == 0 ? common == 0 : common >= shared));
    const auto quality = fem::mesher::computeQuality(r.mesh);
    REQUIRE(quality.has_value());
    for (int e = 0; e < r.mesh.elementCount(); ++e) {
        if (fem::core::elementTypeInfo(r.mesh.elementType(e)).dimension == 3) {
            CHECK(quality->elements[static_cast<std::size_t>(e)].scaledJacobian > leastQuality);
        }
    }
}

double tetVolume(const DrawingMeshResult& r, EntityId id)
{
    double v = 0.0;
    for (int e = 0; e < r.mesh.elementCount(); ++e) {
        if (r.map.elements[static_cast<std::size_t>(e)].entity != id) {
            continue;
        }
        const auto n = r.mesh.elementNodes(e);
        const auto x = [&](std::size_t k) { return Vec3(r.mesh.nodeCoordinates(n[k])); };
        const auto tet = [&](std::size_t a, std::size_t b, std::size_t c, std::size_t d) {
            return (x(b) - x(a)).cross(x(c) - x(a)).dot(x(d) - x(a)) / 6.0;
        };
        if (r.mesh.elementType(e) == ElementType::Tet4) {
            v += tet(0, 1, 2, 3);
        } else if (r.mesh.elementType(e) == ElementType::Pyramid5) {
            v += tet(0, 1, 2, 4) + tet(0, 2, 3, 4);
        }
    }
    return v;
}

int count(const DrawingMeshResult& r, ElementType type)
{
    return r.mesh.elementCount(type);
}

} // namespace

TEST_CASE("REQ-037-01, 03, 13: a box of tetrahedra, its map and its report",
          "[mesher][tetra][drawing_tetra]")
{
    Drawing d;
    const EntityId id = add(d, box(Vec3(1, 2, 3), Vec3(1, 1, 2)));
    const auto r = meshed(d, sized(0.25));
    checkConforming(r);
    CHECK(count(r, ElementType::Tet4) == r.mesh.elementCount());
    CHECK_THAT(tetVolume(r, id), WithinRel(2.0, 1e-9));
    CHECK(r.map.solidFaces.size() == 6);
    REQUIRE(r.mesh.groups().size() == 1);
    CHECK(r.mesh.groups()[0].dimension == 3);
    REQUIRE(r.report.sweeps.tetrahedra.size() == 1);
    const auto& summary = r.report.sweeps.tetrahedra[0];
    CHECK(summary.id == id);
    CHECK_FALSE(summary.automatic);
    CHECK(summary.finer == 0);
    CHECK(summary.minQuality > 0.2);
    CHECK(summary.elementsByType[static_cast<std::size_t>(ElementType::Tet4)] ==
          r.mesh.elementCount());
    CHECK(r.report.elements == r.mesh.elementCount());
    CHECK(r.report.surfaces.meshed.empty());
    CHECK(r.map.surfaceFaces.empty());
    CHECK(r.map.solidsLeftOut.empty());
    for (const auto& node : r.map.nodes) {
        CHECK(node.entities == std::vector<EntityId>{id});
    }
}

TEST_CASE("REQ-037-02: a solid that no sweep makes is filled, unless a sweep was asked for",
          "[mesher][tetra][drawing_tetra]")
{
    Drawing d;
    const EntityId id = add(d, drilled(Vec3::Zero()));
    const auto r = meshed(d, sized(0.3));
    checkConforming(r);
    REQUIRE(r.report.sweeps.tetrahedra.size() == 1);
    CHECK(r.report.sweeps.tetrahedra[0].automatic);
    CHECK(r.report.sweeps.leftOut.empty());
    CHECK(r.map.solidFaces.size() ==
          fem::geom::shellTopology(std::get<SolidEntity>(d.find(id)->shape)).faces.size());
    auto wanted = drilled(Vec3::Zero());
    wanted.mesh.mode = fem::geom::SweepKind::Extrusion;
    Drawing asked;
    add(asked, wanted);
    const auto refused = meshDrawing(asked, sized(0.3));
    REQUIRE_FALSE(refused.has_value());
    CHECK(refused.error().kind == DrawingMeshError::Kind::Nothing);
    CHECK(refused.error().sweepsLeftOut.size() == 1);
}

TEST_CASE("REQ-037-04: two solids and a surface share a face", "[mesher][tetra][drawing_tetra]")
{
    Drawing d;
    const EntityId a = add(d, box(Vec3(0, 0, 0), Vec3(1, 1, 1)));
    const EntityId b = add(d, box(Vec3(1, 0, 0), Vec3(1, 1, 1)));
    // A skin on the far side of b, in quadrilaterals when alone.
    auto skin = box(Vec3(2, 0, 0), Vec3(1, 1, 1), SolidMeshKind::Surface);
    skin.mesh.element = fem::geom::RegionElement::Quad;
    const EntityId c = add(d, skin);
    const auto r = meshed(d, sized(0.25));
    checkConforming(r, 20);
    CHECK_THAT(tetVolume(r, a), WithinRel(1.0, 1e-9));
    CHECK_THAT(tetVolume(r, b), WithinRel(1.0, 1e-9));
    CHECK(r.report.surfaces.warnings.empty());
    // Every triangle of the skin at x = 2 is a face of a tetrahedron of b.
    const auto faces = facesOf(r.mesh);
    int on = 0;
    for (const auto& origin : r.map.surfaceFaces) {
        CHECK(origin.entity == c);
        for (const auto e : origin.elements) {
            Face face;
            bool at = true;
            for (const auto n : r.mesh.elementNodes(e)) {
                face.push_back(n);
                at = at && std::abs(r.mesh.nodeCoordinates(n).x() - 2.0) < 1e-9;
            }
            std::ranges::sort(face);
            if (at) {
                ++on;
                CHECK(faces.contains(face));
            }
        }
    }
    CHECK(on > 20);
    // The nodes of the common face are of both, in drawing order.
    int both = 0;
    for (const auto& node : r.map.nodes) {
        both += node.entities == std::vector<EntityId>{a, b} ? 1 : 0;
    }
    CHECK(both >= 16);
}

TEST_CASE("REQ-037-05: pyramids on the hexahedra of a swept neighbour",
          "[mesher][tetra][drawing_tetra]")
{
    for (const bool first : {false, true}) {
        Drawing d;
        auto swept = box(Vec3(0, 0, 0), Vec3(1, 1, 1), SolidMeshKind::Sweep);
        swept.mesh.method = fem::geom::RegionMethod::Structured;
        EntityId tetra{};
        if (first) {
            tetra = add(d, box(Vec3(0, 0, 1), Vec3(1, 1, 1)));
        }
        add(d, swept);
        if (!first) {
            tetra = add(d, box(Vec3(0, 0, 1), Vec3(1, 1, 1)));
        }
        const auto r = meshed(d, sized(0.25));
        CHECK(count(r, ElementType::Hex8) == 64);
        CHECK(count(r, ElementType::Pyramid5) == 16);
        checkConforming(r, 16);
        CHECK_THAT(tetVolume(r, tetra), WithinRel(1.0, 1e-9));
        CHECK(r.report.surfaces.warnings.empty());
    }
}

TEST_CASE("REQ-037-05: pyramids on a curved face", "[mesher][tetra][drawing_tetra]")
{
    // A swept pin in the hole of a block of tetrahedra.
    Drawing d;
    const auto pin =
        made(fem::geom::makeCylinder(Vec3(0, 0, 0), Vec3(0, 0, 1), 0.5, Vec3::UnitX(), 1e-9),
             SolidMeshKind::Sweep);
    add(d, pin);
    const EntityId block = add(d, cut(box(Vec3(-1, -1, 0), Vec3(2, 2, 1)), {pin}));
    auto options = sized(0.25);
    checkConforming(meshed(d, options), 16);
    options.order = fem::geom::ElementOrder::Quadratic;
    for (const auto family :
         {fem::geom::ElementFamily::Serendipity, fem::geom::ElementFamily::Lagrange}) {
        options.family = family;
        const auto r = meshed(d, options);
        // REQ-037-11: the mid nodes between them are on the cylinder.
        int on = 0;
        int off = 0;
        for (int n = 0; n < r.mesh.nodeCount(); ++n) {
            const Vec3 p = r.mesh.nodeCoordinates(n);
            const auto& through = r.map.nodes[static_cast<std::size_t>(n)].entities;
            if (through.size() == 2) {
                ++on;
                off += std::abs(std::hypot(p.x(), p.y()) - 0.5) > 1e-7 ? 1 : 0;
            }
        }
        CHECK(on > 60);
        // Only what the hexahedra of the pin need when alone (REQ-029-06).
        Drawing alone;
        add(alone, pin);
        const auto swept = meshed(alone, options);
        CHECK(r.report.straightened == swept.report.straightened);
        CHECK(off <= 2 * swept.report.straightened);
        CHECK(count(r, ElementType::Tet10) > 100);
        CHECK(count(r, family == fem::geom::ElementFamily::Serendipity
                           ? ElementType::Pyramid13
                           : ElementType::Pyramid14) > 0);
        CHECK(r.map.elements[static_cast<std::size_t>(r.mesh.elementCount() - 1)].entity == block);
    }
}

TEST_CASE("REQ-037-06: bars on an edge and on a face share the nodes; the others are told",
          "[mesher][tetra][drawing_tetra]")
{
    Drawing d;
    const EntityId solid = add(d, box(Vec3(0, 0, 0), Vec3(1, 1, 1)));
    const EntityId edge = add(d, LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(1, 0, 0)});
    const EntityId face = add(d, LineEntity{.start = Vec3(0.2, 0.3, 1), .end = Vec3(0.8, 0.6, 1)});
    const EntityId through =
        add(d, LineEntity{.start = Vec3(0.5, 0.45, -1), .end = Vec3(0.5, 0.45, 2.01)});
    const EntityId inside =
        add(d, LineEntity{.start = Vec3(0.2, 0.7, 0.3), .end = Vec3(0.8, 0.7, 0.33)});
    const EntityId away = add(d, LineEntity{.start = Vec3(3, 0, 0), .end = Vec3(4, 0, 0)});
    const auto r = meshed(d, sized(0.21));
    checkConforming(r);
    CHECK_THAT(tetVolume(r, solid), WithinRel(1.0, 1e-9));
    int tied = 0;
    for (const auto& node : r.map.nodes) {
        const auto has = [&](EntityId id) {
            return std::ranges::find(node.entities, id) != node.entities.end();
        };
        if (has(edge) || (has(face) && !has(through))) {
            CHECK(has(solid));
            ++tied;
        }
        CHECK_FALSE((has(away) && has(solid)));
    }
    CHECK(tied >= 9);
    CHECK(r.report.sweeps.touching == std::vector<EntityId>{through, inside});
}

TEST_CASE("REQ-037-07: finer around a hole than away from it", "[mesher][tetra][drawing_tetra]")
{
    Drawing d;
    const auto pin =
        made(fem::geom::makeCylinder(Vec3(2, 2, -1), Vec3(2, 2, 5), 0.2, Vec3::UnitX(), 1e-9),
             SolidMeshKind::Sweep);
    add(d, cut(box(Vec3::Zero(), Vec3(4, 4, 4)), {pin}));
    const auto r = meshed(d, sized(0.8));
    checkConforming(r);
    double nearest = 1e9;
    double farthest = 0.0;
    for (int e = 0; e < r.mesh.elementCount(); ++e) {
        const auto n = r.mesh.elementNodes(e);
        const Vec3 a = r.mesh.nodeCoordinates(n[0]);
        const double h = (Vec3(r.mesh.nodeCoordinates(n[1])) - a).norm();
        const double away = std::hypot(a.x() - 2, a.y() - 2);
        if (away < 0.21) {
            nearest = std::min(nearest, h);
        } else if (away > 1.8) {
            farthest = std::max(farthest, h);
        }
    }
    CHECK(nearest < 0.12);
    CHECK(farthest > 0.6);
    CHECK(r.mesh.elementCount() < 30000);
}

TEST_CASE("REQ-037-09: a thin wall is tried finer, then told", "[mesher][tetra][drawing_tetra]")
{
    // A ball less another off its centre: the wall is thinnest at one place.
    const auto shell = [](double wall) {
        const auto ball = [](double at, double radius) {
            return made(fem::geom::makeSphere(WorkPlane{}, Vec3(at, 0.3 * at, 0), radius, 1e-9),
                        SolidMeshKind::Tetrahedra);
        };
        return cut(ball(0.0, 1.0), {ball((0.2 - wall) / std::hypot(1.0, 0.3), 0.8)});
    };
    // The flat triangles of the outside cut the inner sphere until finer.
    Drawing d;
    const EntityId id = add(d, shell(0.001));
    const auto r = meshed(d, sized(0.3));
    REQUIRE(r.report.sweeps.tetrahedra.size() == 1);
    CHECK(r.report.sweeps.tetrahedra[0].finer >= 1);
    // Far thinner than an element: flat tetrahedra there, but none inverted.
    checkConforming(r, 0, 0.0F);
    CHECK(tetVolume(r, id) > 0.0);

    Drawing thin;
    const EntityId bad = add(thin, shell(0.0002));
    const EntityId good = add(thin, box(Vec3(3, 0, 0), Vec3(1, 1, 1)));
    const auto kept = meshed(thin, sized(0.6));
    const std::vector<std::pair<EntityId, SweepLeftOut>> reason{{bad, SweepLeftOut::SkinCrosses}};
    CHECK(kept.report.sweeps.leftOut == reason);
    CHECK(kept.map.solidsLeftOut == reason);
    REQUIRE(kept.report.sweeps.tetrahedra.size() == 1);
    CHECK(kept.report.sweeps.tetrahedra[0].id == good);
    checkConforming(kept);
    // No node of the skin left behind.
    for (const auto& node : kept.map.nodes) {
        CHECK(node.entities == std::vector<EntityId>{good});
    }
}

TEST_CASE("REQ-037-11: the quadratic nodes of a ball are on its sphere",
          "[mesher][tetra][drawing_tetra]")
{
    Drawing d;
    add(d, made(fem::geom::makeSphere(WorkPlane{}, Vec3(1, 2, 3), 1.0, 1e-9),
                SolidMeshKind::Tetrahedra));
    auto options = sized(0.35);
    options.order = fem::geom::ElementOrder::Quadratic;
    const auto r = meshed(d, options);
    CHECK(count(r, ElementType::Tet10) == r.mesh.elementCount());
    std::set<int> skin;
    for (const auto& origin : r.map.solidFaces) {
        for (const auto& ref : origin.faces) {
            const auto nodes = r.mesh.elementNodes(ref.element);
            for (const auto k :
                 fem::core::localFaceNodes(r.mesh.elementType(ref.element), ref.face)) {
                skin.insert(nodes[k]);
            }
        }
    }
    int off = 0;
    for (const int n : skin) {
        off +=
            std::abs((Vec3(r.mesh.nodeCoordinates(n)) - Vec3(1, 2, 3)).norm() - 1.0) > 1e-7 ? 1 : 0;
    }
    // A few near the poles may go back to the chord (REQ-029-06), counted.
    CHECK(off <= r.report.straightened);
    CHECK(off < static_cast<int>(skin.size()) / 50);
}

TEST_CASE("NFR-037-01, 05: the same mesh on any number of threads, and a stop",
          "[mesher][tetra][drawing_tetra]")
{
    Drawing d;
    add(d, drilled(Vec3::Zero()));
    add(d, box(Vec3(2, 0, 0), Vec3(2, 2, 2)));
    add(d, box(Vec3(4, 0, 0), Vec3(2, 2, 2), SolidMeshKind::Sweep));
    add(d, box(Vec3(0, 0, 5), Vec3(1, 1, 1)));
    const auto one = meshed(d, sized(0.3, 1));
    const auto many = meshed(d, sized(0.3, 8));
    checkConforming(one, 20);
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

    // Stopped as soon as the stage starts.
    std::stop_source stop;
    bool seen = false;
    const auto stopped = meshDrawing(d, sized(0.1),
                                     {.report = {},
                                      .stop = stop.get_token(),
                                      .stage = [&](fem::mesher::MeshStage s, int, int total) {
                                          if (s == fem::mesher::MeshStage::Tetrahedra) {
                                              CHECK(total == 3);
                                              seen = true;
                                              stop.request_stop();
                                          }
                                      }});
    CHECK(seen);
    REQUIRE_FALSE(stopped.has_value());
    CHECK(stopped.error().kind == DrawingMeshError::Kind::Cancelled);
}

// NOLINTEND(bugprone-unchecked-optional-access)
