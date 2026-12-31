// Feature 029 (design §5.7; REQ-029-13 to 16): the subdivision of the
// quadratic faces by their curvature, the triangle budget, the sides of
// neighbouring faces of different levels on the same polyline, and the
// Pyramid14 in the cut and the faces.

#include "detail/adaptive_levels.hpp"
#include "detail/quadratic_faces.hpp"
#include "mesh_fixtures.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/core/solid_fields.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/render/camera.hpp>
#include <fem/render/cut_scene.hpp>
#include <fem/render/mesh_picker.hpp>
#include <fem/render/mesh_scene.hpp>
#include <fem/render/plane_scene.hpp>
#include <fem/render/solid_scene.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <span>
#include <utility>
#include <vector>

using Catch::Approx;
using fem::core::ElementType;
using fem::render::detail::FaceNodes;
using Vec = Eigen::Vector3d;
using Vecf = Eigen::Vector3f;

namespace {

constexpr int kWidth = 800;
constexpr int kHeight = 600;

// One face whose node k has index first + k.
FaceNodes faceOf(ElementType type, int first = 0)
{
    FaceNodes face{.type = type};
    for (std::size_t k = 0; k < face.nodes.size(); ++k) {
        face.nodes.at(k) = first + static_cast<int>(k);
    }
    return face;
}

std::vector<Vecf> toFloats(const std::vector<Vec>& points)
{
    std::vector<Vecf> out;
    out.reserve(points.size());
    for (const Vec& p : points) {
        out.emplace_back(p.cast<float>());
    }
    return out;
}

// The unit square as a Quad8 with the middle of side 0-1 moved by `bulge`
// in -y.
std::vector<Vec> unitQuad8(double bulge = 0.0)
{
    return {Vec(0, 0, 0),        Vec(1, 0, 0),   Vec(1, 1, 0),   Vec(0, 1, 0),
            Vec(0.5, -bulge, 0), Vec(1, 0.5, 0), Vec(0.5, 1, 0), Vec(0, 0.5, 0)};
}

bool same(const Vecf& a, const Vecf& b)
{
    return (a.array() == b.array()).all();
}

// Distance from `p` to the polyline `points`.
double toPolyline(const Vecf& p, std::span<const Vecf> points)
{
    double best = 1e300;
    for (std::size_t j = 0; j + 1 < points.size(); ++j) {
        const Vec a = points[j].cast<double>();
        const Vec b = points[j + 1].cast<double>();
        const double t =
            std::clamp((p.cast<double>() - a).dot(b - a) / (b - a).squaredNorm(), 0.0, 1.0);
        best = std::min(best, (p.cast<double>() - (a + t * (b - a))).norm());
    }
    return best;
}

// Every element with values at all its nodes; displacement `u` per node.
fem::core::StaticResult resultOf(std::shared_ptr<const fem::core::Mesh> mesh,
                                 const std::vector<Vec>& u = {})
{
    fem::core::StaticResult result;
    result.mesh = std::move(mesh);
    for (fem::core::ElementIndex e = 0; e < result.mesh->elementCount(); ++e) {
        const auto& info = fem::core::elementTypeInfo(result.mesh->elementType(e));
        const auto nodes = static_cast<std::uint32_t>(info.nodeCount);
        result.solids.appendElement(info.dimension == 3 ? nodes : 0U);
        result.planes.appendElement(info.dimension == 2 ? nodes : 0U);
    }
    result.displacements.assign(static_cast<std::size_t>(result.mesh->nodeCount()), Vec::Zero());
    for (std::size_t n = 0; n < u.size() && n < result.displacements.size(); ++n) {
        result.displacements[n] = u[n];
    }
    return result;
}

fem::render::Vec2 toPixel(const fem::render::Camera& camera, const Vec& world)
{
    const Eigen::Vector4d clip =
        camera.projectionMatrix() * camera.viewMatrix() * world.homogeneous();
    return {(clip.x() / clip.w() + 1.0) * 0.5 * kWidth,
            (1.0 - clip.y() / clip.w()) * 0.5 * kHeight};
}

fem::render::SelectionFilter only(fem::render::SelectionKind kind)
{
    fem::render::SelectionFilter filter;
    filter.enabled.fill(false);
    filter.enabled[fem::render::toIndex(kind)] = true;
    return filter;
}

// Two Quad8 sharing the side 1-2 (middle node 5, 0.03 off the chord): the
// left one [0, 1]^2 much curved on its far side (level 8), the right one
// [1, 3] x [0, 1] only by the common side (level 3).
std::shared_ptr<const fem::core::Mesh> twoQuads()
{
    return fem::render::test::buildMesh({Vec(0, 0, 0), Vec(1, 0, 0), Vec(1, 1, 0), Vec(0, 1, 0),
                                         Vec(0.5, 0, 0), Vec(1.03, 0.5, 0), Vec(0.5, 1, 0),
                                         Vec(-0.3, 0.5, 0), Vec(3, 0, 0), Vec(3, 1, 0),
                                         Vec(2, 0, 0), Vec(3, 0.5, 0), Vec(2, 1, 0)},
                                        {{ElementType::Quad8, {0, 1, 2, 3, 4, 5, 6, 7}},
                                         {ElementType::Quad8, {1, 8, 9, 2, 10, 11, 12, 5}}});
}

std::shared_ptr<const fem::core::Mesh> referenceElement(ElementType type)
{
    std::vector<Vec> nodes;
    std::vector<fem::core::ExternalId> ids;
    for (const auto& p : fem::core::referenceNodeCoordinates(type)) {
        ids.push_back(static_cast<fem::core::ExternalId>(nodes.size()));
        nodes.emplace_back(p[0], p[1], p[2]);
    }
    return fem::render::test::buildMesh(nodes, {{type, ids}});
}

} // namespace

TEST_CASE("REQ-029-14: a flat face with its middle nodes on the chords is drawn at level 1",
          "[render][adaptive]")
{
    using fem::render::detail::adaptiveLevels;
    // Tri6, Quad8 and Quad9 of the reference shapes, scaled and moved.
    for (const ElementType type : {ElementType::Tri6, ElementType::Quad8, ElementType::Quad9}) {
        std::vector<Vec> points;
        for (const auto& p : fem::core::referenceNodeCoordinates(type)) {
            points.emplace_back(1000.0 + 3.0 * p[0], -50.0 + 3.0 * p[1], 7.0);
        }
        CHECK(fem::render::detail::relativeSag(type, points) == Approx(0.0).margin(1e-12));
        const std::array<FaceNodes, 1> faces = {faceOf(type)};
        const auto levels = adaptiveLevels(faces, toFloats(points));
        CHECK(levels.face.at(0) == 1);
        const int sides = fem::render::detail::faceSides(type);
        for (int s = 0; s < sides; ++s) {
            CHECK(levels.edgeLevel(sides + s) == 1);
        }
    }

    // In the mesh view: the two triangles of the corners, straight edges.
    const auto mesh =
        fem::render::test::buildMesh(unitQuad8(), {{ElementType::Quad8, {0, 1, 2, 3, 4, 5, 6, 7}}});
    const auto scene = fem::render::buildMeshScene(mesh);
    REQUIRE(scene != nullptr);
    CHECK(scene->subdivisionLevel() == 1);
    CHECK(scene->triangles(2).count == 2);
    CHECK(scene->lines(fem::render::LineSet::Edges2d).count == 4);
    REQUIRE(scene->faceLevels().size() == 1);
    CHECK(scene->faceLevels()[0] == 1);
}

TEST_CASE("REQ-029-14: the level follows the sag of the arcs", "[render][adaptive]")
{
    using fem::render::detail::sagLevel;
    // A quarter disc of radius 2 as a Tri6, its arc side 1-2 through
    // (2 cos 45°, 2 sin 45°): sag (1 - cos 45°) / sqrt(2) of the size, past
    // the most (ceil(sqrt(0.2071 / 0.002)) = 11): level 8.
    const double r = 2.0;
    const double c = std::cos(std::numbers::pi / 4.0);
    const std::vector<Vec> quarter = {Vec(0, 0, 0),       Vec(r, 0, 0),         Vec(0, r, 0),
                                      Vec(0.5 * r, 0, 0), Vec(r * c, r * c, 0), Vec(0, 0.5 * r, 0)};
    CHECK(fem::render::detail::relativeSag(ElementType::Tri6, quarter) ==
          Approx((1.0 - c) / std::sqrt(2.0)));
    const std::array<FaceNodes, 1> faces = {faceOf(ElementType::Tri6)};
    CHECK(fem::render::detail::adaptiveLevels(faces, toFloats(quarter)).face.at(0) == 8);

    // A sector of 20°: sag 1 - cos 10° = 0.0152 of the radius, the size:
    // ceil(sqrt(7.6)) = 3.
    const double a = 20.0 * std::numbers::pi / 180.0;
    const std::vector<Vec> sector = {Vec(0, 0, 0),
                                     Vec(1, 0, 0),
                                     Vec(std::cos(a), std::sin(a), 0),
                                     Vec(0.5, 0, 0),
                                     Vec(std::cos(a / 2), std::sin(a / 2), 0),
                                     Vec(0.5 * std::cos(a), 0.5 * std::sin(a), 0)};
    CHECK(fem::render::detail::adaptiveLevels(faces, toFloats(sector)).face.at(0) == 3);

    // The formula: n^2 >= sag / (2e-3 h).
    const std::array<FaceNodes, 1> quad = {faceOf(ElementType::Quad8)};
    CHECK(fem::render::detail::adaptiveLevels(quad, toFloats(unitQuad8(0.02))).face.at(0) == 3);
    CHECK(fem::render::detail::adaptiveLevels(quad, toFloats(unitQuad8(0.01))).face.at(0) == 2);
    CHECK(sagLevel(0.0) == 1);
    CHECK(sagLevel(2e-3) == 1);
    CHECK(sagLevel(2.0001e-3) == 2);
    CHECK(sagLevel(8e-3) == 2);
    CHECK(sagLevel(1.0) == 8);
}

TEST_CASE("REQ-029-14: the deformed shape takes the levels of its deformed positions",
          "[render][adaptive]")
{
    // A flat Quad8 whose middle node 4 moves by 0.1 out of the plane:
    // sag 0.1 / sqrt(2) of the size, ceil(sqrt(35.4)) = 6.
    const std::vector<Vec> flat = unitQuad8();
    std::vector<Vec> moved = flat;
    moved[4] += Vec(0, 0, 0.1);
    const std::array<FaceNodes, 1> faces = {faceOf(ElementType::Quad8)};
    const auto positions = toFloats(flat);
    const auto deformed = toFloats(moved);
    CHECK(fem::render::detail::adaptiveLevels(faces, positions).face.at(0) == 1);
    CHECK(fem::render::detail::adaptiveLevels(faces, positions, deformed).face.at(0) == 6);

    // The plane scene of a result: the deformed shape opens with the factor
    // 0.1 x 1 (the side) / 1 (the displacement), node 4 0.1 out of the
    // plane; at least level 2 without displacements.
    const auto mesh =
        fem::render::test::buildMesh(flat, {{ElementType::Quad8, {0, 1, 2, 3, 4, 5, 6, 7}}});
    std::vector<Vec> u(8, Vec::Zero());
    u[4] = Vec(0, 0, 1);
    const auto bent = fem::render::buildPlaneScene(resultOf(mesh, u));
    REQUIRE(bent->quadraticFaces().size() == 1);
    CHECK(bent->quadraticFaces()[0].level == 6);
    CHECK(bent->triangles().size() == std::size_t{3} * 2 * 36);
    const auto still = fem::render::buildPlaneScene(resultOf(mesh));
    REQUIRE(still->quadraticFaces().size() == 1);
    CHECK(still->quadraticFaces()[0].level == 2);
}

TEST_CASE("REQ-029-15: the budget lowers the flattest faces first", "[render][adaptive]")
{
    using fem::render::detail::adaptiveLevels;
    using fem::render::detail::triangleCost;
    // Ten Tri6, all curved past level 8, face f by a sag growing with f,
    // each with its own nodes; 64 triangles each.
    std::vector<FaceNodes> faces;
    std::vector<Vec> points;
    for (int f = 0; f < 10; ++f) {
        faces.push_back(faceOf(ElementType::Tri6, 6 * f));
        const double bulge = 0.5 + 0.01 * f;
        const Vec shift(3.0 * f, 0, 0);
        for (const Vec& p : {Vec(0, 0, 0), Vec(1, 0, 0), Vec(0, 1, 0), Vec(0.5, -bulge, 0),
                             Vec(0.5, 0.5, 0), Vec(0, 0.5, 0)}) {
            points.emplace_back(p + shift);
        }
    }
    const auto positions = toFloats(points);
    const auto all = adaptiveLevels(faces, positions);
    for (const std::uint8_t level : all.face) {
        CHECK(level == 8);
    }

    // 640 triangles in a budget of 300: the six flattest drop to level 1
    // (640 - 6 x 63 = 262).
    const auto levels = adaptiveLevels(faces, positions, {}, 300);
    std::size_t total = 0;
    for (std::size_t f = 0; f < faces.size(); ++f) {
        total += triangleCost(ElementType::Tri6, levels.face[f]);
        CHECK(levels.face[f] == (f < 6 ? 1 : 8));
        // The edges take the lowest level of their faces (one each here).
        CHECK(levels.edgeLevel(faces[f].nodes[3]) == levels.face[f]);
    }
    CHECK(total <= 300);
    CHECK(total == 262);

    // Equal sags: the lower index first; a quadrilateral costs 2 n^2.
    const std::array<FaceNodes, 2> twins = {faceOf(ElementType::Quad8, 0),
                                            faceOf(ElementType::Quad8, 0)};
    const auto pair = adaptiveLevels(twins, toFloats(unitQuad8(0.3)), {}, 130);
    CHECK(pair.face[0] == 1);
    CHECK(pair.face[1] == 8);
    CHECK(triangleCost(ElementType::Quad8, 8) == 128);

    // Within the budget nothing changes.
    CHECK(adaptiveLevels(faces, positions, {}, 640).face == all.face);
}

TEST_CASE("REQ-029-16: side points on a coarser edge polyline", "[render][adaptive]")
{
    using fem::render::detail::edgePoint;
    using fem::render::detail::sidePoint;
    const Vec lo(0, 0, 0);
    const Vec hi(2, 0, 0);
    const Vec mid(1, 0.5, 0);
    for (int faceLevel = 1; faceLevel <= 8; ++faceLevel) {
        for (int edgeLevel = 1; edgeLevel <= faceLevel; ++edgeLevel) {
            CAPTURE(faceLevel, edgeLevel);
            // The ends exactly, every polyline point exactly once, the
            // others on the polyline and in order.
            CHECK(sidePoint(lo, mid, hi, 0, faceLevel, edgeLevel) == lo);
            CHECK(sidePoint(lo, mid, hi, faceLevel, faceLevel, edgeLevel) == hi);
            int found = 0;
            double x = -1.0;
            for (int k = 0; k <= faceLevel; ++k) {
                const Vec p = sidePoint(lo, mid, hi, k, faceLevel, edgeLevel);
                CHECK(p.x() > x);
                x = p.x();
                for (int j = 0; j <= edgeLevel; ++j) {
                    found += p == edgePoint(lo, mid, hi, j, edgeLevel) ? 1 : 0;
                }
                // On the segment of the polyline over its x.
                const int j =
                    std::min(edgeLevel - 1, static_cast<int>(std::floor(0.5 * p.x() * edgeLevel)));
                const Vec a = edgePoint(lo, mid, hi, j, edgeLevel);
                const Vec b = edgePoint(lo, mid, hi, j + 1, edgeLevel);
                CHECK(std::abs((b - a).cross(p - a).z()) < 1e-12);
            }
            CHECK(found == edgeLevel + 1);
        }
    }
}

TEST_CASE("REQ-029-16: neighbouring faces of different levels share their side vertices",
          "[render][adaptive][mesh_scene]")
{
    const auto mesh = twoQuads();
    const auto scene = fem::render::buildMeshScene(mesh);
    REQUIRE(scene != nullptr);
    REQUIRE(scene->faceLevels().size() == 2);
    CHECK(scene->faceLevels()[0] == 8);
    CHECK(scene->faceLevels()[1] == 3);
    CHECK(scene->edgeLevel(5) == 3);
    CHECK(scene->edgeLevel(7) == 8);
    CHECK(scene->triangles(2).count == 128 + 18);

    // The polyline of the common edge from its lower node 1 to node 2.
    const auto positions = scene->nodePositions();
    std::array<Vecf, 4> polyline{};
    for (int j = 0; j <= 3; ++j) {
        polyline.at(static_cast<std::size_t>(j)) =
            fem::render::detail::edgePoint(positions[1], positions[5], positions[2], j, 3);
    }
    // Per element, the vertices of its triangles on the polyline: all within
    // rounding of it, all four polyline points bit for bit among them.
    const auto triangles = scene->triangleVertices();
    const auto elements = scene->triangleElements();
    for (int element = 0; element < 2; ++element) {
        CAPTURE(element);
        std::vector<Vecf> on;
        for (std::size_t t = 0; t < elements.size(); ++t) {
            if (elements[t] != element) {
                continue;
            }
            for (std::size_t k = 0; k < 3; ++k) {
                const Vecf& p = triangles[(3 * t) + k];
                if (toPolyline(p, polyline) < 1e-3) {
                    CHECK(toPolyline(p, polyline) < 1e-6);
                    if (std::ranges::none_of(on, [&](const Vecf& q) { return same(p, q); })) {
                        on.push_back(p);
                    }
                }
            }
        }
        CHECK(on.size() == (element == 0 ? 9U : 4U));
        for (const Vecf& point : polyline) {
            CHECK(std::ranges::any_of(on, [&](const Vecf& q) { return same(point, q); }));
        }
    }

    // The edge is drawn as that polyline.
    bool drawn = false;
    for (int e = 0; e < scene->edgeCount(); ++e) {
        if (scene->edge(e).mid != 5) {
            continue;
        }
        drawn = true;
        const fem::render::Range segments = scene->edgeSegments(e);
        REQUIRE(segments.count == 3);
        const auto lines = scene->lineVertices();
        for (std::uint32_t s = 0; s < 3; ++s) {
            CHECK(same(lines[2 * std::size_t{segments.first + s}], polyline.at(s)));
            CHECK(same(lines[(2 * std::size_t{segments.first + s}) + 1], polyline.at(s + 1)));
        }
    }
    CHECK(drawn);

    // Picking follows the same triangles: each face gives its element, the
    // common edge near its curve gives it.
    fem::render::Camera camera;
    camera.setViewportSize(kWidth, kHeight);
    camera.setProjection(fem::render::Projection::Orthographic);
    camera.setStandardView(fem::render::StandardView::Top);
    camera.fit({.min = Vec(-0.5, -0.5, 0), .max = Vec(3.5, 1.5, 0)});
    const fem::render::MeshPicker picker(scene);
    const fem::render::DisplayOptions display;
    const auto elementsOnly = only(fem::render::SelectionKind::Element);
    for (const auto& [at, element] :
         {std::pair{Vec(-0.2, 0.5, 0), 0}, std::pair{Vec(0.5, 0.5, 0), 0},
          std::pair{Vec(1.015, 0.5, 0), 0}, std::pair{Vec(2.0, 0.5, 0), 1}}) {
        const auto picked = picker.pick(camera, toPixel(camera, at), elementsOnly, display, 1);
        REQUIRE(picked.has_value());
        CHECK(picked.value_or(fem::render::PickedItem{}).index == element);
    }
    const auto edge = picker.pick(camera, toPixel(camera, Vec(1.03, 0.5, 0)),
                                  only(fem::render::SelectionKind::Edge), display, 4);
    REQUIRE(edge.has_value());
    CHECK(scene->edge(edge.value_or(fem::render::PickedItem{}).index).mid == 5);

    // A fixed level for all, as in 028.
    const auto fixed = fem::render::buildMeshScene(mesh, nullptr, {}, 4);
    CHECK(fixed->triangles(2).count == 2 * 32);
    CHECK(fixed->edgeLevel(5) == 4);
}

TEST_CASE("REQ-029-16: the result faces share their side vertices too",
          "[render][adaptive][plane_scene]")
{
    const auto mesh = twoQuads();
    const auto scene = fem::render::buildPlaneScene(resultOf(mesh));
    REQUIRE(scene->quadraticFaces().size() == 2);
    const auto faces = scene->quadraticFaces();
    CHECK(faces[0].level == 8);
    CHECK(faces[1].level == 3);
    // Side 1 of the left face (1 -> 2) and side 3 of the right one (2 -> 1).
    CHECK(faces[0].sideLevels[1] == 3);
    CHECK(faces[0].reversedSides == 0b1000);
    CHECK(faces[1].sideLevels[3] == 3);
    CHECK(faces[1].reversedSides == 0b1100);

    const Vec origin = scene->origin();
    const auto x = [&](int node) { return Vec(mesh->nodeCoordinates(node) - origin); };
    const auto vertices = scene->vertices();
    for (int j = 0; j <= 3; ++j) {
        const Vec p = fem::render::detail::edgePoint(x(1), x(5), x(2), j, 3);
        const std::array<float, 3> expected = {static_cast<float>(p.x()), static_cast<float>(p.y()),
                                               static_cast<float>(p.z())};
        for (const fem::render::QuadraticFace& face : faces) {
            const auto& sub = fem::render::detail::faceSubdivision(face.type, face.level);
            bool found = false;
            for (std::size_t v = 0; v < sub.vertexCount(); ++v) {
                found = found || vertices[face.firstVertex + v].position == expected;
            }
            CHECK(found);
        }
    }

    // The values of a linear field stay exact on the moved side vertices.
    std::vector<float> values;
    for (const fem::core::NodeIndex node : scene->corners().nodes) {
        const Vec p = mesh->nodeCoordinates(node);
        values.push_back(static_cast<float>(1.0 + p.x() + 2.0 * p.y()));
    }
    const auto shown = fem::render::vertexValues(*scene, values);
    const auto& sub = fem::render::detail::faceSubdivision(ElementType::Quad8, 8);
    for (const int v : sub.outline) {
        const auto& vertex = vertices[faces[0].firstVertex + static_cast<std::uint32_t>(v)];
        const Vec p = Vec(vertex.position[0], vertex.position[1], vertex.position[2]) + origin;
        // Isoparametric: exact also on the curved sides and on the side
        // put on the coarser polyline.
        CHECK((*shown)[faces[0].firstVertex + static_cast<std::uint32_t>(v)] ==
              Approx(1.0 + p.x() + 2.0 * p.y()).margin(1e-4));
    }
}

TEST_CASE("REQ-029-13: the Pyramid14 is drawn with its Quad9 base and cut with its centre node",
          "[render][adaptive][cut]")
{
    const auto mesh = referenceElement(ElementType::Pyramid14);
    const fem::core::MeshSurface surface = fem::core::extractSurface(*mesh);
    REQUIRE(surface.faces3d.size() == 5);
    int quads = 0;
    int triangles = 0;
    for (const fem::core::SurfaceFace& face : surface.faces3d) {
        const ElementType type = fem::core::surfaceFaceType(face);
        quads += type == ElementType::Quad9 ? 1 : 0;
        triangles += type == ElementType::Tri6 ? 1 : 0;
        if (type == ElementType::Quad9) {
            CHECK(face.midNodes.at(4) == 13); // the centre of the base
        }
    }
    CHECK(quads == 1);
    CHECK(triangles == 4);

    // Flat faces: level 1 in the mesh view; level 2 in a result.
    const auto scene = fem::render::buildMeshScene(mesh);
    CHECK(scene->triangles(3).count == 2 + 4);
    const fem::core::StaticResult result = resultOf(mesh);
    const fem::core::SolidCorners corners = fem::core::solidCorners(result);
    const auto solid = fem::render::buildSolidScene(result, corners);
    CHECK(solid->surface().quadraticFaces().size() == 5);
    CHECK(solid->surface().triangles().size() == std::size_t{3} * (8 + (4 * 4)));

    // The cut at z = 0.3: a square of side 1.4, a linear field exact, no
    // evaluated point (the centre of the base is node 13).
    const fem::render::CutPlane plane{.point = Vec(0, 0, 0.3), .normal = Vec(0, 0, 1)};
    const auto cut = fem::render::buildCutScene(result, corners, plane);
    REQUIRE(cut != nullptr);
    REQUIRE_FALSE(cut->empty());
    CHECK(cut->evaluatedPoints().empty());
    const auto vertices = cut->section().vertices();
    const auto tris = cut->section().triangles();
    double area = 0.0;
    for (std::size_t t = 0; t + 2 < tris.size(); t += 3) {
        const auto at = [&](std::uint32_t v) {
            return Vec(vertices[v].position[0], vertices[v].position[1], vertices[v].position[2]);
        };
        area += 0.5 * (at(tris[t + 1]) - at(tris[t])).cross(at(tris[t + 2]) - at(tris[t])).norm();
    }
    CHECK(area == Approx(1.96).epsilon(1e-6));
    fem::core::SolidField field;
    for (const fem::core::NodeIndex node : corners.nodes) {
        const Vec p = mesh->nodeCoordinates(node);
        field.values.push_back(static_cast<float>(1.0 + p.x() + 2.0 * p.y() - 3.0 * p.z()));
    }
    const auto values = fem::render::cutValues(*cut, field);
    REQUIRE(values->size() == vertices.size());
    for (std::size_t v = 0; v < values->size(); ++v) {
        const Vec p =
            Vec(vertices[v].position[0], vertices[v].position[1], vertices[v].position[2]) +
            cut->section().origin();
        CHECK((*values)[v] == Approx(1.0 + p.x() + 2.0 * p.y() - 3.0 * p.z()).margin(1e-5));
    }

    // A curved base (its centre node raised) is subdivided by its sag.
    std::vector<Vec> nodes;
    std::vector<fem::core::ExternalId> ids;
    for (const auto& p : fem::core::referenceNodeCoordinates(ElementType::Pyramid14)) {
        ids.push_back(static_cast<fem::core::ExternalId>(nodes.size()));
        nodes.emplace_back(p[0], p[1], p[2]);
    }
    nodes[13].z() = -0.02; // sag 0.02 of a size 2 sqrt(2): ceil(sqrt(3.54)) = 2
    const auto domed = fem::render::buildMeshScene(
        fem::render::test::buildMesh(nodes, {{ElementType::Pyramid14, ids}}));
    CHECK(domed->subdivisionLevel() == 2);
    CHECK(domed->triangles(3).count == 2 * 4 + 4);
}
