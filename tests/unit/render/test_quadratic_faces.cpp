// Feature 028 (design §5.6; REQ-028-20, 21, 23): the faces of quadratic
// elements drawn subdivided in the mesh, plane, solid and cut scenes, and the
// clicks on them.

#include "detail/quadratic_faces.hpp"
#include "mesh_fixtures.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/core/plane_fields.hpp>
#include <fem/core/solid_fields.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/render/camera.hpp>
#include <fem/render/cut_scene.hpp>
#include <fem/render/face_pick.hpp>
#include <fem/render/mesh_picker.hpp>
#include <fem/render/mesh_scene.hpp>
#include <fem/render/plane_scene.hpp>
#include <fem/render/solid_scene.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <vector>

using Catch::Approx;
using fem::core::ElementType;
using fem::render::Camera;
using fem::render::CutPlane;
using fem::render::Vec2;
using fem::render::detail::faceSubdivision;
using fem::render::detail::FaceSubdivision;
using Vec = Eigen::Vector3d;

namespace {

constexpr int kWidth = 800;
constexpr int kHeight = 600;

template <typename T>
const T& checked(const std::optional<T>& value)
{
    if (!value.has_value()) {
        throw std::logic_error("the optional is empty");
    }
    return *value;
}

Vec toVec(const std::array<float, 3>& v)
{
    return {v[0], v[1], v[2]};
}

// One element of `type` whose nodes are those of Gmsh's reference element,
// scaled by `scale`; node k has index k.
std::shared_ptr<const fem::core::Mesh> referenceElement(ElementType type, double scale = 1.0)
{
    std::vector<Vec> nodes;
    std::vector<fem::core::ExternalId> ids;
    for (const auto& p : fem::core::referenceNodeCoordinates(type)) {
        ids.push_back(static_cast<fem::core::ExternalId>(nodes.size()));
        nodes.emplace_back(scale * p[0], scale * p[1], scale * p[2]);
    }
    return fem::render::test::buildMesh(nodes, {{type, ids}});
}

// Every element with values at all its nodes; displacement `u(x)` per node.
template <typename Displacement>
fem::core::StaticResult resultOf(std::shared_ptr<const fem::core::Mesh> mesh, const Displacement& u)
{
    fem::core::StaticResult result;
    result.mesh = std::move(mesh);
    for (fem::core::ElementIndex e = 0; e < result.mesh->elementCount(); ++e) {
        const auto& info = fem::core::elementTypeInfo(result.mesh->elementType(e));
        const auto nodes = static_cast<std::uint32_t>(info.nodeCount);
        result.solids.appendElement(info.dimension == 3 ? nodes : 0U);
        result.planes.appendElement(info.dimension == 2 ? nodes : 0U);
    }
    result.displacements.resize(static_cast<std::size_t>(result.mesh->nodeCount()));
    for (std::size_t n = 0; n < result.displacements.size(); ++n) {
        result.displacements[n] =
            u(result.mesh->nodeCoordinates(static_cast<fem::core::NodeIndex>(n)));
    }
    return result;
}

fem::core::StaticResult resultOf(std::shared_ptr<const fem::core::Mesh> mesh)
{
    return resultOf(std::move(mesh), [](const Vec&) { return Vec::Zero().eval(); });
}

// A linear field, exact on every quadratic element.
double linear(const Vec& p)
{
    return 1.0 + p.x() + 2.0 * p.y() - 3.0 * p.z();
}

// Per corner of `corners`, linear() at its node.
std::vector<float> linearValues(const fem::core::Mesh& mesh,
                                std::span<const fem::core::NodeIndex> nodes)
{
    std::vector<float> values;
    for (const fem::core::NodeIndex node : nodes) {
        values.push_back(static_cast<float>(linear(mesh.nodeCoordinates(node))));
    }
    return values;
}

Camera viewOf(fem::render::StandardView view, const Vec& min, const Vec& max)
{
    Camera camera;
    camera.setViewportSize(kWidth, kHeight);
    camera.setProjection(fem::render::Projection::Orthographic);
    camera.setStandardView(view);
    camera.fit({.min = min, .max = max});
    return camera;
}

Vec2 toPixel(const Camera& camera, const Vec& world)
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

double signedArea(const FaceSubdivision& sub, const std::array<int, 3>& t)
{
    const Eigen::Vector2d a = sub.xi[static_cast<std::size_t>(t[0])];
    const Eigen::Vector2d b = sub.xi[static_cast<std::size_t>(t[1])];
    const Eigen::Vector2d c = sub.xi[static_cast<std::size_t>(t[2])];
    const Eigen::Vector2d ab = b - a;
    const Eigen::Vector2d ac = c - a;
    return 0.5 * (ab.x() * ac.y() - ab.y() * ac.x());
}

} // namespace

TEST_CASE("REQ-028-20: the subdivision tables of the quadratic faces", "[render][quadratic]")
{
    struct Expected
    {
        ElementType type;
        int level;
        std::size_t vertices;
        std::size_t triangles;
        std::size_t outline;
        double area;
    };
    for (const Expected& e : {Expected{.type = ElementType::Tri6,
                                       .level = 2,
                                       .vertices = 6,
                                       .triangles = 4,
                                       .outline = 6,
                                       .area = 0.5},
                              Expected{.type = ElementType::Tri6,
                                       .level = 4,
                                       .vertices = 15,
                                       .triangles = 16,
                                       .outline = 12,
                                       .area = 0.5},
                              Expected{.type = ElementType::Quad8,
                                       .level = 2,
                                       .vertices = 9,
                                       .triangles = 8,
                                       .outline = 8,
                                       .area = 4.0},
                              Expected{.type = ElementType::Quad8,
                                       .level = 4,
                                       .vertices = 25,
                                       .triangles = 32,
                                       .outline = 16,
                                       .area = 4.0},
                              Expected{.type = ElementType::Quad9,
                                       .level = 2,
                                       .vertices = 9,
                                       .triangles = 8,
                                       .outline = 8,
                                       .area = 4.0},
                              Expected{.type = ElementType::Quad9,
                                       .level = 4,
                                       .vertices = 25,
                                       .triangles = 32,
                                       .outline = 16,
                                       .area = 4.0}}) {
        const FaceSubdivision& sub = faceSubdivision(e.type, e.level);
        CHECK(sub.type == e.type);
        CHECK(sub.level == e.level);
        CHECK(sub.vertexCount() == e.vertices);
        CHECK(sub.triangles.size() == e.triangles);
        CHECK(sub.outline.size() == e.outline);
        // The triangles cover the reference face, all turning the same way.
        double area = 0.0;
        for (const auto& t : sub.triangles) {
            CHECK(signedArea(sub, t) > 0.0);
            area += signedArea(sub, t);
        }
        CHECK(area == Approx(e.area));
        // Every node is a sub-vertex, with N_i = delta there; the weights
        // sum to one everywhere.
        const auto reference = fem::core::referenceNodeCoordinates(e.type);
        for (std::size_t node = 0; node < reference.size(); ++node) {
            const int v = sub.nodeVertices.at(node);
            REQUIRE(v >= 0);
            CHECK(sub.vertexNodes.at(static_cast<std::size_t>(v)) == static_cast<int>(node));
            CHECK(sub.xi.at(static_cast<std::size_t>(v)).x() == Approx(reference[node][0]));
            CHECK(sub.xi.at(static_cast<std::size_t>(v)).y() == Approx(reference[node][1]));
            const auto w = sub.weightsOf(static_cast<std::size_t>(v));
            for (std::size_t i = 0; i < w.size(); ++i) {
                CHECK(w[i] == (i == node ? 1.0 : 0.0));
            }
        }
        for (std::size_t v = 0; v < sub.vertexCount(); ++v) {
            double sum = 0.0;
            for (const double w : sub.weightsOf(v)) {
                sum += w;
            }
            CHECK(sum == Approx(1.0));
        }
        // The outline starts at vertex 0 and passes the other vertices
        // after `level` steps each.
        const std::size_t sides = e.outline / static_cast<std::size_t>(e.level);
        for (std::size_t k = 0; k < sides; ++k) {
            CHECK(sub.outline.at(k * static_cast<std::size_t>(e.level)) == sub.nodeVertices.at(k));
        }
    }
    // Level 2: exactly the nodes, and the centre of a Quad8 (no node).
    const FaceSubdivision& quad8 = faceSubdivision(ElementType::Quad8, 2);
    int centre = -1;
    for (std::size_t v = 0; v < quad8.vertexCount(); ++v) {
        if (quad8.vertexNodes[v] < 0) {
            CHECK(centre == -1);
            centre = static_cast<int>(v);
        }
    }
    REQUIRE(centre >= 0);
    CHECK(quad8.xi[static_cast<std::size_t>(centre)].norm() == Approx(0.0).margin(1e-15));
}

TEST_CASE("REQ-029-14: the subdivision tables at every level from 1 to 8", "[render][quadratic]")
{
    for (const ElementType type : {ElementType::Tri6, ElementType::Quad8, ElementType::Quad9}) {
        const bool triangle = type == ElementType::Tri6;
        const std::size_t sides = triangle ? 3 : 4;
        for (int level = 1; level <= 8; ++level) {
            CAPTURE(fem::core::elementTypeInfo(type).name, level);
            const FaceSubdivision& sub = faceSubdivision(type, level);
            const auto n = static_cast<std::size_t>(level);
            CHECK(sub.level == level);
            CHECK(sub.vertexCount() == (triangle ? (n + 1) * (n + 2) / 2 : (n + 1) * (n + 1)));
            CHECK(sub.vertexCount() <= fem::render::detail::kMaxSubVertices);
            CHECK(sub.triangles.size() == (triangle ? n * n : 2 * n * n));
            CHECK(sub.outline.size() == sides * n);
            double area = 0.0;
            for (const auto& t : sub.triangles) {
                CHECK(signedArea(sub, t) > 0.0);
                area += signedArea(sub, t);
            }
            CHECK(area == Approx(triangle ? 0.5 : 4.0));
            // The vertices of the face are sub-vertices with N_i = delta.
            for (std::size_t k = 0; k < sides; ++k) {
                CHECK(sub.outline.at(k * n) == sub.nodeVertices.at(k));
                const auto w = sub.weightsOf(static_cast<std::size_t>(sub.nodeVertices.at(k)));
                for (std::size_t i = 0; i < w.size(); ++i) {
                    CHECK(w[i] == (i == k ? 1.0 : 0.0));
                }
            }
            // Level 1: only the vertices (a Quad8 split along 0-2).
            if (level == 1) {
                CHECK(sub.nodeVertices.at(sides) == -1);
            }
        }
    }
    // Out of range: clamped.
    CHECK(faceSubdivision(ElementType::Quad8, 0).level == 1);
    CHECK(faceSubdivision(ElementType::Quad8, 12).level == 8);
}

TEST_CASE("REQ-028-23: the level of the subdivision follows the number of quadratic faces",
          "[render][quadratic]")
{
    using fem::render::detail::kMaxFineQuadraticFaces;
    using fem::render::detail::subdivisionLevel;
    CHECK(subdivisionLevel(0) == 4);
    CHECK(subdivisionLevel(1000) == 4);
    CHECK(subdivisionLevel(kMaxFineQuadraticFaces) == 4);
    CHECK(subdivisionLevel(kMaxFineQuadraticFaces + 1) == 2);
    CHECK(subdivisionLevel(10'000'000) == 2);
}

TEST_CASE("REQ-028-20: the outer faces of quadratic elements carry their middle nodes",
          "[render][quadratic][mesh_surface]")
{
    // A Hex27: six Quad9 faces.
    const auto mesh = referenceElement(ElementType::Hex27);
    const fem::core::MeshSurface surface = fem::core::extractSurface(*mesh);
    REQUIRE(surface.faces3d.size() == 6);
    for (const fem::core::SurfaceFace& face : surface.faces3d) {
        CHECK(fem::core::surfaceFaceType(face) == ElementType::Quad9);
        // Each middle node halfway between its side's vertices, the centre
        // at the middle of the face.
        Vec centre = Vec::Zero();
        for (std::size_t k = 0; k < 4; ++k) {
            const Vec a = mesh->nodeCoordinates(face.nodes.at(k));
            const Vec b = mesh->nodeCoordinates(face.nodes.at((k + 1) % 4));
            CHECK((mesh->nodeCoordinates(face.midNodes.at(k)) - 0.5 * (a + b)).norm() < 1e-12);
            centre += 0.25 * a;
        }
        CHECK((mesh->nodeCoordinates(face.midNodes.at(4)) - centre).norm() < 1e-12);
    }
    for (const fem::core::SurfaceEdge& edge : surface.edges3d) {
        REQUIRE(edge.mid >= 0);
        const Vec mid = 0.5 * (mesh->nodeCoordinates(edge.a) + mesh->nodeCoordinates(edge.b));
        CHECK((mesh->nodeCoordinates(edge.mid) - mid).norm() < 1e-12);
    }

    // Every quadratic 3D type: the faces in the order of their face type.
    for (const ElementType type :
         {ElementType::Tet10, ElementType::Hex20, ElementType::Hex27, ElementType::Wedge15,
          ElementType::Wedge18, ElementType::Pyramid13, ElementType::Pyramid14}) {
        const auto one = referenceElement(type);
        const fem::core::MeshSurface s = fem::core::extractSurface(*one);
        const auto family = fem::core::elementTypeInfo(type).family;
        REQUIRE(s.faces3d.size() == fem::core::elementFaces(family).size());
        for (const fem::core::SurfaceFace& face : s.faces3d) {
            CHECK(face.midCount >= face.nodeCount);
            CHECK(fem::core::localFaceNodes(type, face.face).size() ==
                  static_cast<std::size_t>(face.nodeCount + face.midCount));
        }
    }
    // The linear types are unchanged.
    const fem::core::MeshSurface linear =
        fem::core::extractSurface(*referenceElement(ElementType::Hex8));
    for (const fem::core::SurfaceFace& face : linear.faces3d) {
        CHECK(face.midCount == 0);
        CHECK(fem::core::surfaceFaceType(face) == ElementType::Quad4);
    }
    for (const fem::core::SurfaceEdge& edge : linear.edges3d) {
        CHECK(edge.mid == -1);
    }
}

TEST_CASE("REQ-028-20: a quadratic mesh is drawn subdivided, its edges curved",
          "[render][quadratic][mesh_scene]")
{
    SECTION("a Quad8 with a middle node moved off its side")
    {
        // Side 0-1 from (0, 0) to (2, 0), its middle node moved to (1, 0.4).
        const auto mesh =
            fem::render::test::buildMesh({Vec(0, 0, 0), Vec(2, 0, 0), Vec(2, 2, 0), Vec(0, 2, 0),
                                          Vec(1, 0.4, 0), Vec(2, 1, 0), Vec(1, 2, 0), Vec(0, 1, 0)},
                                         {{ElementType::Quad8, {0, 1, 2, 3, 4, 5, 6, 7}}});
        // 029: the fixed level 4 of 028 on request.
        const auto scene = fem::render::buildMeshScene(mesh, nullptr, {}, 4);
        REQUIRE(scene != nullptr);
        CHECK(scene->subdivisionLevel() == 4);
        CHECK(scene->triangles(2).count == 32);
        CHECK(scene->triangleVertices().size() == std::size_t{3} * 32);
        REQUIRE(scene->edgeCount() == 4);
        CHECK(scene->lines(fem::render::LineSet::Edges2d).count == 16);
        const Eigen::Vector3f origin = scene->origin().cast<float>();
        bool found = false;
        for (int e = 0; e < scene->edgeCount(); ++e) {
            const fem::render::Range segments = scene->edgeSegments(e);
            REQUIRE(segments.count == 4);
            if (scene->edge(e).mid != 4) {
                continue;
            }
            found = true;
            // The curve through the three nodes: y = 0.4 (1 - t^2).
            const auto vertices = scene->lineVertices();
            for (std::uint32_t s = segments.first; s < segments.first + segments.count; ++s) {
                for (std::size_t k = 0; k < 2; ++k) {
                    const Eigen::Vector3f p = vertices[2 * std::size_t{s} + k] + origin;
                    const double t = static_cast<double>(p.x()) - 1.0;
                    CHECK(p.y() == Approx(0.4 * (1.0 - t * t)).margin(1e-6));
                }
            }
            const Eigen::Vector3f middle = vertices[2 * std::size_t{segments.first} + 3] + origin;
            CHECK(middle.y() == Approx(0.4F));
            const Eigen::Vector3f quarter = vertices[2 * std::size_t{segments.first} + 1] + origin;
            CHECK(quarter.y() == Approx(0.3F));
        }
        CHECK(found);
        // REQ-029-14: by its curvature (sag 0.4 of a size 2 sqrt(2)), level 8.
        const auto adaptive = fem::render::buildMeshScene(mesh);
        CHECK(adaptive->subdivisionLevel() == 8);
        CHECK(adaptive->triangles(2).count == 128);
        CHECK(adaptive->lines(fem::render::LineSet::Edges2d).count == 4 * 8);
    }

    SECTION("a Tet10: four Tri6 faces, six edges, all mapped back")
    {
        // 029: flat faces with the middle nodes on the chords, level 1.
        const auto mesh = referenceElement(ElementType::Tet10, 2.0);
        const auto scene = fem::render::buildMeshScene(mesh);
        REQUIRE(scene != nullptr);
        CHECK(scene->triangles(3).count == 4);
        CHECK(scene->lines(fem::render::LineSet::Edges3d).count == 6);
        for (const std::uint32_t face : scene->triangleFaces()) {
            CHECK(face < 4);
        }
        for (const auto element : scene->triangleElements()) {
            CHECK(element == 0);
        }
        // The nodes shown: all ten (REQ-004-34).
        CHECK(scene->surfaceNodes(3).size() == 10);

        // A click on a face gives it, and the element; a click near a
        // middle node gives that node.
        const Camera camera = viewOf(fem::render::StandardView::Bottom, Vec(0, 0, 0), Vec(2, 2, 2));
        const fem::render::MeshPicker picker(scene);
        const fem::render::SelectionFilter faces = only(fem::render::SelectionKind::Face);
        const fem::render::DisplayOptions display;
        const auto face = picker.pick(camera, toPixel(camera, Vec(0.5, 0.4, 0)), faces, display, 4);
        REQUIRE(face.has_value());
        CHECK(checked(face).kind == fem::render::SelectionKind::Face);
        const auto& picked =
            scene->surface().faces3d.at(static_cast<std::size_t>(checked(face).index));
        CHECK(picked.face == 0); // the face z = 0

        const fem::render::SelectionFilter elements = only(fem::render::SelectionKind::Element);
        const auto element =
            picker.pick(camera, toPixel(camera, Vec(0.5, 0.4, 0)), elements, display, 4);
        REQUIRE(element.has_value());
        CHECK(checked(element).index == 0);

        const fem::render::SelectionFilter nodes = only(fem::render::SelectionKind::Node);
        const auto node =
            picker.pick(camera, toPixel(camera, Vec(1.0, 0.02, 0)), nodes, display, 6);
        REQUIRE(node.has_value());
        CHECK(checked(node).index == 4); // the middle of 0-1

        const fem::render::SelectionFilter edges = only(fem::render::SelectionKind::Edge);
        const auto edge = picker.pick(camera, toPixel(camera, Vec(0.5, 0.0, 0)), edges, display, 4);
        REQUIRE(edge.has_value());
        const auto& picked2 = scene->edge(checked(edge).index);
        CHECK(picked2.mid == 4);

        // The face picker of 025 on the subdivided faces.
        const auto ref = fem::render::pickFace(*mesh, scene->surface(), camera,
                                               toPixel(camera, Vec(0.5, 0.4, 0)));
        REQUIRE(ref.has_value());
        CHECK(checked(ref).face == 0);
        const std::array<fem::core::FaceRef, 1> one = {checked(ref)};
        CHECK(fem::render::faceTriangles(*mesh, one).size() == std::size_t{3});
    }
}

TEST_CASE("REQ-028-20: a quadratic 2D element shows its nodes' values and deformed shape",
          "[render][quadratic][plane_scene]")
{
    // A Quad8 and a Tri6 sharing the side 1-2 (middle node 5).
    const auto mesh = fem::render::test::buildMesh(
        {Vec(0, 0, 0), Vec(2, 0, 0), Vec(2, 2, 0), Vec(0, 2, 0), Vec(1, 0, 0), Vec(2, 1, 0),
         Vec(1, 2, 0), Vec(0, 1, 0), Vec(4, 1, 0), Vec(3, 0.5, 0), Vec(3, 1.5, 0)},
        {{ElementType::Quad8, {0, 1, 2, 3, 4, 5, 6, 7}}, {ElementType::Tri6, {1, 8, 2, 9, 10, 5}}});
    // Only the middle node 4 moves, by (0, 1, 0).
    fem::core::StaticResult result = resultOf(mesh);
    result.displacements[4] = Vec(0, 1, 0);

    const auto scene = fem::render::buildPlaneScene(result, 2);
    REQUIRE(scene != nullptr);
    CHECK(scene->triangles().size() == std::size_t{3} * (8 + 4));
    CHECK(scene->vertices().size() == 9 + 6);
    CHECK(scene->edges().size() == std::size_t{2} * (8 + 6));
    REQUIRE(scene->quadraticFaces().size() == 2);
    const auto fine = fem::render::buildPlaneScene(result, 4);
    CHECK(fine->triangles().size() == std::size_t{3} * (32 + 16));

    // The values at the nodes are the corners' values.
    const fem::core::PlaneCorners& corners = scene->corners();
    REQUIRE(corners.count() == 14);
    fem::core::PlaneField field;
    for (std::uint32_t c = 0; c < corners.count(); ++c) {
        field.values.push_back(static_cast<float>(c));
    }
    const auto values = fem::render::planeValues(*scene, field);
    REQUIRE(values->size() == scene->vertices().size());
    REQUIRE(scene->cornerVertices().size() == corners.count());
    for (std::uint32_t c = 0; c < corners.count(); ++c) {
        const std::uint32_t v = scene->cornerVertices()[c];
        CHECK((*values)[v] == static_cast<float>(c));
        CHECK(scene->vertexCorners()[v] == c);
        const Vec at = toVec(scene->vertices()[v].position) + scene->origin();
        CHECK((at - mesh->nodeCoordinates(corners.nodes[c])).norm() < 1e-6);
    }
    // A linear field is exact everywhere on the fine scene.
    const auto fineValues =
        fem::render::vertexValues(*fine, linearValues(*mesh, fine->corners().nodes));
    for (std::size_t v = 0; v < fine->vertices().size(); ++v) {
        const Vec at = toVec(fine->vertices()[v].position) + fine->origin();
        CHECK((*fineValues)[v] == Approx(linear(at)).margin(1e-5));
    }

    // The deformed shape: the centre of the Quad8 (no node) moves by
    // N_4(0, 0) = 1/2 of node 4's displacement.
    const auto faces = scene->quadraticFaces();
    const auto& quad = faces[0].type == ElementType::Quad8 ? faces[0] : faces[1];
    REQUIRE(quad.type == ElementType::Quad8);
    const FaceSubdivision& sub = faceSubdivision(ElementType::Quad8, 2);
    for (std::size_t v = 0; v < sub.vertexCount(); ++v) {
        const auto& vertex = scene->vertices()[quad.firstVertex + v];
        if (sub.vertexNodes[v] < 0) {
            CHECK(toVec(vertex.displacement).isApprox(Vec(0, 0.5, 0)));
            CHECK((toVec(vertex.position) + scene->origin()).isApprox(Vec(1, 1, 0)));
            CHECK(scene->vertexCorners()[quad.firstVertex + v] == fem::render::kNoCorner);
        }
    }

    // A click on the Quad8 near its middle node 6 (1, 2): the element, its
    // local coordinates and that node.
    Camera camera;
    camera.setViewportSize(kWidth, kHeight);
    camera.setProjection(fem::render::Projection::Orthographic);
    camera.setStandardView(fem::render::StandardView::Top);
    camera.fit({.min = Vec(-1, -1, 0), .max = Vec(5, 3, 0)});
    const auto pick = fem::render::pickPlane(*fine, 0.0, camera, toPixel(camera, Vec(1.1, 1.9, 0)));
    REQUIRE(pick.has_value());
    CHECK(mesh->elementType(checked(pick).element) == ElementType::Quad8);
    CHECK(checked(pick).node == 6);
    CHECK(checked(pick).corner == 6);
    CHECK(checked(pick).xi.x() == Approx(0.1).margin(1e-6));
    CHECK(checked(pick).xi.y() == Approx(0.9).margin(1e-6));
    const auto onTri =
        fem::render::pickPlane(*fine, 0.0, camera, toPixel(camera, Vec(3.0, 0.6, 0)));
    REQUIRE(onTri.has_value());
    CHECK(mesh->elementType(checked(onTri).element) == ElementType::Tri6);
    CHECK(checked(onTri).node == 9);
}

TEST_CASE("REQ-028-20: the outer faces of quadratic solids subdivided, values from the nodes",
          "[render][quadratic][solid]")
{
    const auto mesh = referenceElement(ElementType::Tet10, 2.0);
    const fem::core::StaticResult result =
        resultOf(mesh, [](const Vec& p) { return Vec(0.0, 0.0, 0.1 * p.x() * p.x()); });
    const fem::core::SolidCorners corners = fem::core::solidCorners(result);
    REQUIRE(corners.count() == 10);

    const auto coarse = fem::render::buildSolidScene(result, corners, 2);
    CHECK(coarse->surface().triangles().size() == std::size_t{3} * 4 * 4);
    CHECK(coarse->surface().vertices().size() == std::size_t{4} * 6);
    // Level 2: every sub-vertex is a node.
    for (const std::uint32_t corner : coarse->vertexCorners()) {
        CHECK(corner < 10);
    }

    const auto scene = fem::render::buildSolidScene(result, corners, 4);
    const auto& surface = scene->surface();
    CHECK(surface.triangles().size() == std::size_t{3} * 4 * 16);
    CHECK(surface.vertices().size() == std::size_t{4} * 15);
    CHECK(surface.edges().size() == std::size_t{2} * 4 * 12);
    CHECK(surface.triangleElements().size() == 64);

    // A linear field: exact at every sub-vertex; the nodes show their own.
    fem::core::SolidField field;
    field.values = linearValues(*mesh, corners.nodes);
    const auto values = fem::render::solidValues(*scene, field);
    REQUIRE(values->size() == surface.vertices().size());
    for (std::size_t v = 0; v < values->size(); ++v) {
        const auto& vertex = surface.vertices()[v];
        const Vec at = toVec(vertex.position) + surface.origin();
        CHECK((*values)[v] == Approx(linear(at)).margin(1e-5));
        // The deformed shape: the quadratic displacement of the nodes, exact
        // along the quadratic faces.
        CHECK(vertex.displacement[2] == Approx(0.1 * at.x() * at.x()).margin(1e-6));
        const std::uint32_t corner = scene->vertexCorners()[v];
        if (corner != fem::render::kNoCorner) {
            CHECK((*values)[v] == field.values[corner]);
        }
    }

    // A click near the middle node of 0-1 (node 4 at (1, 0, 0)) from below.
    const Camera camera = viewOf(fem::render::StandardView::Bottom, Vec(0, 0, 0), Vec(2, 2, 2));
    const auto pick =
        fem::render::pickSolid(*scene, 0.0, camera, toPixel(camera, Vec(1.0, 0.1, 0)));
    REQUIRE(pick.has_value());
    CHECK(checked(pick).element == 0);
    CHECK(checked(pick).node == 4);
    CHECK(checked(pick).corner == 4);

    SECTION("a Hex20: six Quad8 faces")
    {
        const auto hex = referenceElement(ElementType::Hex20);
        const fem::core::StaticResult r = resultOf(hex);
        const auto s = fem::render::buildSolidScene(r, fem::core::solidCorners(r), 2);
        CHECK(s->surface().triangles().size() == std::size_t{3} * 6 * 8);
        CHECK(s->surface().vertices().size() == std::size_t{6} * 9);
        CHECK(s->surface().quadraticFaces().size() == 6);
    }
}

namespace {

double sectionArea(const fem::render::PlaneScene& section)
{
    const auto vertices = section.vertices();
    const auto triangles = section.triangles();
    double area = 0.0;
    for (std::size_t t = 0; t + 2 < triangles.size(); t += 3) {
        const Vec a = toVec(vertices[triangles[t]].position);
        const Vec b = toVec(vertices[triangles[t + 1]].position);
        const Vec c = toVec(vertices[triangles[t + 2]].position);
        area += 0.5 * (b - a).cross(c - a).norm();
    }
    return area;
}

} // namespace

TEST_CASE("REQ-028-20: the cut splits quadratic elements into linear ones",
          "[render][quadratic][cut]")
{
    struct Case
    {
        ElementType type = ElementType::Tet10;
        CutPlane plane;
        double area = 0.0; // of the section of the reference element
    };
    const std::array cases = {
        // The reference tetrahedron at x = 0.25: a triangle of legs 0.75.
        Case{.type = ElementType::Tet10,
             .plane = {.point = Vec(0.25, 0, 0), .normal = Vec(1, 0, 0)},
             .area = 0.5 * 0.75 * 0.75},
        Case{.type = ElementType::Hex20,
             .plane = {.point = Vec(0.3, 0, 0), .normal = Vec(1, 0, 0)},
             .area = 4.0},
        Case{.type = ElementType::Hex27,
             .plane = {.point = Vec(0, -0.2, 0), .normal = Vec(0, 1, 0)},
             .area = 4.0},
        Case{.type = ElementType::Wedge15,
             .plane = {.point = Vec(0, 0, 0.25), .normal = Vec(0, 0, 1)},
             .area = 0.5},
        Case{.type = ElementType::Wedge18,
             .plane = {.point = Vec(0, 0, -0.6), .normal = Vec(0, 0, 1)},
             .area = 0.5},
        // The reference pyramid at z = 0.3: a square of side 1.4.
        Case{.type = ElementType::Pyramid13,
             .plane = {.point = Vec(0, 0, 0.3), .normal = Vec(0, 0, 1)},
             .area = 1.96},
        // REQ-029-13: the Pyramid14 with its base centre node.
        Case{.type = ElementType::Pyramid14,
             .plane = {.point = Vec(0, 0, 0.3), .normal = Vec(0, 0, 1)},
             .area = 1.96},
    };
    for (const Case& c : cases) {
        CAPTURE(fem::core::elementTypeInfo(c.type).name);
        const auto mesh = referenceElement(c.type);
        const fem::core::StaticResult result = resultOf(mesh);
        const fem::core::SolidCorners corners = fem::core::solidCorners(result);
        const auto cut = fem::render::buildCutScene(result, corners, c.plane);
        REQUIRE(cut != nullptr);
        REQUIRE_FALSE(cut->empty());
        CHECK(sectionArea(cut->section()) == Approx(c.area).epsilon(1e-6));

        // A linear field is exact on the section, evaluated points too.
        fem::core::SolidField field;
        field.values = linearValues(*mesh, corners.nodes);
        const auto values = fem::render::cutValues(*cut, field);
        REQUIRE(values->size() == cut->section().vertices().size());
        for (std::size_t v = 0; v < values->size(); ++v) {
            const Vec at = toVec(cut->section().vertices()[v].position) + cut->section().origin();
            CHECK(std::abs((at - c.plane.point).dot(c.plane.normal)) < 1e-6);
            CHECK((*values)[v] == Approx(linear(at)).margin(1e-5));
        }
        // Hex20, Wedge15 and Pyramid13 need points their nodes lack.
        const bool evaluated = c.type == ElementType::Hex20 || c.type == ElementType::Wedge15 ||
                               c.type == ElementType::Pyramid13;
        CHECK(cut->evaluatedPoints().empty() != evaluated);
    }

    SECTION("a click on the section gives the element and its nearest node")
    {
        const auto mesh = referenceElement(ElementType::Tet10, 2.0);
        const fem::core::StaticResult result = resultOf(mesh);
        const auto cut =
            fem::render::buildCutScene(result, fem::core::solidCorners(result),
                                       {.point = Vec(0, 0, 0.1), .normal = Vec(0, 0, 1)});
        const Camera camera = viewOf(fem::render::StandardView::Top, Vec(0, 0, 0), Vec(2, 2, 2));
        // Near the middle node of 0-1, (1, 0, 0) below the section.
        const auto pick =
            fem::render::pickCut(*cut, 0.0, camera, toPixel(camera, Vec(1.0, 0.05, 0.1)));
        REQUIRE(pick.has_value());
        CHECK(checked(pick).element == 0);
        CHECK(checked(pick).node == 4);
    }
}
