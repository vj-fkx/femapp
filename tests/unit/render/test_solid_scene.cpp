// Feature 025 (design §5.3, §5.4; REQ-025-09, 22, 24): the outer faces of
// the 3D elements of a result, the click on them, and the face picker.

#include "mesh_fixtures.hpp"

#include <fem/core/mesh_surface.hpp>
#include <fem/core/solid_element.hpp>
#include <fem/core/solid_fields.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/render/camera.hpp>
#include <fem/render/face_pick.hpp>
#include <fem/render/solid_scene.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <cmath>
#include <cstddef>
#include <optional>
#include <stdexcept>
#include <vector>

using fem::render::Camera;
using fem::render::CutPlane;
using fem::render::SolidPick;
using fem::render::Vec2;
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

// A 2 x 2 x 2 block of unit Hex8, every element with a result; the nodes
// move by (0.1 x, 0, 0).
fem::core::StaticResult hexBlock()
{
    fem::core::StaticResult result;
    result.mesh = fem::render::test::hexGrid(2);
    const auto& mesh = *result.mesh;
    result.solids.resize(static_cast<std::size_t>(mesh.elementCount()));
    for (auto& solid : result.solids) {
        solid.corners = 8;
    }
    result.displacements.resize(static_cast<std::size_t>(mesh.nodeCount()));
    for (std::size_t n = 0; n < result.displacements.size(); ++n) {
        const Vec p = mesh.nodeCoordinates(static_cast<fem::core::NodeIndex>(n));
        result.displacements[n] = Vec(0.1 * p.x(), 0, 0);
    }
    return result;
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

Vec centroid(const fem::core::Mesh& mesh, fem::core::ElementIndex element)
{
    Vec sum = Vec::Zero();
    const auto nodes = mesh.elementNodes(element);
    for (const auto node : nodes) {
        sum += mesh.nodeCoordinates(node);
    }
    return sum / static_cast<double>(nodes.size());
}

} // namespace

TEST_CASE("the solid scene has the outer faces only, a vertex per face corner", "[render][solid]")
{
    const fem::core::StaticResult result = hexBlock();
    const fem::core::SolidCorners corners = fem::core::solidCorners(result);
    REQUIRE(corners.elements.size() == 8);
    const auto scene = fem::render::buildSolidScene(result, corners);
    REQUIRE(scene != nullptr);
    REQUIRE_FALSE(scene->empty());
    const auto& surface = scene->surface();
    // 6 sides x 4 quads.
    CHECK(surface.vertices().size() == 96);
    CHECK(surface.triangles().size() == std::size_t{3} * 48);
    CHECK(surface.triangleElements().size() == 48);
    CHECK(surface.edges().size() == std::size_t{2} * 96);
    REQUIRE(scene->vertexCorners().size() == 96);

    const auto& mesh = *result.mesh;
    for (std::size_t v = 0; v < surface.vertices().size(); ++v) {
        const std::uint32_t corner = scene->vertexCorners()[v];
        REQUIRE(corner < corners.count());
        const auto node = corners.nodes[corner];
        const auto& vertex = surface.vertices()[v];
        CHECK((toVec(vertex.position) + surface.origin() - mesh.nodeCoordinates(node)).norm() <
              1e-6);
        CHECK((toVec(vertex.displacement) - result.displacements[static_cast<std::size_t>(node)])
                  .norm() < 1e-6);
        // On the outside of the block.
        const Vec p = mesh.nodeCoordinates(node);
        CHECK((p.minCoeff() == 0.0 || p.maxCoeff() == 2.0));
    }
    // Each triangle's corners belong to its element.
    for (std::size_t t = 0; t < surface.triangleElements().size(); ++t) {
        const std::uint32_t position = surface.triangleElements()[t];
        for (std::size_t k = 0; k < 3; ++k) {
            const std::uint32_t corner = scene->vertexCorners()[surface.triangles()[3 * t + k]];
            CHECK(corner >= corners.offsets[position]);
            CHECK(corner < corners.offsets[position + 1]);
        }
    }

    SECTION("the values follow the element corners")
    {
        fem::core::SolidField field;
        for (std::uint32_t c = 0; c < corners.count(); ++c) {
            field.values.push_back(static_cast<float>(c));
        }
        const auto values = fem::render::solidValues(*scene, field);
        REQUIRE(values->size() == 96);
        for (std::size_t v = 0; v < values->size(); ++v) {
            CHECK((*values)[v] == static_cast<float>(scene->vertexCorners()[v]));
        }
    }

    SECTION("only the elements with a result count")
    {
        fem::core::StaticResult half = result;
        for (std::size_t e = 0; e < half.solids.size(); ++e) {
            if (centroid(mesh, static_cast<fem::core::ElementIndex>(e)).z() > 1.0) {
                half.solids[e].corners = 0;
            }
        }
        const auto lower = fem::render::buildSolidScene(half, fem::core::solidCorners(half));
        // 4 bottom, 4 top (the inner faces now outer), 8 on the sides.
        CHECK(lower->surface().triangleElements().size() == std::size_t{2} * 16);
    }

    SECTION("without 3D results the scene is empty")
    {
        fem::core::StaticResult none = result;
        none.solids.assign(none.solids.size(), {});
        CHECK(fem::render::buildSolidScene(none, fem::core::solidCorners(none))->empty());
    }
}

TEST_CASE("a click on the solid surface gives the element and its nearest corner",
          "[render][solid]")
{
    const fem::core::StaticResult result = hexBlock();
    const auto& mesh = *result.mesh;
    const auto scene = fem::render::buildSolidScene(result, fem::core::solidCorners(result));
    const Camera camera = viewOf(fem::render::StandardView::Top, Vec(0, 0, 0), Vec(2, 2, 2));

    const SolidPick top =
        checked(fem::render::pickSolid(*scene, 0.0, camera, toPixel(camera, Vec(0.3, 1.3, 2))));
    CHECK((centroid(mesh, top.element) - Vec(0.5, 1.5, 1.5)).norm() < 1e-12);
    CHECK((mesh.nodeCoordinates(top.node) - Vec(0, 1, 2)).norm() < 1e-12);
    CHECK(mesh.elementNodes(top.element)[static_cast<std::size_t>(top.corner)] == top.node);
    CHECK((top.point - Vec(0.3, 1.3, 2)).norm() < 1e-6);

    // The deformed shape: x stretched by 1.1.
    const SolidPick moved =
        checked(fem::render::pickSolid(*scene, 1.0, camera, toPixel(camera, Vec(1.15, 0.5, 2))));
    CHECK((centroid(mesh, moved.element) - Vec(1.5, 0.5, 1.5)).norm() < 1e-12);

    // REQ-025-23: the removed side is skipped: the bottom face shows.
    const CutPlane clip{.point = Vec(0, 0, 1.5), .normal = Vec::UnitZ()};
    const SolidPick below = checked(
        fem::render::pickSolid(*scene, 0.0, camera, toPixel(camera, Vec(0.3, 1.3, 2)), clip));
    CHECK((centroid(mesh, below.element) - Vec(0.5, 1.5, 0.5)).norm() < 1e-12);
    CHECK(std::abs(below.point.z()) < 1e-6);

    CHECK_FALSE(
        fem::render::pickSolid(*scene, 0.0, camera, toPixel(camera, Vec(3, 3, 2))).has_value());
}

TEST_CASE("the face picker gives the outer face under the cursor and its triangles",
          "[render][solid]")
{
    const auto mesh = fem::render::test::hexGrid(2);
    const fem::core::MeshSurface surface = fem::core::extractSurface(*mesh);
    const Camera top = viewOf(fem::render::StandardView::Top, Vec(0, 0, 0), Vec(2, 2, 2));

    const fem::core::FaceRef face =
        checked(fem::render::pickFace(*mesh, surface, top, toPixel(top, Vec(0.5, 1.5, 2))));
    CHECK((centroid(*mesh, face.element) - Vec(0.5, 1.5, 1.5)).norm() < 1e-12);
    for (const auto node : fem::core::faceNodes(*mesh, face)) {
        CHECK(mesh->nodeCoordinates(node).z() == 2.0);
    }

    const fem::core::FaceRef side = checked(fem::render::pickFace(
        *mesh, surface, viewOf(fem::render::StandardView::Front, Vec(0, 0, 0), Vec(2, 2, 2)),
        toPixel(viewOf(fem::render::StandardView::Front, Vec(0, 0, 0), Vec(2, 2, 2)),
                Vec(1.5, 0, 0.5))));
    CHECK((centroid(*mesh, side.element) - Vec(1.5, 0.5, 0.5)).norm() < 1e-12);
    for (const auto node : fem::core::faceNodes(*mesh, side)) {
        CHECK(mesh->nodeCoordinates(node).y() == 0.0);
    }

    CHECK_FALSE(fem::render::pickFace(*mesh, surface, top, toPixel(top, Vec(3, 3, 2))).has_value());

    const std::vector<fem::core::FaceRef> faces = {face, side};
    const auto triangles = fem::render::faceTriangles(*mesh, faces);
    REQUIRE(triangles.size() == 12);
    double area = 0.0;
    for (std::size_t k = 0; k < triangles.size(); k += 3) {
        area +=
            0.5 * (triangles[k + 1] - triangles[k]).cross(triangles[k + 2] - triangles[k]).norm();
    }
    CHECK(std::abs(area - 2.0) < 1e-12);
    for (std::size_t k = 0; k < 6; ++k) {
        CHECK(triangles[k].z() == 2.0);
    }
}
