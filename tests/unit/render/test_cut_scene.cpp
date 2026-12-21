// Feature 025 (design §5.4, ADR 0024; REQ-025-23, 24): the section of the 3D
// elements by a cut plane, its values and the click on it.

#include "mesh_fixtures.hpp"

#include <fem/core/solid_element.hpp>
#include <fem/core/solid_fields.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/render/camera.hpp>
#include <fem/render/cut_scene.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

using fem::core::ElementType;
using fem::render::Camera;
using fem::render::CutPlane;
using fem::render::CutScene;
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

// Every 3D element with a result; no displacements.
fem::core::StaticResult resultOf(std::shared_ptr<const fem::core::Mesh> mesh)
{
    fem::core::StaticResult result;
    result.mesh = std::move(mesh);
    result.solids.resize(static_cast<std::size_t>(result.mesh->elementCount()));
    for (fem::core::ElementIndex e = 0; e < result.mesh->elementCount(); ++e) {
        const auto& info = fem::core::elementTypeInfo(result.mesh->elementType(e));
        if (info.dimension == 3) {
            result.solids[static_cast<std::size_t>(e)].corners =
                static_cast<std::uint8_t>(info.vertexCount);
        }
    }
    result.displacements.assign(static_cast<std::size_t>(result.mesh->nodeCount()), Vec::Zero());
    return result;
}

double sectionArea(const CutScene& cut)
{
    const auto& section = cut.section();
    double area = 0.0;
    for (std::size_t t = 0; t + 2 < section.triangles().size(); t += 3) {
        const Vec a = toVec(section.vertices()[section.triangles()[t]].position);
        const Vec b = toVec(section.vertices()[section.triangles()[t + 1]].position);
        const Vec c = toVec(section.vertices()[section.triangles()[t + 2]].position);
        area += 0.5 * (b - a).cross(c - a).norm();
    }
    return area;
}

// A linear field per corner reproduced at every section vertex, which lies
// on the plane.
void checkLinearField(const fem::core::StaticResult& result, const fem::core::SolidCorners& corners,
                      const CutScene& cut)
{
    const auto f = [](const Vec& p) { return 2.0 * p.x() + 3.0 * p.y() - p.z() + 1.0; };
    fem::core::SolidField field;
    for (const auto node : corners.nodes) {
        field.values.push_back(static_cast<float>(f(result.mesh->nodeCoordinates(node))));
    }
    const auto values = fem::render::cutValues(cut, field);
    const auto& section = cut.section();
    REQUIRE(values->size() == section.vertices().size());
    REQUIRE(cut.corners().size() == section.vertices().size());
    REQUIRE(cut.weights().size() == section.vertices().size());
    for (std::size_t v = 0; v < values->size(); ++v) {
        const Vec p = toVec(section.vertices()[v].position) + section.origin();
        CHECK(std::abs((*values)[v] - f(p)) < 1e-4);
        CHECK(std::abs((p - cut.plane().point).dot(cut.plane().normal)) < 1e-5);
    }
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

TEST_CASE("the cut of a unit cube has the area of the cube's section", "[render][solid][cut]")
{
    const auto result = resultOf(fem::render::test::hexGrid(1));
    const auto corners = fem::core::solidCorners(result);
    const CutPlane plane{.point = Vec(0.5, 0, 0), .normal = Vec::UnitX()};
    const auto cut = fem::render::buildCutScene(result, corners, plane);
    REQUIRE(cut != nullptr);
    REQUIRE_FALSE(cut->empty());
    CHECK(std::abs(sectionArea(*cut) - 1.0) < 1e-6);
    CHECK(cut->plane() == plane);
    // The outline: the square, 4 sides, perhaps split.
    CHECK(cut->section().edges().size() >= 8);
    checkLinearField(result, corners, *cut);

    SECTION("an oblique plane gives the hexagon")
    {
        const CutPlane oblique{.point = Vec(0.5, 0.5, 0.5), .normal = Vec(1, 1, 1).normalized()};
        const auto hexagon = fem::render::buildCutScene(result, corners, oblique);
        CHECK(std::abs(sectionArea(*hexagon) - 0.75 * std::sqrt(3.0)) < 1e-6);
        checkLinearField(result, corners, *hexagon);
    }

    SECTION("a plane off the cube cuts nothing")
    {
        const auto none = fem::render::buildCutScene(
            result, corners, {.point = Vec(5, 0, 0), .normal = Vec::UnitX()});
        REQUIRE(none != nullptr);
        CHECK(none->empty());
    }

    SECTION("cancelled, no section")
    {
        const std::atomic<bool> cancel{true};
        CHECK(fem::render::buildCutScene(result, corners, plane, &cancel) == nullptr);
    }
}

TEST_CASE("the cut of a block of hexahedra follows the element faces", "[render][solid][cut]")
{
    const auto result = resultOf(fem::render::test::hexGrid(3));
    const auto corners = fem::core::solidCorners(result);
    // Through a layer of nodes and between them.
    for (const double x : {1.0, 1.3}) {
        const auto cut = fem::render::buildCutScene(
            result, corners, {.point = Vec(x, 0, 0), .normal = Vec::UnitX()});
        CHECK(std::abs(sectionArea(*cut) - 9.0) < 1e-6);
        checkLinearField(result, corners, *cut);
    }
}

TEST_CASE("the cut of tetrahedra and of a mixed mesh", "[render][solid][cut]")
{
    SECTION("a cube of six tetrahedra")
    {
        const std::vector<Vec> nodes = {Vec(0, 0, 0), Vec(1, 0, 0), Vec(1, 1, 0), Vec(0, 1, 0),
                                        Vec(0, 0, 1), Vec(1, 0, 1), Vec(1, 1, 1), Vec(0, 1, 1)};
        const auto mesh = fem::render::test::buildMesh(nodes, {{ElementType::Tet4, {0, 1, 2, 6}},
                                                               {ElementType::Tet4, {0, 5, 1, 6}},
                                                               {ElementType::Tet4, {0, 2, 3, 6}},
                                                               {ElementType::Tet4, {0, 3, 7, 6}},
                                                               {ElementType::Tet4, {0, 4, 5, 6}},
                                                               {ElementType::Tet4, {0, 7, 4, 6}}});
        const auto result = resultOf(mesh);
        const auto corners = fem::core::solidCorners(result);
        const CutPlane plane{.point = Vec(0.5, 0.5, 0.5), .normal = Vec(1, 1, 1).normalized()};
        const auto cut = fem::render::buildCutScene(result, corners, plane);
        CHECK(std::abs(sectionArea(*cut) - 0.75 * std::sqrt(3.0)) < 1e-6);
        checkLinearField(result, corners, *cut);
    }

    SECTION("wedges, a pyramid and a tetrahedron")
    {
        const std::vector<Vec> nodes = {Vec(0, 0, 0),     Vec(1, 0, 0), Vec(1, 1, 0), Vec(0, 1, 0),
                                        Vec(0, 0, 1),     Vec(1, 0, 1), Vec(1, 1, 1), Vec(0, 1, 1),
                                        Vec(0.5, 0.5, 2), Vec(3, 0, 0), Vec(4, 0, 0), Vec(3, 1, 0),
                                        Vec(3, 0, 2)};
        const auto mesh =
            fem::render::test::buildMesh(nodes, {{ElementType::Wedge6, {0, 1, 3, 4, 5, 7}},
                                                 {ElementType::Wedge6, {1, 2, 3, 5, 6, 7}},
                                                 {ElementType::Pyramid5, {4, 5, 6, 7, 8}},
                                                 {ElementType::Tet4, {9, 10, 11, 12}}});
        const auto result = resultOf(mesh);
        const auto corners = fem::core::solidCorners(result);
        REQUIRE(corners.elements.size() == 4);
        const auto low = fem::render::buildCutScene(
            result, corners, {.point = Vec(0, 0, 0.5), .normal = Vec::UnitZ()});
        CHECK(std::abs(sectionArea(*low) - (1.0 + 0.28125)) < 1e-6);
        checkLinearField(result, corners, *low);
        const auto high = fem::render::buildCutScene(
            result, corners, {.point = Vec(0, 0, 1.5), .normal = Vec::UnitZ()});
        CHECK(std::abs(sectionArea(*high) - (0.25 + 0.03125)) < 1e-6);
        checkLinearField(result, corners, *high);
    }
}

TEST_CASE("a click on the section gives the element and its nearest corner", "[render][solid][cut]")
{
    const auto result = resultOf(fem::render::test::hexGrid(2));
    const auto& mesh = *result.mesh;
    const auto corners = fem::core::solidCorners(result);
    const auto cut = fem::render::buildCutScene(result, corners,
                                                {.point = Vec(0.7, 0, 0), .normal = Vec::UnitX()});
    const Camera camera = viewOf(fem::render::StandardView::Right, Vec(0, 0, 0), Vec(2, 2, 2));

    const SolidPick pick =
        checked(fem::render::pickCut(*cut, 0.0, camera, toPixel(camera, Vec(0.7, 0.2, 1.1))));
    CHECK((centroid(mesh, pick.element) - Vec(0.5, 0.5, 1.5)).norm() < 1e-12);
    CHECK((mesh.nodeCoordinates(pick.node) - Vec(1, 0, 1)).norm() < 1e-12);
    CHECK(mesh.elementNodes(pick.element)[static_cast<std::size_t>(pick.corner)] == pick.node);
    CHECK((pick.point - Vec(0.7, 0.2, 1.1)).norm() < 1e-6);

    CHECK_FALSE(
        fem::render::pickCut(*cut, 0.0, camera, toPixel(camera, Vec(0.7, 3, 3))).has_value());
}
