// Feature 024 (design §5.5; REQ-024-17, 19, 20): the 2D elements of a
// result drawn as faces, and the click on them.

#include "gui_app.hpp"
#include "mesh_fixtures.hpp"
#include "scene_renderer.hpp"

#include <fem/core/plane_fields.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/render/camera.hpp>
#include <fem/render/plane_scene.hpp>

#include <QSize>

#include <catch2/catch_test_macros.hpp>
#include <rhi/qrhi.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

using fem::core::ElementType;
using fem::render::Camera;
using fem::render::PlanePick;
using fem::render::Vec2;
using Vec = Eigen::Vector3d;

namespace {

constexpr int kWidth = 800;
constexpr int kHeight = 600;

// bugprone-unchecked-optional-access does not see through Catch2's REQUIRE.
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

// A Quad4 (nodes 0 1 2 3) on [0, 2]^2, a Tri3 (nodes 1 4 2) to its right
// and a bar (nodes 4 5) without a 2D result; node 4 moves by (1, 0, 0).
fem::core::StaticResult twoElements()
{
    const auto mesh = fem::render::test::buildMesh(
        {Vec(0, 0, 0), Vec(2, 0, 0), Vec(2, 2, 0), Vec(0, 2, 0), Vec(4, 0, 0), Vec(10, 0, 0)},
        {{ElementType::Quad4, {0, 1, 2, 3}},
         {ElementType::Tri3, {1, 4, 2}},
         {ElementType::Line2, {4, 5}}});
    fem::core::StaticResult result;
    result.mesh = mesh;
    result.displacements.assign(6, Vec::Zero());
    result.displacements[4] = Vec(1, 0, 0);
    for (fem::core::ElementIndex e = 0; e < 3; ++e) {
        const ElementType type = mesh->elementType(e);
        result.planes.appendElement(type == ElementType::Quad4  ? 4U
                                    : type == ElementType::Tri3 ? 3U
                                                                : 0U);
    }
    return result;
}

fem::core::ElementIndex elementOfType(const fem::core::Mesh& mesh, ElementType type)
{
    for (fem::core::ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        if (mesh.elementType(e) == type) {
            return e;
        }
    }
    return -1;
}

Camera topCamera(const Vec& min, const Vec& max)
{
    Camera camera;
    camera.setViewportSize(kWidth, kHeight);
    camera.setProjection(fem::render::Projection::Orthographic);
    camera.setStandardView(fem::render::StandardView::Top);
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

} // namespace

TEST_CASE("the plane scene has a vertex per corner, triangles and outlines", "[plane][plane_scene]")
{
    const fem::core::StaticResult result = twoElements();
    const auto scene = fem::render::buildPlaneScene(result);
    REQUIRE(scene != nullptr);
    REQUIRE_FALSE(scene->empty());
    CHECK(scene->corners().elements.size() == 2);
    REQUIRE(scene->vertices().size() == 7);
    CHECK(scene->triangles().size() == 9);
    CHECK(scene->triangleElements().size() == 3);
    CHECK(scene->edges().size() == 14);
    // The origin: the centre of the box of the 2D elements (the bar apart).
    CHECK((scene->origin() - Vec(2, 1, 0)).norm() < 1e-12);

    const auto& corners = scene->corners();
    for (std::size_t c = 0; c < scene->vertices().size(); ++c) {
        const auto node = corners.nodes[c];
        const auto& v = scene->vertices()[c];
        CHECK((toVec(v.position) + scene->origin() - result.mesh->nodeCoordinates(node)).norm() <
              1e-6);
        CHECK(
            (toVec(v.displacement) - result.displacements[static_cast<std::size_t>(node)]).norm() <
            1e-6);
    }
    // Every triangle in its element's corners; the quad split along 0-2.
    for (std::size_t t = 0; t < scene->triangleElements().size(); ++t) {
        const std::uint32_t e = scene->triangleElements()[t];
        for (std::size_t k = 0; k < 3; ++k) {
            const std::uint32_t c = scene->triangles()[3 * t + k];
            CHECK(c >= corners.offsets[e]);
            CHECK(c < corners.offsets[e + 1]);
        }
    }
    const auto quad = static_cast<std::size_t>(std::distance(
        corners.elements.begin(),
        std::ranges::find(corners.elements, elementOfType(*result.mesh, ElementType::Quad4))));
    const std::uint32_t first = corners.offsets[quad];
    std::vector<std::uint32_t> quadTriangles;
    for (std::size_t t = 0; t < scene->triangleElements().size(); ++t) {
        if (scene->triangleElements()[t] == quad) {
            for (std::size_t k = 0; k < 3; ++k) {
                quadTriangles.push_back(scene->triangles()[3 * t + k] - first);
            }
        }
    }
    CHECK(quadTriangles == std::vector<std::uint32_t>{0, 1, 2, 0, 2, 3});
    CHECK(scene->gpuBytes() > 0);

    SECTION("without 2D elements the scene is empty")
    {
        fem::core::StaticResult bars = result;
        bars.planes.clear();
        CHECK(fem::render::buildPlaneScene(bars)->empty());
    }
}

TEST_CASE("the plane values are the field's", "[plane][plane_scene]")
{
    fem::core::PlaneField field;
    field.values = {1.0F, 2.0F, 3.0F};
    const auto values = fem::render::planeValues(field);
    REQUIRE(values != nullptr);
    CHECK(*values == field.values);
}

TEST_CASE("a click on a 2D element gives it, its local coordinates and nearest node",
          "[plane][plane_scene]")
{
    const fem::core::StaticResult result = twoElements();
    const auto scene = fem::render::buildPlaneScene(result);
    const Camera camera = topCamera(Vec(-1, -1, 0), Vec(7, 3, 0));
    const auto quad = elementOfType(*result.mesh, ElementType::Quad4);
    const auto tri = elementOfType(*result.mesh, ElementType::Tri3);

    const auto at = [&](const Vec& p, double scale = 0.0) {
        return fem::render::pickPlane(*scene, scale, camera, toPixel(camera, p));
    };

    const PlanePick inQuad = checked(at(Vec(0.5, 1.5, 0)));
    CHECK(inQuad.element == quad);
    CHECK((inQuad.xi - Eigen::Vector2d(-0.5, 0.5)).norm() < 1e-6);
    CHECK(inQuad.corner == 3);
    CHECK(inQuad.node == 3);

    const PlanePick inTri = checked(at(Vec(2.6, 0.4, 0)));
    CHECK(inTri.element == tri);
    CHECK((inTri.xi - Eigen::Vector2d(0.3, 0.2)).norm() < 1e-6);
    CHECK(inTri.corner == 0);
    CHECK(inTri.node == 1);

    CHECK_FALSE(at(Vec(5, 1.5, 0)).has_value());
    CHECK_FALSE(at(Vec(4, 0.5, 0)).has_value()); // outside the undeformed Tri3

    SECTION("on the deformed shape")
    {
        // Node 4 drawn at (6, 0): u = 0.6, v = 0.2 is at (4.4, 0.4).
        const PlanePick deformed = checked(at(Vec(4.4, 0.4, 0), 2.0));
        CHECK(deformed.element == tri);
        CHECK((deformed.xi - Eigen::Vector2d(0.6, 0.2)).norm() < 1e-6);
        CHECK(deformed.node == 4);
    }
}

TEST_CASE("the plane pass draws with the Null backend", "[plane][plane_scene][renderer]")
{
    fem::render::test::ensureGuiApplication();
    QRhiNullInitParams initParams;
    const std::unique_ptr<QRhi> rhi(QRhi::create(QRhi::Null, &initParams));
    REQUIRE(rhi != nullptr);
    const QSize size(320, 240);
    const std::unique_ptr<QRhiTexture> color(
        rhi->newTexture(QRhiTexture::RGBA8, size, 1, QRhiTexture::RenderTarget));
    REQUIRE(color->create());
    const std::unique_ptr<QRhiRenderBuffer> depth(
        rhi->newRenderBuffer(QRhiRenderBuffer::DepthStencil, size, 1));
    REQUIRE(depth->create());
    const std::unique_ptr<QRhiTextureRenderTarget> target(rhi->newTextureRenderTarget(
        QRhiTextureRenderTargetDescription(QRhiColorAttachment(color.get()), depth.get())));
    const std::unique_ptr<QRhiRenderPassDescriptor> renderPass(
        target->newCompatibleRenderPassDescriptor());
    target->setRenderPassDescriptor(renderPass.get());
    REQUIRE(target->create());

    Camera camera = topCamera(Vec(-1, -1, 0), Vec(7, 3, 0));
    camera.setViewportSize(size.width(), size.height());
    fem::render::SceneRenderer renderer;
    const bool initialized = renderer.initialize(rhi.get(), renderPass.get(), 1);
    INFO(renderer.errorString().toStdString());
    REQUIRE(initialized);

    const auto scene = fem::render::buildPlaneScene(twoElements());
    const auto first = std::make_shared<const std::vector<float>>(scene->vertices().size(), 1.0F);
    const auto second = std::make_shared<const std::vector<float>>(scene->vertices().size(), 2.0F);
    const std::vector<std::vector<Vec>> edges = {{Vec(0, 0, 0), Vec(2, 0, 0)}};

    const auto frame = [&](const std::vector<float>* values, std::uint64_t valueVersion, bool shown,
                           std::uint64_t highlightVersion) {
        fem::render::ResultDisplay display;
        display.original = true;
        display.bands = 4;
        QRhiCommandBuffer* commandBuffer = nullptr;
        REQUIRE(rhi->beginOffscreenFrame(&commandBuffer) == QRhi::FrameOpSuccess);
        const bool rendered = renderer.render(commandBuffer, target.get(),
                                              {.camera = &camera,
                                               .pixelSize = size,
                                               .devicePixelRatio = 1.0,
                                               .showGrid = true,
                                               .showAxes = false,
                                               .mesh = {},
                                               .drawing = {},
                                               .symbols = {},
                                               .results = {},
                                               .resultsShown = shown,
                                               .diagram = {},
                                               .sections = {},
                                               .plane = {.scene = scene.get(),
                                                         .shown = shown,
                                                         .values = values,
                                                         .valueVersion = valueVersion,
                                                         .display = display,
                                                         .scale = 2.0,
                                                         .highlight = &edges,
                                                         .highlightVersion = highlightVersion}});
        INFO(renderer.errorString().toStdString());
        CHECK(rendered);
        CHECK(rhi->endOffscreenFrame() == QRhi::FrameOpSuccess);
    };
    frame(first.get(), 1, true, 1);
    CHECK(renderer.planeUploads().geometry == 1);
    CHECK(renderer.planeUploads().values == 1);
    CHECK(renderer.planeUploads().highlight == 1);
    frame(first.get(), 1, true, 1);
    CHECK(renderer.planeUploads().values == 1);
    // REQ-024-17: another quantity sends the values only.
    frame(second.get(), 2, true, 1);
    CHECK(renderer.planeUploads().geometry == 1);
    CHECK(renderer.planeUploads().values == 2);
    // Results hidden: nothing sent; the highlight goes on changing.
    frame(second.get(), 2, false, 2);
    CHECK(renderer.planeUploads().geometry == 1);
    CHECK(renderer.planeUploads().values == 2);
    CHECK(renderer.planeUploads().highlight == 2);
    renderer.release();
}

// REQ-035-12: two shells in a fold, one lying and one standing on the side
// x = 2 of the first, seen from both sides.
TEST_CASE("REQ-035-12: the shells of a result, in space", "[shell][plane_scene]")
{
    const auto mesh = fem::render::test::buildMesh(
        {Vec(0, 0, 0), Vec(2, 0, 0), Vec(2, 2, 0), Vec(0, 2, 0), Vec(2, 0, 2), Vec(2, 2, 2)},
        {{ElementType::Quad4, {0, 1, 2, 3}}, {ElementType::Quad4, {1, 2, 5, 4}}});
    fem::core::StaticResult result;
    result.mesh = mesh;
    result.displacements.assign(6, Vec::Zero());
    result.displacements[4] = Vec(0.5, 0, 0);
    result.shellGroup = {0, 0};
    result.shellThickness = {0.1, 0.1};
    result.shellFrames.resize(2);
    result.shells.appendElement(4);
    result.shells.appendElement(4);

    const auto scene = fem::render::buildPlaneScene(result);
    REQUIRE(scene);
    CHECK(scene->corners().count() == 8);
    CHECK(scene->triangles().size() == 12);
    CHECK(scene->edges().size() == 16);
    CHECK((scene->origin() - Vec(1, 1, 1)).norm() < 1e-12);

    // The lying one from above and from below; the standing one from its side.
    const auto pick = [&](fem::render::StandardView view, const Vec& at) {
        Camera camera;
        camera.setViewportSize(kWidth, kHeight);
        camera.setProjection(fem::render::Projection::Orthographic);
        camera.setStandardView(view);
        camera.fit({.min = Vec(0, 0, 0), .max = Vec(2, 2, 2)});
        return fem::render::pickPlane(*scene, 0.0, camera, toPixel(camera, at));
    };
    using fem::render::StandardView;
    const PlanePick above = checked(pick(StandardView::Top, Vec(0.5, 1.5, 0)));
    CHECK(above.element == 0);
    CHECK((above.xi - Eigen::Vector2d(-0.5, 0.5)).norm() < 1e-6);
    CHECK(above.node == 3);
    CHECK(checked(pick(StandardView::Bottom, Vec(0.5, 1.5, 0))).element == 0);
    const PlanePick side = checked(pick(StandardView::Right, Vec(2, 0.5, 1.5)));
    CHECK(side.element == 1);
    CHECK((side.xi - Eigen::Vector2d(-0.5, 0.5)).norm() < 1e-6);
    CHECK(side.node == 4);
    CHECK(checked(pick(StandardView::Left, Vec(2, 0.5, 1.5))).element == 1);

    // Another instant moves the same faces.
    std::vector<Vec> moved(6, Vec(0, 0, 0.25));
    const auto other = fem::render::withDisplacements(*scene, scene->corners().nodes, moved);
    REQUIRE(other);
    for (const auto& v : other->vertices()) {
        CHECK((toVec(v.displacement) - Vec(0, 0, 0.25)).norm() < 1e-6);
    }
}
