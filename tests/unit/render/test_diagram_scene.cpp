// Feature 013 (design §5.3; REQ-013-02, 03, 04): the diagram of an internal
// force, ready for the GPU.

#include "../core/beam_models.hpp"

#include <fem/core/mesh_builder.hpp>
#include <fem/core/result_sampling.hpp>
#include <fem/render/diagram_scene.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <optional>
#include <utility>
#include <vector>

using fem::core::ElementKind;
using fem::core::ResultQuantity;
using Vec = Eigen::Vector3d;

namespace {

constexpr double kSpan = 6.0;
constexpr double kQ = 1.0e4;

fem::core::Model simpleBeam(std::optional<double> at = std::nullopt)
{
    using namespace fem::core::test;
    const TrussSpec spec{.nodes = {Vec(0, 0, 0), Vec(kSpan, 0, 0)},
                         .bars = {{0, 1}},
                         .lineGroups = {},
                         .pointGroups = {}};
    fem::core::Model model = beamModel(spec, ElementKind::Beam2D);
    restrain(model, {1}, {fem::core::DofType::U, fem::core::DofType::V});
    restrain(model, {2}, {fem::core::DofType::V});
    model.distributedLoads.push_back({.elements = fem::core::ElementIds{{1}},
                                      .startValue = Vec(0, -kQ, 0),
                                      .endValue = Vec(0, -kQ, 0)});
    if (at) {
        model.concentratedLoads.push_back({.elements = fem::core::ElementIds{{1}},
                                           .force = Vec(0, -2e4, 0),
                                           .at = {.value = *at, .fraction = true}});
    }
    return model;
}

struct Diagram
{
    fem::core::StaticResult result;
    fem::core::ShapeSamples shape;
    fem::core::FieldSamples field;
    std::shared_ptr<const fem::render::DiagramScene> scene;
};

Diagram diagramOf(const fem::core::Model& model, ResultQuantity force, int perBeam)
{
    Diagram d{.result = fem::core::test::solve(model), .shape = {}, .field = {}, .scene = {}};
    const fem::core::ResultFields fields = fem::core::fieldsOf(d.result);
    d.shape = fem::core::sampleShape(fields, {.perBeam = perBeam, .threads = 0, .frames = true});
    d.field = fem::core::sampleField(fields, d.shape, force);
    d.scene = fem::render::buildDiagramScene(d.shape, d.field);
    return d;
}

Vec toVec(const std::array<float, 3>& v)
{
    return {v[0], v[1], v[2]};
}

// Where the tip of sample k is drawn with `scale`, from the origin.
Vec tipOf(const fem::render::DiagramScene& scene, std::size_t k, double scale)
{
    const fem::render::DiagramVertex& v = scene.vertices()[2 * k + 1];
    return toVec(v.base) + scale * static_cast<double>(v.value) * toVec(v.direction);
}

} // namespace

// AC-1: Mz of the simply supported beam: the ordinates are the core's
// values on the side in tension (-y), qL^2/8 in the middle.
TEST_CASE("the diagram of a simply supported beam", "[render][diagram]")
{
    const Diagram d = diagramOf(simpleBeam(), ResultQuantity::Mz, 9);
    const fem::render::DiagramScene& scene = *d.scene;
    REQUIRE(scene.vertices().size() == 2 * d.shape.positions.size());
    CHECK(scene.quantity() == ResultQuantity::Mz);
    for (std::size_t k = 0; k < d.shape.positions.size(); ++k) {
        CAPTURE(k);
        const auto& axis = scene.vertices()[2 * k];
        const auto& tip = scene.vertices()[2 * k + 1];
        CHECK(axis.tip == 0.0F);
        CHECK(tip.tip == 1.0F);
        CHECK(axis.base == tip.base);
        CHECK((toVec(tip.direction) - Vec(0, -1, 0)).norm() <= 1e-7);
        CHECK(std::abs(tip.value - static_cast<float>(d.field.values[k])) <=
              1e-6F * static_cast<float>(kQ * kSpan * kSpan));
    }
    // The middle, scaled by 1e-4: 4.5 below the axis.
    const double middle = kQ * kSpan * kSpan / 8;
    CHECK(std::abs(scene.vertices()[9].value - static_cast<float>(middle)) <= 1e-6F * middle);
    const Vec tip = tipOf(scene, 4, 1e-4);
    const Vec base = toVec(scene.vertices()[8].base);
    CHECK((tip - base - Vec(0, -middle * 1e-4, 0)).norm() <= 1e-5);
    // The strips and the outline: 8 segments, closed at both ends.
    CHECK(scene.triangles().size() == std::size_t{48});
    CHECK(scene.lines().size() == std::size_t{20});
    CHECK(scene.gpuBytes() == scene.vertices().size() * sizeof(fem::render::DiagramVertex) +
                                  (scene.triangles().size() + scene.lines().size()) * 4);
    // REQ-013-04: 8% of the span for the largest value.
    const double factor = fem::render::diagramAutoScale(d.shape, d.field);
    CHECK(std::abs(factor * middle - 0.08 * kSpan) <= 1e-9 * kSpan);
}

// AC-2: Vy steps at a concentrated load: both sides at the same point, an
// outline segment between them.
TEST_CASE("the step of a diagram at a concentrated load", "[render][diagram]")
{
    const Diagram d = diagramOf(simpleBeam(0.3), ResultQuantity::Vy, 9);
    const double x = 0.3 * kSpan;
    const auto here = std::ranges::find_if(d.shape.stations,
                                           [&](const fem::core::Station& s) { return s.x == x; });
    REQUIRE(here != d.shape.stations.end());
    const auto k = static_cast<std::size_t>(here - d.shape.stations.begin());
    const fem::render::DiagramScene& scene = *d.scene;
    CHECK(scene.vertices()[2 * k].base == scene.vertices()[2 * k + 2].base);
    CHECK(std::abs(scene.vertices()[2 * k + 1].value - scene.vertices()[2 * k + 3].value) > 1.9e4F);
    // The step in the outline, from one tip to the other.
    bool step = false;
    const auto lines = scene.lines();
    for (std::size_t i = 0; i + 1 < lines.size(); i += 2) {
        step = step || (lines[i] == static_cast<std::uint32_t>(2 * k + 1) &&
                        lines[i + 1] == static_cast<std::uint32_t>(2 * k + 3));
    }
    CHECK(step);
}

// AC-4: the planes turn with the bar; on a curve, they follow it.
TEST_CASE("the plane of a diagram turns with the bar", "[render][diagram]")
{
    using namespace fem::core::test;
    const TrussSpec spec{.nodes = {Vec(0, 0, 0), Vec(4, 0, 0)},
                         .bars = {{0, 1}},
                         .lineGroups = {},
                         .pointGroups = {}};
    fem::core::Model model = beamModel(spec, ElementKind::Beam3D);
    model.assignments.front().rollAngle = std::numbers::pi / 6;
    fixAll(model, {1}, ElementKind::Beam3D);
    model.nodalForces.push_back({.nodes = fem::core::NodeIds{{2}}, .force = Vec(0, -1e3, -2e3)});
    for (const auto force : {ResultQuantity::My, ResultQuantity::Mz, ResultQuantity::Vz}) {
        CAPTURE(static_cast<int>(force));
        const Diagram d = diagramOf(model, force, 5);
        const fem::core::DiagramAxis axis = fem::core::diagramAxis(force);
        for (std::size_t k = 0; k < d.shape.positions.size(); ++k) {
            const Vec expected = axis.sign * d.shape.axes[k].col(axis.axis);
            CHECK((toVec(d.scene->vertices()[2 * k + 1].direction) - expected).norm() <= 1e-7);
        }
        // Not the global axes: turned by 30 degrees about x.
        const Vec first = toVec(d.scene->vertices()[1].direction);
        CHECK(std::abs(first.y()) > 0.4);
        CHECK(std::abs(first.z()) > 0.4);
    }

    // A quarter ring: the direction follows the local axes along it.
    fem::core::MeshBuilder builder;
    const double r = 2.0;
    REQUIRE(builder.addNode(1, Vec(r, 0, 0)).has_value());
    REQUIRE(builder.addNode(2, Vec(0, r, 0)).has_value());
    REQUIRE(builder.addNode(3, r * Vec(std::sqrt(0.5), std::sqrt(0.5), 0)).has_value());
    const std::vector<fem::core::ExternalId> line = {1, 2, 3};
    REQUIRE(builder.addElement(fem::core::ElementType::Line3, 1, line).has_value());
    auto mesh = builder.build();
    REQUIRE(mesh.has_value());
    fem::core::Model ring;
    ring.mesh = std::make_shared<const fem::core::Mesh>(std::move(*mesh));
    ring.materials.push_back(steel());
    ring.sections.push_back(genericSection());
    ring.assignments.push_back({.elements = fem::core::ElementIds{{1}},
                                .kind = ElementKind::Beam3D,
                                .material = "Steel",
                                .section = "S",
                                .theory = fem::core::BeamTheory::Timoshenko,
                                .curved = fem::core::CurvedFormulation::Arc});
    fixAll(ring, {1}, ElementKind::Beam3D);
    ring.nodalForces.push_back({.nodes = fem::core::NodeIds{{2}}, .force = Vec(0, 0, -1e3)});
    const Diagram d = diagramOf(ring, ResultQuantity::My, 7);
    const Vec start = toVec(d.scene->vertices()[1].direction);
    const Vec end = toVec(d.scene->vertices()[2 * (d.shape.positions.size() - 1) + 1].direction);
    for (std::size_t k = 0; k < d.shape.positions.size(); ++k) {
        CHECK((toVec(d.scene->vertices()[2 * k + 1].direction) - d.shape.axes[k].col(2)).norm() <=
              1e-7);
    }
    // On a horizontal arc the local y stays vertical (008b): My, along z,
    // turns with the ring, a quarter turn from end to end; Vy, along y,
    // stays the same.
    CHECK(std::abs(start.dot(end)) <= 1e-6);
    const Diagram vy = diagramOf(ring, ResultQuantity::Vy, 7);
    const Vec y0 = toVec(vy.scene->vertices()[1].direction);
    const Vec y1 = toVec(vy.scene->vertices()[2 * (vy.shape.positions.size() - 1) + 1].direction);
    CHECK((y0 - y1).norm() <= 1e-6);
}

// Without frames, or without values: an empty scene; the factor is 1.
TEST_CASE("the diagram needs the frames of the samples", "[render][diagram]")
{
    const fem::core::StaticResult result = fem::core::test::solve(simpleBeam());
    const fem::core::ResultFields fields = fem::core::fieldsOf(result);
    const fem::core::ShapeSamples plain = fem::core::sampleShape(fields, {.perBeam = 5});
    const fem::core::FieldSamples field = fem::core::sampleField(fields, plain, ResultQuantity::Mz);
    CHECK(fem::render::buildDiagramScene(plain, field)->vertices().empty());
    CHECK(fem::render::diagramAutoScale(plain, fem::core::FieldSamples{}) == 1.0);
}
