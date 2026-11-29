// Feature 013 (design §5.5; REQ-013-08, 09, 10): the bars drawn with their
// sections.

#include <fem/core/result_sampling.hpp>
#include <fem/render/section_scene.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <set>
#include <vector>

using Eigen::Vector2d;
using fem::render::SectionDetail;
using fem::render::SectionOutline;
using Vec = Eigen::Vector3d;

namespace {

constexpr double kPi = std::numbers::pi;

Vec toVec(const std::array<float, 3>& v)
{
    return {v[0], v[1], v[2]};
}

// One bar of `samples` stations from `from` along x for `length`, its axes
// turned by `roll` about x; with a load at the middle (two samples there)
// when asked.
fem::core::ShapeSamples straightBar(int samples, double length, double roll, bool load = false)
{
    fem::core::ShapeSamples shape;
    const Eigen::Matrix3d axes = Eigen::AngleAxisd(roll, Vec::UnitX()).toRotationMatrix();
    for (int k = 0; k < samples; ++k) {
        const double x = length * k / (samples - 1);
        const int copies = load && 2 * k == samples - 1 ? 2 : 1;
        for (int c = 0; c < copies; ++c) {
            shape.stations.push_back(
                {.x = x,
                 .side = c == 0 && copies == 2 ? fem::core::Side::Before : fem::core::Side::After,
                 .node = -1});
            shape.positions.emplace_back(x, 0.0, 0.0);
            shape.displacements.emplace_back(0.0, -0.01 * k, 0.0);
            shape.rotations.emplace_back(0.0, 0.0, -0.002 * k);
            shape.axes.push_back(axes);
        }
    }
    shape.bars = {
        {.element = 0, .first = 0, .count = static_cast<std::uint32_t>(shape.positions.size())}};
    shape.bounds = {.min = Vec(0, 0, 0), .max = Vec(length, 0, 0), .empty = false};
    return shape;
}

SectionOutline rectangle(double b, double h)
{
    SectionOutline o;
    o.rings = {{Vector2d(-h / 2, -b / 2), Vector2d(h / 2, -b / 2), Vector2d(h / 2, b / 2),
                Vector2d(-h / 2, b / 2)}};
    o.holes = {false};
    return o;
}

SectionOutline tube(double d, double t, int sides)
{
    SectionOutline o;
    for (const double radius : {d / 2, d / 2 - t}) {
        std::vector<Vector2d> ring;
        for (int i = 0; i < sides; ++i) {
            const double a = 2 * kPi * i / sides;
            ring.emplace_back(radius * std::cos(a), radius * std::sin(a));
        }
        o.rings.push_back(ring);
    }
    o.holes = {false, true};
    return o;
}

} // namespace

// AC-5: a rectangle on a bar turned by 30 degrees: the vertices at the
// centre of their sample plus the axes times (0, y', z').
TEST_CASE("the extruded section of a turned bar", "[render][section]")
{
    const double roll = kPi / 6;
    const fem::core::ShapeSamples shape = straightBar(3, 4.0, roll);
    const SectionOutline outline = rectangle(0.3, 0.5);
    const auto scene = fem::render::buildSectionScene(shape, std::span(&outline, 1));
    REQUIRE(scene->detail() == SectionDetail::Full);
    CHECK(sizeof(fem::render::SectionVertex) == 60);
    const Eigen::Matrix3d axes = Eigen::AngleAxisd(roll, Vec::UnitX()).toRotationMatrix();
    REQUIRE(scene->vertices().size() == scene->vertexSamples().size());
    std::set<std::uint32_t> samples;
    for (std::size_t v = 0; v < scene->vertices().size(); ++v) {
        const auto& vertex = scene->vertices()[v];
        const std::uint32_t k = scene->vertexSamples()[v];
        samples.insert(k);
        // The centre, from the origin (the middle of the bar).
        CHECK((toVec(vertex.centre) + scene->origin() - shape.positions[k]).norm() <= 1e-6);
        CHECK((toVec(vertex.displacement) - shape.displacements[k]).norm() <= 1e-7);
        CHECK((toVec(vertex.rotation) - shape.rotations[k]).norm() <= 1e-7);
        // The offset is one of the four corners, turned.
        const Vec local = axes.transpose() * toVec(vertex.offset);
        CHECK(std::abs(local.x()) <= 1e-6);
        CHECK(std::abs(std::abs(local.y()) - 0.25) <= 1e-6);
        CHECK(std::abs(std::abs(local.z()) - 0.15) <= 1e-6);
        CHECK(std::abs(toVec(vertex.normal).norm() - 1.0) <= 1e-6);
    }
    CHECK(samples.size() == 3);
    // 4 faces x 2 segments x 2 triangles, and 2 caps of 2 triangles.
    CHECK(scene->triangles().size() == std::size_t{3} * (16 + 4));
    CHECK(scene->gpuBytes() ==
          scene->vertices().size() * 64 + scene->triangles().size() * sizeof(std::uint32_t));
}

// On a curve, each ring turns with the axes of its sample.
TEST_CASE("the extruded section of a curved bar", "[render][section]")
{
    fem::core::ShapeSamples shape;
    const double r = 2.0;
    constexpr int kSamples = 5;
    for (int k = 0; k < kSamples; ++k) {
        const double a = kPi / 2 * k / (kSamples - 1);
        shape.stations.push_back({.x = r * a, .side = fem::core::Side::After, .node = -1});
        shape.positions.emplace_back(r * std::cos(a), r * std::sin(a), 0.0);
        shape.displacements.emplace_back(Vec::Zero());
        shape.rotations.emplace_back(Vec::Zero());
        Eigen::Matrix3d axes;
        axes.col(0) = Vec(-std::sin(a), std::cos(a), 0.0);
        axes.col(1) = Vec::UnitZ();
        axes.col(2) = axes.col(0).cross(axes.col(1));
        shape.axes.push_back(axes);
    }
    shape.bars = {{.element = 0, .first = 0, .count = kSamples}};
    shape.bounds = {.min = Vec(0, 0, 0), .max = Vec(r, r, 0), .empty = false};
    const SectionOutline outline = rectangle(0.1, 0.2);
    const auto scene = fem::render::buildSectionScene(shape, std::span(&outline, 1));
    for (std::size_t v = 0; v < scene->vertices().size(); ++v) {
        const std::uint32_t k = scene->vertexSamples()[v];
        const Vec local = shape.axes[k].transpose() * toVec(scene->vertices()[v].offset);
        CHECK(std::abs(local.x()) <= 1e-6);
        CHECK(std::abs(std::abs(local.y()) - 0.1) <= 1e-6);
        CHECK(std::abs(std::abs(local.z()) - 0.05) <= 1e-6);
    }
}

// Caps on outlines without holes; the two sides of a load make no quad.
TEST_CASE("the caps and the loads of an extruded section", "[render][section]")
{
    const SectionOutline ring = tube(0.3, 0.02, 12);
    const fem::core::ShapeSamples bar = straightBar(3, 4.0, 0.0);
    const auto open = fem::render::buildSectionScene(bar, std::span(&ring, 1));
    // Two rings of 12 edges, 2 segments, 2 triangles each (96), no caps.
    CHECK(open->triangles().size() == std::size_t{288});
    const fem::core::ShapeSamples loaded = straightBar(3, 4.0, 0.0, true);
    REQUIRE(loaded.positions.size() == 4);
    const SectionOutline box = rectangle(0.3, 0.5);
    const auto scene = fem::render::buildSectionScene(loaded, std::span(&box, 1));
    // Still 2 segments: none between the two sides of the load.
    CHECK(scene->triangles().size() == std::size_t{3} * (16 + 4));
}

// REQ-013-10, AC-7: over the budget, simpler rings and straight bars from
// end to end; still over it, lines.
TEST_CASE("the budget of the extruded sections", "[render][section]")
{
    const fem::core::ShapeSamples shape = straightBar(9, 4.0, 0.0);
    const SectionOutline round = tube(0.3, 0.02, 64);
    const auto full = fem::render::buildSectionScene(shape, std::span(&round, 1));
    CHECK(full->detail() == SectionDetail::Full);
    // Two rings of 64 points, 8 segments: 2048 triangles.
    CHECK(full->triangles().size() == std::size_t{6144});
    const auto simple = fem::render::buildSectionScene(shape, std::span(&round, 1), 1000);
    CHECK(simple->detail() == SectionDetail::Simplified);
    // Two rings of 16 points, one segment: 64 triangles.
    CHECK(simple->triangles().size() == std::size_t{192});
    const auto lines = fem::render::buildSectionScene(shape, std::span(&round, 1), 10);
    CHECK(lines->detail() == SectionDetail::Lines);
    CHECK(lines->vertices().empty());
    // Without frames: lines too.
    fem::core::ShapeSamples bare = shape;
    bare.axes.clear();
    CHECK(fem::render::buildSectionScene(bare, std::span(&round, 1))->detail() ==
          SectionDetail::Lines);
}

// REQ-013-09: the value of every vertex is that of its sample.
TEST_CASE("the values of an extruded section", "[render][section]")
{
    const fem::core::ShapeSamples shape = straightBar(3, 4.0, 0.0);
    const SectionOutline box = rectangle(0.3, 0.5);
    const auto scene = fem::render::buildSectionScene(shape, std::span(&box, 1));
    fem::core::FieldSamples field;
    field.values = {10.0, 20.0, 30.0};
    const auto values = fem::render::sectionValues(*scene, field);
    REQUIRE(values->size() == scene->vertices().size());
    for (std::size_t v = 0; v < values->size(); ++v) {
        CHECK((*values)[v] == static_cast<float>(field.values[scene->vertexSamples()[v]]));
    }
}

// The caps of non-convex outlines (an angle) cover their area.
TEST_CASE("the triangles of a cap", "[render][section]")
{
    const std::vector<Vector2d> angle = {Vector2d(0, 0),       Vector2d(0.1, 0),
                                         Vector2d(0.1, 0.01),  Vector2d(0.01, 0.01),
                                         Vector2d(0.01, 0.15), Vector2d(0, 0.15)};
    const std::vector<std::uint32_t> triangles = fem::render::triangulate(angle);
    REQUIRE(triangles.size() == std::size_t{3} * (angle.size() - 2));
    double area = 0.0;
    for (std::size_t t = 0; t < triangles.size(); t += 3) {
        const Vector2d a = angle[triangles[t]];
        const Vector2d b = angle[triangles[t + 1]];
        const Vector2d c = angle[triangles[t + 2]];
        area += std::abs((b - a).x() * (c - a).y() - (b - a).y() * (c - a).x()) / 2;
    }
    CHECK(std::abs(area - (0.1 * 0.01 + 0.01 * 0.14)) <= 1e-15);
    CHECK(fem::render::triangulate(std::vector<Vector2d>{Vector2d(0, 0), Vector2d(1, 0)}).empty());
}
