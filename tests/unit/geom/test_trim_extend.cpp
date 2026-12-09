#include <fem/geom/command_input.hpp>
#include <fem/geom/construction.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/modify.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <numbers>
#include <string>
#include <utility>
#include <variant>
#include <vector>

// Feature 017 (design §5.4; REQ-017-14 to 18): the parameter of a click,
// the cuts, TRIM, EXTEND and the fence.

namespace {

using fem::geom::ArcEntity;
using fem::geom::CircleEntity;
using fem::geom::Curve;
using fem::geom::EllipseEntity;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::EntityShape;
using fem::geom::LineEntity;
using fem::geom::PolylineEntity;
using fem::geom::Ray;
using fem::geom::SplineEntity;
using fem::geom::Vec3;

constexpr int kDense = 100000;

double distanceToRay(const Ray& ray, const Vec3& x)
{
    const Vec3 d = ray.direction.normalized();
    const Vec3 r = x - ray.origin;
    return (r - r.dot(d) * d).norm();
}

// The least distance from the line of the ray to the curve, by a dense
// search.
double denseLeast(const Curve& curve, const Ray& ray)
{
    const auto domain = curve.domain();
    double least = std::numeric_limits<double>::infinity();
    for (int k = 0; k <= kDense; ++k) {
        const double t = domain.t0 + (domain.t1 - domain.t0) * k / kDense;
        least = std::min(least, distanceToRay(ray, curve.point(t)));
    }
    return least;
}

std::vector<std::pair<std::string, EntityShape>> shapesAround(const Vec3& at)
{
    const Vec3 tilted = Vec3(1.0, -2.0, 3.0).normalized();
    std::vector<std::pair<std::string, EntityShape>> shapes = {
        {"line", LineEntity{.start = at + Vec3(-2, -1, 0), .end = at + Vec3(3, 2, 1)}},
        {"polyline", PolylineEntity{.vertices = {at + Vec3(-2, 0, 0), at + Vec3(0, 0, 0),
                                                 at + Vec3(1, 2, 0), at + Vec3(3, 2, 0)},
                                    .closed = true,
                                    .bulges = {0.0, 0.8, -0.5, 0.3},
                                    .normal = Vec3::UnitZ()}},
        {"tilted circle", CircleEntity{.center = at, .radius = 2.0, .normal = tilted}},
        {"arc", ArcEntity{.center = at + Vec3(0, 1, 0),
                          .radius = 1.5,
                          .normal = Vec3::UnitZ(),
                          .startAngle = 4.0,
                          .endAngle = 2.0}},
        {"ellipse", EllipseEntity{.center = at,
                                  .majorAxis = Vec3(3, 1, 0),
                                  .ratio = 0.3,
                                  .normal = Vec3::UnitZ(),
                                  .startParameter = 0.5,
                                  .endParameter = 5.0}},
    };
    const std::vector<Vec3> fit = {at + Vec3(-3, 0, 0), at + Vec3(-1, 2, 1), at + Vec3(1, -1, 0),
                                   at + Vec3(3, 1, -1)};
    const auto spline = fem::geom::splineThroughPoints(fit, false, 1e-9);
    REQUIRE(spline.has_value());
    shapes.emplace_back("spline", spline.value_or(SplineEntity{}));
    return shapes;
}

} // namespace

TEST_CASE("the parameter of a click is the point nearest the ray", "[geom][trim_extend]")
{
    const double far = GENERATE(0.0, 1e6);
    const Vec3 at(far, -far, 0.0);
    const double tol = 1e-9 * (1.0 + far);
    // Targets around the shapes, some on them and some beside them.
    const std::vector<Vec3> targets = {at + Vec3(0.3, 0.2, 0), at + Vec3(2.5, 1.8, 0.4),
                                       at + Vec3(-1.5, 0.5, 0), at + Vec3(1.0, -1.2, 0.8),
                                       at + Vec3(-2.6, 1.9, -0.3)};
    for (const auto& [name, shape] : shapesAround(at)) {
        const auto curve = fem::geom::curveOf(Entity{.id = EntityId{1}, .shape = shape});
        REQUIRE(curve != nullptr);
        for (const Vec3& target : targets) {
            // The view from the top, an oblique orthographic view and a
            // perspective one from an eye.
            const Vec3 eye = at + Vec3(8, -15, 20);
            const std::vector<std::pair<std::string, Ray>> rays = {
                {"top", Ray{.origin = target + Vec3(0, 0, 50), .direction = -Vec3::UnitZ()}},
                {"oblique", Ray{.origin = target + Vec3(-10, -10, 20),
                                .direction = Vec3(1, 1, -2).normalized()}},
                {"perspective", Ray{.origin = eye, .direction = (target - eye).normalized()}},
            };
            for (const auto& [view, ray] : rays) {
                INFO(name << ", " << view << " view, at " << far);
                const double t = fem::geom::pickParameter(*curve, ray, tol);
                const auto domain = curve->domain();
                CHECK(domain.t0 <= t);
                CHECK(t <= domain.t1);
                const double found = distanceToRay(ray, curve->point(t));
                CHECK(found <= denseLeast(*curve, ray) + 1e-9 * (1.0 + far));
            }
        }
    }
}

TEST_CASE("a click on the axis of a circle picks its start", "[geom][trim_extend]")
{
    const auto curve = fem::geom::curveOf(Entity{
        .id = EntityId{1},
        .shape = CircleEntity{.center = Vec3::Zero(), .radius = 1.0, .normal = Vec3::UnitZ()}});
    const Ray axis{.origin = Vec3(0, 0, 10), .direction = -Vec3::UnitZ()};
    CHECK(fem::geom::pickParameter(*curve, axis, 1e-9) == curve->domain().t0);
}

// --- T07: the edges and TRIM (REQ-017-14, 16 to 18) -------------------------

namespace {

using fem::geom::EdgeSet;
using fem::geom::TrimError;

constexpr double kTol = 1e-9;

Entity make(std::uint64_t id, EntityShape shape)
{
    return Entity{.id = EntityId{id}, .shape = std::move(shape)};
}

Entity segment(std::uint64_t id, const Vec3& a, const Vec3& b)
{
    return make(id, LineEntity{.start = a, .end = b});
}

const LineEntity& lineOf(const EntityShape& shape)
{
    REQUIRE(std::holds_alternative<LineEntity>(shape));
    return std::get<LineEntity>(shape);
}

bool same(const Vec3& a, const Vec3& b)
{
    return (a - b).norm() <= 1e-12;
}

} // namespace

TEST_CASE("the cuts of each shape with each shape are on both", "[geom][trim_extend]")
{
    // Targets around the origin, and edges that cross them.
    const std::vector<Entity> targets = {
        segment(1, Vec3(-3, 0.1, 0), Vec3(3, -0.2, 0)),
        make(2, ArcEntity{.center = Vec3(0, -2, 0),
                          .radius = 2.2,
                          .normal = Vec3::UnitZ(),
                          .startAngle = 0.3,
                          .endAngle = 2.8}),
        make(3, CircleEntity{.center = Vec3::Zero(), .radius = 1.7, .normal = Vec3::UnitZ()}),
        make(4, EllipseEntity{.center = Vec3::Zero(),
                              .majorAxis = Vec3(2.5, 0, 0),
                              .ratio = 0.5,
                              .normal = Vec3::UnitZ()}),
        make(5, PolylineEntity{.vertices = {Vec3(-3, -1, 0), Vec3(-1, 1, 0), Vec3(1, -1, 0),
                                            Vec3(3, 1, 0)},
                               .bulges = {0.0, 0.5, 0.0}}),
    };
    const auto spline = fem::geom::splineThroughPoints(
        std::vector{Vec3(-3, 0, 0), Vec3(-1, 1, 0), Vec3(1, -1, 0), Vec3(3, 0.5, 0)}, false, kTol);
    REQUIRE(spline.has_value());
    std::vector<Entity> all = targets;
    all.push_back(make(6, spline.value_or(SplineEntity{})));
    all.push_back(segment(7, Vec3(0.5, -4, 0), Vec3(0.7, 4, 0)));
    all.push_back(make(8, CircleEntity{.center = Vec3(-1.2, 0, 0), .radius = 0.9}));

    const EdgeSet edges(all);
    CHECK(edges.size() == all.size());
    for (const Entity& target : all) {
        INFO("entity " << static_cast<int>(target.id));
        const auto curve = fem::geom::curveOf(target);
        const auto cuts = edges.cutsOf(target.id, *curve, kTol);
        CHECK(cuts.size() >= 2); // every one is crossed by the line 7 and the circle 8
        CHECK(std::ranges::is_sorted(cuts));
        for (const double t : cuts) {
            const Vec3 p = curve->point(t);
            // On another curve of the set.
            double nearest = std::numeric_limits<double>::infinity();
            for (const Entity& other : all) {
                if (other.id != target.id) {
                    nearest = std::min(
                        nearest,
                        fem::geom::closestPoint(*fem::geom::curveOf(other), p, kTol).distance);
                }
            }
            CHECK(nearest <= 1e-8);
        }
    }
}

TEST_CASE("TRIM of an open entity keeps the parts outside the cuts", "[geom][trim_extend]")
{
    const Entity line = segment(1, Vec3(0, 0, 0), Vec3(10, 0, 0));
    const std::vector<Entity> all = {line, segment(2, Vec3(3, -1, 0), Vec3(3, 1, 0)),
                                     segment(3, Vec3(7, -1, 0), Vec3(7, 1, 0))};
    const EdgeSet edges(all);

    SECTION("the middle: two pieces, the first from the start")
    {
        const auto result = fem::geom::trimAt(line, 0.5, edges, kTol);
        REQUIRE(result.has_value());
        REQUIRE(result->kept.size() == 2);
        CHECK(same(lineOf(result->kept[0]).start, Vec3(0, 0, 0)));
        CHECK(same(lineOf(result->kept[0]).end, Vec3(3, 0, 0)));
        CHECK(same(lineOf(result->kept[1]).start, Vec3(7, 0, 0)));
        CHECK(same(lineOf(result->kept[1]).end, Vec3(10, 0, 0)));
    }
    SECTION("an end: one piece")
    {
        const auto result = fem::geom::trimAt(line, 0.85, edges, kTol);
        REQUIRE(result.has_value());
        REQUIRE(result->kept.size() == 1);
        CHECK(same(lineOf(result->kept[0]).end, Vec3(7, 0, 0)));
        const auto start = fem::geom::trimAt(line, 0.1, edges, kTol);
        REQUIRE(start.has_value());
        REQUIRE(start->kept.size() == 1);
        CHECK(same(lineOf(start->kept[0]).start, Vec3(3, 0, 0)));
    }
    SECTION("a shared stretch cuts at both of its ends")
    {
        const std::vector<Entity> overlap = {line, segment(4, Vec3(4, 0, 0), Vec3(6, 0, 0))};
        const auto result = fem::geom::trimAt(line, 0.5, EdgeSet(overlap), kTol);
        REQUIRE(result.has_value());
        REQUIRE(result->kept.size() == 2);
        CHECK(same(lineOf(result->kept[0]).end, Vec3(4, 0, 0)));
        CHECK(same(lineOf(result->kept[1]).start, Vec3(6, 0, 0)));
    }
    SECTION("two edges through one point give one cut")
    {
        const std::vector<Entity> twice = {line, segment(5, Vec3(3, -1, 0), Vec3(3, 1, 0)),
                                           segment(6, Vec3(2, -1, 0), Vec3(4, 1, 0))};
        const auto curve = fem::geom::curveOf(line);
        CHECK(EdgeSet(twice).cutsOf(line.id, *curve, kTol).size() == 1);
    }
    SECTION("an edge that touches an end does not cut")
    {
        const std::vector<Entity> touch = {line, segment(7, Vec3(10, -1, 0), Vec3(10, 1, 0))};
        CHECK(fem::geom::trimAt(line, 0.5, EdgeSet(touch), kTol).error() == TrimError::NoCut);
    }
}

TEST_CASE("curves that cross only in the view do not cut", "[geom][trim_extend]")
{
    const Entity line = segment(1, Vec3(0, 0, 0), Vec3(10, 0, 0));
    const std::vector<Entity> all = {
        line, segment(2, Vec3(5, -1, 1), Vec3(5, 1, 1)),
        make(3, CircleEntity{.center = Vec3(2, 0, 0.5), .radius = 1.0, .normal = Vec3::UnitZ()})};
    const auto result = fem::geom::trimAt(line, 0.5, EdgeSet(all), kTol);
    REQUIRE_FALSE(result.has_value());
    CHECK(result.error() == TrimError::NoCut);
}

TEST_CASE("TRIM of a closed entity opens it", "[geom][trim_extend]")
{
    const Entity circle =
        make(1, CircleEntity{.center = Vec3::Zero(), .radius = 1.0, .normal = Vec3::UnitZ()});
    const auto curve = fem::geom::curveOf(circle);

    SECTION("two cuts: the part away from the pick stays, as an arc")
    {
        const std::vector<Entity> all = {circle, segment(2, Vec3(-2, 0, 0), Vec3(2, 0, 0))};
        const double top = std::numbers::pi / 2.0;
        const auto result = fem::geom::trimAt(circle, top, EdgeSet(all), kTol);
        REQUIRE(result.has_value());
        REQUIRE(result->kept.size() == 1);
        REQUIRE(std::holds_alternative<ArcEntity>(result->kept[0]));
        const auto arc = std::get<ArcEntity>(result->kept[0]);
        CHECK(std::abs(arc.startAngle - std::numbers::pi) <= 1e-12);
        CHECK(std::abs(arc.endAngle) <= 1e-12); // the lower half, across nothing
        // A pick below keeps the upper half, from 0 to pi.
        const auto lower = fem::geom::trimAt(circle, 1.5 * std::numbers::pi, EdgeSet(all), kTol);
        REQUIRE(lower.has_value());
        const auto upper = std::get<ArcEntity>(lower->kept[0]);
        CHECK(std::abs(upper.startAngle) <= 1e-12);
        CHECK(std::abs(upper.endAngle - std::numbers::pi) <= 1e-12);
    }
    SECTION("the part taken across the seam")
    {
        const std::vector<Entity> all = {circle, segment(2, Vec3(0.5, -2, 0), Vec3(0.5, 2, 0))};
        const auto result = fem::geom::trimAt(circle, 0.0, EdgeSet(all), kTol);
        REQUIRE(result.has_value());
        const auto arc = std::get<ArcEntity>(result->kept[0]);
        CHECK(std::abs(arc.startAngle - std::numbers::pi / 3.0) <= 1e-12);
        CHECK(std::abs(arc.endAngle - 5.0 * std::numbers::pi / 3.0) <= 1e-12);
    }
    SECTION("one cut is not enough")
    {
        const std::vector<Entity> all = {circle, segment(2, Vec3(0, 0, 0), Vec3(2, 0, 0))};
        CHECK(fem::geom::trimAt(circle, 1.0, EdgeSet(all), kTol).error() ==
              TrimError::OneCutOnClosed);
    }
    SECTION("a closed polyline opens into an open one")
    {
        const Entity square = make(3, PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(4, 0, 0),
                                                                  Vec3(4, 4, 0), Vec3(0, 4, 0)},
                                                     .closed = true});
        const std::vector<Entity> all = {square, segment(4, Vec3(2, -1, 0), Vec3(2, 5, 0))};
        const auto result = fem::geom::trimAt(square, 0.25, EdgeSet(all), kTol);
        REQUIRE(result.has_value());
        const auto open = std::get<PolylineEntity>(result->kept[0]);
        CHECK_FALSE(open.closed);
        // The pick is on the left half of the bottom: the right side stays,
        // from the cut on the bottom round to the one on the top.
        REQUIRE(open.vertices.size() == 4);
        CHECK(same(open.vertices.front(), Vec3(2, 0, 0)));
        CHECK(same(open.vertices[1], Vec3(4, 0, 0)));
        CHECK(same(open.vertices.back(), Vec3(2, 4, 0)));
    }
}

TEST_CASE("the edges follow the edits, beside the index", "[geom][trim_extend]")
{
    const Entity line = segment(1, Vec3(0, 0, 0), Vec3(10, 0, 0));
    EdgeSet edges(std::vector{line, segment(2, Vec3(3, -1, 0), Vec3(3, 1, 0))});
    const auto curve = fem::geom::curveOf(line);
    const auto first = edges.cutsOf(line.id, *curve, kTol);
    REQUIRE(first.size() == 1);
    CHECK(std::abs(first.front() - 0.3) <= 1e-12);

    // The edge 2 is replaced by one at x = 6.
    edges.update(std::vector{EntityId{2}}, std::vector{segment(3, Vec3(6, -1, 0), Vec3(6, 1, 0))});
    CHECK(edges.pending() == 1);
    CHECK(edges.size() == 2);
    const auto moved = edges.cutsOf(line.id, *curve, kTol);
    REQUIRE(moved.size() == 1);
    CHECK(std::abs(moved.front() - 0.6) <= 1e-12);

    // Many more: the index is built again, and the cuts are the same.
    std::vector<Entity> many;
    for (std::uint64_t k = 0; k <= EdgeSet::kRebuildAbove; ++k) {
        const double x = 20.0 + static_cast<double>(k);
        many.push_back(segment(100 + k, Vec3(x, -1, 0), Vec3(x, 1, 0)));
    }
    edges.update({}, many);
    CHECK(edges.pending() == 0);
    CHECK(edges.size() == 2 + many.size());
    const auto after = edges.cutsOf(line.id, *curve, kTol);
    REQUIRE(after.size() == 1);
    CHECK(std::abs(after.front() - 0.6) <= 1e-12);
    // An edge of the set never cuts itself.
    const EdgeSet self(std::vector{line});
    CHECK(self.cutsOf(line.id, *curve, kTol).empty());
}
