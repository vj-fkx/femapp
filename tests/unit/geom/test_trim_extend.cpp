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
#include <span>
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

// --- T08: EXTEND (REQ-017-15, 16, 18) ----------------------------------------

namespace {

constexpr double kExact = 1e-9;

bool near(const Vec3& a, const Vec3& b)
{
    return (a - b).norm() <= kExact;
}

bool nearAngle(double a, double b)
{
    return std::abs(std::remainder(a - b, 2.0 * std::numbers::pi)) <= kExact;
}

template <typename Shape>
Shape shapeOf(const fem::geom::EntityShape& shape)
{
    REQUIRE(std::holds_alternative<Shape>(shape));
    return std::get<Shape>(shape);
}

} // namespace

TEST_CASE("EXTEND of a line goes straight on to the first edge", "[geom][trim_extend]")
{
    const Entity line = segment(1, Vec3(0, 0, 0), Vec3(1, 0, 0));
    const std::vector<Entity> all = {line,
                                     segment(2, Vec3(3, -1, 0), Vec3(3, 1, 0)),
                                     segment(3, Vec3(5, -1, 0), Vec3(5, 1, 0)),
                                     segment(4, Vec3(-2, -1, 0), Vec3(-2, 1, 0)),
                                     segment(5, Vec3(0.5, -1, 0), Vec3(0.5, 1, 0)),
                                     segment(6, Vec3(1, -1, 0), Vec3(1, 1, 0))};
    const EdgeSet edges(all);

    SECTION("the end nearer the click, to the first edge past it")
    {
        // The edge behind the end and the one through it do not count.
        const auto end = fem::geom::extendAt(line, 0.9, edges, kTol);
        REQUIRE(end.has_value());
        const auto out = shapeOf<LineEntity>(end.value_or(EntityShape{}));
        CHECK(near(out.start, Vec3(0, 0, 0)));
        CHECK(near(out.end, Vec3(3, 0, 0)));

        const auto start = fem::geom::extendAt(line, 0.2, edges, kTol);
        REQUIRE(start.has_value());
        const auto back = shapeOf<LineEntity>(start.value_or(EntityShape{}));
        CHECK(near(back.start, Vec3(-2, 0, 0)));
        CHECK(near(back.end, Vec3(1, 0, 0)));
    }
    SECTION("an edge far away, out of the box of the line")
    {
        const std::vector<Entity> far = {line, segment(7, Vec3(1000, -1, 0), Vec3(1000, 1, 0))};
        const auto end = fem::geom::extendAt(line, 0.9, EdgeSet(far), kTol);
        REQUIRE(end.has_value());
        CHECK(near(shapeOf<LineEntity>(end.value_or(EntityShape{})).end, Vec3(1000, 0, 0)));
    }
    SECTION("an edge that meets the way only in the view does not limit it")
    {
        const std::vector<Entity> above = {line, segment(8, Vec3(3, -1, 1), Vec3(3, 1, 1))};
        CHECK(fem::geom::extendAt(line, 0.9, EdgeSet(above), kTol).error() ==
              TrimError::NoBoundary);
    }
    SECTION("no edge but the line itself")
    {
        const std::vector<Entity> alone = {line};
        CHECK(fem::geom::extendAt(line, 0.9, EdgeSet(alone), kTol).error() ==
              TrimError::NoBoundary);
        CHECK(fem::geom::extendAt(line, 0.9, EdgeSet(std::span<const Entity>{}), kTol).error() ==
              TrimError::NoBoundary);
    }
}

TEST_CASE("EXTEND of an arc goes around its circle", "[geom][trim_extend]")
{
    const Entity arc = make(1, ArcEntity{.center = Vec3::Zero(),
                                         .radius = 1.0,
                                         .normal = Vec3::UnitZ(),
                                         .startAngle = 0.0,
                                         .endAngle = std::numbers::pi / 2.0});
    const std::vector<Entity> all = {arc, segment(2, Vec3(-0.6, -2, 0), Vec3(-0.6, 2, 0)),
                                     segment(3, Vec3(-2, -0.6, 0), Vec3(2, -0.6, 0))};
    const EdgeSet edges(all);
    const double tAtEnd = std::numbers::pi / 2.0 - 0.1;

    // Counterclockwise from the end, the line x = -0.6 at (-0.6, 0.8).
    const auto end = fem::geom::extendAt(arc, tAtEnd, edges, kTol);
    REQUIRE(end.has_value());
    const auto out = shapeOf<ArcEntity>(end.value_or(EntityShape{}));
    CHECK(nearAngle(out.startAngle, 0.0));
    CHECK(nearAngle(out.endAngle, std::atan2(0.8, -0.6)));

    // Clockwise from the start, y = -0.6 at (0.8, -0.6) before (-0.8, -0.6).
    const auto start = fem::geom::extendAt(arc, 0.1, edges, kTol);
    REQUIRE(start.has_value());
    const auto back = shapeOf<ArcEntity>(start.value_or(EntityShape{}));
    CHECK(nearAngle(back.startAngle, std::atan2(-0.6, 0.8)));
    CHECK(nearAngle(back.endAngle, std::numbers::pi / 2.0));

    SECTION("an edge through the other end does not close it")
    {
        const std::vector<Entity> through = {arc, segment(4, Vec3(1, -1, 0), Vec3(1, 1, 0))};
        CHECK(fem::geom::extendAt(arc, tAtEnd, EdgeSet(through), kTol).error() ==
              TrimError::NoBoundary);
    }
    SECTION("an arc turned over, about -Z")
    {
        const Entity down = make(5, ArcEntity{.center = Vec3::Zero(),
                                              .radius = 1.0,
                                              .normal = -Vec3::UnitZ(),
                                              .startAngle = 0.3,
                                              .endAngle = 1.2});
        const std::vector<Entity> withDown = {down, all[1], all[2]};
        const EdgeSet downEdges(withDown);
        const auto curve = fem::geom::curveOf(down);
        for (const double pick : {curve->domain().t0 + 0.05, curve->domain().t1 - 0.05}) {
            const auto grown = fem::geom::extendAt(down, pick, downEdges, kTol);
            REQUIRE(grown.has_value());
            const auto result = fem::geom::curveOf(make(5, grown.value_or(EntityShape{})));
            // The new end is on one of the two lines; the other end stays.
            const bool atEnd = pick > curve->domain().t0 + 0.5;
            const Vec3 moved = result->point(atEnd ? result->domain().t1 : result->domain().t0);
            const Vec3 kept = result->point(atEnd ? result->domain().t0 : result->domain().t1);
            CHECK(near(kept, curve->point(atEnd ? curve->domain().t0 : curve->domain().t1)));
            CHECK(std::abs(moved.norm() - 1.0) <= kExact);
            CHECK((std::abs(moved.x() + 0.6) <= kExact || std::abs(moved.y() + 0.6) <= kExact));
            CHECK(result->domain().t1 - result->domain().t0 >
                  curve->domain().t1 - curve->domain().t0);
        }
    }
}

TEST_CASE("EXTEND of an elliptical arc goes around its ellipse", "[geom][trim_extend]")
{
    const Vec3 normal = GENERATE(Vec3(Vec3::UnitZ()), Vec3(-Vec3::UnitZ()));
    const Entity arc = make(1, EllipseEntity{.center = Vec3::Zero(),
                                             .majorAxis = Vec3(2, 0, 0),
                                             .ratio = 0.5,
                                             .normal = normal,
                                             .startParameter = 0.0,
                                             .endParameter = std::numbers::pi / 2.0});
    const std::vector<Entity> all = {arc, segment(2, Vec3(-1, -2, 0), Vec3(-1, 2, 0)),
                                     segment(3, Vec3(-3, -0.25, 0), Vec3(3, -0.25, 0)),
                                     segment(4, Vec3(-3, 0.25, 0), Vec3(3, 0.25, 0))};
    const EdgeSet edges(all);
    // C(t) = (2 cos t, sin t) in the axes x and y = normal x x: with -Z the
    // arc runs below the X axis. On from the end, the way meets x = -1 at
    // t = 2 pi / 3; back from the start, it meets y = -0.25 (with +Z) or
    // y = 0.25 (with -Z) at t = -asin(1 / 4).
    INFO("normal z " << normal.z());
    const auto end = fem::geom::extendAt(arc, 1.4, edges, kTol);
    REQUIRE(end.has_value());
    const auto out = shapeOf<EllipseEntity>(end.value_or(EntityShape{}));
    CHECK(nearAngle(out.startParameter, 0.0));
    CHECK(nearAngle(out.endParameter, 2.0 * std::numbers::pi / 3.0));

    const auto start = fem::geom::extendAt(arc, 0.1, edges, kTol);
    REQUIRE(start.has_value());
    const auto back = shapeOf<EllipseEntity>(start.value_or(EntityShape{}));
    CHECK(nearAngle(back.startParameter, -std::asin(0.25)));
    CHECK(nearAngle(back.endParameter, std::numbers::pi / 2.0));
}

TEST_CASE("EXTEND of an open polyline moves its end piece", "[geom][trim_extend]")
{
    SECTION("straight pieces")
    {
        const Entity polyline =
            make(1, PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0)}});
        const std::vector<Entity> all = {polyline, segment(2, Vec3(-1, 3, 0), Vec3(3, 3, 0)),
                                         segment(3, Vec3(-2, -1, 0), Vec3(-2, 1, 0))};
        const EdgeSet edges(all);
        const auto end = fem::geom::extendAt(polyline, 1.9, edges, kTol);
        REQUIRE(end.has_value());
        const auto out = shapeOf<PolylineEntity>(end.value_or(EntityShape{}));
        REQUIRE(out.vertices.size() == 3);
        CHECK(near(out.vertices[0], Vec3(0, 0, 0)));
        CHECK(near(out.vertices[1], Vec3(1, 0, 0)));
        CHECK(near(out.vertices[2], Vec3(1, 3, 0)));

        const auto start = fem::geom::extendAt(polyline, 0.1, edges, kTol);
        REQUIRE(start.has_value());
        const auto back = shapeOf<PolylineEntity>(start.value_or(EntityShape{}));
        CHECK(near(back.vertices[0], Vec3(-2, 0, 0)));
        CHECK(near(back.vertices[2], Vec3(1, 1, 0)));
    }
    SECTION("the nearer end is the nearer along the polyline, not by parameter")
    {
        const Entity polyline =
            make(1, PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(10, 0, 0), Vec3(10, 1, 0)}});
        const std::vector<Entity> all = {polyline, segment(2, Vec3(9, 3, 0), Vec3(11, 3, 0)),
                                         segment(3, Vec3(-2, -1, 0), Vec3(-2, 1, 0))};
        const auto end = fem::geom::extendAt(polyline, 0.9, EdgeSet(all), kTol);
        REQUIRE(end.has_value());
        CHECK(
            near(shapeOf<PolylineEntity>(end.value_or(EntityShape{})).vertices[2], Vec3(10, 3, 0)));
    }
    SECTION("an arc piece goes around its circle, at either end")
    {
        // The quarter from (1, 0) to (2, 1) about (1, 1), counterclockwise;
        // on past (2, 1) it meets x = 1.5 at (1.5, 1 + sqrt(3) / 2), a
        // sweep of 5 pi / 6 in all.
        const double quarter = std::tan(std::numbers::pi / 8.0);
        const double grown = std::tan(5.0 * std::numbers::pi / 24.0);
        const Vec3 hit(1.5, 1.0 + std::numbers::sqrt3 / 2.0, 0.0);
        const Entity forward =
            make(1, PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(2, 1, 0)},
                                   .closed = false,
                                   .bulges = {0.0, quarter}});
        const Entity backward =
            make(2, PolylineEntity{.vertices = {Vec3(2, 1, 0), Vec3(1, 0, 0), Vec3(0, 0, 0)},
                                   .closed = false,
                                   .bulges = {-quarter, 0.0}});
        const std::vector<Entity> all = {forward, backward,
                                         segment(3, Vec3(1.5, 0.5, 0), Vec3(1.5, 3, 0))};
        const EdgeSet edges(all);

        const auto end = fem::geom::extendAt(forward, 1.9, edges, kTol);
        REQUIRE(end.has_value());
        const auto out = shapeOf<PolylineEntity>(end.value_or(EntityShape{}));
        CHECK(near(out.vertices[2], hit));
        CHECK(std::abs(out.bulges[1] - grown) <= kExact);
        CHECK(out.bulges[0] == 0.0);

        const auto start = fem::geom::extendAt(backward, 0.1, edges, kTol);
        REQUIRE(start.has_value());
        const auto back = shapeOf<PolylineEntity>(start.value_or(EntityShape{}));
        CHECK(near(back.vertices[0], hit));
        CHECK(std::abs(back.bulges[0] + grown) <= kExact);
        CHECK(near(back.vertices[2], Vec3(0, 0, 0)));
    }
}

TEST_CASE("EXTEND refuses what cannot be extended", "[geom][trim_extend]")
{
    const Entity edge = segment(9, Vec3(-5, -5, 0), Vec3(5, 5, 0));
    const std::vector<Entity> all = {edge};
    const EdgeSet edges(all);
    const std::vector<std::pair<std::string, EntityShape>> closed = {
        {"point", fem::geom::PointEntity{.position = Vec3(1, 0, 0)}},
        {"circle", CircleEntity{.center = Vec3::Zero(), .radius = 1.0, .normal = Vec3::UnitZ()}},
        {"ellipse", EllipseEntity{.center = Vec3::Zero(),
                                  .majorAxis = Vec3(2, 0, 0),
                                  .ratio = 0.5,
                                  .normal = Vec3::UnitZ(),
                                  .startParameter = 0.0,
                                  .endParameter = 2.0 * std::numbers::pi}},
        {"closed polyline",
         PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0)}, .closed = true}},
        {"spline", shapesAround(Vec3::Zero()).back().second},
    };
    for (const auto& [name, shape] : closed) {
        INFO(name);
        CHECK(fem::geom::extendAt(make(1, shape), 0.1, edges, kTol).error() ==
              TrimError::NotExtendable);
    }
}

// --- T09: the fence (REQ-017-14, 15) -----------------------------------------

namespace {

using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Layer;
using fem::geom::LayerId;

using Crossings = std::vector<std::pair<EntityId, double>>;

Drawing drawingOf(std::vector<Entity> entities, std::vector<Layer> layers = {})
{
    Drawing drawing;
    drawing.apply(DrawingEdit{.removed = {},
                              .added = std::move(entities),
                              .layersRemoved = {},
                              .layersAdded = std::move(layers)});
    return drawing;
}

bool sameCrossings(const Crossings& found, const Crossings& expected)
{
    if (found.size() != expected.size()) {
        return false;
    }
    for (std::size_t k = 0; k < found.size(); ++k) {
        if (found[k].first != expected[k].first ||
            std::abs(found[k].second - expected[k].second) > kExact) {
            return false;
        }
    }
    return true;
}

std::string text(const Crossings& crossings)
{
    std::string out;
    for (const auto& [id, t] : crossings) {
        out += std::to_string(static_cast<std::uint64_t>(id)) + "@" + std::to_string(t) + " ";
    }
    return out;
}

} // namespace

TEST_CASE("the fence in the top view crosses what it passes over", "[geom][trim_extend]")
{
    const Layer hidden{.id = LayerId{1}, .name = "Hidden", .color = {}, .visible = false};
    const Layer locked{
        .id = LayerId{2}, .name = "Locked", .color = {}, .visible = true, .locked = true};
    Entity onHidden = segment(5, Vec3(-1, 0, 0), Vec3(1, 0.1, 0));
    onHidden.layer = hidden.id;
    Entity onLocked = segment(6, Vec3(-1, -0.1, 0), Vec3(1, 0, 0));
    onLocked.layer = locked.id;
    const Drawing drawing = drawingOf(
        {segment(1, Vec3(-1, 0, 0), Vec3(1, 0, 0)), segment(2, Vec3(-1, 5, 0), Vec3(1, 5, 0)),
         make(3, CircleEntity{.center = Vec3::Zero(), .radius = 0.5, .normal = Vec3::UnitZ()}),
         // Above the others: the fence picks by the view.
         segment(4, Vec3(-1, 0.2, 10), Vec3(1, 0.2, 10)), onHidden, onLocked,
         make(7, fem::geom::PointEntity{.position = Vec3::Zero()}),
         // Tangent to the fence at (0, 0): it touches and does not cross.
         make(8, CircleEntity{.center = Vec3(1, 0, 0), .radius = 1.0, .normal = Vec3::UnitZ()})},
        {hidden, locked});
    const Ray a{.origin = Vec3(0, -1, 50), .direction = -Vec3::UnitZ()};
    const Ray b{.origin = Vec3(0, 1, 50), .direction = -Vec3::UnitZ()};

    // The circle twice: its first crossing from a is at (0, -0.5).
    const Crossings forward = fem::geom::fenceCrossings(drawing, a, b);
    INFO(text(forward));
    CHECK(sameCrossings(
        forward, {{EntityId{1}, 0.5}, {EntityId{3}, 1.5 * std::numbers::pi}, {EntityId{4}, 0.5}}));
    // From b, the first is at (0, 0.5).
    const Crossings backward = fem::geom::fenceCrossings(drawing, b, a);
    INFO(text(backward));
    CHECK(sameCrossings(
        backward, {{EntityId{1}, 0.5}, {EntityId{3}, 0.5 * std::numbers::pi}, {EntityId{4}, 0.5}}));
    // Two clicks on one ray make no fence.
    CHECK(fem::geom::fenceCrossings(drawing, a, a).empty());
}

TEST_CASE("the fence in an oblique orthographic view", "[geom][trim_extend]")
{
    // The fence stands on the segment from (0, -1, 0) to (0, 1, 0) of the
    // plane z = 0, leaning along the view.
    const Vec3 d = Vec3(1, 1, -2).normalized();
    const Ray a{.origin = Vec3(0, -1, 0) - 20.0 * d, .direction = d};
    const Ray b{.origin = Vec3(0, 1, 0) - 20.0 * d, .direction = d};
    // At z = 1 the fence is the segment from (-0.5, -1.5, 1) to (-0.5, 0.5, 1).
    const Drawing drawing = drawingOf({segment(1, Vec3(-1, 0, 0), Vec3(1, 0, 0)),
                                       segment(2, Vec3(-3, 0, 1), Vec3(3, 0, 1)),
                                       segment(3, Vec3(-3, 3, 0), Vec3(3, 3, 0))});
    const Crossings found = fem::geom::fenceCrossings(drawing, a, b);
    INFO(text(found));
    CHECK(sameCrossings(found, {{EntityId{1}, 0.5}, {EntityId{2}, 2.5 / 6.0}}));
}

TEST_CASE("the fence in a perspective view is a wedge from the eye", "[geom][trim_extend]")
{
    // From the eye through (1, -1, 0) and (1, 1, 0): at z = 5 the wedge
    // spans x = 0.5, |y| <= 0.5; behind the eye there is none.
    const Vec3 eye(0, 0, 10);
    const Ray a{.origin = eye, .direction = Vec3(1, -1, -10)};
    const Ray b{.origin = eye, .direction = Vec3(1, 1, -10)};
    const Drawing drawing = drawingOf({segment(1, Vec3(0, 0, 0), Vec3(2, 0, 0)),
                                       segment(2, Vec3(0, 0.25, 5), Vec3(2, 0.25, 5)),
                                       segment(3, Vec3(0, 0.75, 5), Vec3(2, 0.75, 5)),
                                       segment(4, Vec3(-2, 0, 15), Vec3(0, 0, 15))});
    const Crossings found = fem::geom::fenceCrossings(drawing, a, b);
    INFO(text(found));
    CHECK(sameCrossings(found, {{EntityId{1}, 0.5}, {EntityId{2}, 0.25}}));
}
