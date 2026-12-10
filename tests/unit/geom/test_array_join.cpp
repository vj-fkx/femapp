#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/plane_frame.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

// Feature 017 (design §5.6; REQ-017-24, 25): the placements of the arrays.

namespace {

using fem::geom::PolarArray;
using fem::geom::RectArray;
using fem::geom::Similarity;
using fem::geom::Vec3;

constexpr double kPi = std::numbers::pi;

void requireNear(const Vec3& a, const Vec3& b, double tol)
{
    INFO("(" << a.transpose() << ") vs (" << b.transpose() << ")");
    CHECK((a - b).norm() <= tol);
}

// Whether the placement maps x to y; also that it keeps the scale.
void requireMaps(const Similarity& s, const Vec3& x, const Vec3& y, double tol)
{
    CHECK(s.scale == 1.0);
    CHECK_FALSE(s.reflects());
    requireNear(s.apply(x), y, tol);
}

} // namespace

TEST_CASE("the rectangular array places the copies by columns, rows and levels", "[geom][array]")
{
    const double far = GENERATE(0.0, 1e6);
    const double tol = 1e-9 * (1.0 + far);
    const Vec3 x(far + 1.0, -far + 2.0, far + 3.0);
    const std::vector<Similarity> all = fem::geom::placements(
        RectArray{.columns = 3, .rows = 2, .levels = 2, .dx = 5.0, .dy = -4.0, .dz = 2.5});
    REQUIRE(all.size() == 12);
    requireMaps(all.front(), x, x, 0.0);
    std::size_t n = 0;
    for (int k = 0; k < 2; ++k) {
        for (int j = 0; j < 2; ++j) {
            for (int i = 0; i < 3; ++i) {
                INFO("column " << i << ", row " << j << ", level " << k);
                requireMaps(all[n++], x, x + Vec3(5.0 * i, -4.0 * j, 2.5 * k), tol);
            }
        }
    }
    // One level by default.
    CHECK(fem::geom::placements(RectArray{.columns = 4, .rows = 3, .dx = 1, .dy = 1}).size() == 12);
    CHECK(fem::geom::placements(RectArray{}).size() == 1);
    CHECK_THROWS_AS(fem::geom::placements(RectArray{.columns = 0}), std::invalid_argument);
    CHECK_THROWS_AS(fem::geom::placements(RectArray{.levels = -1}), std::invalid_argument);
}

TEST_CASE("the polar array turns the copies about the center", "[geom][array]")
{
    const double far = GENERATE(0.0, 1e6);
    const double tol = 1e-9 * (1.0 + far);
    const Vec3 center(far, far + 1.0, -far);
    // A point 10 to the right of the center, 2 above its plane.
    const Vec3 x = center + Vec3(10, 0, 2);
    const auto around = [&](double angle) {
        return Vec3(center + Vec3(10 * std::cos(angle), 10 * std::sin(angle), 2));
    };

    SECTION("a whole turn: 360 / n apart, either way")
    {
        const double sign = GENERATE(1.0, -1.0);
        const std::vector<Similarity> all = fem::geom::placements(
            PolarArray{.center = center, .items = 6, .fillRadians = sign * 2.0 * kPi}, x);
        REQUIRE(all.size() == 6);
        for (std::size_t k = 0; k < 6; ++k) {
            INFO("item " << k);
            requireMaps(all[k], x, around(sign * static_cast<double>(k) * kPi / 3.0), tol);
        }
    }
    SECTION("a part of a turn: the last at the angle")
    {
        const std::vector<Similarity> all = fem::geom::placements(
            PolarArray{.center = center, .items = 4, .fillRadians = -kPi / 2.0}, x);
        REQUIRE(all.size() == 4);
        for (std::size_t k = 0; k < 4; ++k) {
            INFO("item " << k);
            requireMaps(all[k], x, around(-static_cast<double>(k) * kPi / 6.0), tol);
        }
        // One item: only the original.
        CHECK(fem::geom::placements(PolarArray{.center = center, .items = 1, .fillRadians = 1.0}, x)
                  .size() == 1);
    }
    SECTION("without Rotate the copies only move, as the reference turns")
    {
        const Vec3 reference = center + Vec3(0, 10, 0);
        const std::vector<Similarity> all = fem::geom::placements(
            PolarArray{.center = center, .items = 4, .rotate = false}, reference);
        REQUIRE(all.size() == 4);
        for (std::size_t k = 0; k < 4; ++k) {
            INFO("item " << k);
            CHECK(all[k].q == Eigen::Matrix3d::Identity());
            const double angle = static_cast<double>(k) * kPi / 2.0;
            const Vec3 moved =
                center + Vec3(-10 * std::sin(angle), 10 * std::cos(angle), 0) - reference;
            requireMaps(all[k], reference, reference + moved, tol);
            // Another point moves the same way: no turn.
            requireMaps(all[k], x, x + moved, tol);
        }
    }
    SECTION("refusals")
    {
        CHECK_THROWS_AS(fem::geom::placements(PolarArray{.items = 0}, x), std::invalid_argument);
        CHECK_THROWS_AS(fem::geom::placements(PolarArray{.fillRadians = std::nan("")}, x),
                        std::invalid_argument);
    }
}

namespace {

using fem::geom::ArcEntity;
using fem::geom::CircleEntity;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::EntityShape;
using fem::geom::LineEntity;
using fem::geom::PolylineEntity;

double lengthOf(const EntityShape& shape)
{
    return fem::geom::length(*fem::geom::curveOf(Entity{.id = EntityId{1}, .shape = shape}));
}

// The ends of a shape (its curve at the ends of its domain).
std::pair<Vec3, Vec3> endsOf(const EntityShape& shape)
{
    const std::unique_ptr<fem::geom::Curve> curve =
        fem::geom::curveOf(Entity{.id = EntityId{1}, .shape = shape});
    const fem::geom::Interval d = curve->domain();
    return {curve->point(d.t0), curve->point(d.t1)};
}

// A drawing of the shapes, with the ids 1, 2, ...
Drawing drawingOf(const std::vector<EntityShape>& shapes)
{
    std::vector<Entity> entities;
    entities.reserve(shapes.size());
    for (std::size_t i = 0; i < shapes.size(); ++i) {
        entities.push_back(Entity{.id = EntityId{i + 1}, .shape = shapes[i]});
    }
    Drawing drawing;
    drawing.apply(DrawingEdit{.removed = {}, .added = std::move(entities)});
    return drawing;
}

fem::geom::Joined joinOf(const Drawing& drawing, const std::vector<EntityId>& ids)
{
    const std::optional<fem::geom::Joined> out = fem::geom::joined(drawing, ids);
    REQUIRE(out.has_value());
    return out.value_or(fem::geom::Joined{});
}

std::vector<EntityId> idsOf(std::initializer_list<std::uint64_t> values)
{
    std::vector<EntityId> out;
    for (const std::uint64_t v : values) {
        out.push_back(EntityId{v});
    }
    return out;
}

template <typename Shape>
Shape as(const EntityShape& shape)
{
    REQUIRE(std::holds_alternative<Shape>(shape));
    return std::get<Shape>(shape);
}

} // namespace

TEST_CASE("EXPLODE gives a line or an arc for each piece", "[geom][explode]")
{
    const double tol = 1e-9;
    const double tilt = GENERATE(0.0, 0.8);
    const Eigen::Isometry3d place =
        Eigen::Translation3d(3, -2, 7) * Eigen::AngleAxisd(tilt, Vec3(1, 2, -1).normalized());
    // A slot: two lines and two half circles, one of them clockwise.
    const PolylineEntity slot{.vertices = {place * Vec3(0, 0, 0), place * Vec3(10, 0, 0),
                                           place * Vec3(10, 4, 0), place * Vec3(0, 4, 0),
                                           place * Vec3(0, 4, 0)},
                              .closed = true,
                              .bulges = {0.0, 1.0, 0.0, 0.0, 1.0},
                              .normal = place.linear() * Vec3::UnitZ()};
    const std::vector<EntityShape> pieces = fem::geom::exploded(slot);
    // The piece of no length is left out.
    REQUIRE(pieces.size() == 4);
    CHECK(std::holds_alternative<LineEntity>(pieces[0]));
    CHECK(std::holds_alternative<ArcEntity>(pieces[1]));
    CHECK(std::holds_alternative<LineEntity>(pieces[2]));
    CHECK(std::holds_alternative<ArcEntity>(pieces[3]));
    double total = 0.0;
    for (const EntityShape& piece : pieces) {
        total += lengthOf(piece);
    }
    CHECK(std::abs(total - lengthOf(slot)) <= 1e-9);
    CHECK(std::abs(total - (20.0 + 4.0 * kPi)) <= 1e-9);
    // The arcs keep the plane and their ends are the vertices.
    const auto arc = as<ArcEntity>(pieces[1]);
    CHECK((arc.normal - slot.normal).norm() <= 1e-12);
    requireNear(arc.center, place * Vec3(10, 2, 0), tol);
    const auto [from, to] = endsOf(arc);
    requireNear(from, place * Vec3(10, 0, 0), tol);
    requireNear(to, place * Vec3(10, 4, 0), tol);

    SECTION("a clockwise piece runs from its end")
    {
        const PolylineEntity hook{.vertices = {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(8, 0, 0)},
                                  .bulges = {0.0, -0.5}};
        const std::vector<EntityShape> parts = fem::geom::exploded(hook);
        REQUIRE(parts.size() == 2);
        const auto [a, b] = endsOf(parts[1]);
        requireNear(a, Vec3(8, 0, 0), tol);
        requireNear(b, Vec3(4, 0, 0), tol);
        CHECK(std::abs(lengthOf(parts[0]) + lengthOf(parts[1]) - lengthOf(hook)) <= 1e-9);
    }
}

TEST_CASE("JOIN makes a line, an arc, a circle or a polyline", "[geom][join]")
{
    SECTION("collinear lines, also reversed, give a line")
    {
        const Drawing d = drawingOf({LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(5, 0, 0)},
                                     LineEntity{.start = Vec3(10, 0, 0), .end = Vec3(5, 0, 0)},
                                     LineEntity{.start = Vec3(10, 0, 0), .end = Vec3(12, 0, 0)}});
        const fem::geom::Joined j = joinOf(d, idsOf({2, 1, 3}));
        CHECK(j.used == idsOf({2, 1, 3}));
        CHECK(j.leftOut.empty());
        const auto line = as<LineEntity>(j.shape);
        // From the first chosen, in its way: (10, 0) to (5, 0), then grown at both ends.
        // The first chosen runs from (10, 0) to (5, 0): the line goes that way.
        requireNear(line.start, Vec3(12, 0, 0), 1e-12);
        requireNear(line.end, Vec3(0, 0, 0), 1e-12);
    }
    SECTION("lines that turn give a polyline, closed when they close")
    {
        const Drawing d = drawingOf({LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(4, 0, 0)},
                                     LineEntity{.start = Vec3(4, 0, 0), .end = Vec3(4, 3, 0)},
                                     LineEntity{.start = Vec3(0, 3, 0), .end = Vec3(4, 3, 0)},
                                     LineEntity{.start = Vec3(0, 3, 0), .end = Vec3(0, 0, 0)}});
        const auto open = as<PolylineEntity>(joinOf(d, idsOf({1, 2, 3})).shape);
        CHECK_FALSE(open.closed);
        CHECK(open.vertices.size() == 4);
        CHECK(open.bulges.empty());
        const auto square = as<PolylineEntity>(joinOf(d, idsOf({1, 2, 3, 4})).shape);
        CHECK(square.closed);
        REQUIRE(square.vertices.size() == 4);
        CHECK(std::abs(lengthOf(square) - 14.0) <= 1e-12);
    }
    SECTION("arcs of one circle give an arc, or a circle when they close")
    {
        const Vec3 c(1, 2, 3);
        const ArcEntity first{.center = c, .radius = 2.0, .startAngle = 0.0, .endAngle = kPi / 2.0};
        const ArcEntity second{
            .center = c, .radius = 2.0, .startAngle = kPi / 2.0, .endAngle = kPi};
        const ArcEntity rest{.center = c, .radius = 2.0, .startAngle = kPi, .endAngle = 2.0 * kPi};
        const Drawing d = drawingOf({first, second, rest});
        const auto arc = as<ArcEntity>(joinOf(d, idsOf({2, 1})).shape);
        const auto [from, to] = endsOf(arc);
        requireNear(from, c + Vec3(2, 0, 0), 1e-12);
        requireNear(to, c + Vec3(-2, 0, 0), 1e-12);
        const auto circle = as<CircleEntity>(joinOf(d, idsOf({1, 2, 3})).shape);
        CHECK((circle.center - c).norm() <= 1e-12);
        CHECK(circle.radius == 2.0);
        // The same arc with the opposite normal goes the other way: still one circle.
        // Counterclockwise about -Z from (2, 0) to (-2, 0): through (0, -2).
        const fem::geom::PlaneFrame down = fem::geom::planeFrame(-Vec3::UnitZ());
        const auto angle = [&](const Vec3& r) { return std::atan2(r.dot(down.y), r.dot(down.x)); };
        const ArcEntity flipped{.center = c,
                                .radius = 2.0,
                                .normal = -Vec3::UnitZ(),
                                .startAngle = angle(Vec3(2, 0, 0)),
                                .endAngle = angle(Vec3(-2, 0, 0))};
        const Drawing e = drawingOf({first, second, flipped});
        CHECK(std::holds_alternative<CircleEntity>(joinOf(e, idsOf({1, 2, 3})).shape));
    }
    SECTION("lines, arcs and polylines give a polyline in the plane of the arcs")
    {
        const Drawing d =
            drawingOf({PolylineEntity{.vertices = {Vec3(0, 5, 0), Vec3(0, 0, 0), Vec3(10, 0, 0)}},
                       ArcEntity{.center = Vec3(10, 2, 0),
                                 .radius = 2.0,
                                 .startAngle = -kPi / 2.0,
                                 .endAngle = kPi / 2.0},
                       LineEntity{.start = Vec3(5, 4, 0), .end = Vec3(10, 4, 0)},
                       // Off the plane of the arc: left out.
                       LineEntity{.start = Vec3(5, 4, 0), .end = Vec3(5, 4, 3)}});
        const fem::geom::Joined j = joinOf(d, idsOf({1, 2, 3, 4}));
        CHECK(j.used == idsOf({1, 2, 3}));
        CHECK(j.leftOut == idsOf({4}));
        const auto p = as<PolylineEntity>(j.shape);
        REQUIRE(p.vertices.size() == 5);
        REQUIRE(p.bulges.size() == 4);
        CHECK(std::abs(p.bulges[2] - 1.0) <= 1e-12);
        CHECK(std::abs(lengthOf(p) - (5.0 + 10.0 + 2.0 * kPi + 5.0)) <= 1e-9);
    }
    SECTION("a 3D chain without arcs")
    {
        const Drawing d = drawingOf({LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(1, 0, 0)},
                                     LineEntity{.start = Vec3(1, 0, 0), .end = Vec3(1, 0, 1)},
                                     LineEntity{.start = Vec3(1, 0, 1), .end = Vec3(1, 1, 1)}});
        const auto p = as<PolylineEntity>(joinOf(d, idsOf({1, 2, 3})).shape);
        CHECK(p.vertices.size() == 4);
        CHECK(p.vertices.back() == Vec3(1, 1, 1));
    }
    SECTION("a branch goes to the first in the selection")
    {
        const Drawing d = drawingOf({LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(5, 0, 0)},
                                     LineEntity{.start = Vec3(5, 0, 0), .end = Vec3(10, 0, 0)},
                                     LineEntity{.start = Vec3(5, 0, 0), .end = Vec3(5, 5, 0)}});
        const fem::geom::Joined j = joinOf(d, idsOf({1, 3, 2}));
        CHECK(j.used == idsOf({1, 3}));
        CHECK(j.leftOut == idsOf({2}));
    }
    SECTION("what JOIN leaves out")
    {
        const Drawing d =
            drawingOf({LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(5, 0, 0)},
                       CircleEntity{.center = Vec3(5, 0, 0), .radius = 1.0},
                       PolylineEntity{.vertices = {Vec3(5, 0, 0), Vec3(6, 0, 0), Vec3(6, 1, 0)},
                                      .closed = true},
                       fem::geom::EllipseEntity{.center = Vec3(5, 0, 0)},
                       LineEntity{.start = Vec3(20, 0, 0), .end = Vec3(25, 0, 0)},
                       LineEntity{.start = Vec3(5, 0, 0), .end = Vec3(5, 2, 0)}});
        const fem::geom::Joined j = joinOf(d, idsOf({1, 2, 3, 4, 5, 6, 99}));
        CHECK(j.used == idsOf({1, 6}));
        CHECK(j.leftOut == idsOf({2, 3, 4, 99, 5}));
        // Nothing to join.
        CHECK_FALSE(fem::geom::joined(d, idsOf({1, 5})).has_value());
        CHECK_FALSE(fem::geom::joined(d, idsOf({1})).has_value());
    }
}
