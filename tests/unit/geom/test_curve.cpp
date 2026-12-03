#include "test_curves.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/drawing.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <utility>
#include <vector>

// Feature 015, T05 (design §4, §5.1, §8, §13): the curves, their points,
// derivatives, boxes, breaks and pieces.

namespace {

using fem::geom::Box;
using fem::geom::Curve;
using fem::geom::CurveKind;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::LineCurve;
using fem::geom::LineEntity;
using fem::geom::PointEntity;
using fem::geom::PolylineCurve;
using fem::geom::PolylineEntity;
using fem::geom::Vec3;
using fem::geom::test::Circle;
using fem::geom::test::Gerono;
using fem::geom::test::Helix;
using fem::geom::test::Parabola;

constexpr double kPi = std::numbers::pi;

bool close(const Vec3& a, const Vec3& b, double tolerance)
{
    return (a - b).norm() <= tolerance * std::max(1.0, b.norm());
}

bool inside(const Box& box, const Vec3& p)
{
    return (box.min.array() <= p.array()).all() && (p.array() <= box.max.array()).all();
}

// The first and second derivatives against central differences (1e-6
// relative), and the box around the points, at `samples` interior points.
void checkByDifferences(const Curve& curve, int samples = 37)
{
    const double t0 = curve.domain().t0;
    const double t1 = curve.domain().t1;
    const double h = 1e-4 * (t1 - t0);
    const Box box = curve.box();
    for (int i = 1; i < samples; ++i) {
        const double t = t0 + (t1 - t0) * i / samples;
        INFO("t = " << t);
        const auto d = curve.derivatives(t);
        CHECK(d.point == curve.point(t));
        CHECK(inside(box, d.point));
        const Vec3 before = curve.point(t - h);
        const Vec3 after = curve.point(t + h);
        CHECK(close((after - before) / (2.0 * h), d.first, 1e-6));
        CHECK(close((after - 2.0 * d.point + before) / (h * h), d.second, 1e-6));
    }
    CHECK(inside(box, curve.point(t0)));
    CHECK(inside(box, curve.point(t1)));
}

// The piece [a, b] has that domain and the same point at every t in it,
// and the same tangent away from the breaks (where the tangent of a piece
// that ends there is the one before).
void checkPiece(const Curve& curve, double a, double b)
{
    const auto piece = curve.piece(a, b);
    REQUIRE(piece != nullptr);
    CHECK(piece->kind() == curve.kind());
    CHECK(piece->domain().t0 == a);
    CHECK(piece->domain().t1 == b);
    const std::vector<double> breaks = curve.breaks();
    for (int i = 0; i <= 20; ++i) {
        const double t = a + (b - a) * i / 20.0;
        INFO("t = " << t);
        CHECK(close(piece->point(t), curve.point(t), 1e-15));
        if (std::ranges::find(breaks, t) == breaks.end()) {
            CHECK(close(piece->derivatives(t).first, curve.derivatives(t).first, 1e-12));
        }
    }
    // Clamped to its own domain.
    CHECK(piece->point(a - 1.0) == piece->point(a));
    CHECK(piece->point(b + 1.0) == piece->point(b));
}

Entity entityOf(fem::geom::EntityShape shape)
{
    return {.id = EntityId{7}, .shape = std::move(shape)};
}

} // namespace

// REQ-015-01, 08
TEST_CASE("a line as a curve", "[geom][curve]")
{
    const Vec3 a(1.0, -2.0, 3.0);
    const Vec3 b(4.0, 2.0, -1.0);
    const LineCurve line(a, b);
    CHECK(line.kind() == CurveKind::Line);
    CHECK(line.domain().t0 == 0.0);
    CHECK(line.domain().t1 == 1.0);
    CHECK_FALSE(line.closed());
    CHECK(line.point(0.0) == a);
    CHECK(line.point(1.0) == b);
    CHECK(line.point(0.25) == a + 0.25 * (b - a));
    // Clamped to the domain.
    CHECK(line.point(-3.0) == a);
    CHECK(line.point(7.0) == b);
    const auto d = line.derivatives(0.6);
    CHECK(d.first == b - a);
    CHECK(d.second == Vec3::Zero());
    CHECK(line.box().min == Vec3(1.0, -2.0, -1.0));
    CHECK(line.box().max == Vec3(4.0, 2.0, 3.0));
    CHECK(line.breaks() == std::vector<double>{0.0, 1.0});
    checkByDifferences(line);
}

// REQ-015-07 (design §13): a piece of a line keeps its parameters.
TEST_CASE("a piece of a line", "[geom][curve]")
{
    const LineCurve line(Vec3(0.0, 0.0, 0.0), Vec3(8.0, 4.0, 2.0));
    checkPiece(line, 0.25, 0.75);
    checkPiece(line, 0.0, 1.0);
    const auto piece = line.piece(0.25, 0.75);
    CHECK(piece->derivatives(0.5).first == Vec3(8.0, 4.0, 2.0));
    CHECK(piece->breaks() == std::vector<double>{0.25, 0.75});
    // A piece of the piece.
    checkPiece(*piece, 0.3, 0.5);
    CHECK_THROWS_AS(line.piece(0.5, 0.5), std::invalid_argument);
    CHECK_THROWS_AS(line.piece(0.7, 0.2), std::invalid_argument);
    CHECK_THROWS_AS(line.piece(-0.1, 0.5), std::invalid_argument);
    CHECK_THROWS_AS(line.piece(0.5, 1.1), std::invalid_argument);
    CHECK_THROWS_AS(LineCurve(Vec3::Zero(), Vec3::Ones(), {.t0 = 1.0, .t1 = 1.0}),
                    std::invalid_argument);
}

// REQ-015-08, 09
TEST_CASE("an open polyline as a curve", "[geom][curve]")
{
    const std::vector<Vec3> v{Vec3(0, 0, 0), Vec3(2, 0, 0), Vec3(2, 3, 0), Vec3(2, 3, 4)};
    const PolylineCurve polyline(v, false);
    CHECK(polyline.kind() == CurveKind::Polyline);
    CHECK_FALSE(polyline.closed());
    CHECK(polyline.pieceCount() == 3);
    CHECK(polyline.domain().t0 == 0.0);
    CHECK(polyline.domain().t1 == 3.0);
    CHECK(std::ranges::equal(polyline.vertices(), v));
    CHECK(polyline.breaks() == std::vector<double>{0.0, 1.0, 2.0, 3.0});
    // The vertex k at t = k.
    for (std::size_t k = 0; k < v.size(); ++k) {
        CHECK(polyline.point(static_cast<double>(k)) == v[k]);
    }
    CHECK(polyline.point(1.5) == Vec3(2.0, 1.5, 0.0));
    // A vertex goes to the piece it starts; the end to the last piece.
    CHECK(polyline.locate(1.0).piece == 1);
    CHECK(polyline.locate(1.0).t == 0.0);
    CHECK(polyline.locate(2.25).piece == 2);
    CHECK(polyline.locate(2.25).t == 0.25);
    CHECK(polyline.locate(3.0).piece == 2);
    CHECK(polyline.locate(3.0).t == 1.0);
    CHECK(polyline.locate(-1.0).piece == 0);
    CHECK(polyline.locate(-1.0).t == 0.0);
    CHECK(polyline.pieceAt(1).start() == v[1]);
    CHECK(polyline.pieceAt(1).end() == v[2]);
    // The tangent of the piece that the parameter starts.
    CHECK(polyline.derivatives(1.0).first == Vec3(0.0, 3.0, 0.0));
    CHECK(polyline.derivatives(3.0).first == Vec3(0.0, 0.0, 4.0));
    CHECK(polyline.box().min == Vec3(0.0, 0.0, 0.0));
    CHECK(polyline.box().max == Vec3(2.0, 3.0, 4.0));
    CHECK_THROWS_AS(PolylineCurve({Vec3::Zero()}, false), std::invalid_argument);
}

// REQ-015-09: the closing piece goes back to the first vertex.
TEST_CASE("a closed polyline as a curve", "[geom][curve]")
{
    const std::vector<Vec3> v{Vec3(3, 0, 0), Vec3(4, 0, 0), Vec3(4, 1, 0), Vec3(3, 1, 0)};
    const PolylineCurve polyline(v, true);
    CHECK(polyline.closed());
    CHECK(polyline.pieceCount() == 4);
    CHECK(polyline.domain().t1 == 4.0);
    CHECK(polyline.vertices().size() == 4);
    CHECK(polyline.point(4.0) == v[0]);
    CHECK(polyline.point(3.5) == Vec3(3.0, 0.5, 0.0));
    CHECK(polyline.locate(4.0).piece == 3);
    CHECK(polyline.pieceAt(3).start() == v[3]);
    CHECK(polyline.pieceAt(3).end() == v[0]);
    CHECK(polyline.breaks() == std::vector<double>{0.0, 1.0, 2.0, 3.0, 4.0});
    // As geom::segmentsOf: two vertices never close.
    const PolylineCurve two({Vec3(0, 0, 0), Vec3(1, 0, 0)}, true);
    CHECK_FALSE(two.closed());
    CHECK(two.pieceCount() == 1);
}

// REQ-015-07 (design §13): a piece of a polyline has the points at its ends
// and the vertices between them, at their own parameters.
TEST_CASE("a piece of a polyline", "[geom][curve]")
{
    const std::vector<Vec3> v{Vec3(3, 0, 0), Vec3(4, 0, 0), Vec3(4, 1, 0), Vec3(3, 1, 0)};
    const PolylineCurve closed(v, true);
    const auto piece = closed.piece(0.5, 3.25);
    const auto& polyline = dynamic_cast<const PolylineCurve&>(*piece);
    CHECK_FALSE(polyline.closed());
    CHECK(polyline.pieceCount() == 4);
    CHECK(polyline.breaks() == std::vector<double>{0.5, 1.0, 2.0, 3.0, 3.25});
    CHECK(polyline.vertices().size() == 5);
    CHECK(polyline.vertices().front() == Vec3(3.5, 0.0, 0.0));
    CHECK(polyline.vertices()[1] == v[1]);
    CHECK(polyline.vertices().back() == Vec3(3.0, 0.75, 0.0));
    CHECK(polyline.locate(0.75).piece == 0);
    CHECK(polyline.locate(0.75).t == 0.5);
    checkPiece(closed, 0.5, 3.25);
    checkPiece(closed, 0.0, 4.0);
    checkPiece(closed, 3.5, 4.0);
    checkPiece(closed, 1.0, 2.0);
    // A piece of the piece keeps the parameters too.
    checkPiece(*piece, 0.75, 2.5);
    // Inside one piece of the polyline.
    const auto inner = closed.piece(1.2, 1.7);
    CHECK(inner->breaks() == std::vector<double>{1.2, 1.7});
    checkPiece(closed, 1.2, 1.7);
    CHECK_THROWS_AS(closed.piece(2.0, 2.0), std::invalid_argument);
    CHECK_THROWS_AS(closed.piece(1.0, 4.5), std::invalid_argument);
}

// REQ-015-08, 09: the curve of an entity; a point has none.
TEST_CASE("the curve of an entity", "[geom][curve]")
{
    const auto line =
        fem::geom::curveOf(entityOf(LineEntity{.start = Vec3(1, 2, 3), .end = Vec3(4, 5, 6)}));
    REQUIRE(line != nullptr);
    CHECK(line->kind() == CurveKind::Line);
    CHECK(line->point(0.0) == Vec3(1, 2, 3));
    CHECK(line->point(1.0) == Vec3(4, 5, 6));
    const auto polyline = fem::geom::curveOf(entityOf(
        PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0)}, .closed = true}));
    REQUIRE(polyline != nullptr);
    CHECK(polyline->kind() == CurveKind::Polyline);
    CHECK(polyline->closed());
    CHECK(polyline->domain().t1 == 3.0);
    CHECK(fem::geom::curveOf(entityOf(PointEntity{.position = Vec3(1, 1, 1)})) == nullptr);
}

// NFR-015-03: the test curves, against their formulas (1e-12) and central
// differences (1e-6).
TEST_CASE("the test curves", "[geom][curve]")
{
    SECTION("circle")
    {
        const Circle circle(Vec3(1.0, -2.0, 0.5), 3.0);
        CHECK(circle.kind() == CurveKind::Other);
        CHECK(circle.closed());
        CHECK(close(circle.point(2.0 * kPi), circle.point(0.0), 1e-15));
        for (const double t : {0.0, 0.4, 1.9, 3.0, 5.5}) {
            const auto d = circle.derivatives(t);
            const Vec3 radial = d.point - circle.centre();
            CHECK(std::abs(radial.norm() - 3.0) <= 1e-12 * 3.0);
            CHECK(std::abs(d.first.norm() - 3.0) <= 1e-12 * 3.0);
            CHECK(std::abs(d.first.dot(radial)) <= 1e-12 * 9.0);
            CHECK(close(d.second, -radial, 1e-12));
        }
        checkByDifferences(circle);
        CHECK_FALSE(circle.piece(1.0, 2.0)->closed());
        checkPiece(circle, 1.0, 2.0);
    }
    SECTION("helix")
    {
        const Helix helix(2.0, 0.5, {.t0 = 0.0, .t1 = 4.0 * kPi});
        CHECK_FALSE(helix.closed());
        for (const double t : {0.0, 1.0, 7.0, 12.0}) {
            const auto d = helix.derivatives(t);
            CHECK(std::abs(d.first.norm() - std::sqrt(4.25)) <= 1e-12);
            CHECK(std::abs(d.point.z() - 0.5 * t) <= 1e-12 * std::max(1.0, t));
            CHECK(close(d.second, -Vec3(d.point.x(), d.point.y(), 0.0), 1e-12));
        }
        checkByDifferences(helix);
        checkPiece(helix, 2.0, 9.0);
    }
    SECTION("parabola")
    {
        const Parabola parabola({.t0 = -1.0, .t1 = 2.0});
        CHECK(parabola.point(1.5) == Vec3(1.5, 2.25, 0.0));
        CHECK(parabola.derivatives(1.5).first == Vec3(1.0, 3.0, 0.0));
        CHECK(parabola.derivatives(1.5).second == Vec3(0.0, 2.0, 0.0));
        checkByDifferences(parabola);
        checkPiece(parabola, -0.5, 0.5);
    }
    SECTION("lemniscate of Gerono")
    {
        const Gerono gerono;
        CHECK(gerono.closed());
        // It crosses itself at the origin.
        CHECK(gerono.point(kPi / 2.0).norm() <= 1e-15);
        CHECK(gerono.point(3.0 * kPi / 2.0).norm() <= 1e-15);
        for (const double t : {0.3, 1.0, 2.5, 4.0, 6.0}) {
            const auto d = gerono.derivatives(t);
            CHECK(std::abs(d.point.y() - std::sin(t) * std::cos(t)) <= 1e-12);
            CHECK(std::abs(d.first.y() - (std::cos(t) * std::cos(t) - std::sin(t) * std::sin(t))) <=
                  1e-12);
            CHECK(std::abs(d.second.y() + 4.0 * std::sin(t) * std::cos(t)) <= 1e-12);
        }
        checkByDifferences(gerono);
        checkPiece(gerono, 0.5, 5.0);
    }
}
