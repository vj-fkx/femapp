#include <fem/geom/construction.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/modify.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

// Feature 017, T05 (design §5.2; REQ-017-17, 29): the piece of each kind of
// entity is the part of its curve between the two parameters, of the
// expected kind, also across the seam of a closed one.

namespace {

using fem::geom::ArcEntity;
using fem::geom::CircleEntity;
using fem::geom::Curve;
using fem::geom::EllipseEntity;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::EntityShape;
using fem::geom::LineEntity;
using fem::geom::PointEntity;
using fem::geom::PolylineEntity;
using fem::geom::SplineEntity;
using fem::geom::Vec3;

constexpr int kSamples = 200;
constexpr double kTol = 1e-9;

Entity entityOf(EntityShape shape)
{
    return Entity{.id = EntityId{1}, .shape = std::move(shape)};
}

// Checks the piece of `entity` over [a, b] (across the seam when b < a)
// against the curve of the entity.
void checkPiece(const Entity& entity, double a, double b, std::size_t kind)
{
    const EntityShape piece = fem::geom::pieceOf(entity, a, b);
    CHECK(piece.index() == kind);
    const auto whole = fem::geom::curveOf(entity);
    const auto part = fem::geom::curveOf(entityOf(piece));
    REQUIRE(whole != nullptr);
    REQUIRE(part != nullptr);
    CHECK_FALSE(part->closed());
    const auto domain = whole->domain();
    const double period = domain.t1 - domain.t0;
    const double span = b < a ? b + period - a : b - a;

    // The ends.
    CHECK((part->point(part->domain().t0) - whole->point(a)).norm() <= kTol);
    CHECK((part->point(part->domain().t1) - whole->point(b)).norm() <= kTol);
    // The part of the curve lies on the piece ...
    double worst = 0.0;
    for (int k = 0; k <= kSamples; ++k) {
        double t = a + span * k / kSamples;
        if (t > domain.t1) {
            t -= period;
        }
        worst = std::max(worst, fem::geom::closestPoint(*part, whole->point(t), kTol).distance);
    }
    CHECK(worst <= kTol);
    // ... and the piece on the curve, no longer than the part.
    worst = 0.0;
    const auto pd = part->domain();
    for (int k = 0; k <= kSamples; ++k) {
        const double t = pd.t0 + (pd.t1 - pd.t0) * k / kSamples;
        worst = std::max(worst, fem::geom::closestPoint(*whole, part->point(t), kTol).distance);
    }
    CHECK(worst <= kTol);
    const double expected =
        b < a ? fem::geom::length(*whole, a, domain.t1) + fem::geom::length(*whole, domain.t0, b)
              : fem::geom::length(*whole, a, b);
    CHECK(std::abs(fem::geom::length(*part) - expected) <= 1e-8 * expected);
}

constexpr std::size_t kLine = 1;
constexpr std::size_t kPolyline = 2;
constexpr std::size_t kArc = 4;
constexpr std::size_t kEllipse = 5;
constexpr std::size_t kSpline = 6;

} // namespace

TEST_CASE("the piece of a line", "[geom][entity_piece]")
{
    const Entity line = entityOf(LineEntity{.start = Vec3(1, 2, 3), .end = Vec3(5, -2, 4)});
    checkPiece(line, 0.2, 0.7, kLine);
    checkPiece(line, 0.0, 0.5, kLine);
    checkPiece(line, 0.5, 1.0, kLine);
    CHECK_THROWS_AS(fem::geom::pieceOf(line, 0.7, 0.2), std::invalid_argument);
    CHECK_THROWS_AS(fem::geom::pieceOf(line, 0.5, 0.5), std::invalid_argument);
    CHECK_THROWS_AS(fem::geom::pieceOf(line, 0.5, 1.5), std::invalid_argument);
    CHECK_THROWS_AS(fem::geom::pieceOf(entityOf(PointEntity{.position = Vec3::Zero()}), 0.0, 1.0),
                    std::invalid_argument);
}

TEST_CASE("the piece of a circle and of an arc is an arc", "[geom][entity_piece]")
{
    const Vec3 tilted = Vec3(1, 2, -2).normalized();
    const Entity circle =
        entityOf(CircleEntity{.center = Vec3(1, 1, 1), .radius = 2.0, .normal = tilted});
    checkPiece(circle, 0.5, 2.0, kArc);
    checkPiece(circle, 5.0, 1.0, kArc); // across the seam
    checkPiece(circle, 0.0, 3.0, kArc);

    const Entity arc = entityOf(ArcEntity{.center = Vec3::Zero(),
                                          .radius = 1.5,
                                          .normal = Vec3::UnitZ(),
                                          .startAngle = 5.0,
                                          .endAngle = 2.0});
    const auto domain = fem::geom::curveOf(arc)->domain(); // [5, 5 + sweep], past 2 pi
    checkPiece(arc, domain.t0 + 0.3, domain.t1 - 0.2, kArc);
    checkPiece(arc, domain.t0, domain.t1 - 1.0, kArc);
    CHECK_THROWS_AS(fem::geom::pieceOf(arc, domain.t1 - 0.2, domain.t0 + 0.3),
                    std::invalid_argument);
}

TEST_CASE("the piece of an ellipse", "[geom][entity_piece]")
{
    const Entity full = entityOf(EllipseEntity{.center = Vec3(2, 0, 0),
                                               .majorAxis = Vec3(3, 1, 0),
                                               .ratio = 0.4,
                                               .normal = Vec3::UnitZ()});
    checkPiece(full, 1.0, 4.0, kEllipse);
    checkPiece(full, 5.0, 0.5, kEllipse); // across the seam

    const Entity partial = entityOf(EllipseEntity{.center = Vec3::Zero(),
                                                  .majorAxis = Vec3(0, 2, 0),
                                                  .ratio = 0.7,
                                                  .normal = Vec3::UnitZ(),
                                                  .startParameter = 4.0,
                                                  .endParameter = 1.5});
    const auto domain = fem::geom::curveOf(partial)->domain();
    checkPiece(partial, domain.t0 + 0.5, domain.t1 - 0.25, kEllipse);
}

TEST_CASE("the piece of a polyline", "[geom][entity_piece]")
{
    const PolylineEntity open{
        .vertices = {Vec3(0, 0, 0), Vec3(3, 0, 0), Vec3(3, 2, 0), Vec3(0, 4, 0)},
        .closed = false,
        .bulges = {0.0, 0.7, -0.3},
        .normal = Vec3::UnitZ()};
    checkPiece(entityOf(open), 0.5, 2.25, kPolyline);
    checkPiece(entityOf(open), 1.0, 2.0, kPolyline); // whole pieces
    checkPiece(entityOf(open), 1.2, 1.7, kPolyline); // inside one arc piece
    const auto piece = std::get<PolylineEntity>(fem::geom::pieceOf(entityOf(open), 1.0, 2.0));
    CHECK(piece.vertices.size() == 2);
    CHECK(piece.bulges.size() == 1);
    CHECK(std::abs(piece.bulges.front() - 0.7) <= 1e-15);

    PolylineEntity closed = open;
    closed.closed = true;
    closed.bulges = {0.0, 0.7, -0.3, 0.2};
    checkPiece(entityOf(closed), 0.5, 3.5, kPolyline);
    checkPiece(entityOf(closed), 3.5, 0.5, kPolyline); // across the seam
    checkPiece(entityOf(closed), 2.0, 1.0, kPolyline);
    const auto across = std::get<PolylineEntity>(fem::geom::pieceOf(entityOf(closed), 3.5, 0.5));
    CHECK_FALSE(across.closed);
    CHECK(across.vertices.size() == 3); // from 3.5 to the first vertex, then to 0.5
    CHECK(across.vertices[1] == closed.vertices.front());

    PolylineEntity straight{.vertices = {Vec3(0, 0, 0), Vec3(1, 1, 1), Vec3(2, 0, 3)}};
    checkPiece(entityOf(straight), 0.25, 1.75, kPolyline);
    CHECK(std::get<PolylineEntity>(fem::geom::pieceOf(entityOf(straight), 0.25, 1.75))
              .bulges.empty());
}

TEST_CASE("the piece of a spline drops its fit points", "[geom][entity_piece]")
{
    const std::vector<Vec3> fit = {Vec3(0, 0, 0), Vec3(2, 1, 0), Vec3(4, 0, 1), Vec3(6, 2, 0)};
    const auto open = fem::geom::splineThroughPoints(fit, false, 1e-9);
    REQUIRE(open.has_value());
    const Entity openSpline = entityOf(open.value_or(SplineEntity{}));
    const auto openDomain = fem::geom::curveOf(openSpline)->domain();
    const double length = openDomain.t1 - openDomain.t0;
    checkPiece(openSpline, openDomain.t0 + 0.2 * length, openDomain.t0 + 0.8 * length, kSpline);
    CHECK(std::get<SplineEntity>(fem::geom::pieceOf(openSpline, openDomain.t0, openDomain.t1))
              .fitPoints.empty());

    const auto closed = fem::geom::splineThroughPoints(fit, true, 1e-9);
    REQUIRE(closed.has_value());
    const Entity closedSpline = entityOf(closed.value_or(SplineEntity{}));
    const auto domain = fem::geom::curveOf(closedSpline)->domain();
    const double period = domain.t1 - domain.t0;
    checkPiece(closedSpline, domain.t0 + 0.1 * period, domain.t0 + 0.6 * period, kSpline);
    checkPiece(closedSpline, domain.t0 + 0.7 * period, domain.t0 + 0.3 * period, kSpline);

    const double w = std::sqrt(0.5);
    const Entity circle =
        entityOf(SplineEntity{.degree = 2,
                              .controlPoints = {Vec3(1, 0, 0), Vec3(1, 1, 0), Vec3(0, 1, 0),
                                                Vec3(-1, 1, 0), Vec3(-1, 0, 0), Vec3(-1, -1, 0),
                                                Vec3(0, -1, 0), Vec3(1, -1, 0), Vec3(1, 0, 0)},
                              .knots = {0, 0, 0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1, 1, 1},
                              .weights = {1, w, 1, w, 1, w, 1, w, 1}});
    checkPiece(circle, 0.1, 0.65, kSpline);
}
