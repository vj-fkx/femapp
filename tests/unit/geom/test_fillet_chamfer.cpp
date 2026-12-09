#include <fem/geom/construction.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/plane_frame.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Geometry>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

// Feature 017 (design §5.5; REQ-017-19, 20, 22, NFR-017-01): the fillet
// and the chamfer between two entities.

namespace {

using fem::geom::ArcEntity;
using fem::geom::ChamferSize;
using fem::geom::Corner;
using fem::geom::CornerError;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::EntityShape;
using fem::geom::LineEntity;
using fem::geom::PolylineEntity;
using fem::geom::Vec3;

constexpr double kPi = std::numbers::pi;

Entity make(EntityShape shape)
{
    return Entity{.id = EntityId{1}, .shape = std::move(shape)};
}

// A placement of the plane XY: far away and tilted.
struct Placement
{
    Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
    [[nodiscard]] Vec3 operator()(double x, double y) const { return iso * Vec3(x, y, 0.0); }
    [[nodiscard]] Vec3 normal() const { return iso.linear() * Vec3::UnitZ(); }
    [[nodiscard]] LineEntity line(double x0, double y0, double x1, double y1) const
    {
        return LineEntity{.start = (*this)(x0, y0), .end = (*this)(x1, y1)};
    }
    // The arc about (cx, cy) counterclockwise from a0 to a1 in the plane.
    [[nodiscard]] ArcEntity arc(double cx, double cy, double r, double a0, double a1) const
    {
        const Vec3 n = normal();
        const fem::geom::PlaneFrame frame = fem::geom::planeFrame(n);
        const Vec3 c = (*this)(cx, cy);
        // The angles in planeFrame(n) of the points at a0 and a1 in XY.
        const auto angle = [&](double a) {
            const Vec3 p = (*this)(cx + r * std::cos(a), cy + r * std::sin(a)) - c;
            return std::atan2(p.dot(frame.y), p.dot(frame.x));
        };
        return ArcEntity{
            .center = c, .radius = r, .normal = n, .startAngle = angle(a0), .endAngle = angle(a1)};
    }
};

Corner done(const tl::expected<Corner, CornerError>& result)
{
    REQUIRE(result.has_value());
    return result.value_or(Corner{});
}

template <typename Shape>
Shape as(const EntityShape& shape)
{
    REQUIRE(std::holds_alternative<Shape>(shape));
    return std::get<Shape>(shape);
}

// The ends of a shape (its curve at the ends of its domain).
std::pair<Vec3, Vec3> endsOf(const EntityShape& shape)
{
    const std::unique_ptr<fem::geom::Curve> curve = fem::geom::curveOf(make(shape));
    const fem::geom::Interval d = curve->domain();
    return {curve->point(d.t0), curve->point(d.t1)};
}

// The distance from x to the curve of a shape.
double toCurve(const EntityShape& shape, const Vec3& x)
{
    return fem::geom::closestPoint(*fem::geom::curveOf(make(shape)), x, 1e-12).distance;
}

// The fillet arc touches both entities at its ends (an end of each), is
// tangent there (the center at the radius from each curve) and short.
void requireFillet(const Corner& corner, double radius, double tol)
{
    REQUIRE(corner.bridge.has_value());
    const auto arc = as<ArcEntity>(corner.bridge.value_or(EntityShape{}));
    CHECK(std::abs(arc.radius - radius) <= tol);
    const auto [from, to] = endsOf(arc);
    const auto [a0, a1] = endsOf(corner.a);
    const auto [b0, b1] = endsOf(corner.b);
    const auto meets = [&](const Vec3& p, const Vec3& x0, const Vec3& x1) {
        return std::min((p - x0).norm(), (p - x1).norm()) <= tol;
    };
    CHECK(
        ((meets(from, a0, a1) && meets(to, b0, b1)) || (meets(to, a0, a1) && meets(from, b0, b1))));
    // Tangency: the center is at the radius from the whole carriers too
    // (the nearest points are the points of contact).
    CHECK(std::abs(toCurve(corner.a, arc.center) - radius) <= tol);
    CHECK(std::abs(toCurve(corner.b, arc.center) - radius) <= tol);
    const double sweep = std::fmod(arc.endAngle - arc.startAngle + 4.0 * kPi, 2.0 * kPi);
    CHECK(sweep < kPi + 1e-12);
}

// The parameter at `fraction` of the domain of an entity's curve.
double at(const Entity& entity, double fraction)
{
    const fem::geom::Interval d = fem::geom::curveOf(entity)->domain();
    return d.t0 + fraction * (d.t1 - d.t0);
}

void requireNear(const Vec3& a, const Vec3& b, double tol)
{
    INFO("(" << a.transpose() << ") vs (" << b.transpose() << ")");
    CHECK((a - b).norm() <= tol);
}

} // namespace

TEST_CASE("the fillet of two lines keeps the quadrant of the clicks", "[geom][fillet]")
{
    // NFR-017-01: also far from the origin, in a tilted plane.
    const double far = GENERATE(0.0, 1e6);
    const Placement place{Eigen::Translation3d(far, -far, far) *
                          Eigen::AngleAxisd(far == 0.0 ? 0.0 : 0.6, Vec3(1, 2, 3).normalized())};
    const double tol = 1e-9 * (1.0 + far);
    INFO("at " << far);

    SECTION("the four quadrants of two crossing lines")
    {
        const Entity a = make(place.line(-10, 0, 10, 0));
        const Entity b = make(place.line(0, -10, 0, 10));
        const double sx = GENERATE(-1.0, 1.0);
        const double sy = GENERATE(-1.0, 1.0);
        // The click parameters: 0.85 on the +x (+y) side, 0.15 on the other.
        const Corner c =
            done(fem::geom::fillet(a, sx > 0 ? 0.85 : 0.15, b, sy > 0 ? 0.85 : 0.15, 2.0, tol));
        requireFillet(c, 2.0, tol);
        const auto arc = as<ArcEntity>(c.bridge.value_or(EntityShape{}));
        requireNear(arc.center, place(2 * sx, 2 * sy), tol);
        const auto la = as<LineEntity>(c.a);
        const auto lb = as<LineEntity>(c.b);
        // The end on the other side moved to the point of contact.
        requireNear(sx > 0 ? la.start : la.end, place(2 * sx, 0), tol);
        requireNear(sx > 0 ? la.end : la.start, place(10 * sx, 0), tol);
        requireNear(sy > 0 ? lb.start : lb.end, place(0, 2 * sy), tol);
        requireNear(sy > 0 ? lb.end : lb.start, place(0, 10 * sy), tol);
    }
    SECTION("acute and obtuse angles, the lines extended to the arc")
    {
        const double theta = GENERATE(kPi / 6.0, 2.0 * kPi / 3.0);
        INFO("theta " << theta);
        const double r = 1.5;
        // The lines start away from the corner at the origin.
        const Entity a = make(place.line(20, 0, 30, 0));
        const Entity b = make(place.line(20 * std::cos(theta), 20 * std::sin(theta),
                                         30 * std::cos(theta), 30 * std::sin(theta)));
        const Corner c = done(fem::geom::fillet(a, 0.5, b, 0.5, r, tol));
        requireFillet(c, r, tol);
        const double toCenter = r / std::sin(theta / 2.0);
        const double toContact = r / std::tan(theta / 2.0);
        const auto arc = as<ArcEntity>(c.bridge.value_or(EntityShape{}));
        requireNear(arc.center,
                    place(toCenter * std::cos(theta / 2.0), toCenter * std::sin(theta / 2.0)), tol);
        requireNear(as<LineEntity>(c.a).start, place(toContact, 0), tol);
        requireNear(as<LineEntity>(c.b).start,
                    place(toContact * std::cos(theta), toContact * std::sin(theta)), tol);
    }
    SECTION("radius 0 trims and extends to the corner")
    {
        const Entity a = make(place.line(-3, 0, 10, 0));
        const Entity b = make(place.line(4, 2, 4, 9));
        const Corner c = done(fem::geom::fillet(a, 0.1, b, 0.5, 0.0, tol));
        CHECK_FALSE(c.bridge.has_value());
        requireNear(as<LineEntity>(c.a).start, place(-3, 0), tol);
        requireNear(as<LineEntity>(c.a).end, place(4, 0), tol);
        requireNear(as<LineEntity>(c.b).start, place(4, 0), tol);
        requireNear(as<LineEntity>(c.b).end, place(4, 9), tol);
    }
}

TEST_CASE("the fillet with arcs is tangent to them", "[geom][fillet]")
{
    const double far = GENERATE(0.0, 1e6);
    const Placement place{Eigen::Translation3d(far, far, -far) *
                          Eigen::AngleAxisd(far == 0.0 ? 0.0 : -0.4, Vec3(3, -1, 2).normalized())};
    const double tol = 1e-9 * (1.0 + far);
    INFO("at " << far);

    SECTION("a line and an arc")
    {
        // The lower part of the circle about (0, 5) of radius 3, over the line.
        const Entity line = make(place.line(-10, 0, 10, 0));
        const Entity arc = make(place.arc(0, 5, 3, 200.0 * kPi / 180.0, 340.0 * kPi / 180.0));
        const Corner c = done(fem::geom::fillet(line, 0.7, arc, at(arc, 0.9), 1.5, tol));
        requireFillet(c, 1.5, tol);
        // The center 1.5 over the line and 4.5 from (0, 5), on the right.
        const double x = std::sqrt(4.5 * 4.5 - 3.5 * 3.5);
        const auto bridge = as<ArcEntity>(c.bridge.value_or(EntityShape{}));
        requireNear(bridge.center, place(x, 1.5), tol);
        const auto kept = as<LineEntity>(c.a);
        requireNear(kept.start, place(x, 0), tol);
        requireNear(kept.end, place(10, 0), tol);
        // The arc keeps its end at 340 degrees, and starts at the contact.
        const auto [from, to] = endsOf(c.b);
        requireNear(from, place(0, 5) + 3.0 / 4.5 * (place(x, 1.5) - place(0, 5)), tol);
        requireNear(to,
                    place(3 * std::cos(340.0 * kPi / 180.0), 5 + 3 * std::sin(340.0 * kPi / 180.0)),
                    tol);
    }
    SECTION("two arcs")
    {
        const Entity left = make(place.arc(-4, 0, 3, -kPi / 2.0, kPi / 2.0));
        const Entity right = make(place.arc(4, 0, 3, kPi / 2.0, 3.0 * kPi / 2.0));
        const Corner c =
            done(fem::geom::fillet(left, at(left, 0.8), right, at(right, 0.2), 2.0, tol));
        requireFillet(c, 2.0, tol);
        const auto bridge = as<ArcEntity>(c.bridge.value_or(EntityShape{}));
        requireNear(bridge.center, place(0, 3), tol);
        // Each keeps the part above its point of contact.
        const auto [l0, l1] = endsOf(c.a);
        requireNear(l0, place(-1.6, 1.8), tol);
        requireNear(l1, place(-4, 3), tol);
        const auto [r0, r1] = endsOf(c.b);
        requireNear(r0, place(4, 3), tol);
        requireNear(r1, place(1.6, 1.8), tol);
    }
    SECTION("an arc and a line at radius 0")
    {
        const Entity line = make(place.line(-10, 0, 10, 0));
        const Entity arc = make(place.arc(0, 2, 3, 200.0 * kPi / 180.0, 260.0 * kPi / 180.0));
        const Corner c = done(fem::geom::fillet(arc, at(arc, 0.1), line, 0.2, 0.0, tol));
        CHECK_FALSE(c.bridge.has_value());
        // The arc goes on to the line at (-sqrt(5), 0); the line keeps its left part.
        const auto [from, to] = endsOf(c.a);
        requireNear(to, place(-std::sqrt(5.0), 0), tol);
        requireNear(as<LineEntity>(c.b).end, place(-std::sqrt(5.0), 0), tol);
        requireNear(as<LineEntity>(c.b).start, place(-10, 0), tol);
    }
}

TEST_CASE("the chamfer of two lines by distances and by angle", "[geom][chamfer]")
{
    const double far = GENERATE(0.0, 1e6);
    const Placement place{Eigen::Translation3d(-far, far, far) *
                          Eigen::AngleAxisd(far == 0.0 ? 0.0 : 1.1, Vec3(-1, 2, 1).normalized())};
    const double tol = 1e-9 * (1.0 + far);
    const Entity a = make(place.line(0, 0, 10, 0));
    const Entity b = make(place.line(0, 1, 0, 10));

    SECTION("two distances")
    {
        const Corner c =
            done(fem::geom::chamfer(a, 0.5, b, 0.5, ChamferSize{.first = 2.0, .second = 3.0}, tol));
        requireNear(as<LineEntity>(c.a).start, place(2, 0), tol);
        requireNear(as<LineEntity>(c.b).start, place(0, 3), tol);
        const auto bridge = as<LineEntity>(c.bridge.value_or(EntityShape{}));
        requireNear(bridge.start, place(2, 0), tol);
        requireNear(bridge.end, place(0, 3), tol);
        // One distance: both.
        const Corner same =
            done(fem::geom::chamfer(a, 0.5, b, 0.5, ChamferSize{.first = 2.0}, tol));
        requireNear(as<LineEntity>(same.b).start, place(0, 2), tol);
    }
    SECTION("a distance and an angle")
    {
        // 30 degrees from a, 2 along it: the second side 2 tan(30).
        const Corner c = done(
            fem::geom::chamfer(a, 0.5, b, 0.5, ChamferSize{.first = 2.0, .angle = kPi / 6.0}, tol));
        requireNear(as<LineEntity>(c.b).start, place(0, 2.0 * std::tan(kPi / 6.0)), tol);
        CHECK(fem::geom::chamfer(a, 0.5, b, 0.5, ChamferSize{.first = 2.0, .angle = kPi / 2.0}, tol)
                  .error() == CornerError::TooLarge);
    }
    SECTION("zero distances meet at the corner")
    {
        const Corner c = done(fem::geom::chamfer(a, 0.5, b, 0.5, ChamferSize{}, tol));
        CHECK_FALSE(c.bridge.has_value());
        requireNear(as<LineEntity>(c.b).start, place(0, 0), tol);
    }
    SECTION("too large")
    {
        CHECK(fem::geom::chamfer(a, 0.5, b, 0.5, ChamferSize{.first = 10.5}, tol).error() ==
              CornerError::TooLarge);
    }
}

TEST_CASE("the end piece of a polyline takes part in a corner", "[geom][fillet]")
{
    const double tol = 1e-9;
    // The last piece runs along the x axis toward the line x = 5.
    const Entity pline =
        make(PolylineEntity{.vertices = {Vec3(-10, 5, 0), Vec3(-10, 0, 0), Vec3(0, 0, 0)}});
    const Entity line = make(LineEntity{.start = Vec3(5, 3, 0), .end = Vec3(5, 10, 0)});

    SECTION("a straight end piece")
    {
        const Corner c = done(fem::geom::fillet(pline, 1.5, line, 0.5, 1.0, tol));
        requireFillet(c, 1.0, tol);
        const auto out = as<PolylineEntity>(c.a);
        REQUIRE(out.vertices.size() == 3);
        requireNear(out.vertices[2], Vec3(4, 0, 0), tol);
        requireNear(out.vertices[0], Vec3(-10, 5, 0), tol);
        requireNear(as<LineEntity>(c.b).start, Vec3(5, 1, 0), tol);
        // The first piece moves the first vertex.
        const Entity across = make(LineEntity{.start = Vec3(-20, 8, 0), .end = Vec3(-12, 8, 0)});
        const Corner first = done(fem::geom::fillet(pline, 0.5, across, 0.5, 0.0, tol));
        requireNear(as<PolylineEntity>(first.a).vertices[0], Vec3(-10, 8, 0), tol);
    }
    SECTION("an arc end piece keeps its circle")
    {
        // The last piece a half circle about (5, 0) from (0, 0) to (10, 0),
        // counterclockwise (below), and the line x = 11 beside it: the
        // center at 6 from (5, 0) on x = 10, below.
        const Entity arcs = make(PolylineEntity{
            .vertices = {Vec3(-5, 0, 0), Vec3(0, 0, 0), Vec3(10, 0, 0)}, .bulges = {0.0, 1.0}});
        const Entity side = make(LineEntity{.start = Vec3(11, -10, 0), .end = Vec3(11, 10, 0)});
        const Corner c = done(fem::geom::fillet(arcs, 1.9, side, 0.2, 1.0, tol));
        requireFillet(c, 1.0, tol);
        const double y = std::sqrt(11.0);
        requireNear(as<ArcEntity>(c.bridge.value_or(EntityShape{})).center, Vec3(10, -y, 0), tol);
        const auto out = as<PolylineEntity>(c.a);
        const Vec3 contact = Vec3(5, 0, 0) + 5.0 / 6.0 * Vec3(5, -y, 0);
        requireNear(out.vertices[2], contact, tol);
        // The arc from 180 degrees counterclockwise to the contact.
        const double sweep = std::atan2(-y, 5.0) + 2.0 * kPi - kPi;
        REQUIRE(out.bulges.size() == 2);
        CHECK(std::abs(out.bulges[1] - std::tan(sweep / 4.0)) <= 1e-12);
        requireNear(as<LineEntity>(c.b).end, Vec3(11, -y, 0), tol);
        requireNear(as<LineEntity>(c.b).start, Vec3(11, -10, 0), tol);
    }
    SECTION("a middle piece, a closed polyline, the inner vertex")
    {
        const Entity three = make(PolylineEntity{
            .vertices = {Vec3(-10, 5, 0), Vec3(-10, 0, 0), Vec3(0, 0, 0), Vec3(0, -5, 0)}});
        CHECK(fem::geom::fillet(three, 1.5, line, 0.5, 1.0, tol).error() ==
              CornerError::NotAdjacent);
        PolylineEntity closed = std::get<PolylineEntity>(pline.shape);
        closed.closed = true;
        CHECK(fem::geom::fillet(make(closed), 1.5, line, 0.5, 1.0, tol).error() ==
              CornerError::NotAdjacent);
        // The first piece toward a line below: the corner at its inner end.
        const Entity below = make(LineEntity{.start = Vec3(-20, -2, 0), .end = Vec3(-12, -2, 0)});
        CHECK(fem::geom::fillet(pline, 0.2, below, 0.5, 0.0, tol).error() ==
              CornerError::NotAdjacent);
    }
}

TEST_CASE("the corner refuses", "[geom][fillet]")
{
    const double tol = 1e-9;
    const Entity a = make(LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(10, 0, 0)});
    SECTION("parallel lines")
    {
        const Entity b = make(LineEntity{.start = Vec3(0, 3, 0), .end = Vec3(10, 3, 0)});
        CHECK(fem::geom::fillet(a, 0.5, b, 0.5, 1.0, tol).error() == CornerError::Parallel);
        CHECK(fem::geom::chamfer(a, 0.5, b, 0.5, ChamferSize{.first = 1.0}, tol).error() ==
              CornerError::Parallel);
    }
    SECTION("not in one plane")
    {
        const Entity skew = make(LineEntity{.start = Vec3(5, -5, 1), .end = Vec3(5, 5, 1)});
        CHECK(fem::geom::fillet(a, 0.5, skew, 0.5, 1.0, tol).error() == CornerError::NotCoplanar);
        const Entity tilted = make(ArcEntity{.center = Vec3(5, 5, 0),
                                             .radius = 2.0,
                                             .normal = Vec3(0, 1, 1).normalized(),
                                             .startAngle = 0.0,
                                             .endAngle = 1.0});
        CHECK(fem::geom::fillet(a, 0.5, tilted, 0.5, 1.0, tol).error() == CornerError::NotCoplanar);
    }
    SECTION("too large")
    {
        const Entity b = make(LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(0, 3, 0)});
        CHECK(fem::geom::fillet(a, 0.5, b, 0.5, 3.5, tol).error() == CornerError::TooLarge);
        CHECK(fem::geom::fillet(a, 0.5, b, 0.5, 2.9, tol).has_value());
        // Concentric arcs never meet, nor do their parallels.
        const Entity inner =
            make(ArcEntity{.center = Vec3(5, 5, 0), .radius = 1.0, .endAngle = 2.0});
        const Entity outer =
            make(ArcEntity{.center = Vec3(5, 5, 0), .radius = 3.0, .endAngle = 2.0});
        CHECK(fem::geom::fillet(inner, 1.0, outer, 1.0, 0.5, tol).error() == CornerError::TooLarge);
    }
    SECTION("not supported")
    {
        const Entity arc = make(
            ArcEntity{.center = Vec3(5, 5, 0), .radius = 3.0, .startAngle = 3.5, .endAngle = 6.0});
        CHECK(fem::geom::chamfer(a, 0.5, arc, 4.7, ChamferSize{.first = 1.0}, tol).error() ==
              CornerError::NotSupported);
        const Entity circle = make(fem::geom::CircleEntity{.center = Vec3(5, 5, 0), .radius = 3.0});
        const Entity ellipse = make(fem::geom::EllipseEntity{.center = Vec3(5, 5, 0)});
        const Entity spline = make(fem::geom::SplineEntity{
            .degree = 1, .controlPoints = {Vec3(5, 1, 0), Vec3(6, 5, 0)}, .knots = {0, 0, 1, 1}});
        for (const Entity* other : {&circle, &ellipse, &spline}) {
            CHECK(fem::geom::fillet(a, 0.5, *other, 0.5, 1.0, tol).error() ==
                  CornerError::NotSupported);
        }
    }
    SECTION("negative sizes throw")
    {
        const Entity b = make(LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(0, 3, 0)});
        CHECK_THROWS_AS(fem::geom::fillet(a, 0.5, b, 0.5, -1.0, tol), std::invalid_argument);
        CHECK_THROWS_AS(
            fem::geom::chamfer(a, 0.5, b, 0.5, ChamferSize{.first = 1.0, .second = -1.0}, tol),
            std::invalid_argument);
    }
}

namespace {

// The vertices and bulges of a polyline, exactly as given (within tol).
void requireShape(const PolylineEntity& p, const std::vector<Vec3>& vertices,
                  const std::vector<double>& bulges, double tol)
{
    REQUIRE(p.vertices.size() == vertices.size());
    for (std::size_t i = 0; i < vertices.size(); ++i) {
        INFO("vertex " << i);
        requireNear(p.vertices[i], vertices[i], tol);
    }
    REQUIRE(p.bulges.size() == bulges.size());
    for (std::size_t i = 0; i < bulges.size(); ++i) {
        INFO("bulge " << i);
        CHECK(std::abs(p.bulges[i] - bulges[i]) <= 1e-12);
    }
}

PolylineEntity inside(const tl::expected<PolylineEntity, CornerError>& result)
{
    REQUIRE(result.has_value());
    return result.value_or(PolylineEntity{});
}

const double kQuarter = std::tan(kPi / 8.0); // the bulge of a quarter turn

} // namespace

TEST_CASE("the corner between two pieces of a polyline enters it", "[geom][fillet]")
{
    const double tol = 1e-9;
    const PolylineEntity ell{.vertices = {Vec3(0, 10, 0), Vec3(0, 0, 0), Vec3(10, 0, 0)}};

    SECTION("a fillet, the pieces in either order")
    {
        for (const auto& [a, b] : {std::pair<std::size_t, std::size_t>{0, 1}, {1, 0}}) {
            requireShape(inside(fem::geom::filletInside(ell, a, b, 2.0, tol)),
                         {Vec3(0, 10, 0), Vec3(0, 2, 0), Vec3(2, 0, 0), Vec3(10, 0, 0)},
                         {0.0, kQuarter, 0.0}, tol);
        }
        // Turning the other way, the bulge is negative.
        const PolylineEntity back{.vertices = {Vec3(10, 0, 0), Vec3(0, 0, 0), Vec3(0, 10, 0)}};
        requireShape(inside(fem::geom::filletInside(back, 0, 1, 2.0, tol)),
                     {Vec3(10, 0, 0), Vec3(2, 0, 0), Vec3(0, 2, 0), Vec3(0, 10, 0)},
                     {0.0, -kQuarter, 0.0}, tol);
        // Radius 0 leaves it.
        requireShape(inside(fem::geom::filletInside(ell, 0, 1, 0.0, tol)), ell.vertices, {}, tol);
    }
    SECTION("at the first vertex of a closed polyline")
    {
        const PolylineEntity square{
            .vertices = {Vec3(0, 0, 0), Vec3(10, 0, 0), Vec3(10, 10, 0), Vec3(0, 10, 0)},
            .closed = true};
        requireShape(
            inside(fem::geom::filletInside(square, 3, 0, 2.0, tol)),
            {Vec3(2, 0, 0), Vec3(10, 0, 0), Vec3(10, 10, 0), Vec3(0, 10, 0), Vec3(0, 2, 0)},
            {0.0, 0.0, 0.0, 0.0, kQuarter}, tol);
        CHECK(fem::geom::filletInside(square, 0, 2, 1.0, tol).error() == CornerError::NotAdjacent);
        CHECK(fem::geom::filletInside(square, 1, 1, 1.0, tol).error() == CornerError::NotAdjacent);
        CHECK(fem::geom::filletInside(square, 0, 4, 1.0, tol).error() == CornerError::NotAdjacent);
        // The whole side: the piece used up goes.
        requireShape(inside(fem::geom::filletInside(square, 0, 1, 10.0, tol)),
                     {Vec3(0, 0, 0), Vec3(10, 10, 0), Vec3(0, 10, 0)}, {kQuarter, 0.0, 0.0}, tol);
        CHECK(fem::geom::filletInside(square, 0, 1, 10.5, tol).error() == CornerError::TooLarge);
    }
    SECTION("a line and an arc piece")
    {
        // Along y = 0 to the origin, then the lower half circle about
        // (5, 0) to (10, 0): the fillet circle outside it, below the line.
        const PolylineEntity p{.vertices = {Vec3(-10, 0, 0), Vec3(0, 0, 0), Vec3(10, 0, 0)},
                               .bulges = {0.0, 1.0}};
        const PolylineEntity out = inside(fem::geom::filletInside(p, 0, 1, 1.0, tol));
        const double x = 5.0 - std::sqrt(35.0);
        const Vec3 contact = Vec3(5, 0, 0) + 5.0 / 6.0 * Vec3(x - 5.0, -1, 0);
        REQUIRE(out.vertices.size() == 4);
        requireNear(out.vertices[1], Vec3(x, 0, 0), tol);
        requireNear(out.vertices[2], contact, tol);
        REQUIRE(out.bulges.size() == 3);
        // The arc keeps its circle: the rest of it, from the contact on to
        // 360 degrees.
        const double rest = -std::atan2(-1.0, x - 5.0);
        CHECK(std::abs(out.bulges[2] - std::tan(rest / 4.0)) <= 1e-12);
        const std::unique_ptr<fem::geom::Curve> curve = fem::geom::curveOf(make(out));
        // The new arc piece ends at (10, 0) on the old circle.
        const fem::geom::CurveDerivatives mid = curve->derivatives(2.5);
        CHECK(std::abs((mid.point - Vec3(5, 0, 0)).norm() - 5.0) <= 1e-9);
        // The fillet piece is tangent: its middle at 1 from the center.
        const Vec3 center(x, -1, 0);
        CHECK(std::abs((curve->point(1.5) - center).norm() - 1.0) <= 1e-9);
        CHECK(out.bulges[1] < 0.0);
        CHECK(fem::geom::chamferInside(p, 0, 1, ChamferSize{.first = 1.0}, tol).error() ==
              CornerError::NotSupported);
    }
    SECTION("a chamfer, its first distance on the piece chosen first")
    {
        requireShape(inside(fem::geom::chamferInside(
                         ell, 1, 0, ChamferSize{.first = 2.0, .second = 3.0}, tol)),
                     {Vec3(0, 10, 0), Vec3(0, 3, 0), Vec3(2, 0, 0), Vec3(10, 0, 0)}, {}, tol);
        requireShape(inside(fem::geom::chamferInside(
                         ell, 0, 1, ChamferSize{.first = 2.0, .second = 3.0}, tol)),
                     {Vec3(0, 10, 0), Vec3(0, 2, 0), Vec3(3, 0, 0), Vec3(10, 0, 0)}, {}, tol);
        requireShape(inside(fem::geom::chamferInside(
                         ell, 1, 0, ChamferSize{.first = 2.0, .angle = kPi / 4.0}, tol)),
                     {Vec3(0, 10, 0), Vec3(0, 2, 0), Vec3(2, 0, 0), Vec3(10, 0, 0)}, {}, tol);
        CHECK(fem::geom::chamferInside(ell, 1, 0, ChamferSize{.first = 11.0}, tol).error() ==
              CornerError::TooLarge);
        // A 3D polyline: the chamfer needs no plane.
        const PolylineEntity bent{.vertices = {Vec3(0, 0, 0), Vec3(10, 0, 0), Vec3(10, 0, 10)}};
        requireShape(inside(fem::geom::chamferInside(bent, 0, 1, ChamferSize{.first = 2.0}, tol)),
                     {Vec3(0, 0, 0), Vec3(8, 0, 0), Vec3(10, 0, 2), Vec3(10, 0, 10)}, {}, tol);
        CHECK(fem::geom::filletInside(bent, 0, 1, 2.0, tol).error() == CornerError::NotCoplanar);
    }
    SECTION("pieces in line")
    {
        const PolylineEntity straight{.vertices = {Vec3(0, 0, 0), Vec3(5, 0, 0), Vec3(10, 0, 0)}};
        CHECK(fem::geom::filletInside(straight, 0, 1, 1.0, tol).error() == CornerError::Parallel);
        CHECK(fem::geom::chamferInside(straight, 0, 1, ChamferSize{.first = 1.0}, tol).error() ==
              CornerError::Parallel);
    }
}

TEST_CASE("every corner of a polyline, and the corners of a rectangle", "[geom][fillet]")
{
    const double tol = 1e-9;
    const auto rect = fem::geom::rectangle(Vec3(0, 0, 0), Vec3(10, 6, 0), tol);
    REQUIRE(rect.has_value());
    const PolylineEntity box = rect.value_or(PolylineEntity{});

    SECTION("fillets")
    {
        const fem::geom::CornersDone one = fem::geom::filletAll(box, 1.0, tol);
        CHECK(one.done == 4);
        CHECK(one.tooShort == 0);
        requireShape(one.polyline,
                     {Vec3(0, 1, 0), Vec3(1, 0, 0), Vec3(9, 0, 0), Vec3(10, 1, 0), Vec3(10, 5, 0),
                      Vec3(9, 6, 0), Vec3(1, 6, 0), Vec3(0, 5, 0)},
                     {kQuarter, 0.0, kQuarter, 0.0, kQuarter, 0.0, kQuarter, 0.0}, tol);
        // Half the short side: the short sides go.
        const fem::geom::CornersDone half = fem::geom::filletAll(box, 3.0, tol);
        CHECK(half.done == 4);
        requireShape(half.polyline,
                     {Vec3(0, 3, 0), Vec3(3, 0, 0), Vec3(7, 0, 0), Vec3(10, 3, 0), Vec3(7, 6, 0),
                      Vec3(3, 6, 0)},
                     {kQuarter, 0.0, kQuarter, kQuarter, 0.0, kQuarter}, tol);
        // Too large: nothing is done, and RECTANG refuses (T21).
        const fem::geom::CornersDone large = fem::geom::filletAll(box, 3.5, tol);
        CHECK(large.done == 0);
        CHECK(large.tooShort == 4);
        requireShape(large.polyline, box.vertices, {}, tol);
    }
    SECTION("chamfers, the first distance on the piece before")
    {
        const fem::geom::CornersDone c =
            fem::geom::chamferAll(box, ChamferSize{.first = 1.0, .second = 2.0}, tol);
        CHECK(c.done == 4);
        requireShape(c.polyline,
                     {Vec3(0, 1, 0), Vec3(2, 0, 0), Vec3(9, 0, 0), Vec3(10, 2, 0), Vec3(10, 5, 0),
                      Vec3(8, 6, 0), Vec3(1, 6, 0), Vec3(0, 4, 0)},
                     {}, tol);
    }
    SECTION("open polylines: short pieces, pieces in line, arcs")
    {
        const PolylineEntity step{
            .vertices = {Vec3(0, 0, 0), Vec3(10, 0, 0), Vec3(10, 1, 0), Vec3(20, 1, 0)}};
        const fem::geom::CornersDone both = fem::geom::filletAll(step, 1.0, tol);
        CHECK(both.done == 0);
        CHECK(both.tooShort == 2);
        const fem::geom::CornersDone fit = fem::geom::filletAll(step, 0.5, tol);
        CHECK(fit.done == 2);
        CHECK(fit.polyline.vertices.size() == 5);

        const PolylineEntity mixed{.vertices = {Vec3(0, 0, 0), Vec3(5, 0, 0), Vec3(10, 0, 0),
                                                Vec3(10, 10, 0), Vec3(20, 10, 0)},
                                   .bulges = {0.0, 0.0, 0.0, 0.5}};
        const fem::geom::CornersDone one = fem::geom::filletAll(mixed, 1.0, tol);
        CHECK(one.done == 1);
        CHECK(one.tooShort == 0);
        requireShape(one.polyline,
                     {Vec3(0, 0, 0), Vec3(5, 0, 0), Vec3(9, 0, 0), Vec3(10, 1, 0), Vec3(10, 10, 0),
                      Vec3(20, 10, 0)},
                     {0.0, 0.0, kQuarter, 0.0, 0.5}, tol);
    }
}
