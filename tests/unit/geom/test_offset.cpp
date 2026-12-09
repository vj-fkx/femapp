#include <fem/geom/drawing.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/plane_frame.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Geometry>
#include <cmath>
#include <utility>
#include <variant>
#include <vector>

// Feature 017 (design §5.3; REQ-017-10 to 13, NFR-017-01): the offset.

namespace {

using fem::geom::ArcEntity;
using fem::geom::CircleEntity;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::EntityShape;
using fem::geom::LineEntity;
using fem::geom::OffsetError;
using fem::geom::Vec3;

Entity make(EntityShape shape)
{
    return Entity{.id = EntityId{1}, .shape = std::move(shape)};
}

// The one shape of a result.
template <typename Shape, typename Result>
Shape onlyShape(const Result& result)
{
    REQUIRE(result.has_value());
    const std::vector<EntityShape> shapes = result.value_or(std::vector<EntityShape>{});
    REQUIRE(shapes.size() == 1);
    REQUIRE(std::holds_alternative<Shape>(shapes.front()));
    return std::get<Shape>(shapes.front());
}

// The distance from x to the infinite line through a and b.
double toLine(const Vec3& a, const Vec3& b, const Vec3& x)
{
    const Vec3 u = (b - a).normalized();
    const Vec3 r = x - a;
    return (r - r.dot(u) * u).norm();
}

} // namespace

TEST_CASE("the offset of a line is the parallel in its plane with the side", "[geom][offset]")
{
    // NFR-017-01: also far from the origin and scaled.
    const double far = GENERATE(0.0, 1e6);
    const double scale = GENERATE(1.0, 1e-3, 1e3);
    const Vec3 at(far, -far, far);
    const double tol = 1e-9 * scale * (1.0 + far / scale);
    INFO("at " << far << ", scale " << scale);

    SECTION("in the plane XY")
    {
        const Entity line = make(LineEntity{.start = at, .end = at + scale * Vec3(10, 0, 0)});
        const auto up = onlyShape<LineEntity>(
            fem::geom::offsetOf(line, 2.0 * scale, at + scale * Vec3(3, 5, 0), tol));
        CHECK((up.start - (at + scale * Vec3(0, 2, 0))).norm() <= tol);
        CHECK((up.end - (at + scale * Vec3(10, 2, 0))).norm() <= tol);
        // The side below the plane: the parallel goes down.
        const auto down = onlyShape<LineEntity>(
            fem::geom::offsetOf(line, 2.0 * scale, at + scale * Vec3(3, 0, -4), tol));
        CHECK((down.start - (at + scale * Vec3(0, 0, -2))).norm() <= tol);
        CHECK((down.end - (at + scale * Vec3(10, 0, -2))).norm() <= tol);
    }
    SECTION("a line in 3D")
    {
        const Vec3 a = at + scale * Vec3(1, 2, 3);
        const Vec3 b = at + scale * Vec3(3, 4, 7);
        const Vec3 side = at + scale * Vec3(-2, 5, 1);
        const double d = 1.5 * scale;
        const auto out = onlyShape<LineEntity>(
            fem::geom::offsetOf(make(LineEntity{.start = a, .end = b}), d, side, tol));
        // Parallel, at d, in the plane of the line and the side, toward it.
        CHECK(((out.end - out.start) - (b - a)).norm() <= tol);
        CHECK(std::abs(toLine(a, b, out.start) - d) <= tol);
        const Vec3 shift = out.start - a;
        CHECK(std::abs(shift.dot((b - a).normalized())) <= tol);
        const Vec3 normal = (b - a).cross(side - a).normalized();
        CHECK(std::abs(shift.dot(normal)) <= tol);
        CHECK(shift.dot(side - a) > 0.0);
    }
}

TEST_CASE("the offset of an arc or a circle is concentric", "[geom][offset]")
{
    const double far = GENERATE(0.0, 1e6);
    const Vec3 c(far, far, -far);
    const double tol = 1e-9 * (1.0 + far);
    const Vec3 tilted = Vec3(1, -2, 2).normalized();
    const fem::geom::PlaneFrame frame = fem::geom::planeFrame(tilted);
    const Entity circle = make(CircleEntity{.center = c, .radius = 2.0, .normal = tilted});
    const Entity arc = make(ArcEntity{
        .center = c, .radius = 2.0, .normal = tilted, .startAngle = 0.5, .endAngle = 2.0});
    INFO("at " << far);

    // Outside and inside, the side also off the plane (it is projected).
    const Vec3 outside = c + 3.0 * frame.x + 5.0 * tilted;
    const Vec3 inside = c + 0.5 * frame.y - 4.0 * tilted;
    const auto bigger = onlyShape<CircleEntity>(fem::geom::offsetOf(circle, 0.75, outside, tol));
    CHECK(std::abs(bigger.radius - 2.75) <= tol);
    CHECK((bigger.center - c).norm() <= tol);
    CHECK((bigger.normal - tilted).norm() <= tol);
    const auto smaller = onlyShape<CircleEntity>(fem::geom::offsetOf(circle, 0.75, inside, tol));
    CHECK(std::abs(smaller.radius - 1.25) <= tol);

    const auto arcOut = onlyShape<ArcEntity>(fem::geom::offsetOf(arc, 0.75, outside, tol));
    CHECK(std::abs(arcOut.radius - 2.75) <= tol);
    CHECK(arcOut.startAngle == 0.5);
    CHECK(arcOut.endAngle == 2.0);
    const auto arcIn = onlyShape<ArcEntity>(fem::geom::offsetOf(arc, 0.75, inside, tol));
    CHECK(std::abs(arcIn.radius - 1.25) <= tol);

    SECTION("inside by the radius or more, it vanishes")
    {
        CHECK(fem::geom::offsetOf(circle, 2.0, inside, tol).error() == OffsetError::Vanishes);
        CHECK(fem::geom::offsetOf(arc, 2.5, inside, tol).error() == OffsetError::Vanishes);
        CHECK(fem::geom::offsetOf(circle, 2.5, outside, tol).has_value());
    }
    SECTION("a side on the circle")
    {
        CHECK(fem::geom::offsetOf(circle, 1.0, c + 2.0 * frame.y + tilted, tol).error() ==
              OffsetError::OnTheCurve);
    }
}

TEST_CASE("the offset refuses", "[geom][offset]")
{
    const double tol = 1e-9;
    const Entity line = make(LineEntity{.start = Vec3::Zero(), .end = Vec3(10, 0, 0)});
    SECTION("a distance of zero")
    {
        CHECK(fem::geom::offsetOf(line, 0.0, Vec3(0, 1, 0), tol).error() ==
              OffsetError::ZeroDistance);
        CHECK(fem::geom::offsetOf(line, 1e-12, Vec3(0, 1, 0), tol).error() ==
              OffsetError::ZeroDistance);
        CHECK(fem::geom::offsetOf(line, -1.0, Vec3(0, 1, 0), tol).error() ==
              OffsetError::ZeroDistance);
        CHECK(fem::geom::offsetOf(line, std::nan(""), Vec3(0, 1, 0), tol).error() ==
              OffsetError::ZeroDistance);
    }
    SECTION("a side on the line, also beyond its ends")
    {
        CHECK(fem::geom::offsetOf(line, 1.0, Vec3(4, 0, 0), tol).error() ==
              OffsetError::OnTheCurve);
        CHECK(fem::geom::offsetOf(line, 1.0, Vec3(-5, 0, 0), tol).error() ==
              OffsetError::OnTheCurve);
    }
    SECTION("a point, and a line without length")
    {
        CHECK(
            fem::geom::offsetOf(make(fem::geom::PointEntity{}), 1.0, Vec3(0, 1, 0), tol).error() ==
            OffsetError::Vanishes);
        CHECK(fem::geom::offsetOf(make(LineEntity{.start = Vec3(1, 1, 1), .end = Vec3(1, 1, 1)}),
                                  1.0, Vec3(0, 1, 0), tol)
                  .error() == OffsetError::Vanishes);
    }
}

TEST_CASE("the offset through a point passes through it", "[geom][offset]")
{
    const double tol = 1e-9;
    SECTION("a line, also in 3D")
    {
        const Entity flat = make(LineEntity{.start = Vec3::Zero(), .end = Vec3(10, 0, 0)});
        const auto out = onlyShape<LineEntity>(fem::geom::offsetThrough(flat, Vec3(13, 5, 0), tol));
        CHECK((out.start - Vec3(0, 5, 0)).norm() <= tol);
        CHECK((out.end - Vec3(10, 5, 0)).norm() <= tol);

        const Vec3 a(1, 2, 3);
        const Vec3 b(3, 4, 7);
        const Vec3 through(-2, 5, 1);
        const auto skew = onlyShape<LineEntity>(
            fem::geom::offsetThrough(make(LineEntity{.start = a, .end = b}), through, tol));
        CHECK(toLine(skew.start, skew.end, through) <= tol);
        CHECK(((skew.end - skew.start) - (b - a)).norm() <= tol);
    }
    SECTION("a circle, outward and inward, by the point projected on its plane")
    {
        const Entity circle =
            make(CircleEntity{.center = Vec3::Zero(), .radius = 1.0, .normal = Vec3::UnitZ()});
        CHECK(std::abs(onlyShape<CircleEntity>(fem::geom::offsetThrough(circle, Vec3(0, 3, 7), tol))
                           .radius -
                       3.0) <= tol);
        CHECK(std::abs(onlyShape<CircleEntity>(
                           fem::geom::offsetThrough(circle, Vec3(0.24, 0.32, 0), tol))
                           .radius -
                       0.4) <= tol);
    }
    SECTION("a point on the curve")
    {
        const Entity arc = make(ArcEntity{.center = Vec3::Zero(),
                                          .radius = 1.0,
                                          .normal = Vec3::UnitZ(),
                                          .startAngle = 0.0,
                                          .endAngle = 1.0});
        CHECK(fem::geom::offsetThrough(arc, Vec3(0, -1, 2), tol).error() ==
              OffsetError::OnTheCurve);
        const Entity line = make(LineEntity{.start = Vec3::Zero(), .end = Vec3(10, 0, 0)});
        CHECK(fem::geom::offsetThrough(line, Vec3(20, 0, 0), tol).error() ==
              OffsetError::OnTheCurve);
    }
}
