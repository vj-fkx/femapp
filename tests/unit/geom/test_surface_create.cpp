// Feature 027, T05 (REQ-027-03 to 06, NFR-027-04): making surfaces.

#include "detail/solid_shape.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
#include <fem/geom/ucs.hpp>

#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <gp_Pnt.hxx>

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <vector>

using namespace fem::geom;
using Catch::Approx;

namespace {

constexpr double kTol = 1e-6;
constexpr double kPi = std::numbers::pi;

template <typename T, typename E>
const T& checked(const tl::expected<T, E>& result)
{
    if (!result.has_value()) {
        throw std::logic_error("the result is a refusal");
    }
    return *result;
}

SurfaceProfile profileOfShape(const EntityShape& shape)
{
    const auto profile = surfaceProfileOf(shape, kTol);
    REQUIRE(profile.has_value());
    return checked(profile);
}

double areaOf(const SurfaceEntity& surface)
{
    return surfaceSummary(surface).area;
}

// A clamped quadratic spline through three control points.
SplineEntity quadratic(const Vec3& a, const Vec3& b, const Vec3& c)
{
    return SplineEntity{.degree = 2,
                        .controlPoints = {a, b, c},
                        .knots = {0.0, 0.0, 0.0, 1.0, 1.0, 1.0},
                        .weights = {},
                        .fitPoints = {},
                        .closed = false};
}

// The distance from `p` to the shape of `surface`.
double distanceTo(const SurfaceEntity& surface, const Vec3& p)
{
    const BRepExtrema_DistShapeShape distance(
        BRepBuilderAPI_MakeVertex(gp_Pnt(p.x(), p.y(), p.z())).Vertex(), surface.shape->root());
    REQUIRE(distance.IsDone());
    return distance.Value();
}

// The largest distance from samples of `a` to the nearest of `curves`.
double farthestFrom(const Curve& a, std::span<const std::unique_ptr<Curve>> curves)
{
    double far = 0.0;
    const Interval d = a.domain();
    for (int i = 0; i <= 20; ++i) {
        const Vec3 p = a.point(d.t0 + (d.t1 - d.t0) * i / 20.0);
        double nearest = std::numeric_limits<double>::infinity();
        for (const auto& curve : curves) {
            nearest = std::min(nearest, closestPoint(*curve, p, 1e-12).distance);
        }
        far = std::max(far, nearest);
    }
    return far;
}

std::unique_ptr<Curve> curveOfShape(const EntityShape& shape)
{
    return curveOf(Entity{.id = EntityId{1}, .shape = shape});
}

// The centre of the triangles of face k of the display mesh.
Vec3 faceCentre(const SolidMesh& mesh, std::size_t k)
{
    const std::size_t from = mesh.faceStart[k];
    const std::size_t to =
        k + 1 < mesh.faceStart.size() ? mesh.faceStart[k + 1] : mesh.indices.size();
    Vec3 sum = Vec3::Zero();
    for (std::size_t i = from; i < to; ++i) {
        sum += mesh.positions[mesh.indices[i]];
    }
    return sum / static_cast<double>(to - from);
}

} // namespace

TEST_CASE("REQ-027-03: open curves extrude into surfaces of exact area", "[geom][surface]")
{
    const LineEntity line{.start = Vec3(0, 0, 0), .end = Vec3(4, 0, 0)};
    const SurfaceEntity flat = checked(extrudeSurface(profileOfShape(line), Vec3(0, 0, 3), kTol));
    CHECK(areaOf(flat) == Approx(12.0));
    CHECK(surfaceSummary(flat).faces == 1);
    // Oblique: the area of the parallelogram.
    CHECK(areaOf(checked(extrudeSurface(profileOfShape(line), Vec3(1, 0, 3), kTol))) ==
          Approx(12.0));

    const ArcEntity arc{.center = Vec3(0, 0, 0),
                        .radius = 2.0,
                        .normal = Vec3::UnitZ(),
                        .startAngle = 0.0,
                        .endAngle = kPi / 2.0};
    CHECK(areaOf(checked(extrudeSurface(profileOfShape(arc), Vec3(0, 0, 3), kTol))) ==
          Approx(3.0 * kPi));

    // A straight piece and a half circle (bulge 1) of diameter 4.
    const PolylineEntity polyline{.vertices = {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 4, 0)},
                                  .closed = false,
                                  .bulges = {0.0, 1.0},
                                  .normal = Vec3::UnitZ()};
    const SurfaceProfile chain = profileOfShape(polyline);
    CHECK(chain.pieces.size() == 2);
    CHECK_FALSE(chain.closed);
    const SurfaceEntity wall = checked(extrudeSurface(chain, Vec3(0, 0, 2), kTol));
    CHECK(areaOf(wall) == Approx(2.0 * (4.0 + 2.0 * kPi)));
    CHECK(surfaceSummary(wall).faces == 2);

    const SplineEntity spline = quadratic(Vec3(0, 0, 0), Vec3(2, 2, 0), Vec3(4, 0, 0));
    const auto curve = curveOfShape(spline);
    CHECK(areaOf(checked(extrudeSurface(profileOfShape(spline), Vec3(0, 0, 2), kTol))) ==
          Approx(2.0 * length(*curve)).epsilon(1e-6));
}

TEST_CASE("REQ-027-03: closed profiles extrude into walls, one per loop", "[geom][surface]")
{
    const CircleEntity circle{.center = Vec3(0, 0, 0), .radius = 1.0, .normal = Vec3::UnitZ()};
    const SurfaceProfile ring = profileOfShape(circle);
    CHECK(ring.closed);
    const SurfaceEntity tube = checked(extrudeSurface(ring, Vec3(0, 0, 2), kTol));
    CHECK(areaOf(tube) == Approx(4.0 * kPi)); // no caps

    const PolylineEntity square{
        .vertices = {Vec3(0, 0, 0), Vec3(2, 0, 0), Vec3(2, 2, 0), Vec3(0, 2, 0)},
        .closed = true,
        .bulges = {},
        .normal = Vec3::UnitZ()};
    const SurfaceEntity box = checked(extrudeSurface(profileOfShape(square), Vec3(0, 0, 1), kTol));
    CHECK(areaOf(box) == Approx(8.0));
    CHECK(surfaceSummary(box).faces == 4);
}

TEST_CASE("REQ-027-03: the refusals of extruding a surface", "[geom][surface]")
{
    const LineEntity line{.start = Vec3(0, 0, 0), .end = Vec3(4, 0, 0)};
    const SurfaceProfile chain = profileOfShape(line);
    CHECK(extrudeSurface(chain, Vec3(0, 0, 0), kTol).error() == SolidProblem::ZeroSize);
    CHECK(extrudeSurface(chain, Vec3(2, 0, 0), kTol).error() == SolidProblem::DirectionInPlane);

    const ArcEntity arc{.center = Vec3(0, 0, 0),
                        .radius = 2.0,
                        .normal = Vec3::UnitZ(),
                        .startAngle = 0.0,
                        .endAngle = kPi / 2.0};
    CHECK(extrudeSurface(profileOfShape(arc), Vec3(1, 1, 0), kTol).error() ==
          SolidProblem::DirectionInPlane);

    CHECK(surfaceProfileOf(PointEntity{}, kTol).error() == ProfileRefusal::NotProfile);
    // A polyline that crosses itself.
    const PolylineEntity bow{
        .vertices = {Vec3(0, 0, 0), Vec3(2, 2, 0), Vec3(2, 0, 0), Vec3(0, 2, 0)},
        .closed = false,
        .bulges = {},
        .normal = Vec3::UnitZ()};
    CHECK(surfaceProfileOf(bow, kTol).error() == ProfileRefusal::SelfCrossing);
}

TEST_CASE("REQ-027-03: open curves revolve into surfaces of exact area", "[geom][surface]")
{
    // A cylinder, then a frustum, about the z axis.
    const LineEntity side{.start = Vec3(1, 0, 0), .end = Vec3(1, 0, 2)};
    const SurfaceEntity cylinder =
        checked(revolveSurface(profileOfShape(side), Vec3::Zero(), Vec3::UnitZ(), 2.0 * kPi, kTol));
    CHECK(areaOf(cylinder) == Approx(4.0 * kPi));
    CHECK(surfaceSummary(cylinder).faces == 1);

    const LineEntity slant{.start = Vec3(2, 0, 0), .end = Vec3(1, 0, 2)};
    const double frustum = kPi * 3.0 * std::sqrt(5.0);
    CHECK(areaOf(checked(revolveSurface(profileOfShape(slant), Vec3::Zero(), Vec3::UnitZ(),
                                        2.0 * kPi, kTol))) == Approx(frustum));
    CHECK(areaOf(checked(revolveSurface(profileOfShape(slant), Vec3::Zero(), Vec3::UnitZ(), kPi,
                                        kTol))) == Approx(frustum / 2.0));
    // A cone: the line ends on the axis.
    const LineEntity cone{.start = Vec3(0, 0, 2), .end = Vec3(1, 0, 0)};
    CHECK(areaOf(checked(revolveSurface(profileOfShape(cone), Vec3::Zero(), Vec3::UnitZ(),
                                        2.0 * kPi, kTol))) == Approx(kPi * std::sqrt(5.0)));

    // Out of the plane of the axis: a hyperboloid, accepted.
    const LineEntity skew{.start = Vec3(1, -1, 0), .end = Vec3(1, 1, 2)};
    CHECK(revolveSurface(profileOfShape(skew), Vec3::Zero(), Vec3::UnitZ(), 2.0 * kPi, kTol)
              .has_value());
}

TEST_CASE("REQ-027-03: the refusals of revolving a surface", "[geom][surface]")
{
    const LineEntity across{.start = Vec3(-1, 0, 1), .end = Vec3(1, 0, 1)};
    CHECK(revolveSurface(profileOfShape(across), Vec3::Zero(), Vec3::UnitZ(), kPi, kTol).error() ==
          SolidProblem::AxisCrossesProfile);
    const LineEntity side{.start = Vec3(1, 0, 0), .end = Vec3(1, 0, 2)};
    CHECK(revolveSurface(profileOfShape(side), Vec3::Zero(), Vec3::UnitZ(), 0.0, kTol).error() ==
          SolidProblem::ZeroSize);
    // A closed chain turns only about an axis in its plane.
    const CircleEntity circle{.center = Vec3(3, 0, 0), .radius = 1.0, .normal = Vec3::UnitZ()};
    CHECK(revolveSurface(profileOfShape(circle), Vec3(0, 0, 1), Vec3::UnitY(), kPi, kTol).error() ==
          SolidProblem::AxisOutOfPlane);
    // Half a turn of it in its plane: half a torus, open.
    const CircleEntity upright{.center = Vec3(3, 0, 0), .radius = 1.0, .normal = Vec3::UnitY()};
    CHECK(areaOf(checked(revolveSurface(profileOfShape(upright), Vec3::Zero(), Vec3::UnitZ(), kPi,
                                        kTol))) == Approx(2.0 * kPi * kPi * 3.0).epsilon(1e-6));
    // The whole turn closes the torus: a closed shell is no surface.
    CHECK_FALSE(
        revolveSurface(profileOfShape(upright), Vec3::Zero(), Vec3::UnitZ(), 2.0 * kPi, kTol)
            .has_value());
}

TEST_CASE("REQ-027-04, NFR-027-04: EDGESURF of four 3D curves", "[geom][surface]")
{
    // Given out of order and in either direction.
    const std::array<EntityShape, 4> curves{
        LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(4, 0, 0)},
        LineEntity{.start = Vec3(4, 4, 0), .end = Vec3(0, 4, 0)},
        quadratic(Vec3(4, 0, 0), Vec3(5, 2, 2), Vec3(4, 4, 0)),
        quadratic(Vec3(0, 0, 0), Vec3(-1, 2, 2), Vec3(0, 4, 0)),
    };
    const SurfaceEntity patch = checked(edgeSurface(curves, kTol));
    CHECK(surfaceSummary(patch).faces == 1);
    CHECK(surfaceSummary(patch).area > 16.0);

    std::vector<std::unique_ptr<Curve>> sides;
    for (const EntityShape& curve : curves) {
        sides.push_back(curveOfShape(curve));
        // The curves lie on the surface ...
        const Interval d = sides.back()->domain();
        for (int i = 0; i <= 10; ++i) {
            CHECK(distanceTo(patch, sides.back()->point(d.t0 + (d.t1 - d.t0) * i / 10.0)) <= kTol);
        }
    }
    // ... and its edges on the curves.
    const auto edges = solidEdges(patch);
    CHECK(edges.size() == 4);
    for (const EdgeShape& edge : edges) {
        const auto curve =
            curveOfShape(std::visit([](const auto& s) { return EntityShape(s); }, edge));
        CHECK(farthestFrom(*curve, sides) <= kTol);
    }
}

TEST_CASE("REQ-027-04: EDGESURF of a polyline and an arc in a plane", "[geom][surface]")
{
    // A 4 x 4 square with its right side a half circle out (rational: made
    // polynomial within the tolerance) and its bottom a polyline of two pieces.
    const std::array<EntityShape, 4> curves{
        PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(2, 0, 0), Vec3(4, 0, 0)},
                       .closed = false,
                       .bulges = {},
                       .normal = Vec3::UnitZ()},
        ArcEntity{.center = Vec3(4, 2, 0),
                  .radius = 2.0,
                  .normal = Vec3::UnitZ(),
                  .startAngle = -kPi / 2.0,
                  .endAngle = kPi / 2.0},
        LineEntity{.start = Vec3(4, 4, 0), .end = Vec3(0, 4, 0)},
        LineEntity{.start = Vec3(0, 4, 0), .end = Vec3(0, 0, 0)},
    };
    const SurfaceEntity patch = checked(edgeSurface(curves, kTol));
    CHECK(areaOf(patch) == Approx(16.0 + 2.0 * kPi).epsilon(1e-5));
}

TEST_CASE("REQ-027-04: EDGESURF refuses and says where", "[geom][surface]")
{
    std::array<EntityShape, 4> curves{
        LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(4, 0, 0)},
        LineEntity{.start = Vec3(4, 0, 0), .end = Vec3(4, 4, 0)},
        LineEntity{.start = Vec3(4, 4, 0), .end = Vec3(0, 4, 0)},
        LineEntity{.start = Vec3(0, 4, 0), .end = Vec3(0, 0, 0)},
    };
    CHECK(edgeSurface(curves, kTol).has_value());
    CHECK(edgeSurface(std::span(curves).first(3), kTol).error().reason ==
          EdgeSurfaceRefusal::Reason::Count);

    // The third curve is short of the corner (4, 4).
    auto gap = curves;
    gap[2] = LineEntity{.start = Vec3(4, 4.5, 0), .end = Vec3(0, 4, 0)};
    const auto refused = edgeSurface(gap, kTol);
    REQUIRE_FALSE(refused.has_value());
    CHECK(refused.error().reason == EdgeSurfaceRefusal::Reason::Gap);
    CHECK((refused.error().point - Vec3(4, 4, 0)).norm() < 1e-9);

    auto twice = curves;
    twice[3] = LineEntity{.start = Vec3(4, 0, 0), .end = Vec3(0, 0, 0)};
    CHECK(edgeSurface(twice, kTol).error().reason == EdgeSurfaceRefusal::Reason::Degenerate);

    auto closed = curves;
    closed[0] = CircleEntity{};
    CHECK(edgeSurface(closed, kTol).error().reason == EdgeSurfaceRefusal::Reason::Degenerate);
}

TEST_CASE("REQ-027-05: a planar surface of a region keeps its hole", "[geom][surface]")
{
    RegionEntity region;
    region.loops.push_back({
        {.shape = LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(10, 0, 0)}},
        {.shape = LineEntity{.start = Vec3(10, 0, 0), .end = Vec3(10, 10, 0)}},
        {.shape = LineEntity{.start = Vec3(10, 10, 0), .end = Vec3(0, 10, 0)}},
        {.shape = LineEntity{.start = Vec3(0, 10, 0), .end = Vec3(0, 0, 0)}},
    });
    region.loops.push_back(
        {{.shape = CircleEntity{.center = Vec3(5, 5, 0), .radius = 2.0, .normal = Vec3::UnitZ()},
          .reversed = true}});
    const SurfaceEntity plate = checked(planeSurface(region, kTol));
    CHECK(areaOf(plate) == Approx(100.0 - 4.0 * kPi));
    CHECK(surfaceSummary(plate).faces == 1);
    CHECK(solidEdges(plate).size() == 5);
}

TEST_CASE("REQ-027-06: faces of a solid copied, one surface per joined group", "[geom][surface]")
{
    const SolidEntity box = checked(makeBox(WorkPlane{}, Vec3::Zero(), Vec3(1, 2, 3), kTol));
    const SolidMesh& mesh = solidMesh(box);
    std::vector<int> corner;
    std::vector<int> opposite;
    for (std::size_t k = 0; k < mesh.faceStart.size(); ++k) {
        const Vec3 c = faceCentre(mesh, k);
        if (std::abs(c.x()) < 1e-9 || std::abs(c.y()) < 1e-9 || std::abs(c.z()) < 1e-9) {
            corner.push_back(static_cast<int>(k));
        }
        if (std::abs(c.x()) < 1e-9 || std::abs(c.x() - 1.0) < 1e-9) {
            opposite.push_back(static_cast<int>(k));
        }
    }
    REQUIRE(corner.size() == 3);
    REQUIRE(opposite.size() == 2);

    const auto joined = extractFaces(box, corner);
    REQUIRE(joined.size() == 1);
    CHECK(surfaceSummary(joined.front()).faces == 3);
    CHECK(areaOf(joined.front()) == Approx(2.0 + 3.0 + 6.0));

    const auto apart = extractFaces(box, opposite);
    REQUIRE(apart.size() == 2);
    CHECK(areaOf(apart[0]) == Approx(6.0));
    CHECK(areaOf(apart[1]) == Approx(6.0));

    // The solid stays as it was; out-of-range faces are ignored.
    CHECK(solidSummary(box).volume == Approx(6.0));
    CHECK(solidSummary(box).faces == 6);
    const std::array bad{-1, 6, 99};
    CHECK(extractFaces(box, bad).empty());
}
