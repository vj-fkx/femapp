#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/ucs.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <vector>

// Feature 019b (design §5.3, T11): the booleans of the solids.

namespace {

using fem::geom::RegionBoolean;
using fem::geom::SolidEntity;
using fem::geom::SolidResult;
using fem::geom::Vec3;
using fem::geom::WorkPlane;

template <typename T>
const T& checked(const SolidResult<T>& result)
{
    if (!result.has_value()) {
        throw std::logic_error("the result is a problem");
    }
    return *result;
}

bool nearRelative(double a, double b, double rel)
{
    return std::abs(a - b) <= rel * std::max(std::abs(a), std::abs(b));
}

// A work plane turned about the three axes, away from the origin.
WorkPlane turnedPlane(const Vec3& origin)
{
    const Eigen::Matrix3d turn =
        (Eigen::AngleAxisd(0.4, Vec3::UnitZ()) * Eigen::AngleAxisd(-0.6, Vec3::UnitY()) *
         Eigen::AngleAxisd(0.9, Vec3::UnitX()))
            .toRotationMatrix();
    WorkPlane plane;
    plane.origin = origin;
    plane.axes.x = turn.col(0);
    plane.axes.y = turn.col(1);
    plane.axes.z = turn.col(2);
    return plane;
}

// A box of the plane, its corner at (a, b, c) in its axes.
SolidEntity box(const WorkPlane& plane, const Vec3& at, const Vec3& size)
{
    const Vec3 corner =
        plane.origin + at.x() * plane.axes.x + at.y() * plane.axes.y + at.z() * plane.axes.z;
    return checked(fem::geom::makeBox(plane, corner, size, 1e-9));
}

double volume(const SolidEntity& solid)
{
    return fem::geom::solidSummary(solid).volume;
}

using Solids = std::vector<SolidEntity>;

Solids run(RegionBoolean op, const Solids& first, const Solids& second)
{
    return checked(fem::geom::solidBoolean(op, first, second, 1e-9));
}

} // namespace

TEST_CASE("two overlapping blocks give the exact volumes", "[solid_boolean]")
{
    // REQ-019b-11, NFR-019b-02: 8 + 8 - 1, 8 - 1 and 1.
    const WorkPlane plane = turnedPlane(Vec3(10.0, -20.0, 5.0));
    const SolidEntity a = box(plane, Vec3::Zero(), Vec3(2.0, 2.0, 2.0));
    const SolidEntity b = box(plane, Vec3(1.0, 1.0, 1.0), Vec3(2.0, 2.0, 2.0));

    const Solids both = run(RegionBoolean::Union, {a, b}, {});
    REQUIRE(both.size() == 1);
    CHECK(nearRelative(volume(both[0]), 15.0, 1e-9));
    // The same with the second in `second`.
    const Solids again = run(RegionBoolean::Union, {a}, {b});
    REQUIRE(again.size() == 1);
    CHECK(nearRelative(volume(again[0]), 15.0, 1e-9));

    const Solids less = run(RegionBoolean::Subtract, {a}, {b});
    REQUIRE(less.size() == 1);
    CHECK(nearRelative(volume(less[0]), 7.0, 1e-9));
    // The coplanar faces are joined: an L of three cubes in each
    // direction has 9 faces.
    CHECK(fem::geom::solidSummary(less[0]).faces == 9);

    const Solids common = run(RegionBoolean::Intersect, {a, b}, {});
    REQUIRE(common.size() == 1);
    CHECK(nearRelative(volume(common[0]), 1.0, 1e-9));
    CHECK(fem::geom::solidSummary(common[0]).faces == 6);
}

TEST_CASE("a block less a cylinder, and a sphere with a block", "[solid_boolean]")
{
    // REQ-019b-11, NFR-019b-02 (curved faces: 1e-6).
    constexpr double kPi = std::numbers::pi;
    const WorkPlane plane = turnedPlane(Vec3(-3.0, 4.0, 2.0));
    const SolidEntity block = box(plane, Vec3::Zero(), Vec3(4.0, 4.0, 2.0));
    const Vec3 centre = plane.origin + 2.0 * plane.axes.x + 2.0 * plane.axes.y;
    const SolidEntity cylinder = checked(fem::geom::makeCylinder(
        centre - plane.axes.z, centre + 3.0 * plane.axes.z, 1.0, plane.axes.x, 1e-9));
    const Solids holed = run(RegionBoolean::Subtract, {block}, {cylinder});
    REQUIRE(holed.size() == 1);
    CHECK(nearRelative(volume(holed[0]), 32.0 - 2.0 * kPi, 1e-6));

    // A sphere about a corner of the block: an eighth of it is inside.
    const SolidEntity sphere = checked(fem::geom::makeSphere(plane, plane.origin, 1.5, 1e-9));
    const Solids eighth = run(RegionBoolean::Intersect, {sphere, block}, {});
    REQUIRE(eighth.size() == 1);
    CHECK(nearRelative(volume(eighth[0]), 4.0 / 3.0 * kPi * 1.5 * 1.5 * 1.5 / 8.0, 1e-6));
    const Solids rest = run(RegionBoolean::Subtract, {sphere}, {block});
    REQUIRE(rest.size() == 1);
    CHECK(nearRelative(volume(rest[0]), 4.0 / 3.0 * kPi * 1.5 * 1.5 * 1.5 * 7.0 / 8.0, 1e-6));
}

TEST_CASE("blocks that touch on a face become one block", "[solid_boolean]")
{
    // REQ-019b-11: the shared face goes, and the sides on one plane join.
    const WorkPlane plane = turnedPlane(Vec3(1.0, 2.0, 3.0));
    const SolidEntity a = box(plane, Vec3::Zero(), Vec3(1.0, 1.0, 1.0));
    const SolidEntity b = box(plane, Vec3(1.0, 0.0, 0.0), Vec3(1.0, 1.0, 1.0));
    const Solids one = run(RegionBoolean::Union, {a, b}, {});
    REQUIRE(one.size() == 1);
    CHECK(fem::geom::solidSummary(one[0]).faces == 6);
    CHECK(nearRelative(volume(one[0]), 2.0, 1e-9));
}

TEST_CASE("the parts apart are solids apart; an empty result is nothing", "[solid_boolean]")
{
    // REQ-019b-11.
    const WorkPlane plane = turnedPlane(Vec3(0.0, 0.0, 0.0));
    const SolidEntity a = box(plane, Vec3::Zero(), Vec3(1.0, 1.0, 1.0));
    const SolidEntity apart = box(plane, Vec3(3.0, 0.0, 0.0), Vec3(1.0, 1.0, 1.0));
    CHECK(run(RegionBoolean::Union, {a, apart}, {}).size() == 2);
    CHECK(run(RegionBoolean::Intersect, {a, apart}, {}).empty());
    CHECK(run(RegionBoolean::Subtract, {a}, {a}).empty());

    // A bar cut across in the middle: two parts.
    const SolidEntity bar = box(plane, Vec3::Zero(), Vec3(3.0, 1.0, 1.0));
    const SolidEntity cutter = box(plane, Vec3(1.0, -1.0, -1.0), Vec3(1.0, 3.0, 3.0));
    const Solids parts = run(RegionBoolean::Subtract, {bar}, {cutter});
    REQUIRE(parts.size() == 2);
    CHECK(nearRelative(volume(parts[0]), 1.0, 1e-9));
    CHECK(nearRelative(volume(parts[1]), 1.0, 1e-9));

    // INTERSECT of three in a chain: the part in all of them.
    const SolidEntity b = box(plane, Vec3(0.5, 0.0, 0.0), Vec3(1.0, 1.0, 1.0));
    const SolidEntity c = box(plane, Vec3(0.0, 0.5, 0.0), Vec3(1.0, 1.0, 1.0));
    const Solids common = run(RegionBoolean::Intersect, {a, b, c}, {});
    REQUIRE(common.size() == 1);
    CHECK(nearRelative(volume(common[0]), 0.25, 1e-9));
    // With one that misses: nothing.
    CHECK(run(RegionBoolean::Intersect, {a, b, apart}, {}).empty());

    // One solid alone stays as it is.
    const Solids alone = run(RegionBoolean::Union, {a}, {});
    REQUIRE(alone.size() == 1);
    CHECK(alone[0] == a);
}
