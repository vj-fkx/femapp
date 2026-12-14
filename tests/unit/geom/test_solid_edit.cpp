#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/ucs.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <variant>
#include <vector>

// Feature 019b (design §5.3, T12 to T14): SLICE, FILLETEDGE and
// CHAMFEREDGE.

namespace {

using fem::geom::SliceKeep;
using fem::geom::SolidEntity;
using fem::geom::SolidProblem;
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

double volume(const SolidEntity& solid)
{
    return fem::geom::solidSummary(solid).volume;
}

using Pieces = std::vector<SolidEntity>;

// The pieces of a slice that cuts.
Pieces cut(const SolidEntity& solid, const Vec3& point, const Vec3& normal, SliceKeep keep)
{
    const auto result = checked(fem::geom::slice(solid, point, normal, keep, 1e-9));
    if (!result.has_value()) {
        throw std::logic_error("the plane does not cut");
    }
    return *result;
}

std::vector<double> volumes(const Pieces& pieces)
{
    std::vector<double> out;
    for (const SolidEntity& piece : pieces) {
        out.push_back(volume(piece));
    }
    std::ranges::sort(out);
    return out;
}

} // namespace

TEST_CASE("a block is sliced, keeping either side or both", "[solid_edit]")
{
    // REQ-019b-13 (T12): a 4 x 2 x 2 block cut at x = 1.
    const WorkPlane world;
    const SolidEntity block =
        checked(fem::geom::makeBox(world, Vec3::Zero(), Vec3(4.0, 2.0, 2.0), 1e-9));
    const Vec3 at(1.0, 0.0, 0.0);
    const Pieces positive = cut(block, at, Vec3::UnitX(), SliceKeep::Positive);
    REQUIRE(positive.size() == 1);
    CHECK(nearRelative(volume(positive[0]), 12.0, 1e-9));
    CHECK(fem::geom::solidSummary(positive[0]).centroid.x() > 1.0);
    const Pieces negative = cut(block, at, Vec3::UnitX(), SliceKeep::Negative);
    REQUIRE(negative.size() == 1);
    CHECK(nearRelative(volume(negative[0]), 4.0, 1e-9));
    CHECK(fem::geom::solidSummary(negative[0]).centroid.x() < 1.0);
    const Pieces both = cut(block, at, Vec3::UnitX(), SliceKeep::Both);
    REQUIRE(both.size() == 2);
    const auto v = volumes(both);
    CHECK(nearRelative(v[0], 4.0, 1e-9));
    CHECK(nearRelative(v[1], 12.0, 1e-9));
    // The other normal swaps the sides.
    const Pieces other = cut(block, at, -Vec3::UnitX(), SliceKeep::Positive);
    REQUIRE(other.size() == 1);
    CHECK(nearRelative(volume(other[0]), 4.0, 1e-9));
}

TEST_CASE("a cylinder is sliced on a slant into halves", "[solid_edit]")
{
    // REQ-019b-13 (T12): through the middle of the axis, at 45 degrees,
    // missing the ends: two halves of 2 pi.
    constexpr double kPi = std::numbers::pi;
    const SolidEntity cylinder = checked(
        fem::geom::makeCylinder(Vec3::Zero(), Vec3(0.0, 0.0, 4.0), 1.0, Vec3::UnitX(), 1e-9));
    const Pieces halves = cut(cylinder, Vec3(0.0, 0.0, 2.0), Vec3(1.0, 0.0, 1.0), SliceKeep::Both);
    REQUIRE(halves.size() == 2);
    for (const SolidEntity& half : halves) {
        CHECK(nearRelative(volume(half), 2.0 * kPi, 1e-6));
    }
}

TEST_CASE("a slice can leave two pieces on one side", "[solid_edit]")
{
    // REQ-019b-13 (T12): a U (a 3 x 1 x 2 block less its middle above
    // z = 1) cut through its arms at z = 1.5: the two tops are above.
    const WorkPlane world;
    const SolidEntity block =
        checked(fem::geom::makeBox(world, Vec3::Zero(), Vec3(3.0, 1.0, 2.0), 1e-9));
    const SolidEntity notch =
        checked(fem::geom::makeBox(world, Vec3(1.0, -1.0, 1.0), Vec3(1.0, 3.0, 2.0), 1e-9));
    const std::vector<SolidEntity> u = checked(fem::geom::solidBoolean(
        fem::geom::RegionBoolean::Subtract, std::vector{block}, std::vector{notch}, 1e-9));
    REQUIRE(u.size() == 1);
    const Pieces tops = cut(u[0], Vec3(0.0, 0.0, 1.5), Vec3::UnitZ(), SliceKeep::Positive);
    REQUIRE(tops.size() == 2);
    CHECK(nearRelative(volume(tops[0]), 0.5, 1e-9));
    CHECK(nearRelative(volume(tops[1]), 0.5, 1e-9));
    const Pieces bottom = cut(u[0], Vec3(0.0, 0.0, 1.5), Vec3::UnitZ(), SliceKeep::Negative);
    REQUIRE(bottom.size() == 1);
    CHECK(nearRelative(volume(bottom[0]), 4.0, 1e-9));
}

TEST_CASE("a plane that misses or only touches the solid does not slice it", "[solid_edit]")
{
    // REQ-019b-13 (T12).
    const WorkPlane world;
    const SolidEntity block =
        checked(fem::geom::makeBox(world, Vec3::Zero(), Vec3(4.0, 2.0, 2.0), 1e-9));
    const auto none = [&](const Vec3& point, const Vec3& normal) {
        return !checked(fem::geom::slice(block, point, normal, SliceKeep::Both, 1e-9)).has_value();
    };
    CHECK(none(Vec3(5.0, 0.0, 0.0), Vec3::UnitX()));
    CHECK(none(Vec3(0.0, 0.0, 0.0), Vec3::UnitX()));       // on a face
    CHECK(none(Vec3(0.0, 0.0, 2.0), Vec3::UnitZ()));       // on the top
    CHECK(none(Vec3(4.0, 2.0, 2.0), Vec3(1.0, 1.0, 1.0))); // at a corner
    const SolidEntity sphere = checked(fem::geom::makeSphere(world, Vec3::Zero(), 1.0, 1e-9));
    CHECK(!checked(
               fem::geom::slice(sphere, Vec3(0.0, 0.0, 1.0), Vec3::UnitZ(), SliceKeep::Both, 1e-9))
               .has_value());
}

namespace {

// The indices of the edges of a solid that are lines with both ends where
// `on` holds, and arcs with their centre where it holds.
template <typename On>
std::vector<int> edgesWhere(const SolidEntity& solid, On on)
{
    std::vector<int> out;
    const auto edges = fem::geom::solidEdges(solid);
    for (std::size_t k = 0; k < edges.size(); ++k) {
        bool in = false;
        if (const auto* line = std::get_if<fem::geom::LineEntity>(&edges[k])) {
            in = on(line->start) && on(line->end);
        } else if (const auto* arc = std::get_if<fem::geom::ArcEntity>(&edges[k])) {
            in = on(arc->center);
        }
        if (in) {
            out.push_back(static_cast<int>(k));
        }
    }
    return out;
}

bool at(double a, double b)
{
    return std::abs(a - b) <= 1e-9;
}

} // namespace

TEST_CASE("the edges of a block are rounded", "[solid_edit]")
{
    // REQ-019b-14 (T13): one edge, abc - (1 - pi/4) r^2 L; the four on top;
    // all twelve, the volume of the rounded box.
    constexpr double kPi = std::numbers::pi;
    const WorkPlane world;
    const double a = 4.0;
    const double b = 3.0;
    const double c = 2.0;
    const double r = 0.5;
    const SolidEntity block = checked(fem::geom::makeBox(world, Vec3::Zero(), Vec3(a, b, c), 1e-9));
    const double cut = (1.0 - kPi / 4.0) * r * r;

    const std::vector<int> front =
        edgesWhere(block, [&](const Vec3& p) { return at(p.y(), 0.0) && at(p.z(), c); });
    REQUIRE(front.size() == 1);
    const SolidEntity one = checked(fem::geom::filletEdges(block, front, r));
    CHECK(nearRelative(volume(one), a * b * c - cut * a, 1e-6));
    CHECK(fem::geom::solidSummary(one).faces == 7);

    const std::vector<int> top = edgesWhere(block, [&](const Vec3& p) { return at(p.z(), c); });
    REQUIRE(top.size() == 4);
    const SolidEntity four = checked(fem::geom::filletEdges(block, top, r));
    const double removed = cut * 2.0 * (a + b);
    // Where two meet, the part they share is taken once: at most r^3 each.
    CHECK(volume(four) >= a * b * c - removed - 1e-9);
    CHECK(volume(four) <= a * b * c - removed + 4.0 * r * r * r);

    std::vector<int> all(fem::geom::solidEdges(block).size());
    for (std::size_t k = 0; k < all.size(); ++k) {
        all[k] = static_cast<int>(k);
    }
    REQUIRE(all.size() == 12);
    const SolidEntity rounded = checked(fem::geom::filletEdges(block, all, r));
    const double ia = a - 2.0 * r;
    const double ib = b - 2.0 * r;
    const double ic = c - 2.0 * r;
    const double expected = ia * ib * ic + 2.0 * r * (ia * ib + ib * ic + ia * ic) +
                            kPi * r * r * (ia + ib + ic) + 4.0 / 3.0 * kPi * r * r * r;
    CHECK(nearRelative(volume(rounded), expected, 1e-6));
}

TEST_CASE("a radius that does not fit is refused", "[solid_edit]")
{
    // REQ-019b-16 (T13).
    const WorkPlane world;
    const SolidEntity cube =
        checked(fem::geom::makeBox(world, Vec3::Zero(), Vec3(2.0, 2.0, 2.0), 1e-9));
    const std::vector<int> edge{0};
    CHECK(fem::geom::filletEdges(cube, edge, 2.5).error() == SolidProblem::TooLarge);
    CHECK(fem::geom::filletEdges(cube, edge, 0.0).error() == SolidProblem::ZeroSize);
    const std::vector<int> outside{12};
    CHECK(fem::geom::filletEdges(cube, outside, 0.5).error() == SolidProblem::Invalid);
}

TEST_CASE("the chain of an edge follows the tangent edges", "[solid_edit]")
{
    // REQ-019b-14 (T13): on top of an extruded slot (two lines and two half
    // circles, tangent), the chain of a line is the whole top; an edge of a
    // block is a chain alone.
    const auto slot = fem::geom::profileOf(
        fem::geom::PolylineEntity{.vertices = {Vec3::Zero(), Vec3(4.0, 0.0, 0.0),
                                               Vec3(4.0, 2.0, 0.0), Vec3(0.0, 2.0, 0.0)},
                                  .closed = true,
                                  .bulges = {0.0, 1.0, 0.0, 1.0}},
        1e-9);
    REQUIRE(slot.has_value());
    const SolidEntity solid = checked(fem::geom::extrude(slot.value(), Vec3(0.0, 0.0, 1.0), 1e-9));
    const std::vector<int> top = edgesWhere(solid, [](const Vec3& p) { return at(p.z(), 1.0); });
    REQUIRE(top.size() == 4);
    for (const int edge : top) {
        CHECK(fem::geom::tangentChain(solid, edge) == top);
    }

    const WorkPlane world;
    const SolidEntity block =
        checked(fem::geom::makeBox(world, Vec3::Zero(), Vec3(1.0, 1.0, 1.0), 1e-9));
    for (int edge = 0; edge < 12; ++edge) {
        CHECK(fem::geom::tangentChain(block, edge) == std::vector<int>{edge});
    }
    CHECK(fem::geom::tangentChain(block, 12).empty());
}

TEST_CASE("the edges of a block are cut off, each distance on its face", "[solid_edit]")
{
    // REQ-019b-15 (T14): abc - d^2 L / 2 and abc - d1 d2 L / 2. The front
    // edge on top is between the faces y = 0 (third of a box) and z = c
    // (sixth): `first` goes down the front, `second` across the top.
    const WorkPlane world;
    const double a = 4.0;
    const double b = 3.0;
    const double c = 2.0;
    const SolidEntity block = checked(fem::geom::makeBox(world, Vec3::Zero(), Vec3(a, b, c), 1e-9));
    const std::vector<int> front =
        edgesWhere(block, [&](const Vec3& p) { return at(p.y(), 0.0) && at(p.z(), c); });
    REQUIRE(front.size() == 1);

    const SolidEntity even = checked(fem::geom::chamferEdges(block, front, 0.5, 0.5));
    CHECK(nearRelative(volume(even), a * b * c - 0.5 * 0.5 * a / 2.0, 1e-9));
    CHECK(fem::geom::solidSummary(even).faces == 7);

    const double d1 = 0.4;
    const double d2 = 0.8;
    const SolidEntity uneven = checked(fem::geom::chamferEdges(block, front, d1, d2));
    CHECK(nearRelative(volume(uneven), a * b * c - d1 * d2 * a / 2.0, 1e-9));
    // The new edges: on the front at z = c - d1, on top at y = d2.
    CHECK(edgesWhere(uneven, [&](const Vec3& p) {
              return at(p.y(), 0.0) && at(p.z(), c - d1);
          }).size() == 1);
    CHECK(edgesWhere(uneven, [&](const Vec3& p) { return at(p.y(), d2) && at(p.z(), c); }).size() ==
          1);
}

TEST_CASE("a chamfer that does not fit is refused", "[solid_edit]")
{
    // REQ-019b-16 (T14).
    const WorkPlane world;
    const SolidEntity cube =
        checked(fem::geom::makeBox(world, Vec3::Zero(), Vec3(2.0, 2.0, 2.0), 1e-9));
    const std::vector<int> edge{0};
    CHECK(fem::geom::chamferEdges(cube, edge, 2.5, 0.5).error() == SolidProblem::TooLarge);
    CHECK(fem::geom::chamferEdges(cube, edge, 0.5, 0.0).error() == SolidProblem::ZeroSize);
}
