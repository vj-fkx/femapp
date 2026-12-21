// Feature 026: the faces under a ray and after an edit (REQ-026-21, 23).

#include <fem/geom/command_input.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/sweep.hpp>
#include <fem/geom/ucs.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <span>
#include <utility>
#include <variant>
#include <vector>

// NOLINTBEGIN(bugprone-unchecked-optional-access): REQUIRE checks them.

namespace {

using Catch::Approx;
using namespace fem::geom;
using Pairs = std::vector<std::pair<int, int>>;

constexpr double kTol = 1e-6;
const WorkPlane kWorld{};

SolidEntity block(const Vec3& corner, const Vec3& size)
{
    return makeBox(kWorld, corner, size, kTol).value();
}

SolidEntity rod(const Vec3& base, const Vec3& top, double radius)
{
    return makeCylinder(base, top, radius, Vec3::UnitX(), kTol).value();
}

SolidEntity combined(RegionBoolean op, const SolidEntity& a, const SolidEntity& b)
{
    const auto parts = solidBoolean(op, std::span(&a, 1), std::span(&b, 1), kTol);
    REQUIRE(parts);
    REQUIRE(parts->size() == 1);
    return parts->front();
}

// The face that a ray from `from` along `direction` hits: -1 for none.
int faceAt(const SolidEntity& solid, const Vec3& from, const Vec3& direction)
{
    const auto hit = nearestFace(solid, {.origin = from, .direction = direction});
    return hit ? hit->face : -1;
}

std::vector<int> partners(const Pairs& pairs, int before)
{
    std::vector<int> out;
    for (const auto& [b, a] : pairs) {
        if (b == before) {
            out.push_back(a);
        }
    }
    return out;
}

} // namespace

TEST_CASE("a ray finds the nearest face of a solid", "[solid_faces]")
{
    const SolidEntity solid = block(Vec3::Zero(), {4.0, 2.0, 3.0});
    CHECK(solidFaceCount(solid) == 6);
    CHECK(solidFaceCount(SolidEntity{}) == 0);
    const auto top = nearestFace(solid, {.origin = {1.0, 0.5, 10.0}, .direction = -Vec3::UnitZ()});
    REQUIRE(top);
    CHECK(top->t == Approx(7.0));
    CHECK((top->point - Vec3(1.0, 0.5, 3.0)).norm() < 1e-9);
    const auto bottom =
        nearestFace(solid, {.origin = {1.0, 0.5, -10.0}, .direction = Vec3::UnitZ()});
    REQUIRE(bottom);
    CHECK(bottom->t == Approx(10.0));
    CHECK(bottom->face != top->face);
    // `t` is in lengths of the direction.
    CHECK(nearestFace(solid, {.origin = {1.0, 0.5, 10.0}, .direction = {0.0, 0.0, -2.0}})->t ==
          Approx(3.5));
    // Behind the eye, beside the solid, and none at all.
    CHECK(faceAt(solid, {1.0, 0.5, 10.0}, Vec3::UnitZ()) == -1);
    CHECK(faceAt(solid, {5.0, 0.5, 10.0}, -Vec3::UnitZ()) == -1);
    CHECK_FALSE(nearestFace(SolidEntity{}, {}));
    // The six faces are six numbers, each with its normal.
    const SolidMesh& mesh = solidMesh(solid);
    std::vector<int> seen;
    for (const Vec3& d : {Vec3(1, 0, 0), Vec3(-1, 0, 0), Vec3(0, 1, 0), Vec3(0, -1, 0),
                          Vec3(0, 0, 1), Vec3(0, 0, -1)}) {
        const int face = faceAt(solid, Vec3(2.1, 0.9, 1.4) - 10.0 * d, d);
        REQUIRE(face >= 0);
        const auto first = mesh.indices[mesh.faceStart[static_cast<std::size_t>(face)]];
        CHECK(mesh.normals[first].dot(d) == Approx(-1.0));
        seen.push_back(face);
    }
    std::ranges::sort(seen);
    CHECK(seen == std::vector{0, 1, 2, 3, 4, 5});
    // Through the diagonal of the triangles, no gap.
    for (int i = 0; i <= 100; ++i) {
        const double x = i / 100.0;
        CHECK(faceAt(solid, {4.0 * x, 2.0 * x, 10.0}, -Vec3::UnitZ()) >= 0);
        CHECK(faceAt(solid, {4.0 * x, 2.0 - 2.0 * x, 10.0}, -Vec3::UnitZ()) >= 0);
    }
}

TEST_CASE("a ray through a hole hits what is behind it", "[solid_faces]")
{
    const SolidEntity solid =
        combined(RegionBoolean::Subtract, block(Vec3::Zero(), {4.0, 4.0, 1.0}),
                 rod({2.0, 2.0, -1.0}, {2.0, 2.0, 2.0}, 1.0));
    CHECK(faceAt(solid, {2.0, 2.0, 5.0}, -Vec3::UnitZ()) == -1);
    // Slanted, into the wall of the hole.
    const auto wall =
        nearestFace(solid, {.origin = {2.0, 2.0, 1.5}, .direction = {1.0, 0.0, -1.0}});
    REQUIRE(wall);
    CHECK(wall->t == Approx(1.0).epsilon(1e-2)); // on the chords
    CHECK(wall->point.z() == Approx(0.5).epsilon(2e-2));
}

TEST_CASE("the faces of the same solid match themselves", "[solid_faces]")
{
    const std::vector<SolidEntity> solids{
        block(Vec3::Zero(), {4.0, 2.0, 3.0}),
        rod(Vec3::Zero(), {1.0, 1.0, 5.0}, 2.0),
        makeSphere(kWorld, Vec3::Zero(), 2.0, kTol).value(),
        makeTorus(kWorld, Vec3::Zero(), 4.0, 1.0, kTol).value(),
        makeCone(Vec3::Zero(), {0.0, 0.0, 3.0}, 2.0, 0.0, Vec3::UnitX(), kTol).value(),
        combined(RegionBoolean::Subtract, block(Vec3::Zero(), {4.0, 4.0, 1.0}),
                 rod({2.0, 2.0, -1.0}, {2.0, 2.0, 2.0}, 1.0))};
    for (const SolidEntity& solid : solids) {
        Pairs expected;
        for (int f = 0; f < solidFaceCount(solid); ++f) {
            expected.emplace_back(f, f);
        }
        CHECK(matchFaces(solid, solid, kTol) == expected);
    }
    // Elsewhere, nothing matches.
    CHECK(matchFaces(solids[0], block({10.0, 0.0, 0.0}, {4.0, 2.0, 3.0}), kTol).size() == 0);
    CHECK(matchFaces(solids[0], SolidEntity{}, kTol).empty());
}

TEST_CASE("the faces after a hole", "[solid_faces]")
{
    const SolidEntity before = block(Vec3::Zero(), {4.0, 4.0, 1.0});
    const SolidEntity after =
        combined(RegionBoolean::Subtract, before, rod({2.0, 2.0, -1.0}, {2.0, 2.0, 2.0}, 1.0));
    const Pairs pairs = matchFaces(before, after, kTol);
    CHECK(std::ranges::is_sorted(pairs));
    REQUIRE(pairs.size() == 6);
    CHECK(partners(pairs, faceAt(before, {0.5, 0.5, 9.0}, -Vec3::UnitZ())) ==
          std::vector{faceAt(after, {0.5, 0.5, 9.0}, -Vec3::UnitZ())});
    // The wall of the hole is new.
    const int wall = faceAt(after, {2.0, 2.0, 0.5}, Vec3::UnitX());
    CHECK(std::ranges::none_of(pairs, [&](const auto& p) { return p.second == wall; }));
}

TEST_CASE("the faces after a union", "[solid_faces]")
{
    // Side by side, with the tops level: the two tops become one, and the
    // faces in contact are lost.
    const SolidEntity left = block(Vec3::Zero(), {2.0, 2.0, 2.0});
    const SolidEntity right = block({2.0, 0.0, 0.0}, {3.0, 1.0, 2.0});
    const SolidEntity after = combined(RegionBoolean::Union, left, right);
    REQUIRE(solidFaceCount(after) == 8);
    const Vec3 down = -Vec3::UnitZ();
    const int top = faceAt(after, {1.0, 0.5, 9.0}, down);
    CHECK(faceAt(after, {4.0, 0.5, 9.0}, down) == top);

    const Pairs fromLeft = matchFaces(left, after, kTol);
    const Pairs fromRight = matchFaces(right, after, kTol);
    CHECK(partners(fromLeft, faceAt(left, {1.0, 0.5, 9.0}, down)) == std::vector{top});
    CHECK(partners(fromRight, faceAt(right, {4.0, 0.5, 9.0}, down)) == std::vector{top});
    // The side x = 2 of the left one stays where the right one does not
    // cover it; the side x = 2 of the right one is all inside.
    CHECK(partners(fromLeft, faceAt(left, {9.0, 1.5, 1.0}, -Vec3::UnitX())) ==
          std::vector{faceAt(after, {9.0, 1.5, 1.0}, -Vec3::UnitX())});
    CHECK(partners(fromRight, faceAt(right, {-9.0, 0.5, 1.0}, Vec3::UnitX())).empty());
    CHECK(fromLeft.size() == 6);
    CHECK(fromRight.size() == 5);
}

TEST_CASE("the faces after a slice", "[solid_faces]")
{
    const SolidEntity before = rod(Vec3::Zero(), {0.0, 0.0, 4.0}, 2.0);
    for (const bool lengthwise : {false, true}) {
        const auto pieces =
            slice(before, {0.0, 0.0, 1.0}, lengthwise ? Vec3(1.0, 1.0, 0.0) : Vec3(0.0, 0.0, 1.0),
                  SliceKeep::Both, kTol);
        REQUIRE(pieces);
        REQUIRE(pieces->has_value());
        REQUIRE(pieces->value().size() == 2);
        const int wall = faceAt(before, {9.0, 0.0, 2.0}, -Vec3::UnitX());
        for (const SolidEntity& piece : pieces->value()) {
            const Pairs pairs = matchFaces(before, piece, kTol);
            // The piece with the seam of the cylinder in the middle of its wall
            // has the wall in two faces: both come from the wall.
            const std::size_t walls = partners(pairs, wall).size();
            CHECK(walls >= 1);
            CHECK(walls <= (lengthwise ? 2 : 1));
            CHECK(pairs.size() == walls + (lengthwise ? 2 : 1)); // the ends it keeps
            // The cut itself comes from no face.
            CHECK(static_cast<int>(pairs.size()) == solidFaceCount(piece) - 1);
        }
    }
}

TEST_CASE("the faces after a fillet", "[solid_faces]")
{
    const SolidEntity before = block(Vec3::Zero(), {4.0, 3.0, 2.0});
    std::vector<int> edges;
    const auto all = solidEdges(before);
    for (std::size_t i = 0; i < all.size(); ++i) {
        const auto& line = std::get<LineEntity>(all[i]);
        if (line.start.head<2>().norm() < 1e-9 && line.end.head<2>().norm() < 1e-9) {
            edges.push_back(static_cast<int>(i));
        }
    }
    REQUIRE(edges.size() == 1);
    const SolidEntity after = filletEdges(before, edges, 0.5).value();
    const Pairs pairs = matchFaces(before, after, kTol);
    CHECK(pairs.size() == 6);
    for (int f = 0; f < 6; ++f) {
        CHECK(partners(pairs, f).size() == 1);
    }
    // The round is tangent to two of them, and is neither.
    const int round = faceAt(after, {-5.0, -5.0, 1.0}, {1.0, 1.0, 0.0});
    CHECK(std::ranges::none_of(pairs, [&](const auto& p) { return p.second == round; }));
}

TEST_CASE("curved faces are matched through any parametrization", "[solid_faces]")
{
    // The same cylinder with another seam and its axis the other way.
    const SolidEntity one = rod(Vec3::Zero(), {0.0, 0.0, 4.0}, 2.0);
    const SolidEntity two =
        makeCylinder({0.0, 0.0, 6.0}, {0.0, 0.0, 1.0}, 2.0, Vec3(1.0, 2.0, 0.0), kTol).value();
    const int wall = faceAt(one, {9.0, 0.0, 2.0}, -Vec3::UnitX());
    CHECK(matchFaces(one, two, kTol) ==
          Pairs{{wall, faceAt(two, {9.0, 0.0, 2.0}, -Vec3::UnitX())}});
    // Slightly wider: another surface.
    CHECK(matchFaces(one, rod(Vec3::Zero(), {0.0, 0.0, 4.0}, 2.001), kTol).size() == 2);

    // A wall on a spline, cut in two by a plane.
    const SplineEntity side{
        .degree = 3,
        .controlPoints = {{0.0, 2.0, 0.0}, {1.0, 4.0, 0.0}, {3.0, 0.5, 0.0}, {4.0, 1.0, 0.0}},
        .knots = {0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0}};
    const RegionEntity profile{
        .loops = {{{.shape = LineEntity{.start = {0.0, 0.0, 0.0}, .end = {4.0, 0.0, 0.0}}},
                   {.shape = LineEntity{.start = {4.0, 0.0, 0.0}, .end = {4.0, 1.0, 0.0}}},
                   {.shape = side, .reversed = true},
                   {.shape = LineEntity{.start = {0.0, 2.0, 0.0}, .end = {0.0, 0.0, 0.0}}}}}};
    const SolidEntity vase = extrude(profile, {0.0, 0.0, 3.0}, kTol).value();
    CHECK(matchFaces(vase, vase, kTol).size() == 6);
    const auto pieces = slice(vase, {2.0, 0.0, 0.0}, Vec3::UnitX(), SliceKeep::Both, kTol);
    REQUIRE(pieces->value().size() == 2);
    const int curved = faceAt(vase, {1.0, 9.0, 1.0}, -Vec3::UnitY());
    for (const SolidEntity& piece : pieces->value()) {
        const Pairs pairs = matchFaces(vase, piece, kTol);
        CHECK(pairs.size() == 5);
        CHECK(partners(pairs, curved).size() == 1);
    }
}

// NOLINTEND(bugprone-unchecked-optional-access)
