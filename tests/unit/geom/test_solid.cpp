#include "detail/solid_check.hpp"

#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/ucs.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

// Feature 019b (design §4.2, §5, ADR 0018): the solids.

namespace {

using fem::geom::Box;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::SolidEntity;
using fem::geom::SolidProblem;
using fem::geom::SolidResult;
using fem::geom::SolidSettings;
using fem::geom::Vec3;
using fem::geom::VisualStyle;
using fem::geom::WorkPlane;

// The value of a result a test has just required: clang-tidy's
// bugprone-unchecked-optional-access does not see through Catch2's REQUIRE.
template <typename T>
const T& checked(const SolidResult<T>& result)
{
    if (!result.has_value()) {
        throw std::logic_error("the result is a problem");
    }
    return *result;
}

// A work plane turned about the three axes, away from the origin.
WorkPlane turnedPlane(const Vec3& origin)
{
    const Eigen::Matrix3d turn =
        (Eigen::AngleAxisd(0.3, Vec3::UnitZ()) * Eigen::AngleAxisd(-0.7, Vec3::UnitY()) *
         Eigen::AngleAxisd(1.1, Vec3::UnitX()))
            .toRotationMatrix();
    WorkPlane plane;
    plane.origin = origin;
    plane.axes.x = turn.col(0);
    plane.axes.y = turn.col(1);
    plane.axes.z = turn.col(2);
    return plane;
}

// The box (WCS) of the eight corners of a box placed as makeBox does.
Box expectedBox(const WorkPlane& frame, const Vec3& corner, const Vec3& size)
{
    constexpr double kHuge = std::numeric_limits<double>::infinity();
    Box box{.min = Vec3::Constant(kHuge), .max = Vec3::Constant(-kHuge)};
    for (int i = 0; i < 8; ++i) {
        const Vec3 p = corner + ((i & 1) != 0 ? size.x() : 0.0) * frame.axes.x +
                       ((i & 2) != 0 ? size.y() : 0.0) * frame.axes.y +
                       ((i & 4) != 0 ? size.z() : 0.0) * frame.axes.z;
        box.min = box.min.cwiseMin(p);
        box.max = box.max.cwiseMax(p);
    }
    return box;
}

bool near(const Vec3& a, const Vec3& b, double tol)
{
    return (a - b).norm() <= tol;
}

} // namespace

TEST_CASE("a box is made on the work plane with sides of either sign", "[solid]")
{
    // REQ-019b-01, 03 (T01).
    for (const Vec3& at : {Vec3(0.0, 0.0, 0.0), Vec3(1e6, -2e6, 3e6)}) {
        const WorkPlane frame = turnedPlane(at);
        const Vec3 corner = at + Vec3(1.0, 2.0, 3.0);
        for (int signs = 0; signs < 8; ++signs) {
            const Vec3 size((signs & 1) != 0 ? -2.0 : 2.0, (signs & 2) != 0 ? -3.0 : 3.0,
                            (signs & 4) != 0 ? -5.0 : 5.0);
            const auto made = fem::geom::makeBox(frame, corner, size, 1e-9);
            REQUIRE(made.has_value());
            const Box& box = fem::geom::solidBox(checked(made));
            const Box expected = expectedBox(frame, corner, size);
            const double tol = 1e-12 * std::max(1.0, at.norm());
            CHECK(near(box.min, expected.min, tol));
            CHECK(near(box.max, expected.max, tol));
        }
    }
}

TEST_CASE("a box with a side of no length is refused", "[solid]")
{
    // REQ-019b-06 (T01).
    const WorkPlane frame;
    for (const Vec3& size : {Vec3(0.0, 1.0, 1.0), Vec3(1.0, 1e-12, 1.0), Vec3(1.0, 1.0, -0.0)}) {
        const auto made = fem::geom::makeBox(frame, Vec3::Zero(), size, 1e-9);
        REQUIRE_FALSE(made.has_value());
        CHECK(made.error() == SolidProblem::ZeroSize);
    }
}

TEST_CASE("a solid is an entity of the drawing, with the undo", "[solid]")
{
    // REQ-019b-01, 29 (T01).
    Drawing drawing;
    const SolidEntity box =
        checked(fem::geom::makeBox(WorkPlane{}, Vec3::Zero(), Vec3(1.0, 2.0, 3.0), 1e-9));
    const Entity entity{.id = drawing.nextId(), .shape = box};
    CHECK(fem::geom::isSolid(entity));
    CHECK(fem::geom::isLeftOutByCuts(entity));
    CHECK_FALSE(fem::geom::isRegion(entity));

    const DrawingEdit edit{.removed = {}, .added = {entity}};
    drawing.apply(edit);
    REQUIRE(drawing.find(entity.id) != nullptr);
    CHECK(std::get<SolidEntity>(drawing.find(entity.id)->shape) == box);
    const std::optional<Box> bounds = drawing.bounds();
    REQUIRE(bounds.has_value());
    CHECK(near(bounds.value_or(Box{}).max, Vec3(1.0, 2.0, 3.0), 1e-12));
    drawing.revert(edit);
    CHECK(drawing.find(entity.id) == nullptr);
}

TEST_CASE("the settings of the solids are kept outside the undo", "[solid]")
{
    // REQ-019b-14, 15, 18, 25 (T01).
    Drawing drawing;
    CHECK(drawing.solidSettings() == SolidSettings{});
    const SolidSettings changed{.style = VisualStyle::Wireframe,
                                .filletRadius = 2.5,
                                .chamferFirst = 0.5,
                                .chamferSecond = 0.75};
    drawing.setSolidSettings(changed);
    const DrawingEdit edit{.removed = {}, .added = {Entity{.id = drawing.nextId(), .shape = {}}}};
    drawing.apply(edit);
    drawing.revert(edit);
    CHECK(drawing.solidSettings() == changed);

    // The restores before version 5 give the default ones.
    drawing.restore({}, 0);
    CHECK(drawing.solidSettings() == SolidSettings{});
}

namespace {

// The UCS of a work plane.
fem::geom::Ucs ucsOf(const WorkPlane& plane)
{
    return fem::geom::Ucs{.origin = plane.origin, .x = plane.axes.x, .y = plane.axes.y};
}

bool nearRelative(double a, double b, double rel)
{
    return std::abs(a - b) <= rel * std::max(std::abs(a), std::abs(b));
}

bool nearMatrix(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b, double rel)
{
    return (a - b).norm() <= rel * std::max(a.norm(), b.norm());
}

} // namespace

TEST_CASE("the mass properties of a box are those of the closed formulas", "[solid]")
{
    // REQ-019b-17, 23, NFR-019b-01 (T02): in the UCS of the box (diagonal
    // tensors) and in the World (the same tensor turned), near and far
    // from the origin.
    const double a = 2.0, b = 3.0, c = 5.0;
    for (const Vec3& at : {Vec3(0.0, 0.0, 0.0), Vec3(1e6, -2e6, 3e6)}) {
        const WorkPlane frame = turnedPlane(at);
        const Vec3 offset(1.0, 2.0, 3.0); // of the corner, in the frame
        const Vec3 corner =
            at + offset.x() * frame.axes.x + offset.y() * frame.axes.y + offset.z() * frame.axes.z;
        const SolidEntity box = checked(fem::geom::makeBox(frame, corner, Vec3(a, b, c), 1e-9));
        const std::vector<SolidEntity> solids{box};

        const auto local = fem::geom::volumeProperties(solids, ucsOf(frame));
        const double m = a * b * c;
        CHECK(nearRelative(local.volume, m, 1e-9));
        CHECK(local.mass == local.volume);
        CHECK(nearRelative(local.area, 2.0 * (a * b + b * c + c * a), 1e-9));
        const Vec3 centroid = offset + Vec3(a, b, c) / 2.0;
        CHECK(near(local.centroid, centroid, 1e-9 * centroid.norm()));
        const Eigen::Matrix3d central =
            Vec3(m * (b * b + c * c) / 12.0, m * (a * a + c * c) / 12.0, m * (a * a + b * b) / 12.0)
                .asDiagonal();
        CHECK(nearMatrix(local.central, central, 1e-9));
        const Eigen::Matrix3d about =
            central + m * (centroid.squaredNorm() * Eigen::Matrix3d::Identity() -
                           centroid * centroid.transpose());
        CHECK(nearMatrix(local.inertia, about, 1e-9));
        CHECK(near(local.radii, (central.diagonal() / m).cwiseSqrt(), 1e-9));
        CHECK(nearRelative(local.principal.x(), central(0, 0), 1e-9)); // b, c are the longest
        CHECK(nearRelative(local.principal.z(), central(2, 2), 1e-9));
        CHECK(std::abs(std::abs(local.directions.col(0).dot(Vec3::UnitX())) - 1.0) <= 1e-9);
        CHECK(local.directions.determinant() > 0.0);
        CHECK(near(local.box.min, offset, 1e-9 * std::max(1.0, at.norm())));
        CHECK(near(local.box.max, offset + Vec3(a, b, c), 1e-9 * std::max(1.0, at.norm())));

        // In the World: the tensor turned (its products have the sign of
        // a tensor), the centroid in the WCS.
        const auto world = fem::geom::volumeProperties(solids, fem::geom::Ucs{});
        Eigen::Matrix3d axes;
        axes << frame.axes.x, frame.axes.y, frame.axes.z;
        CHECK(nearMatrix(world.central, axes * central * axes.transpose(), 1e-9));
        CHECK(
            near(world.centroid, corner + axes * (Vec3(a, b, c) / 2.0), 1e-12 * at.norm() + 1e-9));

        const auto& summary = fem::geom::solidSummary(box);
        CHECK(nearRelative(summary.volume, m, 1e-9));
        CHECK(nearRelative(summary.area, local.area, 1e-12));
        CHECK(summary.faces == 6);
        CHECK(near(summary.centroid, world.centroid, 1e-12 * at.norm() + 1e-9));
    }
}

TEST_CASE("the mass properties of two boxes are those of their union", "[solid]")
{
    // REQ-019b-17 (T02): two unit cubes side by side are a 2 x 1 x 1 box.
    const WorkPlane frame;
    const std::vector<SolidEntity> two{
        checked(fem::geom::makeBox(frame, Vec3::Zero(), Vec3(1.0, 1.0, 1.0), 1e-9)),
        checked(fem::geom::makeBox(frame, Vec3(1.0, 0.0, 0.0), Vec3(1.0, 1.0, 1.0), 1e-9))};
    const auto both = fem::geom::volumeProperties(two, fem::geom::Ucs{});
    const std::vector<SolidEntity> one{
        checked(fem::geom::makeBox(frame, Vec3::Zero(), Vec3(2.0, 1.0, 1.0), 1e-9))};
    const auto whole = fem::geom::volumeProperties(one, fem::geom::Ucs{});
    CHECK(nearRelative(both.volume, whole.volume, 1e-12));
    CHECK(near(both.centroid, whole.centroid, 1e-12));
    CHECK(nearMatrix(both.central, whole.central, 1e-12));
    CHECK(nearMatrix(both.inertia, whole.inertia, 1e-12));
    CHECK(near(both.box.max, Vec3(2.0, 1.0, 1.0), 1e-12));
    // The surfaces add up, the shared face twice.
    CHECK(nearRelative(both.area, whole.area + 2.0, 1e-12));
}

namespace {

// The mass properties of one solid in the UCS of `frame`.
fem::geom::VolumeProperties propertiesIn(const SolidEntity& solid, const WorkPlane& frame)
{
    const std::vector<SolidEntity> one{solid};
    return fem::geom::volumeProperties(one, ucsOf(frame));
}

// A point given in `frame`, in the WCS.
Vec3 inFrame(const WorkPlane& frame, const Vec3& local)
{
    return frame.origin + local.x() * frame.axes.x + local.y() * frame.axes.y +
           local.z() * frame.axes.z;
}

// A solid of revolution about the z of the frame, with its centroid at
// `centroid` (local): the volume, the area, the centroid and the moments
// about the centroid, axial and transverse.
void checkRevolved(const fem::geom::VolumeProperties& p, double volume, double area,
                   const Vec3& centroid, double axial, double transverse, double rel)
{
    CHECK(nearRelative(p.volume, volume, rel));
    CHECK(nearRelative(p.area, area, rel));
    CHECK(near(p.centroid, centroid, rel * std::max(1.0, centroid.norm())));
    const Eigen::Matrix3d central = Vec3(transverse, transverse, axial).asDiagonal();
    CHECK(nearMatrix(p.central, central, rel));
}

} // namespace

TEST_CASE("a wedge slopes down from the side of the first corner", "[solid]")
{
    // REQ-019b-05, NFR-019b-01 (T03): a right triangle of legs a (x) and c
    // (z) swept along b (y).
    const double a = 4.0, b = 3.0, c = 2.0;
    for (const Vec3& at : {Vec3(0.0, 0.0, 0.0), Vec3(1e6, -2e6, 3e6)}) {
        const WorkPlane frame = turnedPlane(at);
        for (const double sx : {1.0, -1.0}) {
            const SolidEntity wedge =
                checked(fem::geom::makeWedge(frame, frame.origin, Vec3(sx * a, b, c), 1e-9));
            const auto p = propertiesIn(wedge, frame);
            const double area = a * c / 2.0;
            const double m = area * b;
            CHECK(nearRelative(p.volume, m, 1e-9));
            CHECK(nearRelative(p.area, 2.0 * area + a * b + b * c + std::hypot(a, c) * b, 1e-9));
            CHECK(near(p.centroid, Vec3(sx * a / 3.0, b / 2.0, c / 3.0), 1e-9 * a));
            Eigen::Matrix3d central = Eigen::Matrix3d::Zero();
            central(0, 0) = m * b * b / 12.0 + b * a * c * c * c / 36.0;
            central(1, 1) = b * (a * a * a * c + a * c * c * c) / 36.0;
            central(2, 2) = b * a * a * a * c / 36.0 + m * b * b / 12.0;
            central(0, 2) = central(2, 0) = sx * b * a * a * c * c / 72.0;
            CHECK(nearMatrix(p.central, central, 1e-9));
        }
    }
}

TEST_CASE("cylinders, cones, spheres and tori have the closed formulas", "[solid]")
{
    // REQ-019b-04, 05, NFR-019b-01 (T03).
    constexpr double kPi = std::numbers::pi;
    for (const Vec3& at : {Vec3(0.0, 0.0, 0.0), Vec3(1e6, -2e6, 3e6)}) {
        const WorkPlane frame = turnedPlane(at);
        const Vec3 base = frame.origin;
        const Vec3 x = frame.axes.x;
        const double r = 1.5, h = 4.0;

        SECTION("a cylinder")
        {
            const auto made =
                fem::geom::makeCylinder(base, inFrame(frame, Vec3(0.0, 0.0, h)), r, x, 1e-9);
            const double m = kPi * r * r * h;
            checkRevolved(propertiesIn(checked(made), frame), m, 2.0 * kPi * r * (r + h),
                          Vec3(0.0, 0.0, h / 2.0), m * r * r / 2.0,
                          m * (3.0 * r * r + h * h) / 12.0, 1e-6);
            CHECK(fem::geom::solidSummary(checked(made)).faces == 3);
        }
        SECTION("a cylinder by an axis endpoint")
        {
            const Vec3 top = inFrame(frame, Vec3(1.0, -2.0, 3.0));
            const SolidEntity cylinder = checked(fem::geom::makeCylinder(base, top, r, x, 1e-9));
            const auto& summary = fem::geom::solidSummary(cylinder);
            CHECK(nearRelative(summary.volume, kPi * r * r * (top - base).norm(), 1e-6));
            CHECK(near(summary.centroid, (base + top) / 2.0, 1e-9 * std::max(1.0, at.norm())));
        }
        SECTION("a cone")
        {
            const auto made =
                fem::geom::makeCone(base, inFrame(frame, Vec3(0.0, 0.0, h)), r, 0.0, x, 1e-9);
            const double m = kPi * r * r * h / 3.0;
            checkRevolved(propertiesIn(checked(made), frame), m,
                          kPi * r * r + kPi * r * std::hypot(r, h), Vec3(0.0, 0.0, h / 4.0),
                          3.0 * m * r * r / 10.0, m * (3.0 * r * r / 20.0 + 3.0 * h * h / 80.0),
                          1e-6);
        }
        SECTION("a frustum")
        {
            const double big = 2.0, small = 0.5;
            const auto made =
                fem::geom::makeCone(base, inFrame(frame, Vec3(0.0, 0.0, h)), big, small, x, 1e-9);
            const auto p = propertiesIn(checked(made), frame);
            const double sum = big * big + big * small + small * small;
            CHECK(nearRelative(p.volume, kPi * h * sum / 3.0, 1e-6));
            CHECK(nearRelative(p.area,
                               kPi * (big * big + small * small) +
                                   kPi * (big + small) * std::hypot(big - small, h),
                               1e-6));
            const double zc =
                h * (big * big + 2.0 * big * small + 3.0 * small * small) / (4.0 * sum);
            CHECK(near(p.centroid, Vec3(0.0, 0.0, zc), 1e-6));
        }
        SECTION("a cone of equal radii is a cylinder")
        {
            const auto made =
                fem::geom::makeCone(base, inFrame(frame, Vec3(0.0, 0.0, h)), r, r, x, 1e-9);
            CHECK(
                nearRelative(fem::geom::solidSummary(checked(made)).volume, kPi * r * r * h, 1e-6));
        }
        SECTION("a sphere")
        {
            const auto made = fem::geom::makeSphere(frame, base, r, 1e-9);
            const double m = 4.0 * kPi * r * r * r / 3.0;
            checkRevolved(propertiesIn(checked(made), frame), m, 4.0 * kPi * r * r, Vec3::Zero(),
                          2.0 * m * r * r / 5.0, 2.0 * m * r * r / 5.0, 1e-6);
        }
        SECTION("a torus")
        {
            const double big = 3.0, tube = 0.75;
            const auto made = fem::geom::makeTorus(frame, base, big, tube, 1e-9);
            const double m = 2.0 * kPi * kPi * big * tube * tube;
            checkRevolved(propertiesIn(checked(made), frame), m, 4.0 * kPi * kPi * big * tube,
                          Vec3::Zero(), m * (big * big + 3.0 * tube * tube / 4.0),
                          m * (big * big / 2.0 + 5.0 * tube * tube / 8.0), 1e-6);
        }
    }
}

TEST_CASE("primitives with no size, or a tube too large, are refused", "[solid]")
{
    // REQ-019b-06 (T03).
    const WorkPlane frame;
    const Vec3 o = Vec3::Zero();
    const Vec3 up = Vec3::UnitZ();
    const Vec3 x = Vec3::UnitX();
    const auto problem = [](const SolidResult<SolidEntity>& made) {
        REQUIRE_FALSE(made.has_value());
        return made.error();
    };
    CHECK(problem(fem::geom::makeWedge(frame, o, Vec3(1.0, 0.0, 1.0), 1e-9)) ==
          SolidProblem::ZeroSize);
    CHECK(problem(fem::geom::makeCylinder(o, up, 0.0, x, 1e-9)) == SolidProblem::ZeroSize);
    CHECK(problem(fem::geom::makeCylinder(o, o, 1.0, x, 1e-9)) == SolidProblem::ZeroSize);
    CHECK(problem(fem::geom::makeCone(o, up, 0.0, 0.0, x, 1e-9)) == SolidProblem::ZeroSize);
    CHECK(problem(fem::geom::makeCone(o, up, -1.0, 0.5, x, 1e-9)) == SolidProblem::ZeroSize);
    CHECK(problem(fem::geom::makeSphere(frame, o, 0.0, 1e-9)) == SolidProblem::ZeroSize);
    CHECK(problem(fem::geom::makeTorus(frame, o, 1.0, 0.0, 1e-9)) == SolidProblem::ZeroSize);
    CHECK(problem(fem::geom::makeTorus(frame, o, 1.0, 1.0, 1e-9)) == SolidProblem::TubeTooLarge);
    CHECK(problem(fem::geom::makeTorus(frame, o, 1.0, 2.0, 1e-9)) == SolidProblem::TubeTooLarge);
}

TEST_CASE("the edges of a solid are curves of the drawing, without seams", "[solid]")
{
    // REQ-019b-18 to 20 (T04).
    const WorkPlane frame = turnedPlane(Vec3(10.0, 20.0, 30.0));
    const Vec3 o = frame.origin;
    const Vec3 up = inFrame(frame, Vec3(0.0, 0.0, 2.0));
    const auto count = [](const SolidEntity& solid, auto holds) {
        int n = 0;
        for (const auto& edge : fem::geom::solidEdges(solid)) {
            n += holds(edge) ? 1 : 0;
        }
        return std::pair{n, static_cast<int>(fem::geom::solidEdges(solid).size())};
    };
    const auto isLine = [](const fem::geom::EdgeShape& e) {
        return std::holds_alternative<fem::geom::LineEntity>(e);
    };
    const auto isCircle = [](const fem::geom::EdgeShape& e) {
        return std::holds_alternative<fem::geom::CircleEntity>(e);
    };

    const SolidEntity box = checked(fem::geom::makeBox(frame, o, Vec3(1.0, 2.0, 3.0), 1e-9));
    CHECK(count(box, isLine) == std::pair{12, 12});
    // Each end of a line is a corner of the box.
    for (const auto& edge : fem::geom::solidEdges(box)) {
        const auto& line = std::get<fem::geom::LineEntity>(edge);
        for (const Vec3& end : {line.start, line.end}) {
            const Vec3 local(frame.axes.x.dot(end - o), frame.axes.y.dot(end - o),
                             frame.axes.z.dot(end - o));
            for (int k = 0; k < 3; ++k) {
                const double side = std::array{1.0, 2.0, 3.0}[static_cast<std::size_t>(k)];
                CHECK((std::abs(local[k]) <= 1e-12 || std::abs(local[k] - side) <= 1e-12));
            }
        }
    }
    const SolidEntity cylinder = checked(fem::geom::makeCylinder(o, up, 1.0, frame.axes.x, 1e-9));
    CHECK(count(cylinder, isCircle) == std::pair{2, 2});
    const SolidEntity cone = checked(fem::geom::makeCone(o, up, 1.0, 0.0, frame.axes.x, 1e-9));
    CHECK(count(cone, isCircle) == std::pair{1, 1});
    CHECK(fem::geom::solidEdges(checked(fem::geom::makeSphere(frame, o, 1.0, 1e-9))).empty());
    CHECK(fem::geom::solidEdges(checked(fem::geom::makeTorus(frame, o, 2.0, 0.5, 1e-9))).empty());
}

TEST_CASE("the edge nearest a click is found within the aperture", "[solid]")
{
    // REQ-019b-14, 15 (T04): a unit cube; the click looks down -z near the
    // middle of the edge from (0,0,1) to (1,0,1).
    const SolidEntity box =
        checked(fem::geom::makeBox(WorkPlane{}, Vec3::Zero(), Vec3(1.0, 1.0, 1.0), 1e-9));
    const fem::geom::Ray near{.origin = Vec3(0.5, -0.01, 5.0), .direction = -Vec3::UnitZ()};
    // Straight down, the edges (0,0,0)-(1,0,0) and the top one overlap: the
    // click looks at a slant through the middle of the top one only.
    const fem::geom::Ray slanted{.origin = Vec3(0.5, -5.0, 3.5), .direction = Vec3(0.0, 5.0, -2.5)};
    const auto picked = fem::geom::nearestEdge(box, slanted, 0.05);
    REQUIRE(picked.has_value());
    const auto& line = std::get<fem::geom::LineEntity>(
        fem::geom::solidEdges(box)[static_cast<std::size_t>(picked.value_or(0))]);
    CHECK(std::abs(line.start.z() - 1.0) <= 1e-12);
    CHECK(std::abs(line.end.z() - 1.0) <= 1e-12);
    CHECK(std::abs(line.start.y()) <= 1e-12);
    CHECK(fem::geom::nearestEdge(box, near, 0.05).has_value());
    const fem::geom::Ray far{.origin = Vec3(0.5, 0.5, 5.0), .direction = -Vec3::UnitZ()};
    CHECK_FALSE(fem::geom::nearestEdge(box, far, 0.05).has_value());
}

TEST_CASE("the triangles of a solid cover its faces, the normals out", "[solid]")
{
    // REQ-019b-18, 19 (T05).
    const WorkPlane frame = turnedPlane(Vec3(3.0, -4.0, 5.0));
    const Vec3 centre = frame.origin;
    const auto areaOf = [](const fem::geom::SolidMesh& mesh) {
        double area = 0.0;
        for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
            const Vec3& a = mesh.positions[mesh.indices[t]];
            const Vec3& b = mesh.positions[mesh.indices[t + 1]];
            const Vec3& c = mesh.positions[mesh.indices[t + 2]];
            area += (b - a).cross(c - a).norm() / 2.0;
        }
        return area;
    };
    const SolidEntity sphere = checked(fem::geom::makeSphere(frame, centre, 2.0, 1e-9));
    const fem::geom::SolidMesh& mesh = fem::geom::solidMesh(sphere);
    CHECK(&mesh == &fem::geom::solidMesh(sphere));            // made once
    CHECK_FALSE(fem::geom::detail::hasTriangulation(sphere)); // a copy is meshed
    REQUIRE(mesh.positions.size() == mesh.normals.size());
    REQUIRE(mesh.indices.size() % 3 == 0);
    CHECK(mesh.faceStart.size() == 1);
    CHECK(nearRelative(areaOf(mesh), fem::geom::solidSummary(sphere).area, 1e-2));
    for (std::size_t i = 0; i < mesh.positions.size(); ++i) {
        CHECK(std::abs(mesh.normals[i].norm() - 1.0) <= 1e-9);
        CHECK(mesh.normals[i].dot(mesh.positions[i] - centre) > 0.0);
    }
    // The triangles turn counterclockwise about the outward normal. The two at
    // the poles have no area: rounding gives them either sign. The others are
    // above 1e-3.
    for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
        const Vec3& a = mesh.positions[mesh.indices[t]];
        const Vec3& b = mesh.positions[mesh.indices[t + 1]];
        const Vec3& c = mesh.positions[mesh.indices[t + 2]];
        CHECK((b - a).cross(c - a).dot((a + b + c) / 3.0 - centre) >= -1e-9);
    }

    const SolidEntity box = checked(fem::geom::makeBox(frame, centre, Vec3(1.0, 2.0, 3.0), 1e-9));
    const fem::geom::SolidMesh& boxMesh = fem::geom::solidMesh(box);
    CHECK(boxMesh.faceStart.size() == 6);
    CHECK(nearRelative(areaOf(boxMesh), 22.0, 1e-9));
    const Vec3 middle = fem::geom::solidSummary(box).centroid;
    for (std::size_t t = 0; t + 2 < boxMesh.indices.size(); t += 3) {
        const Vec3& a = boxMesh.positions[boxMesh.indices[t]];
        const Vec3& b = boxMesh.positions[boxMesh.indices[t + 1]];
        const Vec3& c = boxMesh.positions[boxMesh.indices[t + 2]];
        CHECK((b - a).cross(c - a).dot((a + b + c) / 3.0 - middle) > 0.0);
    }
}

namespace {

// The points that place an edge: the ends of a line, the centre of a
// circle or an arc.
std::vector<Vec3> placingPoints(const fem::geom::EdgeShape& edge)
{
    if (const auto* line = std::get_if<fem::geom::LineEntity>(&edge)) {
        return {line->start, line->end};
    }
    if (const auto* circle = std::get_if<fem::geom::CircleEntity>(&edge)) {
        return {circle->center};
    }
    if (const auto* arc = std::get_if<fem::geom::ArcEntity>(&edge)) {
        return {arc->center};
    }
    return {};
}

// Each edge of `solid`, moved by `map`, is an edge of `image`.
bool edgesMapped(const SolidEntity& solid, const SolidEntity& image, const Eigen::Affine3d& map,
                 double tol)
{
    const auto before = fem::geom::solidEdges(solid);
    const auto after = fem::geom::solidEdges(image);
    if (before.size() != after.size()) {
        return false;
    }
    for (const auto& edge : before) {
        std::vector<Vec3> wanted = placingPoints(edge);
        for (Vec3& p : wanted) {
            p = map * p;
        }
        bool found = false;
        for (const auto& other : after) {
            const std::vector<Vec3> have = placingPoints(other);
            if (have.size() != wanted.size() || edge.index() != other.index()) {
                continue;
            }
            const auto same = [&](std::size_t i, std::size_t j) {
                return (have[i] - wanted[j]).norm() <= tol;
            };
            found =
                found || (have.size() == 1 && same(0, 0)) ||
                (have.size() == 2 && ((same(0, 0) && same(1, 1)) || (same(0, 1) && same(1, 0))));
        }
        if (!found) {
            return false;
        }
    }
    return true;
}

} // namespace

TEST_CASE("a moved, turned, mirrored or scaled solid stays valid", "[solid]")
{
    // REQ-019b-21, NFR-019b-01 (T06): the volume times s^3, the centroid
    // mapped, the same edges.
    const WorkPlane frame;
    const SolidEntity wedge =
        checked(fem::geom::makeWedge(frame, Vec3(1.0, 2.0, 3.0), Vec3(4.0, 3.0, 2.0), 1e-9));
    const SolidEntity cylinder = checked(fem::geom::makeCylinder(
        Vec3(-1.0, 2.0, 0.5), Vec3(1.0, 3.0, 4.0), 1.5, Vec3::UnitX(), 1e-9));
    Eigen::Matrix3d mirror = Eigen::Matrix3d::Identity();
    mirror(0, 0) = -1.0; // in the plane x = 0
    const Eigen::Matrix3d turn =
        Eigen::AngleAxisd(0.8, Vec3(1.0, 2.0, 2.0) / 3.0).toRotationMatrix();
    struct Case
    {
        Eigen::Matrix3d linear;
        double scale;
        Vec3 shift;
    };
    const Eigen::Matrix3d same = Eigen::Matrix3d::Identity();
    for (const Case& c : {Case{.linear = same, .scale = 1.0, .shift = Vec3(1e6, 2.0, -3.0)},
                          Case{.linear = turn, .scale = 1.0, .shift = Vec3(0.5, 0.0, 0.0)},
                          Case{.linear = mirror, .scale = 1.0, .shift = Vec3::Zero()},
                          Case{.linear = turn * mirror, .scale = 1.0, .shift = Vec3(1.0, 1.0, 1.0)},
                          Case{.linear = same, .scale = 2.0, .shift = Vec3(-1.0, 0.0, 0.0)},
                          Case{.linear = mirror, .scale = 0.5, .shift = Vec3::Zero()}}) {
        Eigen::Affine3d map = Eigen::Affine3d::Identity();
        map.linear() = c.scale * c.linear;
        map.translation() = c.shift;
        for (const SolidEntity& solid : {wedge, cylinder}) {
            const auto& before = fem::geom::solidSummary(solid);
            const SolidEntity image = fem::geom::transformed(solid, map);
            const auto& after = fem::geom::solidSummary(image);
            const double cube = c.scale * c.scale * c.scale;
            const double reach = std::max(1.0, c.shift.norm());
            CHECK(nearRelative(after.volume, cube * before.volume, 1e-9));
            CHECK(nearRelative(after.area, c.scale * c.scale * before.area, 1e-9));
            CHECK(near(after.centroid, map * before.centroid, 1e-9 * reach));
            CHECK(after.faces == before.faces);
            CHECK(edgesMapped(solid, image, map, 1e-9 * reach));
            CHECK_FALSE(image == solid);
        }
    }
}

namespace {

using fem::geom::ProfileRefusal;
using fem::geom::RegionEntity;

// The value of a profile a test has just required.
RegionEntity profile(const fem::geom::EntityShape& shape)
{
    auto result = fem::geom::profileOf(shape, 1e-9);
    if (!result.has_value()) {
        throw std::logic_error("the shape is not a profile");
    }
    return *std::move(result);
}

// A point of `plane` at (a, b) in its axes.
Vec3 at(const WorkPlane& plane, double a, double b)
{
    return plane.origin + a * plane.axes.x + b * plane.axes.y;
}

} // namespace

TEST_CASE("a closed curve is extruded along the normal or obliquely", "[solid]")
{
    // REQ-019b-07, 08 (T09): the volume is the area times the height along
    // the normal, whatever the direction.
    constexpr double kPi = std::numbers::pi;
    const WorkPlane plane = turnedPlane(Vec3(3.0, -2.0, 5.0));
    const Vec3 n = plane.axes.z;
    // A circle of radius 2; a 4 x 2 rectangle with a half circle of radius 1
    // out of its right side (bulge 1: counterclockwise about the normal);
    // a 10 x 6 rectangle with two holes of radius 1.
    const fem::geom::CircleEntity circle{.center = at(plane, 1.0, 1.0), .radius = 2.0, .normal = n};
    const fem::geom::PolylineEntity rounded{.vertices = {at(plane, 0.0, 0.0), at(plane, 4.0, 0.0),
                                                         at(plane, 4.0, 2.0), at(plane, 0.0, 2.0)},
                                            .closed = true,
                                            .bulges = {0.0, 1.0, 0.0, 0.0},
                                            .normal = n};
    RegionEntity holed;
    holed.normal = n;
    holed.loops.emplace_back();
    const std::array<Vec3, 4> corners{at(plane, 0.0, 0.0), at(plane, 10.0, 0.0),
                                      at(plane, 10.0, 6.0), at(plane, 0.0, 6.0)};
    for (std::size_t k = 0; k < corners.size(); ++k) {
        holed.loops[0].push_back(
            {.shape = fem::geom::LineEntity{.start = corners[k],
                                            .end = corners[(k + 1) % corners.size()]}});
    }
    for (const double a : {3.0, 7.0}) {
        holed.loops.push_back({{.shape = fem::geom::CircleEntity{
                                    .center = at(plane, a, 3.0), .radius = 1.0, .normal = n}}});
    }
    fem::geom::orientLoops(holed);

    struct Case
    {
        RegionEntity region;
        double area = 0.0;
    };
    for (const Case& c : {Case{.region = profile(circle), .area = 4.0 * kPi},
                          Case{.region = profile(rounded), .area = 8.0 + kPi / 2.0},
                          Case{.region = profile(holed), .area = 60.0 - 2.0 * kPi}}) {
        for (const Vec3& along : {Vec3(3.0 * n), Vec3(-3.0 * n + 2.0 * plane.axes.x),
                                  Vec3(3.0 * n - 1.0 * plane.axes.x + 4.0 * plane.axes.y)}) {
            const SolidEntity solid = checked(fem::geom::extrude(c.region, along, 1e-9));
            const auto& summary = fem::geom::solidSummary(solid);
            CHECK(nearRelative(summary.volume, c.area * 3.0, 1e-9));
            // The centroid is that of the profile moved by half the vector.
            const Vec3 base = fem::geom::regionCentroid(c.region);
            CHECK(near(summary.centroid, base + along / 2.0, 1e-9 * along.norm()));
        }
    }
}

TEST_CASE("an extrusion with no length or in the plane is refused", "[solid]")
{
    // REQ-019b-09 (T09).
    const WorkPlane plane = turnedPlane(Vec3(1.0, 1.0, 1.0));
    const RegionEntity region = profile(
        fem::geom::CircleEntity{.center = plane.origin, .radius = 1.0, .normal = plane.axes.z});
    CHECK(fem::geom::extrude(region, Vec3::Zero(), 1e-9).error() == SolidProblem::ZeroSize);
    CHECK(fem::geom::extrude(region, 1e-12 * plane.axes.z, 1e-9).error() == SolidProblem::ZeroSize);
    CHECK(fem::geom::extrude(region, 2.0 * plane.axes.x - plane.axes.y, 1e-9).error() ==
          SolidProblem::DirectionInPlane);
    CHECK(fem::geom::extrude(region, plane.axes.x + 1e-12 * plane.axes.z, 1e-9).error() ==
          SolidProblem::DirectionInPlane);
}

TEST_CASE("only a closed planar curve that does not cross itself is a profile", "[solid]")
{
    // REQ-019b-09 (T09): the reasons of REGION (REQ-019-14).
    using fem::geom::LineEntity;
    using fem::geom::PolylineEntity;
    const auto refusal = [](const fem::geom::EntityShape& shape) {
        return fem::geom::profileOf(shape, 1e-9).error();
    };
    CHECK(refusal(LineEntity{.start = Vec3::Zero(), .end = Vec3::UnitX()}) == ProfileRefusal::Open);
    CHECK(refusal(PolylineEntity{.vertices = {Vec3::Zero(), Vec3::UnitX(), Vec3(1.0, 1.0, 0.0)},
                                 .closed = false}) == ProfileRefusal::Open);
    CHECK(refusal(PolylineEntity{
              .vertices = {Vec3::Zero(), Vec3::UnitX(), Vec3(1.0, 1.0, 0.0), Vec3(0.0, 1.0, 1.0)},
              .closed = true}) == ProfileRefusal::NotPlanar);
    // A figure eight.
    CHECK(refusal(PolylineEntity{.vertices = {Vec3::Zero(), Vec3(3.0, 1.0, 0.0),
                                              Vec3(3.0, 0.0, 0.0), Vec3(0.0, 2.0, 0.0)},
                                 .closed = true}) == ProfileRefusal::SelfCrossing);
    CHECK(refusal(fem::geom::PointEntity{}) == ProfileRefusal::NotProfile);

    // A closed polyline, an ellipse and a region are profiles.
    CHECK(fem::geom::profileOf(
              PolylineEntity{.vertices = {Vec3::Zero(), Vec3::UnitX(), Vec3(0.0, 1.0, 0.0)},
                             .closed = true},
              1e-9)
              .has_value());
    const RegionEntity region = profile(fem::geom::EllipseEntity{
        .center = Vec3::Zero(), .majorAxis = Vec3(2.0, 0.0, 0.0), .ratio = 0.5});
    CHECK(region.loops.size() == 1);
    const auto again = fem::geom::profileOf(region, 1e-9);
    REQUIRE(again.has_value());
    CHECK(again.value().loops.size() == 1);
    CHECK(again.value().normal == region.normal);
}

namespace {

// A w x h rectangle of `plane` with its lower left corner at (a, b).
RegionEntity rectangle(const WorkPlane& plane, double a, double b, double w, double h)
{
    return profile(
        fem::geom::PolylineEntity{.vertices = {at(plane, a, b), at(plane, a + w, b),
                                               at(plane, a + w, b + h), at(plane, a, b + h)},
                                  .closed = true,
                                  .normal = plane.axes.z});
}

} // namespace

TEST_CASE("a profile is revolved about an axis in its plane", "[solid]")
{
    // REQ-019b-08 (T10): the axis is the y of the plane; the volumes are
    // those of Pappus, V = A theta r (r: the distance of the centroid of
    // the profile from the axis).
    constexpr double kPi = std::numbers::pi;
    const WorkPlane plane = turnedPlane(Vec3(-2.0, 4.0, 1.0));
    const Vec3 axis = plane.axes.y;
    struct Case
    {
        RegionEntity region;
        double area = 0.0;
        double reach = 0.0; // of the centroid from the axis
        int faces = 0;      // in a full turn
    };
    const double w = 1.5;
    const double h = 2.0;
    for (const Case& c :
         {Case{.region = rectangle(plane, 0.0, 0.0, w, h),
               .area = w * h,
               .reach = w / 2.0,
               .faces = 3}, // a cylinder: a side on the axis
          Case{.region = rectangle(plane, 3.0, 0.0, w, h),
               .area = w * h,
               .reach = 3.0 + w / 2.0,
               .faces = 4}, // a tube
          Case{.region = profile(fem::geom::CircleEntity{
                   .center = at(plane, 4.0, 1.0), .radius = 1.0, .normal = plane.axes.z}),
               .area = kPi,
               .reach = 4.0,
               .faces = 1}}) { // a torus
        const SolidEntity full =
            checked(fem::geom::revolve(c.region, plane.origin, axis, 2.0 * kPi, 1e-9));
        const auto& whole = fem::geom::solidSummary(full);
        CHECK(nearRelative(whole.volume, c.area * 2.0 * kPi * c.reach, 1e-6));
        CHECK(whole.faces == c.faces);
        // The centroid is on the axis.
        const Vec3 off = whole.centroid - plane.origin;
        CHECK((off - off.dot(axis) * axis).norm() <= 1e-6);

        for (const double angle : {kPi / 2.0, -kPi / 2.0}) {
            const SolidEntity part =
                checked(fem::geom::revolve(c.region, plane.origin, axis, angle, 1e-9));
            const auto& quarter = fem::geom::solidSummary(part);
            CHECK(nearRelative(quarter.volume, c.area * kPi / 2.0 * c.reach, 1e-6));
            // Right hand about the axis: +90 deg takes the x of the plane
            // to -z (y cross x), -90 deg to +z.
            const double side = (quarter.centroid - plane.origin).dot(plane.axes.z);
            CHECK((angle > 0.0 ? -side : side) > 0.5);
        }
    }
}

TEST_CASE("a revolution with the axis out of the plane or across the profile is refused", "[solid]")
{
    // REQ-019b-09 (T10).
    constexpr double kPi = std::numbers::pi;
    const WorkPlane plane = turnedPlane(Vec3(1.0, 2.0, 3.0));
    const RegionEntity region = rectangle(plane, 1.0, 0.0, 2.0, 1.0);
    const auto problem = [&](const Vec3& point, const Vec3& direction, double angle) {
        return fem::geom::revolve(region, point, direction, angle, 1e-9).error();
    };
    CHECK(problem(plane.origin, plane.axes.z, kPi) == SolidProblem::AxisOutOfPlane);
    CHECK(problem(plane.origin + 0.5 * plane.axes.z, plane.axes.y, kPi) ==
          SolidProblem::AxisOutOfPlane);
    CHECK(problem(plane.origin, plane.axes.y + 1e-3 * plane.axes.z, kPi) ==
          SolidProblem::AxisOutOfPlane);
    CHECK(problem(at(plane, 2.0, 0.0), plane.axes.y, kPi) == SolidProblem::AxisCrossesProfile);
    CHECK(problem(at(plane, 0.0, 0.5), plane.axes.x, kPi) == SolidProblem::AxisCrossesProfile);
    CHECK(problem(plane.origin, plane.axes.y, 0.0) == SolidProblem::ZeroSize);
    CHECK(problem(plane.origin, Vec3::Zero(), kPi) == SolidProblem::ZeroSize);
    // An arc that bulges over the axis, its ends on the other side.
    const RegionEntity bulging =
        profile(fem::geom::PolylineEntity{.vertices = {at(plane, 0.3, 0.0), at(plane, 2.0, 0.0),
                                                       at(plane, 2.0, 1.0), at(plane, 0.3, 1.0)},
                                          .closed = true,
                                          .bulges = {0.0, 0.0, 0.0, 1.0},
                                          .normal = plane.axes.z});
    CHECK(fem::geom::revolve(bulging, plane.origin, plane.axes.y, kPi, 1e-9).error() ==
          SolidProblem::AxisCrossesProfile);
    // The axis on an edge is accepted (the cylinder above).
    CHECK(fem::geom::revolve(region, at(plane, 1.0, 0.0), plane.axes.y, kPi, 1e-9).has_value());
}

namespace {

// The ends of the chords of the isolines of `solid`, at `count`.
std::vector<Vec3> isolinePoints(const SolidEntity& solid, int count)
{
    std::vector<Vec3> points;
    for (const fem::geom::EdgeShape& edge : fem::geom::solidIsolines(solid, count)) {
        const Entity curve{
            .shape = std::visit([](const auto& s) { return fem::geom::EntityShape(s); }, edge)};
        for (const fem::geom::Segment& segment : fem::geom::segmentsOf(curve)) {
            points.push_back(segment.a);
            points.push_back(segment.b);
        }
    }
    return points;
}

} // namespace

TEST_CASE("the curved faces have isolines, n per direction", "[solid][isolines]")
{
    // REQ-019b-30 (T35).
    const WorkPlane frame = turnedPlane(Vec3(3.0, -4.0, 5.0));
    const Vec3 centre = frame.origin;
    const SolidEntity sphere = checked(fem::geom::makeSphere(frame, centre, 2.0, 1e-9));
    CHECK(fem::geom::solidIsolines(sphere, 0).empty());
    CHECK(fem::geom::solidIsolines(sphere, -3).empty());
    CHECK(fem::geom::solidIsolines(sphere, 1).size() == 2);
    // Four meridians from pole to pole and four parallels.
    CHECK(fem::geom::solidIsolines(sphere, 4).size() == 8);
    for (const Vec3& p : isolinePoints(sphere, 4)) {
        CHECK(std::abs((p - centre).norm() - 2.0) <= 1e-7);
    }

    const SolidEntity torus = checked(fem::geom::makeTorus(frame, centre, 2.0, 0.5, 1e-9));
    CHECK(fem::geom::solidIsolines(torus, 4).size() == 8);
    for (const Vec3& p : isolinePoints(torus, 4)) {
        const Vec3 local = p - centre;
        const double up = frame.axes.z.dot(local);
        const double out = (local - up * frame.axes.z).norm();
        CHECK(std::abs(std::hypot(out - 2.0, up) - 0.5) <= 1e-7);
    }

    const Vec3 top = centre + 3.0 * frame.axes.z;
    const SolidEntity cylinder =
        checked(fem::geom::makeCylinder(centre, top, 1.0, frame.axes.x, 1e-9));
    const auto isolines = fem::geom::solidIsolines(cylinder, 4);
    CHECK(isolines.size() == 8);
    CHECK(std::ranges::count_if(isolines, [](const fem::geom::EdgeShape& e) {
              return std::holds_alternative<fem::geom::LineEntity>(e);
          }) == 4);
    CHECK(fem::geom::solidIsolines(cylinder, 5000).size() ==
          fem::geom::solidIsolines(cylinder, fem::geom::kMaxIsolines).size());

    const SolidEntity box = checked(fem::geom::makeBox(frame, centre, Vec3(1.0, 2.0, 3.0), 1e-9));
    CHECK(fem::geom::solidIsolines(box, 4).empty());
}

TEST_CASE("the isolines stop at the boundary of a face", "[solid][isolines]")
{
    // REQ-019b-30 (T35): a cylinder with a hole across it; with one isoline
    // per direction, the line along the side and the circle half way up
    // both cross the hole and come in two pieces each.
    const SolidEntity cylinder = checked(
        fem::geom::makeCylinder(Vec3::Zero(), Vec3(0.0, 0.0, 20.0), 5.0, Vec3::UnitX(), 1e-9));
    const SolidEntity bar = checked(fem::geom::makeCylinder(
        Vec3(-10.0, 0.0, 10.0), Vec3(10.0, 0.0, 10.0), 2.0, Vec3::UnitY(), 1e-9));
    const auto cut = fem::geom::solidBoolean(fem::geom::RegionBoolean::Subtract,
                                             std::span(&cylinder, 1), std::span(&bar, 1), 1e-9);
    REQUIRE(cut.has_value());
    REQUIRE(checked(cut).size() == 1);
    const SolidEntity& holed = checked(cut).front();
    CHECK(fem::geom::solidIsolines(cylinder, 1).size() == 2);
    // The outer face: 2 + 2 pieces; the face of the hole: a line and a circle.
    CHECK(fem::geom::solidIsolines(holed, 1).size() == 6);
    for (const Vec3& p : isolinePoints(holed, 1)) {
        const bool outer = std::abs(std::hypot(p.x(), p.y()) - 5.0) <= 1e-7;
        if (outer) {
            CHECK(std::hypot(p.y(), p.z() - 10.0) >= 2.0 - 1e-7);
        }
    }
}

TEST_CASE("the mesh of a solid follows the deflection of its size", "[solid][mesh]")
{
    // T38 (design §5.1): 1e-3 of the diagonal of the box, at most 0.2 rad.
    const SolidEntity cylinder = checked(
        fem::geom::makeCylinder(Vec3::Zero(), Vec3(0.0, 0.0, 2.0), 1.0, Vec3::UnitX(), 1e-9));
    const fem::geom::SolidMesh& mesh = fem::geom::solidMesh(cylinder);
    REQUIRE_FALSE(mesh.indices.empty());
    // The nodes are on the surface: the side or a cap.
    for (const Vec3& p : mesh.positions) {
        const double radial = std::hypot(p.x(), p.y());
        const bool side = std::abs(radial - 1.0) <= 1e-7;
        const bool cap =
            (std::abs(p.z()) <= 1e-7 || std::abs(p.z() - 2.0) <= 1e-7) && radial <= 1.0 + 1e-7;
        CHECK((side || cap));
    }
    // The middle of each triangle of the side is within the sag of a chord
    // of 0.2 rad, and no deeper than the deflection allows.
    const Box& box = fem::geom::solidBox(cylinder);
    const double deflection = 1e-3 * (box.max - box.min).norm();
    const double chord = 1.0 - std::cos(0.1);
    for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
        const Vec3 a = mesh.positions[mesh.indices[t]];
        const Vec3 b = mesh.positions[mesh.indices[t + 1]];
        const Vec3 c = mesh.positions[mesh.indices[t + 2]];
        const auto onSide = [](const Vec3& p) {
            return std::abs(std::hypot(p.x(), p.y()) - 1.0) <= 1e-7;
        };
        const bool flat = std::abs(a.z() - b.z()) <= 1e-9 && std::abs(a.z() - c.z()) <= 1e-9;
        if (onSide(a) && onSide(b) && onSide(c) && !flat) { // not a cap
            const Vec3 middle = (a + b + c) / 3.0;
            CHECK(1.0 - std::hypot(middle.x(), middle.y()) <= std::max(deflection, chord) + 1e-9);
        }
    }
}

namespace {

// The same curves, in the same order: the same kinds and placing points.
bool sameEdges(std::span<const fem::geom::EdgeShape> a, std::span<const fem::geom::EdgeShape> b)
{
    return std::ranges::equal(a, b, [](const auto& x, const auto& y) {
        return x.index() == y.index() && placingPoints(x) == placingPoints(y);
    });
}

} // namespace

TEST_CASE("the caches prepared in parallel are those made one by one", "[solid][mesh]")
{
    // T38 (NFR-019b-04): 50 solids of three kinds, each with its own shape.
    const SolidEntity cylinder = checked(
        fem::geom::makeCylinder(Vec3::Zero(), Vec3(0.0, 0.0, 2.0), 1.0, Vec3::UnitX(), 1e-9));
    const SolidEntity hole = checked(fem::geom::makeCylinder(
        Vec3(0.0, 0.0, -0.5), Vec3(0.0, 0.0, 2.5), 0.5, Vec3::UnitX(), 1e-9));
    const auto cut = fem::geom::solidBoolean(fem::geom::RegionBoolean::Subtract,
                                             std::span(&cylinder, 1), std::span(&hole, 1), 1e-9);
    REQUIRE(cut.has_value());
    REQUIRE(checked(cut).size() == 1);
    const std::array<SolidEntity, 3> kinds{
        checked(cut).front(), checked(fem::geom::makeSphere(WorkPlane{}, Vec3::Zero(), 1.0, 1e-9)),
        checked(fem::geom::makeTorus(WorkPlane{}, Vec3::Zero(), 2.0, 0.5, 1e-9))};
    const auto copies = [&] {
        std::vector<SolidEntity> solids;
        for (int i = 0; i < 50; ++i) {
            Eigen::Affine3d move = Eigen::Affine3d::Identity();
            move.translate(Vec3(5.0 * i, 0.0, 0.0));
            solids.push_back(
                fem::geom::transformed(kinds.at(static_cast<std::size_t>(i % 3)), move));
        }
        return solids;
    };
    const std::vector<SolidEntity> parallel = copies();
    const std::vector<SolidEntity> serial = copies();
    std::vector<const SolidEntity*> pointers{nullptr};
    for (const SolidEntity& solid : parallel) {
        pointers.push_back(&solid);
    }
    fem::geom::prepareSolids(pointers, 3);

    for (std::size_t i = 0; i < parallel.size(); ++i) {
        INFO(i);
        const fem::geom::SolidMesh& a = fem::geom::solidMesh(parallel[i]);
        const fem::geom::SolidMesh& b = fem::geom::solidMesh(serial[i]);
        CHECK(a.positions == b.positions);
        CHECK(a.normals == b.normals);
        CHECK(a.indices == b.indices);
        CHECK(a.faceStart == b.faceStart);
        const auto edgesA = fem::geom::solidEdges(parallel[i]);
        const auto edgesB = fem::geom::solidEdges(serial[i]);
        CHECK(sameEdges(edgesA, edgesB));
        const auto linesA = fem::geom::solidIsolines(parallel[i], 3);
        const auto linesB = fem::geom::solidIsolines(serial[i], 3);
        CHECK(sameEdges(linesA, linesB));
        CHECK_FALSE(linesA.empty());
    }
}
