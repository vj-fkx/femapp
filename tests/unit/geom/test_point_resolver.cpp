#include <fem/geom/associate.hpp>
#include <fem/geom/command_input.hpp>
#include <fem/geom/construction.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/point_resolver.hpp>
#include <fem/geom/solid.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <tuple>
#include <utility>
#include <vector>

using fem::geom::ArcEntity;
using fem::geom::CircleEntity;
using fem::geom::Color;
using fem::geom::DraftingSettings;
using fem::geom::Drawing;
using fem::geom::EllipseEntity;
using fem::geom::Entity;
using fem::geom::EntityShape;
using fem::geom::LineEntity;
using fem::geom::PointResolver;
using fem::geom::PolylineEntity;
using fem::geom::ResolvedPoint;
using fem::geom::ScreenView;
using fem::geom::SnapMode;
using fem::geom::Vec3;

namespace {

// The value of an optional a test has just required: clang-tidy's
// bugprone-unchecked-optional-access does not see through Catch2's REQUIRE.
template <typename T>
const T& checked(const std::optional<T>& value)
{
    if (!value.has_value()) {
        throw std::logic_error("the optional is empty");
    }
    return *value;
}

constexpr double kWidth = 800.0;
constexpr double kHeight = 600.0;
constexpr double kHalfWidth = 10.0; // world units across half the screen
constexpr double kHalfHeight = 7.5; // 40 pixels per unit
constexpr double kTolerance = 1e-9;

// Orthographic view from above, centred on the origin, with the cursor over
// the world point (x, y).
ScreenView topView(double x, double y)
{
    ScreenView view;
    view.viewProjection << 1.0 / kHalfWidth, 0, 0, 0, //
        0, 1.0 / kHalfHeight, 0, 0,                   //
        0, 0, -0.01, 0,                               //
        0, 0, 0, 1;
    view.width = kWidth;
    view.height = kHeight;
    view.orthographic = true;
    view.rayOrigin = Vec3(x, y, 100.0);
    view.rayDirection = -Vec3::UnitZ();
    view.cursor = {(x / kHalfWidth + 1.0) * 0.5 * kWidth, (1.0 - y / kHalfHeight) * 0.5 * kHeight};
    return view;
}

void addLines(Drawing& drawing, const std::vector<std::pair<Vec3, Vec3>>& lines)
{
    fem::geom::DrawingEdit edit;
    for (const auto& [a, b] : lines) {
        edit.added.push_back({.id = drawing.nextId(), .shape = LineEntity{.start = a, .end = b}});
    }
    drawing.apply(edit);
}

ResolvedPoint resolved(const Drawing& drawing, const ScreenView& view,
                       const DraftingSettings& settings = {},
                       const std::optional<Vec3>& last = std::nullopt)
{
    const PointResolver resolver;
    const auto point = resolver.resolve(drawing, view, settings, last);
    REQUIRE(point.has_value());
    return point.value_or(ResolvedPoint{});
}

bool near(const Vec3& a, const Vec3& b)
{
    return (a - b).norm() < kTolerance;
}

} // namespace

// REQ-005-19: endpoint and midpoint within the aperture, nothing outside.
TEST_CASE("snaps to endpoints and midpoints within the aperture", "[geom][snap]")
{
    Drawing drawing;
    addLines(drawing, {{Vec3(0, 0, 0), Vec3(5, 0, 0)}});

    const auto end = resolved(drawing, topView(0.1, 0.1)); // about 6 px away
    CHECK(end.snap == SnapMode::Endpoint);
    CHECK(near(end.point, Vec3(0, 0, 0)));

    const auto middle = resolved(drawing, topView(2.6, 0.1));
    CHECK(middle.snap == SnapMode::Midpoint);
    CHECK(near(middle.point, Vec3(2.5, 0, 0)));

    // 1 unit = 40 px: out of the 10 px aperture, the plane point.
    const auto plane = resolved(drawing, topView(1.0, 1.0));
    CHECK_FALSE(plane.snap.has_value());
    CHECK(near(plane.point, Vec3(1, 1, 0)));
}

// REQ-005-19: intersection of crossing segments, also in 3D, and not of
// segments that only cross on the screen.
TEST_CASE("snaps to intersections in space", "[geom][snap]")
{
    const Vec3 a(0, 0, 0);
    const Vec3 b(4, 4, 0);
    SECTION("in the plane")
    {
        Drawing drawing;
        addLines(drawing, {{a, b}, {Vec3(0, 2, 0), Vec3(3, -1, 0)}});
        const auto p = resolved(drawing, topView(1.05, 1.05));
        CHECK(p.snap == SnapMode::Intersection);
        CHECK(near(p.point, Vec3(1, 1, 0)));
    }
    SECTION("crossing in 3D")
    {
        Drawing drawing;
        addLines(drawing, {{a, b}, {Vec3(0, 2, 1), Vec3(3, -1, -2)}});
        const auto p = resolved(drawing, topView(1.05, 1.05));
        CHECK(p.snap == SnapMode::Intersection);
        CHECK(near(p.point, Vec3(1, 1, 0)));
    }
    SECTION("passing above without touching")
    {
        Drawing drawing;
        addLines(drawing, {{a, b}, {Vec3(0, 2, 1), Vec3(3, -1, 1)}});
        const auto p = resolved(drawing, topView(1.05, 1.05));
        CHECK_FALSE(p.snap.has_value());
    }
}

// REQ-005-19, 21: modes and the global switch.
TEST_CASE("snap modes can be turned off", "[geom][snap]")
{
    Drawing drawing;
    addLines(drawing, {{Vec3(0, 0, 0), Vec3(5, 0, 0)}});
    DraftingSettings settings;
    settings.modes = {false, true, true};
    CHECK_FALSE(resolved(drawing, topView(0.1, 0.1), settings).snap.has_value());
    settings = {};
    settings.objectSnap = false;
    CHECK_FALSE(resolved(drawing, topView(2.6, 0.1), settings).snap.has_value());

    // Endpoint wins a tie with the midpoint of a degenerate segment.
    Drawing dot;
    addLines(dot, {{Vec3(1, 1, 0), Vec3(1, 1, 0)}});
    CHECK(resolved(dot, topView(1.0, 1.0)).snap == SnapMode::Endpoint);
}

// REQ-005-22: grid rounding, below the object snap.
TEST_CASE("grid snap rounds to the step", "[geom][snap]")
{
    DraftingSettings settings;
    settings.gridSnap = true;
    settings.gridStep = 0.5;
    const Drawing empty;
    CHECK(near(resolved(empty, topView(1.3, 2.2), settings).point, Vec3(1.5, 2.0, 0)));

    Drawing drawing;
    addLines(drawing, {{Vec3(0.3, 0.3, 0), Vec3(5, 0.3, 0)}});
    const auto p = resolved(drawing, topView(0.35, 0.35), settings);
    CHECK(p.snap == SnapMode::Endpoint);
    CHECK(near(p.point, Vec3(0.3, 0.3, 0)));
}

// REQ-005-23: ortho along X or Y from the last point, on its plane, below the
// object snap.
TEST_CASE("ortho constrains to X or Y", "[geom][snap]")
{
    DraftingSettings settings;
    settings.ortho = true;
    const Drawing empty;
    CHECK(near(resolved(empty, topView(3, 1), settings, Vec3(0, 0, 0)).point, Vec3(3, 0, 0)));
    CHECK(near(resolved(empty, topView(1, 3), settings, Vec3(0, 0, 0)).point, Vec3(0, 3, 0)));
    CHECK(near(resolved(empty, topView(3, 1), settings, Vec3(0, 0, 2)).point, Vec3(3, 0, 2)));
    // Without a last point ortho does nothing.
    CHECK(near(resolved(empty, topView(3, 1), settings).point, Vec3(3, 1, 0)));

    Drawing drawing;
    addLines(drawing, {{Vec3(2, 2, 0), Vec3(5, 5, 0)}});
    const auto p = resolved(drawing, topView(2.1, 2.1), settings, Vec3(0, 0, 0));
    CHECK(p.snap == SnapMode::Endpoint);
    CHECK(near(p.point, Vec3(2, 2, 0)));
}

// REQ-005-14: a ray parallel to the plane gives no point without a snap.
TEST_CASE("no point when the cursor ray misses the plane", "[geom][snap]")
{
    ScreenView view = topView(0, 0);
    view.rayDirection = Vec3::UnitY();
    const PointResolver resolver;
    CHECK_FALSE(resolver.resolve(Drawing{}, view, {}, std::nullopt).has_value());
}

TEST_CASE("closest points of two segments", "[geom][snap]")
{
    const auto crossing =
        fem::geom::closestPoints(Vec3(0, 0, 0), Vec3(2, 0, 0), Vec3(1, -1, 1), Vec3(1, 1, 1));
    CHECK(std::abs(crossing.distance - 1.0) < kTolerance);
    CHECK(near(crossing.first, Vec3(1, 0, 0)));
    CHECK(near(crossing.second, Vec3(1, 0, 1)));
    // Parallel and apart.
    const auto parallel =
        fem::geom::closestPoints(Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(0, 2, 0), Vec3(1, 2, 0));
    CHECK(std::abs(parallel.distance - 2.0) < kTolerance);
}

// T13: REQ-015-12, 15 — far from the origin, the intersection offered is the
// crossing within the tolerance of the drawing, and the endpoints and
// midpoints of the lines are exact.
TEST_CASE("snaps far from the origin", "[geom][snap]")
{
    const Vec3 offset(1e6, -1e6, 1e6);
    // The view of topView, moved to the offset.
    const auto viewAt = [&](double x, double y) {
        ScreenView view = topView(x, y);
        Eigen::Matrix4d move = Eigen::Matrix4d::Identity();
        move.topRightCorner<3, 1>() = -offset;
        view.viewProjection = view.viewProjection * move;
        view.rayOrigin += offset;
        return view;
    };
    Drawing drawing;
    addLines(drawing, {{offset + Vec3(0, 0, 0), offset + Vec3(4, 4, 0)},
                       {offset + Vec3(0, 2, 0), offset + Vec3(3, -1, 0)}});
    const double tolerance = drawing.tolerance();

    const auto crossing = resolved(drawing, viewAt(1.05, 1.05));
    CHECK(crossing.snap == SnapMode::Intersection);
    CHECK((crossing.point - (offset + Vec3(1, 1, 0))).norm() <= tolerance);

    const auto end = resolved(drawing, viewAt(3.95, 3.95));
    CHECK(end.snap == SnapMode::Endpoint);
    CHECK(end.point == offset + Vec3(4, 4, 0));

    const auto middle = resolved(drawing, viewAt(2.05, 1.95));
    CHECK(middle.snap == SnapMode::Midpoint);
    CHECK(middle.point == 0.5 * (offset + (offset + Vec3(4, 4, 0))));
}

// T13: REQ-015-12 — a closed polyline: its vertices, and the midpoint of each
// piece, the closing one included.
TEST_CASE("snaps on a closed polyline", "[geom][snap]")
{
    Drawing drawing;
    fem::geom::DrawingEdit edit;
    edit.added.push_back(
        {.id = drawing.nextId(),
         .shape = fem::geom::PolylineEntity{
             .vertices = {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 3, 0), Vec3(0, 3, 0)},
             .closed = true}});
    drawing.apply(edit);

    const auto corner = resolved(drawing, topView(3.95, 3.05));
    CHECK(corner.snap == SnapMode::Endpoint);
    CHECK(corner.point == Vec3(4, 3, 0));
    const auto top = resolved(drawing, topView(2.05, 3.05));
    CHECK(top.snap == SnapMode::Midpoint);
    CHECK(top.point == Vec3(2, 3, 0));
    // The closing piece, from (0, 3) back to the first vertex.
    const auto closing = resolved(drawing, topView(0.05, 1.45));
    CHECK(closing.snap == SnapMode::Midpoint);
    CHECK(closing.point == Vec3(0, 1.5, 0));
}

// Feature 016, T23 (REQ-016-15, 17, 25, NFR-016-01): the curves of 016.

namespace {

constexpr double kPi = std::numbers::pi;

void addShapes(Drawing& drawing, const std::vector<EntityShape>& shapes,
               fem::geom::LayerId layer = fem::geom::LayerId{})
{
    fem::geom::DrawingEdit edit;
    for (const EntityShape& shape : shapes) {
        edit.added.push_back({.id = drawing.nextId(), .shape = shape, .layer = layer});
    }
    drawing.apply(edit);
}

bool near(const Vec3& a, const Vec3& b, double tolerance)
{
    return (a - b).norm() <= tolerance;
}

// The snap at the cursor over (x, y), if any.
std::optional<SnapMode> snapAt(const Drawing& drawing, double x, double y)
{
    return resolved(drawing, topView(x, y)).snap;
}

} // namespace

TEST_CASE("the seven snap modes, four of them on by default", "[geom][snap]")
{
    STATIC_REQUIRE(fem::geom::kSnapModes == 7);
    const DraftingSettings settings;
    CHECK(settings.modes == std::array{true, true, true, true, false, false, false});
    CHECK(settings.isOn(SnapMode::Center));
    CHECK_FALSE(settings.isOn(SnapMode::Nearest));
}

TEST_CASE("endpoints and midpoints of the curves of 016", "[geom][snap]")
{
    Drawing drawing;
    SECTION("a circle: its start, and the midpoint half way round")
    {
        addShapes(drawing, {CircleEntity{.center = Vec3::Zero(), .radius = 2.0}});
        const auto start = resolved(drawing, topView(2.05, 0.05));
        CHECK(start.snap == SnapMode::Endpoint);
        CHECK(near(start.point, Vec3(2, 0, 0)));
        const auto middle = resolved(drawing, topView(-2.05, 0.05));
        CHECK(middle.snap == SnapMode::Midpoint);
        CHECK(near(middle.point, Vec3(-2, 0, 0)));
        // Elsewhere on the circle: no snap at the joints of its chords (only
        // its center, T24).
        for (const double angle : {0.5, 1.0, 1.3, 2.0, 4.0, 5.5}) {
            INFO("angle: " << angle);
            const auto p = resolved(drawing, topView(2.0 * std::cos(angle), 2.0 * std::sin(angle)));
            CHECK(p.snap == SnapMode::Center);
            CHECK(p.point == Vec3::Zero());
        }
    }
    SECTION("an arc: both ends and the middle")
    {
        addShapes(
            drawing,
            {ArcEntity{
                .center = Vec3::Zero(), .radius = 2.0, .startAngle = 0.0, .endAngle = kPi / 2.0}});
        CHECK(near(resolved(drawing, topView(2.05, 0.05)).point, Vec3(2, 0, 0)));
        const auto end = resolved(drawing, topView(0.05, 2.05));
        CHECK(end.snap == SnapMode::Endpoint);
        CHECK(near(end.point, Vec3(0, 2, 0)));
        const auto middle = resolved(drawing, topView(1.45, 1.45));
        CHECK(middle.snap == SnapMode::Midpoint);
        CHECK(near(middle.point, Vec3(std::sqrt(2.0), std::sqrt(2.0), 0)));
    }
    SECTION("an ellipse: its start, and the middle of its length")
    {
        addShapes(drawing, {EllipseEntity{
                               .center = Vec3::Zero(), .majorAxis = Vec3(3, 0, 0), .ratio = 0.5}});
        const auto start = resolved(drawing, topView(3.05, 0.05));
        CHECK(start.snap == SnapMode::Endpoint);
        CHECK(near(start.point, Vec3(3, 0, 0)));
        const auto middle = resolved(drawing, topView(-3.05, 0.05));
        CHECK(middle.snap == SnapMode::Midpoint);
        CHECK(near(middle.point, Vec3(-3, 0, 0), 1e-8));
    }
    SECTION("a polyline with an arc: the vertices and the middle of each piece")
    {
        addShapes(drawing,
                  {PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(2, 0, 0), Vec3(4, 0, 0)},
                                  .bulges = {1.0, 0.0}}});
        const auto vertex = resolved(drawing, topView(2.05, 0.05));
        CHECK(vertex.snap == SnapMode::Endpoint);
        CHECK(near(vertex.point, Vec3(2, 0, 0)));
        const auto bottom = resolved(drawing, topView(1.05, -1.05));
        CHECK(bottom.snap == SnapMode::Midpoint);
        CHECK(near(bottom.point, Vec3(1, -1, 0)));
        const auto straight = resolved(drawing, topView(3.05, 0.05));
        CHECK(straight.snap == SnapMode::Midpoint);
        CHECK(near(straight.point, Vec3(3, 0, 0)));
    }
    SECTION("a spline: its ends")
    {
        const auto spline = fem::geom::splineThroughPoints(
            std::vector{Vec3(0, 0, 0), Vec3(1, 1, 0), Vec3(2, 0, 0), Vec3(3, 1, 0)}, false,
            drawing.tolerance());
        REQUIRE(spline.has_value());
        addShapes(drawing, {*spline});
        const auto start = resolved(drawing, topView(0.05, -0.05));
        CHECK(start.snap == SnapMode::Endpoint);
        CHECK(near(start.point, Vec3(0, 0, 0)));
        const auto end = resolved(drawing, topView(3.05, 1.05));
        CHECK(end.snap == SnapMode::Endpoint);
        CHECK(near(end.point, Vec3(3, 1, 0)));
    }
}

TEST_CASE("intersections of the curves themselves, not of their chords", "[geom][snap]")
{
    Drawing drawing;
    SECTION("a line across a circle")
    {
        addShapes(drawing, {CircleEntity{.center = Vec3::Zero(), .radius = 2.0},
                            fem::geom::LineEntity{.start = Vec3(-3, 1, 0), .end = Vec3(3, 1, 0)}});
        const auto p = resolved(drawing, topView(1.75, 1.05));
        CHECK(p.snap == SnapMode::Intersection);
        CHECK(near(p.point, Vec3(std::sqrt(3.0), 1, 0), drawing.tolerance()));
    }
    SECTION("two circles")
    {
        addShapes(drawing, {CircleEntity{.center = Vec3::Zero(), .radius = 2.0},
                            CircleEntity{.center = Vec3(2, 0, 0), .radius = 2.0}});
        const auto p = resolved(drawing, topView(1.05, 1.7));
        CHECK(p.snap == SnapMode::Intersection);
        CHECK(near(p.point, Vec3(1, std::sqrt(3.0), 0), drawing.tolerance()));
    }
    SECTION("a circle and an ellipse")
    {
        addShapes(drawing, {CircleEntity{.center = Vec3::Zero(), .radius = 2.0},
                            EllipseEntity{
                                .center = Vec3::Zero(), .majorAxis = Vec3(3, 0, 0), .ratio = 0.5}});
        // x^2 + y^2 = 4 and x^2 / 9 + y^2 / 2.25 = 1.
        const Vec3 exact(std::sqrt(7.0 / 3.0), std::sqrt(5.0 / 3.0), 0);
        const auto p = resolved(drawing, topView(exact.x() + 0.05, exact.y() + 0.05));
        CHECK(p.snap == SnapMode::Intersection);
        CHECK(near(p.point, exact, 1e-8));
    }
    SECTION("a polyline with arcs crossing itself")
    {
        // Two half circles below and above a line that comes back: the
        // second arc crosses the first piece.
        addShapes(drawing,
                  {PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(2, -1, 0)},
                                  .bulges = {0.0, 1.0}}});
        const auto self = fem::geom::selfIntersections(
            *fem::geom::curveOf(drawing.entities().front()), drawing.tolerance());
        REQUIRE(self.crossings.size() == 1);
        const Vec3 crossing = self.crossings.front().point;
        const auto p = resolved(drawing, topView(crossing.x() + 0.05, crossing.y() + 0.05));
        CHECK(p.snap == SnapMode::Intersection);
        CHECK(near(p.point, crossing, drawing.tolerance()));
    }
}

TEST_CASE("no snaps on hidden layers; locked layers keep them", "[geom][snap]")
{
    Drawing drawing;
    const auto add = [&](const char* name) {
        const auto edit = fem::geom::addLayer(drawing, name, Color{});
        REQUIRE(edit.has_value());
        drawing.apply(*edit);
        return edit->layersAdded.front().id;
    };
    const auto hidden = add("hidden");
    const auto locked = add("locked");
    addShapes(drawing, {CircleEntity{.center = Vec3::Zero(), .radius = 2.0}}, hidden);
    addShapes(drawing, {CircleEntity{.center = Vec3(6, 0, 0), .radius = 2.0}}, locked);

    const PointResolver resolver; // one cache across the changes
    const auto snapOf = [&](double x, double y) {
        const auto point =
            resolver.resolve(drawing, topView(x, y), DraftingSettings{}, std::nullopt);
        REQUIRE(point.has_value());
        return point.value_or(ResolvedPoint{}).snap;
    };
    CHECK(snapOf(2.05, 0.05) == SnapMode::Endpoint);
    for (const auto& [id, visible, isLocked] :
         {std::tuple{hidden, false, false}, std::tuple{locked, true, true}}) {
        fem::geom::Layer changed = *drawing.findLayer(id);
        changed.visible = visible;
        changed.locked = isLocked;
        const auto edit = fem::geom::changeLayer(drawing, changed);
        REQUIRE(edit.has_value());
        drawing.apply(*edit);
    }
    CHECK_FALSE(snapOf(2.05, 0.05).has_value());     // hidden
    CHECK(snapOf(8.05, 0.05) == SnapMode::Endpoint); // locked
}

TEST_CASE("the curves far from the cursor do not hide the snaps", "[geom][snap]")
{
    // NFR-016-01: a grid of circles and arcs, most of them far; the snaps
    // under the cursor are those of the curve there, whichever it is.
    Drawing drawing;
    std::vector<EntityShape> shapes;
    for (int i = -3; i <= 3; ++i) {
        for (int j = -2; j <= 2; ++j) {
            const Vec3 center(2.5 * i, 2.5 * j, 0);
            if ((i + j) % 2 == 0) {
                shapes.emplace_back(CircleEntity{.center = center, .radius = 1.0});
            } else {
                shapes.emplace_back(
                    ArcEntity{.center = center, .radius = 1.0, .startAngle = 0.0, .endAngle = kPi});
            }
        }
    }
    addShapes(drawing, shapes);
    for (int i = -3; i <= 3; ++i) {
        for (int j = -2; j <= 2; ++j) {
            const Vec3 start(2.5 * i + 1.0, 2.5 * j, 0);
            INFO("curve at " << i << ", " << j);
            const auto p = resolved(drawing, topView(start.x() + 0.05, start.y() - 0.05));
            CHECK(p.snap == SnapMode::Endpoint);
            CHECK(near(p.point, start, 1e-12));
        }
    }
    // Between the curves, nothing.
    CHECK_FALSE(snapAt(drawing, 1.25, 1.25).has_value());
}

TEST_CASE("the curves far from the cursor in a turned orthographic view", "[geom][snap]")
{
    // NFR-016-01: an orthographic view that is not from above (turned about
    // x, then about z), where the box of each curve goes to the screen in
    // one step. Arcs standing in vertical planes, in a row.
    const Eigen::Matrix3d turn =
        (Eigen::AngleAxisd(0.6, Vec3::UnitX()) * Eigen::AngleAxisd(-0.4, Vec3::UnitZ()))
            .toRotationMatrix();
    ScreenView base = topView(0, 0);
    Eigen::Matrix4d rotate = Eigen::Matrix4d::Identity();
    rotate.topLeftCorner<3, 3>() = turn;
    base.viewProjection = base.viewProjection * rotate;
    base.rayDirection = turn.transpose() * -Vec3::UnitZ();
    // The view with the cursor over the world point p.
    const auto viewAt = [&](const Vec3& p) {
        ScreenView view = base;
        const Eigen::Vector4d clip = view.viewProjection * Eigen::Vector4d(p.x(), p.y(), p.z(), 1);
        view.cursor = {(clip.x() + 1.0) * 0.5 * kWidth, (1.0 - clip.y()) * 0.5 * kHeight};
        view.rayOrigin = p - 100.0 * view.rayDirection;
        return view;
    };
    Drawing drawing;
    std::vector<EntityShape> shapes;
    for (int i = -3; i <= 3; ++i) {
        shapes.emplace_back(ArcEntity{.center = Vec3(2.5 * i, 0, 1),
                                      .radius = 1.0,
                                      .normal = Vec3::UnitY(),
                                      .startAngle = 0.0,
                                      .endAngle = kPi});
    }
    addShapes(drawing, shapes);
    for (const Entity& entity : drawing.entities()) {
        for (const Vec3& end : fem::geom::verticesOf(entity)) {
            INFO("end at " << end.transpose());
            const auto p = resolved(drawing, viewAt(end));
            CHECK(p.snap == SnapMode::Endpoint);
            CHECK(near(p.point, end, 1e-12));
        }
    }
}

// T24 (REQ-016-16, 17): the center and nearest snaps.

TEST_CASE("the center of the curve under the cursor, or of one near it", "[geom][snap]")
{
    Drawing drawing;
    SECTION("a circle")
    {
        addShapes(drawing, {CircleEntity{.center = Vec3(1, 1, 0), .radius = 2.0}});
        // On the circle, far from its center.
        const auto on = resolved(drawing, topView(1 + 2 * std::cos(1.0), 1 + 2 * std::sin(1.0)));
        CHECK(on.snap == SnapMode::Center);
        CHECK(on.point == Vec3(1, 1, 0));
        // Near the center.
        const auto at = resolved(drawing, topView(1.1, 0.95));
        CHECK(at.snap == SnapMode::Center);
        CHECK(at.point == Vec3(1, 1, 0));
        // An endpoint within the aperture is closer, and wins.
        CHECK(snapAt(drawing, 3.05, 1.05) == SnapMode::Endpoint);
        // Neither on the circle nor near the center (12 px from it).
        CHECK_FALSE(snapAt(drawing, 1.3, 1.0).has_value());

        DraftingSettings off;
        off.modes.at(static_cast<std::size_t>(SnapMode::Center)) = false;
        CHECK_FALSE(resolved(drawing, topView(1.1, 0.95), off).snap.has_value());
    }
    SECTION("an arc, whose center is off its box")
    {
        addShapes(drawing, {ArcEntity{.center = Vec3(0, -3, 0),
                                      .radius = 4.0,
                                      .startAngle = kPi / 3.0,
                                      .endAngle = 2.0 * kPi / 3.0}});
        const auto on = resolved(drawing, topView(4 * std::cos(1.3), -3 + 4 * std::sin(1.3)));
        CHECK(on.snap == SnapMode::Center);
        CHECK(on.point == Vec3(0, -3, 0));
        CHECK(snapAt(drawing, 0.05, -3.05) == SnapMode::Center);
    }
    SECTION("an ellipse")
    {
        addShapes(
            drawing,
            {EllipseEntity{.center = Vec3(-1, 0, 0), .majorAxis = Vec3(3, 0, 0), .ratio = 0.5}});
        const auto on = resolved(drawing, topView(-1, 1.5));
        CHECK(on.snap == SnapMode::Center);
        CHECK(on.point == Vec3(-1, 0, 0));
    }
    SECTION("the arc piece of a polyline under the cursor, not its straight ones")
    {
        addShapes(drawing,
                  {PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(2, 0, 0), Vec3(4, 0, 0)},
                                  .bulges = {1.0, 0.0}}});
        const auto on = resolved(drawing, topView(1 - std::sqrt(0.5), -std::sqrt(0.5)));
        CHECK(on.snap == SnapMode::Center);
        CHECK(near(on.point, Vec3(1, 0, 0)));
        CHECK_FALSE(snapAt(drawing, 3.5, 0.05).has_value()); // the straight piece
    }
    SECTION("two circles: the one under the cursor")
    {
        addShapes(drawing, {CircleEntity{.center = Vec3::Zero(), .radius = 1.0},
                            CircleEntity{.center = Vec3(5, 0, 0), .radius = 1.0}});
        CHECK(resolved(drawing, topView(5, 1.02)).point == Vec3(5, 0, 0));
        CHECK(resolved(drawing, topView(0, -1.02)).point == Vec3::Zero());
    }
}

TEST_CASE("the nearest point, only when no other snap is found", "[geom][snap]")
{
    DraftingSettings settings;
    settings.modes.at(static_cast<std::size_t>(SnapMode::Nearest)) = true;
    DraftingSettings nearestOnly;
    nearestOnly.modes = {false, false, false, false, false, false, true};
    Drawing drawing;

    SECTION("a line: the point under the cursor")
    {
        addLines(drawing, {{Vec3(0, 0, 0), Vec3(5, 0, 0)}});
        const auto p = resolved(drawing, topView(1.3, 0.05), settings);
        CHECK(p.snap == SnapMode::Nearest);
        CHECK(near(p.point, Vec3(1.3, 0, 0)));
        // The endpoint is farther than the nearest point, but wins.
        const auto end = resolved(drawing, topView(0.1, 0.05), settings);
        CHECK(end.snap == SnapMode::Endpoint);
        // Out of the aperture (12 px), nothing.
        CHECK_FALSE(resolved(drawing, topView(1.3, 0.3), settings).snap.has_value());
    }
    SECTION("a circle: on the circle, when the center is off")
    {
        addShapes(drawing, {CircleEntity{.center = Vec3::Zero(), .radius = 2.0}});
        const double a = 1.0;
        const auto p =
            resolved(drawing, topView(2.1 * std::cos(a), 2.1 * std::sin(a)), nearestOnly);
        CHECK(p.snap == SnapMode::Nearest);
        // On the circle, at the spot of the chord under the cursor.
        CHECK(std::abs(p.point.norm() - 2.0) <= drawing.tolerance());
        CHECK(std::abs(std::atan2(p.point.y(), p.point.x()) - a) < 0.01);
        // With the center on, the center.
        CHECK(resolved(drawing, topView(2.1 * std::cos(a), 2.1 * std::sin(a)), settings).snap ==
              SnapMode::Center);
    }
    SECTION("an ellipse and a spline: points on the curves")
    {
        const auto spline = fem::geom::splineThroughPoints(
            std::vector{Vec3(0, 3, 0), Vec3(1, 4, 0), Vec3(2, 3, 0), Vec3(3, 4, 0)}, false,
            drawing.tolerance());
        REQUIRE(spline.has_value());
        addShapes(drawing,
                  {EllipseEntity{.center = Vec3::Zero(), .majorAxis = Vec3(3, 0, 0), .ratio = 0.5},
                   *spline});
        const auto onEllipse = resolved(drawing, topView(1.0, -1.45), nearestOnly);
        REQUIRE(onEllipse.snap == SnapMode::Nearest);
        const Vec3& e = onEllipse.point;
        CHECK(std::abs(e.x() * e.x() / 9.0 + e.y() * e.y() / 2.25 - 1.0) < 1e-9);
        CHECK(std::abs(e.x() - 1.0) < 0.05);

        const auto curve = fem::geom::curveOf(drawing.entities().back());
        const Vec3 under = curve->point(0.4 * curve->domain().t1);
        const auto onSpline = resolved(drawing, topView(under.x(), under.y() + 0.05), nearestOnly);
        REQUIRE(onSpline.snap == SnapMode::Nearest);
        CHECK(fem::geom::closestPoint(*curve, onSpline.point, drawing.tolerance()).distance < 1e-9);
        CHECK((onSpline.point - under).norm() < 0.06);
    }
}

// T25 (REQ-016-16, 17): the perpendicular and tangent snaps.

namespace {

DraftingSettings only(SnapMode mode)
{
    DraftingSettings settings;
    settings.modes.fill(false);
    settings.modes.at(static_cast<std::size_t>(mode)) = true;
    return settings;
}

// The snap over (x, y) from the previous point `last`.
ResolvedPoint from(const Drawing& drawing, const Vec3& last, double x, double y, SnapMode mode)
{
    return resolved(drawing, topView(x, y), only(mode), last);
}

} // namespace

TEST_CASE("the perpendicular from the previous point", "[geom][snap]")
{
    Drawing drawing;
    const auto perpendicular = only(SnapMode::Perpendicular);
    SECTION("to a line, within it only")
    {
        addLines(drawing, {{Vec3(0, 0, 0), Vec3(5, 0, 0)}});
        const auto p = from(drawing, Vec3(2, 3, 0), 2.05, 0.05, SnapMode::Perpendicular);
        CHECK(p.snap == SnapMode::Perpendicular);
        CHECK(near(p.point, Vec3(2, 0, 0)));
        // The foot of (7, 3) is off the line.
        CHECK_FALSE(from(drawing, Vec3(7, 3, 0), 4.5, 0.05, SnapMode::Perpendicular).snap);
        // No previous point, no perpendicular.
        CHECK_FALSE(resolved(drawing, topView(2.05, 0.05), perpendicular).snap.has_value());
    }
    SECTION("to a circle")
    {
        addShapes(drawing, {CircleEntity{.center = Vec3::Zero(), .radius = 2.0}});
        const double root = std::numbers::sqrt2;
        const auto p = from(drawing, Vec3(5, 5, 0), root + 0.05, root, SnapMode::Perpendicular);
        CHECK(p.snap == SnapMode::Perpendicular);
        CHECK(near(p.point, Vec3(root, root, 0), drawing.tolerance()));
    }
    SECTION("to an ellipse and a spline: the closest points are feet")
    {
        const auto spline = fem::geom::splineThroughPoints(
            std::vector{Vec3(-3, 4, 0), Vec3(-1, 5, 0), Vec3(1, 4, 0), Vec3(3, 5, 0)}, false,
            drawing.tolerance());
        REQUIRE(spline.has_value());
        addShapes(drawing,
                  {EllipseEntity{.center = Vec3::Zero(), .majorAxis = Vec3(3, 0, 0), .ratio = 0.5},
                   *spline});
        const Vec3 last(1.0, 2.6, 0.0);
        for (const Entity& entity : drawing.entities()) {
            const auto curve = fem::geom::curveOf(entity);
            const Vec3 foot = fem::geom::closestPoint(*curve, last, drawing.tolerance()).point;
            INFO("foot: " << foot.transpose());
            const auto p = from(drawing, last, foot.x() + 0.05, foot.y(), SnapMode::Perpendicular);
            CHECK(p.snap == SnapMode::Perpendicular);
            CHECK(near(p.point, foot, 1e-8));
        }
    }
}

TEST_CASE("the tangent from the previous point", "[geom][snap]")
{
    Drawing drawing;
    const double root3 = std::numbers::sqrt3;
    SECTION("to a circle")
    {
        addShapes(drawing, {CircleEntity{.center = Vec3::Zero(), .radius = 2.0}});
        const Vec3 last(4, 0, 0);
        for (const double side : {1.0, -1.0}) {
            const auto p = from(drawing, last, 1.05, side * (root3 + 0.05), SnapMode::Tangent);
            CHECK(p.snap == SnapMode::Tangent);
            CHECK(near(p.point, Vec3(1, side * root3, 0), drawing.tolerance()));
        }
        // From above the plane: the same, the point taken to the plane.
        CHECK(near(from(drawing, Vec3(4, 0, 7), 1.05, root3, SnapMode::Tangent).point,
                   Vec3(1, root3, 0), drawing.tolerance()));
        // From inside the circle there is none.
        CHECK_FALSE(from(drawing, Vec3(0.5, 0, 0), 1.0, root3, SnapMode::Tangent).snap);
        // Nor without a previous point.
        CHECK_FALSE(resolved(drawing, topView(1.05, root3), only(SnapMode::Tangent)).snap);
    }
    SECTION("to an arc: only the points on it")
    {
        addShapes(
            drawing,
            {ArcEntity{
                .center = Vec3::Zero(), .radius = 2.0, .startAngle = 0.0, .endAngle = kPi / 2.0}});
        const auto p = from(drawing, Vec3(4, 0, 0), 1.05, root3, SnapMode::Tangent);
        CHECK(p.snap == SnapMode::Tangent);
        CHECK(near(p.point, Vec3(1, root3, 0), drawing.tolerance()));
        // An arc the other way round, without the upper point.
        Drawing lower;
        addShapes(lower, {ArcEntity{.center = Vec3::Zero(),
                                    .radius = 2.0,
                                    .startAngle = kPi / 3.0 + 0.2,
                                    .endAngle = kPi}});
        CHECK_FALSE(from(lower, Vec3(4, 0, 0), 1.05, root3, SnapMode::Tangent).snap);
    }
    SECTION("to an arc piece of a polyline")
    {
        addShapes(drawing,
                  {PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(2, 0, 0), Vec3(4, 0, 0)},
                                  .bulges = {1.0, 0.0}}});
        // The piece is the lower half of the circle of center (1, 0) and
        // radius 1; from (1, -3), cos = 1/3.
        const double s = std::sqrt(8.0) / 3.0;
        for (const double side : {1.0, -1.0}) {
            const Vec3 exact(1 + side * s, -1.0 / 3.0, 0);
            const auto p =
                from(drawing, Vec3(1, -3, 0), exact.x(), exact.y() - 0.05, SnapMode::Tangent);
            CHECK(p.snap == SnapMode::Tangent);
            CHECK(near(p.point, exact, drawing.tolerance()));
        }
    }
    SECTION("to an ellipse, by Newton")
    {
        addShapes(drawing, {EllipseEntity{
                               .center = Vec3::Zero(), .majorAxis = Vec3(3, 0, 0), .ratio = 0.5}});
        // From (0, 4): y = 4 + m x touches x^2/9 + y^2/2.25 = 1 where
        // 16 = 9 m^2 + 2.25, at (-9 m / 4, 2.25 / 4).
        const double m = std::sqrt(13.75 / 9.0);
        for (const double side : {1.0, -1.0}) {
            const Vec3 exact(side * 9.0 * m / 4.0, 2.25 / 4.0, 0);
            const auto p =
                from(drawing, Vec3(0, 4, 0), exact.x(), exact.y() + 0.05, SnapMode::Tangent);
            CHECK(p.snap == SnapMode::Tangent);
            CHECK(near(p.point, exact, 1e-8));
        }
    }
}

// T26 (REQ-016-18, 19): polar tracking.

namespace {

fem::geom::PolarTrack polarOf(const ResolvedPoint& p)
{
    return p.polar.value_or(fem::geom::PolarTrack{});
}

DraftingSettings polarOn(double incrementDeg = 90.0)
{
    DraftingSettings settings;
    settings.setPolar(true);
    settings.polarIncrementDeg = incrementDeg;
    return settings;
}

} // namespace

TEST_CASE("ortho and polar tracking turn each other off", "[geom][snap]")
{
    DraftingSettings settings;
    CHECK_FALSE(settings.polar);
    CHECK(settings.polarIncrementDeg == 90.0);
    settings.setOrtho(true);
    settings.setPolar(true);
    CHECK(settings.polar);
    CHECK_FALSE(settings.ortho);
    settings.setOrtho(true);
    CHECK(settings.ortho);
    CHECK_FALSE(settings.polar);
    settings.setOrtho(false);
    CHECK_FALSE(settings.ortho);
    CHECK_FALSE(settings.polar);
    settings.setPolar(false); // turning one off leaves the other off
    CHECK_FALSE(settings.ortho);
}

TEST_CASE("polar tracking catches the cursor near a multiple of the increment", "[geom][snap]")
{
    const Drawing drawing;
    const Vec3 last(0, 0, 0);

    SECTION("within the aperture: on the ray, with its angle and distance")
    {
        const auto p = resolved(drawing, topView(3, 0.1), polarOn(), last); // 4 px off
        REQUIRE(p.polar.has_value());
        CHECK_FALSE(p.snap.has_value());
        CHECK(near(p.point, Vec3(3, 0, 0)));
        CHECK(polarOf(p).angleDeg == 0.0);
        CHECK(std::abs(polarOf(p).distance - 3.0) < kTolerance);

        const auto down = resolved(drawing, topView(-0.1, -2), polarOn(), last);
        REQUIRE(down.polar.has_value());
        CHECK(near(down.point, Vec3(0, -2, 0)));
        CHECK(std::abs(polarOf(down).angleDeg - 270.0) < 1e-12);
    }
    SECTION("out of the aperture: the plane point")
    {
        const auto p = resolved(drawing, topView(3, 0.3), polarOn(), last); // 12 px off
        CHECK_FALSE(p.polar.has_value());
        CHECK(near(p.point, Vec3(3, 0.3, 0)));
    }
    SECTION("another increment")
    {
        const double a = 31.0 * kPi / 180.0;
        const auto p =
            resolved(drawing, topView(2 * std::cos(a), 2 * std::sin(a)), polarOn(30.0), last);
        REQUIRE(p.polar.has_value());
        CHECK(std::abs(polarOf(p).angleDeg - 30.0) < 1e-12);
        const double s = 2 * std::cos(kPi / 180.0);
        CHECK(std::abs(polarOf(p).distance - s) < kTolerance);
        CHECK(near(p.point, Vec3(s * std::cos(kPi / 6), s * std::sin(kPi / 6), 0)));
    }
    SECTION("in the plane of the last point")
    {
        const auto p = resolved(drawing, topView(1, 2.05), polarOn(), Vec3(1, 0, 2));
        REQUIRE(p.polar.has_value());
        CHECK(near(p.point, Vec3(1, 2.05, 2)));
        CHECK(std::abs(polarOf(p).angleDeg - 90.0) < 1e-12);
    }
    SECTION("only with a last point, and only when turned on")
    {
        CHECK_FALSE(resolved(drawing, topView(3, 0.1), polarOn()).polar.has_value());
        CHECK_FALSE(resolved(drawing, topView(3, 0.1), DraftingSettings{}, last).polar);
        CHECK_FALSE(resolved(drawing, topView(0, 0), polarOn(), last).polar); // on the last point
    }
}

TEST_CASE("polar tracking comes after the object snap and ignores the grid", "[geom][snap]")
{
    Drawing drawing;
    addLines(drawing, {{Vec3(2.5, 0.1, 0), Vec3(2.5, 3, 0)}});
    const Vec3 last(0, 0, 0);
    DraftingSettings settings = polarOn();
    settings.gridSnap = true;
    settings.gridStep = 1.0;

    // The endpoint of the line is on the way: the object snap wins.
    const auto snapped = resolved(drawing, topView(2.45, 0.05), settings, last);
    CHECK(snapped.snap == SnapMode::Endpoint);
    CHECK_FALSE(snapped.polar.has_value());

    // Caught by polar tracking, the point is not rounded to the grid.
    const auto caught = resolved(drawing, topView(1.3, 0.05), settings, last);
    REQUIRE(caught.polar.has_value());
    CHECK(near(caught.point, Vec3(1.3, 0, 0)));

    // Not caught: the grid applies.
    const auto free = resolved(drawing, topView(1.3, 1.3), settings, last);
    CHECK_FALSE(free.polar.has_value());
    CHECK(near(free.point, Vec3(1, 1, 0)));

    // A distance typed along the cursor direction follows the polar ray.
    const Vec3 along = caught.point - last;
    const auto typed = fem::geom::resolvePoint(fem::geom::Distance{.value = 5.0}, last, along);
    REQUIRE(typed.has_value());
    CHECK(near(checked(typed), Vec3(5, 0, 0)));
}

// Feature 019, T05 (design §5.2; REQ-019-07): the cursor, the grid, ortho
// and polar tracking on the work plane.
namespace {

// Orthographic view looking down the Z of `ucs`, 40 pixels per unit, with
// the cursor over its local point (x, y).
ScreenView ucsView(const fem::geom::Ucs& ucs, double x, double y)
{
    const Vec3 z = ucs.z();
    Eigen::Matrix4d rotation = Eigen::Matrix4d::Identity();
    rotation.block<1, 3>(0, 0) = ucs.x.transpose();
    rotation.block<1, 3>(1, 0) = ucs.y.transpose();
    rotation.block<1, 3>(2, 0) = z.transpose();
    Eigen::Matrix4d translation = Eigen::Matrix4d::Identity();
    translation.block<3, 1>(0, 3) = -ucs.origin;
    Eigen::Matrix4d scale = Eigen::Matrix4d::Identity();
    scale(0, 0) = 1.0 / kHalfWidth;
    scale(1, 1) = 1.0 / kHalfHeight;
    scale(2, 2) = -0.01;
    ScreenView view;
    view.viewProjection = scale * rotation * translation;
    view.width = kWidth;
    view.height = kHeight;
    view.orthographic = true;
    view.rayOrigin = ucs.toWorld(Vec3(x, y, 100.0));
    view.rayDirection = -z;
    view.cursor = {(x / kHalfWidth + 1.0) * 0.5 * kWidth, (1.0 - y / kHalfHeight) * 0.5 * kHeight};
    return view;
}

fem::geom::Ucs inclined()
{
    const Eigen::Matrix3d r =
        (Eigen::AngleAxisd(0.4, Vec3::UnitX()) * Eigen::AngleAxisd(-0.9, Vec3::UnitZ()))
            .toRotationMatrix();
    return {.origin = Vec3(100.0, -50.0, 20.0), .x = r.col(0), .y = r.col(1)};
}

fem::geom::WorkPlane planeOf(const fem::geom::Ucs& ucs)
{
    return fem::geom::workPlaneOf(ucs, fem::geom::ViewOrientation{}, kTolerance);
}

ResolvedPoint onPlane(const fem::geom::Ucs& ucs, double x, double y,
                      const DraftingSettings& settings = {},
                      const std::optional<Vec3>& last = std::nullopt)
{
    const Drawing drawing;
    const PointResolver resolver;
    const auto point = resolver.resolve(drawing, ucsView(ucs, x, y), settings, last, planeOf(ucs));
    REQUIRE(point.has_value());
    return point.value_or(ResolvedPoint{});
}

} // namespace

TEST_CASE("the cursor falls on the XY of the UCS", "[geom][snap][ucs]")
{
    const auto ucs = inclined();
    const ResolvedPoint p = onPlane(ucs, 1.25, -2.5);
    CHECK(near(ucs.toLocal(p.point), Vec3(1.25, -2.5, 0.0)));
}

TEST_CASE("the grid and ortho follow the axes of the UCS", "[geom][snap][ucs]")
{
    const auto ucs = inclined();
    DraftingSettings grid;
    grid.objectSnap = false;
    grid.gridSnap = true;
    grid.gridStep = 1.0;
    CHECK(near(ucs.toLocal(onPlane(ucs, 1.3, 2.6, grid).point), Vec3(1.0, 3.0, 0.0)));

    DraftingSettings ortho;
    ortho.objectSnap = false;
    ortho.setOrtho(true);
    const Vec3 last = ucs.toWorld(Vec3(1.0, 1.0, 0.0));
    CHECK(near(ucs.toLocal(onPlane(ucs, 4.0, 1.5, ortho, last).point), Vec3(4.0, 1.0, 0.0)));
    CHECK(near(ucs.toLocal(onPlane(ucs, 1.2, -3.0, ortho, last).point), Vec3(1.0, -3.0, 0.0)));
    // Above the plane, ortho stays on the parallel through the last point.
    const Vec3 high = ucs.toWorld(Vec3(1.0, 1.0, 2.0));
    CHECK(near(ucs.toLocal(onPlane(ucs, 4.0, 1.5, ortho, high).point), Vec3(4.0, 1.0, 2.0)));
}

TEST_CASE("polar tracking measures the angles from the X of the UCS", "[geom][snap][ucs]")
{
    const auto ucs = inclined();
    DraftingSettings polar;
    polar.objectSnap = false;
    polar.setPolar(true);
    polar.polarIncrementDeg = 45.0;
    const Vec3 last = ucs.toWorld(Vec3::Zero());
    const ResolvedPoint p = onPlane(ucs, 3.0, 3.05, polar, last);
    REQUIRE(p.polar.has_value());
    CHECK(std::abs(p.polar.value_or(fem::geom::PolarTrack{}).angleDeg - 45.0) < kTolerance);
    const Vec3 local = ucs.toLocal(p.point);
    CHECK(std::abs(local.x() - local.y()) < kTolerance);
    CHECK(std::abs(local.z()) < kTolerance);
}

TEST_CASE("in the World, the Front view puts the cursor on the XZ", "[geom][snap][ucs]")
{
    const auto plane = fem::geom::workPlaneOf(
        fem::geom::Ucs{}, fem::geom::ViewOrientation{.standard = fem::geom::StandardPlane::Front},
        kTolerance);
    // Looking along +Y, the screen right is +X and up is +Z.
    const fem::geom::Ucs screen{.origin = Vec3::Zero(), .x = Vec3::UnitX(), .y = Vec3::UnitZ()};
    const Drawing drawing;
    const PointResolver resolver;
    const auto p = resolver.resolve(drawing, ucsView(screen, 2.0, 3.0), DraftingSettings{},
                                    std::nullopt, plane);
    REQUIRE(p.has_value());
    CHECK(near(p.value_or(ResolvedPoint{}).point, Vec3(2.0, 0.0, 3.0)));
    // The default plane (the XY) finds no point there, as in 005.
    CHECK_FALSE(
        resolver.resolve(drawing, ucsView(screen, 2.0, 3.0), DraftingSettings{}, std::nullopt));
}

TEST_CASE("the edges of a region snap as curves, under its id", "[geom][snap][region]")
{
    // REQ-019-23, 24: a slab with a round top and a round hole, and a line
    // crossing its bottom edge.
    using fem::geom::RegionEdge;
    using fem::geom::RegionEntity;
    const auto line = [](const Vec3& a, const Vec3& b) {
        return RegionEdge{.shape = LineEntity{.start = a, .end = b}, .reversed = false};
    };
    const RegionEntity region{
        .normal = Vec3::UnitZ(),
        .loops = {{line(Vec3(0, 0, 0), Vec3(6, 0, 0)), line(Vec3(6, 0, 0), Vec3(6, 4, 0)),
                   RegionEdge{.shape = ArcEntity{.center = Vec3(3, 4, 0),
                                                 .radius = 3.0,
                                                 .startAngle = 0.0,
                                                 .endAngle = kPi},
                              .reversed = false},
                   line(Vec3(0, 4, 0), Vec3(0, 0, 0))},
                  {RegionEdge{.shape = CircleEntity{.center = Vec3(3, 2, 0), .radius = 1.0},
                              .reversed = true}}}};
    Drawing drawing;
    addShapes(drawing, {region});
    addLines(drawing, {{Vec3(1.5, -1, 0), Vec3(1.5, 1, 0)}});
    const fem::geom::EntityId id = drawing.entities().front().id;
    const auto onRegion = [&](const ResolvedPoint& p) {
        return p.source.has_value() && p.source->entity == id;
    };

    const auto end = resolved(drawing, topView(6.05, 0.05));
    CHECK(end.snap == SnapMode::Endpoint);
    CHECK(near(end.point, Vec3(6, 0, 0)));
    CHECK(onRegion(end));
    // REQ-019-24: a dimension made by this snap holds no anchor.
    REQUIRE(end.source.has_value());
    CHECK_FALSE(fem::geom::anchorAt(drawing, checked(end.source), end.point).has_value());

    const auto mid = resolved(drawing, topView(3.05, 0.05));
    CHECK(mid.snap == SnapMode::Midpoint);
    CHECK(near(mid.point, Vec3(3, 0, 0)));
    CHECK(onRegion(mid));

    const auto top = resolved(drawing, topView(3 + 3 * std::cos(1.0), 4 + 3 * std::sin(1.0)));
    CHECK(top.snap == SnapMode::Center);
    CHECK(near(top.point, Vec3(3, 4, 0)));
    const auto hole = resolved(drawing, topView(3 + std::cos(1.0), 2 + std::sin(1.0)));
    CHECK(hole.snap == SnapMode::Center);
    CHECK(near(hole.point, Vec3(3, 2, 0)));

    const auto cross = resolved(drawing, topView(1.55, 0.05));
    CHECK(cross.snap == SnapMode::Intersection);
    CHECK(near(cross.point, Vec3(1.5, 0, 0), 1e-9));

    const auto foot = from(drawing, Vec3(5, -3, 0), 5.05, 0.05, SnapMode::Perpendicular);
    CHECK(foot.snap == SnapMode::Perpendicular);
    CHECK(near(foot.point, Vec3(5, 0, 0), drawing.tolerance()));

    const double s60 = std::numbers::sqrt3 / 2.0;
    const auto tangent = from(drawing, Vec3(5, 2, 0), 3.55, 2 + s60, SnapMode::Tangent);
    CHECK(tangent.snap == SnapMode::Tangent);
    CHECK(near(tangent.point, Vec3(3.5, 2 + s60, 0), drawing.tolerance()));

    const auto nearest = resolved(drawing, topView(6.05, 1.3), only(SnapMode::Nearest));
    CHECK(nearest.snap == SnapMode::Nearest);
    CHECK(near(nearest.point, Vec3(6, 1.3, 0), 1e-9));
    CHECK(onRegion(nearest));
}

TEST_CASE("the edges of a solid snap as curves, under its id", "[geom][snap][solid]")
{
    // REQ-019b-20, 21: a block from (0, 0, 0) to (6, 4, 2), a cylinder of
    // radius 1 about (-5, 3), and a line crossing the bottom of the block.
    // Seen from above, the top and the bottom edges are one over the other:
    // only x and y are checked where either may be found.
    const auto box =
        fem::geom::makeBox(fem::geom::WorkPlane{}, Vec3::Zero(), Vec3(6, 4, 2), kTolerance);
    const auto cylinder =
        fem::geom::makeCylinder(Vec3(-5, 3, 0), Vec3(-5, 3, 2), 1.0, Vec3::UnitX(), kTolerance);
    REQUIRE(box.has_value());
    REQUIRE(cylinder.has_value());
    Drawing drawing;
    addShapes(drawing, {box.value(), cylinder.value()});
    addLines(drawing, {{Vec3(1.5, -1, 0), Vec3(1.5, 1, 0)}});
    const fem::geom::EntityId block = drawing.entities().front().id;
    const auto inPlan = [](const Vec3& a, const Vec3& b) {
        return std::hypot(a.x() - b.x(), a.y() - b.y()) < 1e-9;
    };

    const auto end = resolved(drawing, topView(6.05, 0.05));
    CHECK(end.snap == SnapMode::Endpoint);
    CHECK(inPlan(end.point, Vec3(6, 0, 0)));
    REQUIRE(end.source.has_value());
    CHECK(checked(end.source).entity == block);
    CHECK_FALSE(fem::geom::anchorAt(drawing, checked(end.source), end.point).has_value());

    const auto mid = resolved(drawing, topView(3.05, 0.05));
    CHECK(mid.snap == SnapMode::Midpoint);
    CHECK(inPlan(mid.point, Vec3(3, 0, 0)));

    const auto centre = resolved(drawing, topView(-5 + std::cos(1.0), 3 + std::sin(1.0)));
    CHECK(centre.snap == SnapMode::Center);
    CHECK(inPlan(centre.point, Vec3(-5, 3, 0)));

    const auto cross = resolved(drawing, topView(1.55, 0.05));
    CHECK(cross.snap == SnapMode::Intersection);
    CHECK(near(cross.point, Vec3(1.5, 0, 0), 1e-9));

    const auto foot = from(drawing, Vec3(5, -3, 0), 5.05, 0.05, SnapMode::Perpendicular);
    CHECK(foot.snap == SnapMode::Perpendicular);
    CHECK(inPlan(foot.point, Vec3(5, 0, 0)));

    const double s60 = std::numbers::sqrt3 / 2.0;
    const auto tangent = from(drawing, Vec3(-3, 3, 0), -4.45, 3 + s60, SnapMode::Tangent);
    CHECK(tangent.snap == SnapMode::Tangent);
    CHECK(inPlan(tangent.point, Vec3(-4.5, 3 + s60, 0)));

    const auto nearest = resolved(drawing, topView(6.05, 1.3), only(SnapMode::Nearest));
    CHECK(nearest.snap == SnapMode::Nearest);
    CHECK(inPlan(nearest.point, Vec3(6, 1.3, 0)));
}
