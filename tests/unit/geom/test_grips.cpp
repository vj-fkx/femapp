#include <fem/geom/commands.hpp>
#include <fem/geom/construction.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/plane_frame.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

// Feature 017 (design §5.7; REQ-017-34): the grips and their stretching.

namespace {

using fem::geom::ArcEntity;
using fem::geom::CircleEntity;
using fem::geom::ConstructionError;
using fem::geom::EllipseEntity;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::EntityShape;
using fem::geom::Grip;
using fem::geom::LineEntity;
using fem::geom::PointEntity;
using fem::geom::PolylineEntity;
using fem::geom::SplineEntity;
using fem::geom::Vec3;
using Kind = Grip::Kind;

constexpr double kPi = std::numbers::pi;
constexpr double kTol = 1e-9;

Entity make(EntityShape shape)
{
    return Entity{.id = EntityId{1}, .shape = std::move(shape)};
}

void requireNear(const Vec3& a, const Vec3& b, double tol = kTol)
{
    INFO("(" << a.transpose() << ") vs (" << b.transpose() << ")");
    CHECK((a - b).norm() <= tol);
}

template <typename Shape>
Shape stretched(const EntityShape& shape, const Grip& grip, const Vec3& to)
{
    const auto out = fem::geom::stretchGrip(make(shape), grip, to, kTol);
    REQUIRE(out.has_value());
    const EntityShape got = out.value_or(EntityShape{});
    REQUIRE(std::holds_alternative<Shape>(got));
    return std::get<Shape>(got);
}

// The grip of that kind and index.
Grip gripOf(const EntityShape& shape, Kind kind, std::size_t index = 0)
{
    const auto grips = fem::geom::gripsOf(make(shape));
    const auto g = std::ranges::find_if(
        grips, [&](const Grip& c) { return c.kind == kind && c.index == index; });
    INFO("no such grip");
    REQUIRE(g != grips.end());
    return *g;
}

double toCurve(const EntityShape& shape, const Vec3& x)
{
    return fem::geom::closestPoint(*fem::geom::curveOf(make(shape)), x, 1e-12).distance;
}

std::pair<Vec3, Vec3> endsOf(const EntityShape& shape)
{
    const std::unique_ptr<fem::geom::Curve> curve = fem::geom::curveOf(make(shape));
    const fem::geom::Interval d = curve->domain();
    return {curve->point(d.t0), curve->point(d.t1)};
}

} // namespace

TEST_CASE("the grips of each shape", "[geom][grips]")
{
    SECTION("a point, a line, a polyline")
    {
        const auto point = fem::geom::gripsOf(make(PointEntity{.position = Vec3(1, 2, 3)}));
        REQUIRE(point.size() == 1);
        CHECK(point[0].kind == Kind::Point);

        const auto line =
            fem::geom::gripsOf(make(LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(4, 2, 0)}));
        REQUIRE(line.size() == 3);
        CHECK(line[0].kind == Kind::End);
        CHECK(line[1].index == 1);
        requireNear(line[2].point, Vec3(2, 1, 0));

        const auto pline = fem::geom::gripsOf(make(PolylineEntity{
            .vertices = {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0)}, .closed = true}));
        REQUIRE(pline.size() == 3);
        CHECK(pline[2].kind == Kind::Vertex);
        CHECK(pline[2].index == 2);
    }
    SECTION("a circle, an arc, an ellipse")
    {
        const auto circle =
            fem::geom::gripsOf(make(CircleEntity{.center = Vec3(1, 1, 0), .radius = 2.0}));
        REQUIRE(circle.size() == 5);
        requireNear(circle[1].point, Vec3(3, 1, 0));
        requireNear(circle[2].point, Vec3(1, 3, 0));
        requireNear(circle[3].point, Vec3(-1, 1, 0));
        requireNear(circle[4].point, Vec3(1, -1, 0));

        const auto arc = fem::geom::gripsOf(make(ArcEntity{
            .center = Vec3(0, 0, 0), .radius = 1.0, .startAngle = 0.0, .endAngle = kPi / 2.0}));
        REQUIRE(arc.size() == 3);
        CHECK(arc[0].kind == Kind::Center);
        requireNear(arc[1].point, Vec3(1, 0, 0));
        requireNear(arc[2].point, Vec3(0, 1, 0));

        const auto ellipse = fem::geom::gripsOf(
            make(EllipseEntity{.center = Vec3(0, 0, 0), .majorAxis = Vec3(0, 4, 0), .ratio = 0.5}));
        REQUIRE(ellipse.size() == 5);
        requireNear(ellipse[1].point, Vec3(0, 4, 0));
        requireNear(ellipse[2].point, Vec3(-2, 0, 0)); // y = Z x major
        requireNear(ellipse[3].point, Vec3(0, -4, 0));
        requireNear(ellipse[4].point, Vec3(2, 0, 0));
    }
    SECTION("a spline: its fit points, else its control points")
    {
        const auto fit = fem::geom::splineThroughPoints(
            std::vector<Vec3>{Vec3(0, 0, 0), Vec3(2, 1, 0), Vec3(4, 0, 0), Vec3(6, 2, 0)}, false,
            kTol);
        REQUIRE(fit.has_value());
        const auto byFit = fem::geom::gripsOf(make(fit.value_or(SplineEntity{})));
        REQUIRE(byFit.size() == 4);
        CHECK(byFit[3].kind == Kind::FitPoint);

        const auto closed = fem::geom::splineControlPoints(
            std::vector<Vec3>{Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 4, 0), Vec3(0, 4, 0)}, 3, true,
            kTol);
        REQUIRE(closed.has_value());
        const auto byControl = fem::geom::gripsOf(make(closed.value_or(SplineEntity{})));
        REQUIRE(byControl.size() == 4);
        CHECK(byControl[0].kind == Kind::ControlPoint);
    }
}

TEST_CASE("stretching a grip", "[geom][grips]")
{
    SECTION("a point, a line end and middle, a polyline vertex")
    {
        const PointEntity point{.position = Vec3(1, 2, 3)};
        requireNear(
            stretched<PointEntity>(point, gripOf(point, Kind::Point), Vec3(5, 5, 5)).position,
            Vec3(5, 5, 5));

        const LineEntity line{.start = Vec3(0, 0, 0), .end = Vec3(4, 2, 0)};
        const auto end = stretched<LineEntity>(line, gripOf(line, Kind::End, 1), Vec3(7, 7, 1));
        requireNear(end.start, Vec3(0, 0, 0));
        requireNear(end.end, Vec3(7, 7, 1));
        const auto moved = stretched<LineEntity>(line, gripOf(line, Kind::Mid), Vec3(3, 3, 3));
        requireNear(moved.start, Vec3(1, 2, 3));
        requireNear(moved.end, Vec3(5, 4, 3));
        CHECK(fem::geom::stretchGrip(make(line), gripOf(line, Kind::End, 1), Vec3(0, 0, 0), kTol)
                  .error() == ConstructionError::Coincident);

        const PolylineEntity pline{.vertices = {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 4, 0)},
                                   .bulges = {0.5, 0.0}};
        const auto bent =
            stretched<PolylineEntity>(pline, gripOf(pline, Kind::Vertex, 1), Vec3(5, -1, 0));
        requireNear(bent.vertices[1], Vec3(5, -1, 0));
        CHECK(bent.bulges == pline.bulges);
        CHECK(
            fem::geom::stretchGrip(make(pline), gripOf(pline, Kind::Vertex, 1), Vec3(4, 4, 0), kTol)
                .error() == ConstructionError::Coincident);
    }
    SECTION("centers move, a quadrant sets the radius")
    {
        const CircleEntity circle{.center = Vec3(1, 1, 0), .radius = 2.0};
        requireNear(
            stretched<CircleEntity>(circle, gripOf(circle, Kind::Center), Vec3(5, 5, 1)).center,
            Vec3(5, 5, 1));
        // The distance in its plane: the height does not count.
        CHECK(std::abs(
                  stretched<CircleEntity>(circle, gripOf(circle, Kind::Quadrant, 2), Vec3(1, 4, 9))
                      .radius -
                  3.0) <= kTol);
        CHECK(fem::geom::stretchGrip(make(circle), gripOf(circle, Kind::Quadrant, 0), Vec3(1, 1, 5),
                                     kTol)
                  .error() == ConstructionError::ZeroLength);
        const EllipseEntity ellipse{
            .center = Vec3(0, 0, 0), .majorAxis = Vec3(4, 0, 0), .ratio = 0.5};
        const auto movedEllipse =
            stretched<EllipseEntity>(ellipse, gripOf(ellipse, Kind::Center), Vec3(1, 2, 3));
        requireNear(movedEllipse.center, Vec3(1, 2, 3));
        requireNear(movedEllipse.majorAxis, Vec3(4, 0, 0));
    }
    SECTION("an arc end keeps the old middle and the other end, and the normal")
    {
        const double tilt = GENERATE(0.0, 0.9);
        const Eigen::Isometry3d place =
            Eigen::Translation3d(2, 3, -1) * Eigen::AngleAxisd(tilt, Vec3(1, -2, 2).normalized());
        const Vec3 normal = place.linear() * Vec3::UnitZ();
        const fem::geom::PlaneFrame frame = fem::geom::planeFrame(normal);
        const auto angle = [&](double x, double y) {
            const Vec3 r = place.linear() * Vec3(x, y, 0);
            return std::atan2(r.dot(frame.y), r.dot(frame.x));
        };
        // The upper half of the unit circle about the placed origin.
        const ArcEntity arc{.center = place * Vec3::Zero(),
                            .radius = 5.0,
                            .normal = normal,
                            .startAngle = angle(1, 0),
                            .endAngle = angle(-1, 0)};
        const Vec3 middle = place * Vec3(0, 5, 0);
        // The new start below the old one, and off the plane (projected).
        const Vec3 to = place * Vec3(4, -3, 0) + 2.0 * normal;
        const auto out = stretched<ArcEntity>(arc, gripOf(arc, Kind::End, 0), to);
        CHECK((out.normal.normalized() - normal).norm() <= 1e-12);
        const auto [from, end] = endsOf(out);
        requireNear(from, place * Vec3(4, -3, 0));
        requireNear(end, place * Vec3(-5, 0, 0));
        CHECK(toCurve(out, middle) <= kTol);
        // The end past the start: the arc goes the long way round, still
        // through the three points.
        const auto other =
            stretched<ArcEntity>(arc, gripOf(arc, Kind::End, 1), place * Vec3(3, -4, 0));
        CHECK((other.normal.normalized() - normal).norm() <= 1e-12);
        CHECK(toCurve(other, middle) <= kTol);
        CHECK(toCurve(other, place * Vec3(5, 0, 0)) <= kTol);
        CHECK(toCurve(other, place * Vec3(3, -4, 0)) <= kTol);
        CHECK(fem::geom::stretchGrip(make(arc), gripOf(arc, Kind::End, 0), middle, kTol)
                  .has_value() == false);
    }
    SECTION("the axes of an ellipse, swapping when the minor grows past the major")
    {
        const EllipseEntity ellipse{.center = Vec3(0, 0, 0),
                                    .majorAxis = Vec3(4, 0, 0),
                                    .ratio = 0.5,
                                    .startParameter = 0.3,
                                    .endParameter = 2.0};
        // The major end turns and stretches the major axis.
        const auto turned =
            stretched<EllipseEntity>(ellipse, gripOf(ellipse, Kind::AxisEnd, 2), Vec3(0, -5, 0));
        requireNear(turned.majorAxis, Vec3(0, 5, 0));
        CHECK(std::abs(turned.ratio - 0.4) <= 1e-12);
        // The minor end sets the ratio.
        const auto rounder =
            stretched<EllipseEntity>(ellipse, gripOf(ellipse, Kind::AxisEnd, 1), Vec3(0, 3, 7));
        CHECK(std::abs(rounder.ratio - 0.75) <= 1e-12);
        requireNear(rounder.majorAxis, Vec3(4, 0, 0));
        // Past the major: the axes swap, and the arc keeps its parameters
        // on the stretched axes: the point at t is (4 cos t, 8 sin t).
        const auto swapped =
            stretched<EllipseEntity>(ellipse, gripOf(ellipse, Kind::AxisEnd, 3), Vec3(0, -8, 0));
        requireNear(swapped.majorAxis, Vec3(0, 8, 0));
        CHECK(std::abs(swapped.ratio - 0.5) <= 1e-12);
        CHECK(toCurve(swapped, Vec3(4.0 * std::cos(1.0), 8.0 * std::sin(1.0), 0)) <= 1e-9);
        const auto [first, last] = endsOf(swapped);
        requireNear(first, Vec3(4.0 * std::cos(0.3), 8.0 * std::sin(0.3), 0));
        requireNear(last, Vec3(4.0 * std::cos(2.0), 8.0 * std::sin(2.0), 0));
        CHECK(fem::geom::stretchGrip(make(ellipse), gripOf(ellipse, Kind::AxisEnd, 0),
                                     Vec3(0, 0, 3), kTol)
                  .error() == ConstructionError::ZeroLength);
    }
    SECTION("a spline by a fit point and by a control point")
    {
        const std::vector<Vec3> points{Vec3(0, 0, 0), Vec3(2, 1, 0), Vec3(4, 0, 0), Vec3(6, 2, 0)};
        const auto fit = fem::geom::splineThroughPoints(points, false, kTol);
        REQUIRE(fit.has_value());
        const SplineEntity byFit = fit.value_or(SplineEntity{});
        const auto refit =
            stretched<SplineEntity>(byFit, gripOf(byFit, Kind::FitPoint, 2), Vec3(4, -2, 0));
        REQUIRE(refit.fitPoints.size() == 4);
        requireNear(refit.fitPoints[2], Vec3(4, -2, 0));
        CHECK(toCurve(refit, Vec3(4, -2, 0)) <= 1e-9);
        CHECK(toCurve(refit, Vec3(2, 1, 0)) <= 1e-9);
        CHECK(fem::geom::stretchGrip(make(byFit), gripOf(byFit, Kind::FitPoint, 2), Vec3(2, 1, 0),
                                     kTol)
                  .error() == ConstructionError::Coincident);

        const auto closed = fem::geom::splineControlPoints(
            std::vector<Vec3>{Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 4, 0), Vec3(0, 4, 0)}, 3, true,
            kTol);
        REQUIRE(closed.has_value());
        const SplineEntity byControl = closed.value_or(SplineEntity{});
        const auto moved = stretched<SplineEntity>(
            byControl, gripOf(byControl, Kind::ControlPoint, 1), Vec3(5, -1, 0));
        requireNear(moved.controlPoints[1], Vec3(5, -1, 0));
        // Its repeat at the end moves with it.
        requireNear(moved.controlPoints[moved.controlPoints.size() - 3 + 1], Vec3(5, -1, 0));
        CHECK_THROWS_AS(fem::geom::stretchGrip(make(byControl),
                                               Grip{.kind = Kind::ControlPoint, .index = 4},
                                               Vec3::Zero(), kTol),
                        std::invalid_argument);
    }
    SECTION("a grip the entity does not have")
    {
        const LineEntity line{.start = Vec3(0, 0, 0), .end = Vec3(1, 0, 0)};
        CHECK_THROWS_AS(
            fem::geom::stretchGrip(make(line), Grip{.kind = Kind::Center}, Vec3::Zero(), kTol),
            std::invalid_argument);
        CHECK_THROWS_AS(fem::geom::stretchGrip(make(line), Grip{.kind = Kind::End, .index = 2},
                                               Vec3::Zero(), kTol),
                        std::invalid_argument);
    }
}

// Feature 017, T24 (design §4.3, §5.7; REQ-017-33 to 37): the edit of a hot
// grip through the session: the grips on it stretched together, the five
// modes by Enter, Copy, Base point, Reference, Esc with nothing changed,
// one undo step, and the locked layers.

namespace {

using fem::geom::CommandSession;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::MessageId;
using fem::geom::OptionId;
using fem::geom::PromptId;

// A drawing with the lines a (0,0)-(10,0) and b (10,0)-(10,10), and c
// (10,0)-(20,0), not selected, all meeting at (10,0).
struct Grips
{
    Drawing drawing;
    CommandSession session{drawing};
    EntityId a{};
    EntityId b{};
    EntityId c{};
    std::vector<fem::geom::Message> messages;
    std::vector<DrawingEdit> edits;

    Grips()
    {
        a = add(LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(10, 0, 0)});
        b = add(LineEntity{.start = Vec3(10, 0, 0), .end = Vec3(10, 10, 0)});
        c = add(LineEntity{.start = Vec3(10, 0, 0), .end = Vec3(20, 0, 0)});
    }
    EntityId add(EntityShape shape)
    {
        const EntityId id = drawing.nextId();
        drawing.apply({.removed = {},
                       .added = {Entity{
                           .id = id, .shape = std::move(shape), .layer = drawing.currentLayer()}}});
        return id;
    }
    void drain()
    {
        for (const auto& m : session.takeMessages()) {
            messages.push_back(m);
        }
        for (auto& e : session.takeFinishedEdits()) {
            edits.push_back(std::move(e));
        }
    }
    void grip(const std::vector<EntityId>& selection, const Vec3& at)
    {
        session.startGrip(selection, at);
        drain();
    }
    void point(const Vec3& p)
    {
        session.feedPoint(p);
        drain();
    }
    void text(std::string_view line)
    {
        session.feedText(line);
        drain();
    }
    [[nodiscard]] LineEntity line(EntityId id) const
    {
        const Entity* e = drawing.find(id);
        REQUIRE(e != nullptr);
        REQUIRE(std::holds_alternative<LineEntity>(e->shape));
        return std::get<LineEntity>(e->shape);
    }
    [[nodiscard]] PromptId prompt() const { return session.prompt().id; }
};

} // namespace

TEST_CASE("a hot grip stretches every selected grip on it", "[geom][grips]")
{
    Grips g;
    g.grip({g.a, g.b}, {10.0, 0.0, 0.0});
    REQUIRE(g.session.gripActive());
    CHECK(g.session.isActive());
    CHECK(g.prompt() == PromptId::GripStretch);
    CHECK(g.session.prompt().options ==
          std::vector{OptionId::BasePoint, OptionId::Copy, OptionId::Exit});
    CHECK(g.session.referencePoint() == Vec3(10.0, 0.0, 0.0));
    CHECK(g.session.preview(Vec3(12.0, 1.0, 0.0)).ghosts.size() == 2);

    g.point({12.0, 1.0, 0.0});
    CHECK_FALSE(g.session.gripActive());
    CHECK_FALSE(g.session.isActive());
    requireNear(g.line(g.a).end, {12.0, 1.0, 0.0});
    requireNear(g.line(g.b).start, {12.0, 1.0, 0.0});
    // c was not selected: it stays.
    requireNear(g.line(g.c).start, {10.0, 0.0, 0.0});
    REQUIRE(g.edits.size() == 1);
    CHECK(g.edits.front().added.size() == 2);
    g.drawing.revert(g.edits.front());
    requireNear(g.line(g.a).end, {10.0, 0.0, 0.0});
}

TEST_CASE("no grip there, a locked one, and Esc", "[geom][grips]")
{
    Grips g;
    g.grip({g.a}, {5.0, 5.0, 0.0});
    CHECK_FALSE(g.session.gripActive());

    SECTION("Esc changes nothing")
    {
        g.grip({g.a}, {0.0, 0.0, 0.0});
        REQUIRE(g.session.gripActive());
        g.session.cancel();
        g.drain();
        CHECK_FALSE(g.session.gripActive());
        CHECK(g.edits.empty());
        requireNear(g.line(g.a).start, {0.0, 0.0, 0.0});
    }
    SECTION("a refused stretch keeps asking")
    {
        g.grip({g.a}, {10.0, 0.0, 0.0});
        g.point({0.0, 0.0, 0.0});
        CHECK_FALSE(g.messages.empty());
        CHECK(g.session.gripActive());
        CHECK(g.edits.empty());
    }
    SECTION("an entity of a locked layer has no grips")
    {
        const auto made = fem::geom::addLayer(g.drawing, "frozen", fem::geom::Color{});
        REQUIRE(made.has_value());
        g.drawing.apply(made.value_or(DrawingEdit{}));
        fem::geom::Layer frozen = g.drawing.layers().back();
        frozen.locked = true;
        const EntityId locked = g.drawing.nextId();
        g.drawing.apply(
            {.removed = {},
             .added = {Entity{.id = locked,
                              .shape = LineEntity{.start = Vec3(0, 5, 0), .end = Vec3(5, 5, 0)},
                              .layer = frozen.id}}});
        const auto lock = fem::geom::changeLayer(g.drawing, frozen);
        REQUIRE(lock.has_value());
        g.drawing.apply(lock.value_or(DrawingEdit{}));
        g.grip({locked}, {0.0, 5.0, 0.0});
        CHECK_FALSE(g.session.gripActive());
        // With an editable one, only that one moves.
        g.grip({locked, g.a}, {0.0, 0.0, 0.0});
        REQUIRE(g.session.gripActive());
        g.text("");
        g.point({0.0, 5.0, 0.0});
        requireNear(g.line(g.a).start, {0.0, 5.0, 0.0});
    }
}

TEST_CASE("Enter goes through the five modes", "[geom][grips]")
{
    Grips g;
    g.grip({g.a}, {0.0, 0.0, 0.0});
    const std::vector<PromptId> modes{PromptId::GripMove, PromptId::GripRotate, PromptId::GripScale,
                                      PromptId::GripMirror, PromptId::GripStretch};
    for (const PromptId mode : modes) {
        g.text("");
        CHECK(g.prompt() == mode);
        CHECK(g.session.gripActive());
    }
    g.text("");
    CHECK(g.session.prompt().options ==
          std::vector{OptionId::BasePoint, OptionId::Copy, OptionId::Exit});
    g.text("");
    CHECK(g.session.prompt().options ==
          std::vector{OptionId::BasePoint, OptionId::Copy, OptionId::Reference, OptionId::Exit});
    g.text("x");
    CHECK_FALSE(g.session.gripActive());
    CHECK(g.edits.empty());
}

TEST_CASE("the grip modes act on the whole selection", "[geom][grips]")
{
    Grips g;
    g.grip({g.a, g.b}, {0.0, 0.0, 0.0});

    SECTION("move")
    {
        g.text("");
        g.point({1.0, 1.0, 0.0});
        requireNear(g.line(g.a).end, {11.0, 1.0, 0.0});
        requireNear(g.line(g.b).end, {11.0, 11.0, 0.0});
    }
    SECTION("rotate by a typed angle about the grip")
    {
        g.text("");
        g.text("");
        g.text("90");
        requireNear(g.line(g.a).end, {0.0, 10.0, 0.0});
        requireNear(g.line(g.b).end, {-10.0, 10.0, 0.0});
    }
    SECTION("scale with Reference")
    {
        g.text("");
        g.text("");
        g.text("");
        CHECK(g.prompt() == PromptId::GripScale);
        g.text("r");
        CHECK(g.prompt() == PromptId::ReferenceLength);
        g.text("10");
        CHECK(g.prompt() == PromptId::NewLength);
        g.text("5");
        requireNear(g.line(g.a).end, {5.0, 0.0, 0.0});
    }
    SECTION("mirror: the grip is the first point of the line")
    {
        for (int i = 0; i < 4; ++i) {
            g.text("");
        }
        CHECK(g.prompt() == PromptId::GripMirror);
        g.point({0.0, 1.0, 0.0});
        requireNear(g.line(g.a).end, {-10.0, 0.0, 0.0});
    }
    CHECK(g.edits.size() == 1);
    CHECK_FALSE(g.session.gripActive());
}

TEST_CASE("Copy goes on until Enter; Base point moves the base", "[geom][grips]")
{
    Grips g;
    SECTION("copies of the stretched line, the original kept")
    {
        g.grip({g.a}, {0.0, 0.0, 0.0});
        g.text("c");
        g.point({0.0, 5.0, 0.0});
        CHECK(g.session.gripActive());
        g.point({0.0, 6.0, 0.0});
        g.text("");
        CHECK_FALSE(g.session.gripActive());
        requireNear(g.line(g.a).start, {0.0, 0.0, 0.0});
        CHECK(g.drawing.entities().size() == 5);
        REQUIRE(g.edits.size() == 1);
        CHECK(g.edits.front().added.size() == 2);
        CHECK(g.edits.front().removed.empty());
    }
    SECTION("the stretch goes by the displacement from the new base")
    {
        g.grip({g.a}, {0.0, 0.0, 0.0});
        g.text("b");
        CHECK(g.prompt() == PromptId::BasePoint);
        g.point({1.0, 0.0, 0.0});
        CHECK(g.prompt() == PromptId::GripStretch);
        g.point({1.0, 2.0, 0.0});
        requireNear(g.line(g.a).start, {0.0, 2.0, 0.0});
        requireNear(g.line(g.a).end, {10.0, 0.0, 0.0});
    }
}
