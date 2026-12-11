#include <fem/geom/commands.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/plane_frame.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

// Feature 016, T17 (design §5.5; REQ-016-06, 07, 08, 14): the CIRCLE and
// ARC commands through the session: each form and option, numbers and
// points at the number prompts, the refusals, the preview and one undo step.

namespace {

using fem::geom::ArcEntity;
using fem::geom::CircleEntity;
using fem::geom::Color;
using fem::geom::CommandName;
using fem::geom::CommandSession;
using fem::geom::Drawing;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::InputKind;
using fem::geom::Layer;
using fem::geom::LayerId;
using fem::geom::MessageId;
using fem::geom::OptionId;
using fem::geom::PolylineEntity;
using fem::geom::PromptId;
using fem::geom::Vec3;

constexpr double kPi = std::numbers::pi;
constexpr double kClose = 1e-12;

bool near(const Vec3& a, const Vec3& b, double scale = 1.0)
{
    return (a - b).norm() <= kClose * scale;
}

bool near(double a, double b, double scale = 1.0)
{
    return std::abs(a - b) <= kClose * scale;
}

Vec3 arcPoint(const ArcEntity& arc, double angle)
{
    const auto frame = fem::geom::planeFrame(arc.normal);
    return arc.center + arc.radius * (std::cos(angle) * frame.x + std::sin(angle) * frame.y);
}

double sweepOf(const ArcEntity& arc)
{
    return fem::geom::arcSweep(arc.startAngle, arc.endAngle);
}

// A session on its own drawing, with what came out of the last calls.
struct Run
{
    Drawing drawing;
    CommandSession session{drawing};
    std::vector<fem::geom::Message> messages;
    std::size_t edits = 0;

    void start(CommandName name)
    {
        session.start(name);
        drain();
    }
    void text(std::string_view line)
    {
        session.feedText(line);
        drain();
    }
    void point(const Vec3& p)
    {
        session.feedPoint(p);
        drain();
    }
    void drain()
    {
        for (const auto& m : session.takeMessages()) {
            messages.push_back(m);
        }
        edits += session.takeFinishedEdits().size();
    }
    [[nodiscard]] bool said(MessageId id) const
    {
        return std::ranges::any_of(messages, [id](const auto& m) { return m.id == id; });
    }
    [[nodiscard]] PromptId prompt() const { return session.prompt().id; }
    [[nodiscard]] std::vector<OptionId> options() const { return session.prompt().options; }

    // The only entity of the drawing, of that shape.
    template <typename Shape>
    [[nodiscard]] const Shape& only() const
    {
        REQUIRE(drawing.entities().size() == 1);
        const auto* shape = std::get_if<Shape>(&drawing.entities().front().shape);
        REQUIRE(shape != nullptr);
        return *shape;
    }
};

} // namespace

TEST_CASE("CIRCLE by center and a typed radius", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Circle);
    CHECK(run.prompt() == PromptId::CenterPoint);
    CHECK(run.options() == std::vector{OptionId::ThreePoint, OptionId::TwoPoint});
    CHECK(run.session.inputKind() == InputKind::Point);

    run.point({1.0, 2.0, 3.0});
    CHECK(run.prompt() == PromptId::Radius);
    CHECK(run.options() == std::vector{OptionId::Diameter});
    CHECK(run.session.inputKind() == InputKind::Number);
    CHECK(run.session.referencePoint() == Vec3(1.0, 2.0, 3.0));

    run.text("2.5");
    const auto& circle = run.only<CircleEntity>();
    CHECK(circle.center == Vec3(1.0, 2.0, 3.0));
    CHECK(circle.radius == 2.5);
    CHECK(circle.normal == Vec3::UnitZ());
    CHECK(run.said(MessageId::CirclesCreated));
    CHECK_FALSE(run.session.isActive());
    CHECK(run.edits == 1);
}

TEST_CASE("CIRCLE takes a point at the radius prompt as its distance in the plane",
          "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Circle);
    run.point({1.0, 1.0, 0.0});
    run.point({4.0, 5.0, 7.0});
    const auto& circle = run.only<CircleEntity>();
    CHECK(near(circle.radius, 5.0));
    CHECK(circle.center.z() == 0.0);
}

TEST_CASE("CIRCLE Diameter halves the value, typed or picked", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Circle);
    run.point(Vec3::Zero());
    run.text("d");
    CHECK(run.prompt() == PromptId::Diameter);
    CHECK(run.session.inputKind() == InputKind::Number);
    SECTION("typed")
    {
        run.text("6");
        CHECK(run.only<CircleEntity>().radius == 3.0);
    }
    SECTION("picked")
    {
        run.point({0.0, 8.0, 0.0});
        CHECK(near(run.only<CircleEntity>().radius, 4.0));
    }
}

TEST_CASE("CIRCLE 3P passes through three points, in their plane", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Circle);
    run.text("3p");
    CHECK(run.prompt() == PromptId::FirstCirclePoint);
    run.point({1.0, 0.0, 0.0});
    CHECK(run.prompt() == PromptId::SecondCirclePoint);
    CHECK(run.session.inputKind() == InputKind::PointFromPrevious);
    run.point({0.0, 1.0, 1.0});
    CHECK(run.prompt() == PromptId::ThirdCirclePoint);
    CHECK(run.session.referencePoint() == Vec3(0.0, 1.0, 1.0));
    run.point({-1.0, 0.0, 0.0});
    const auto& circle = run.only<CircleEntity>();
    for (const Vec3& p : {Vec3(1.0, 0.0, 0.0), Vec3(0.0, 1.0, 1.0), Vec3(-1.0, 0.0, 0.0)}) {
        CHECK(near((p - circle.center).norm(), circle.radius));
    }
    CHECK(circle.normal.z() > 0.0);
    CHECK(near(circle.normal, Vec3(0.0, -1.0, 1.0).normalized()));
    CHECK(run.edits == 1);
}

TEST_CASE("CIRCLE 2P is the circle of a diameter", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Circle);
    run.text("2P");
    CHECK(run.prompt() == PromptId::FirstDiameterPoint);
    run.point({0.0, 0.0, 0.0});
    CHECK(run.prompt() == PromptId::SecondDiameterPoint);
    run.text("@4,0");
    const auto& circle = run.only<CircleEntity>();
    CHECK(near(circle.center, Vec3(2.0, 0.0, 0.0)));
    CHECK(near(circle.radius, 2.0));
}

TEST_CASE("CIRCLE refuses a degenerate input and stays at the same prompt", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Circle);
    SECTION("a zero radius, then a good one")
    {
        run.point(Vec3::Zero());
        run.text("0");
        CHECK(run.said(MessageId::ZeroLength));
        CHECK(run.prompt() == PromptId::Radius);
        CHECK(run.drawing.entities().empty());
        run.text("-2");
        CHECK(run.prompt() == PromptId::Radius);
        run.text("2");
        CHECK(run.only<CircleEntity>().radius == 2.0);
        CHECK(run.edits == 1);
    }
    SECTION("three points on a line")
    {
        run.text("3P");
        run.point({0.0, 0.0, 0.0});
        run.point({1.0, 1.0, 0.0});
        run.point({2.0, 2.0, 0.0});
        CHECK(run.said(MessageId::Collinear));
        CHECK(run.prompt() == PromptId::ThirdCirclePoint);
        CHECK(run.drawing.entities().empty());
    }
    SECTION("a word that is not an option")
    {
        run.point(Vec3::Zero());
        run.text("3P");
        CHECK(run.said(MessageId::InvalidInput));
        CHECK(run.prompt() == PromptId::Radius);
    }
    SECTION("Esc leaves nothing")
    {
        run.point(Vec3::Zero());
        run.session.cancel();
        run.drain();
        CHECK_FALSE(run.session.isActive());
        CHECK(run.drawing.entities().empty());
        CHECK(run.edits == 0);
    }
}

TEST_CASE("CIRCLE previews the circle with the cursor as the next input", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Circle);
    CHECK(run.session.preview(Vec3(3.0, 4.0, 0.0)).ghosts.empty());
    run.point(Vec3::Zero());

    const auto preview = run.session.preview(Vec3(3.0, 4.0, 0.0));
    REQUIRE(preview.ghosts.size() == 1);
    const auto* circle = std::get_if<CircleEntity>(&preview.ghosts.front().shape);
    REQUIRE(circle != nullptr);
    CHECK(near(circle->radius, 5.0));
    CHECK(preview.rubberBand.value_or(std::pair{Vec3::Ones(), Vec3::Ones()}).first == Vec3::Zero());
    CHECK(run.session.preview(std::nullopt).ghosts.empty());
    // The cursor on the center makes no circle: nothing is shown.
    CHECK(run.session.preview(Vec3::Zero()).ghosts.empty());

    run.session.cancel();
    run.start(CommandName::Circle);
    run.text("3P");
    run.point({0.0, 0.0, 0.0});
    run.point({1.0, 0.0, 0.0});
    CHECK(run.session.preview(Vec3(2.0, 0.0, 0.0)).ghosts.empty());
    CHECK(run.session.preview(Vec3(0.5, 0.5, 0.0)).ghosts.size() == 1);
    CHECK(run.drawing.entities().empty());
}

TEST_CASE("ARC by three points", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Arc);
    CHECK(run.prompt() == PromptId::ArcStart);
    CHECK(run.options() == std::vector{OptionId::Center});
    run.point({1.0, 0.0, 0.0});
    CHECK(run.prompt() == PromptId::ArcSecond);
    CHECK(run.options() == std::vector{OptionId::Center, OptionId::End});
    run.point(Vec3(1.0, 1.0, 0.0).normalized());
    CHECK(run.prompt() == PromptId::ArcEnd);
    // Clockwise is kept counterclockwise, the ends swapped.
    const auto preview = run.session.preview(Vec3(0.0, -1.0, 0.0));
    CHECK(preview.ghosts.size() == 1);
    run.point({0.0, 1.0, 0.0});
    const auto& arc = run.only<ArcEntity>();
    CHECK(near(arc.center, Vec3::Zero()));
    CHECK(near(arc.radius, 1.0));
    CHECK(near(arc.startAngle, 0.0));
    CHECK(near(arc.endAngle, kPi / 2.0));
    CHECK(run.said(MessageId::ArcCreated));
    CHECK(run.edits == 1);
}

TEST_CASE("ARC start, center and end, angle or chord length", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Arc);
    run.point({2.0, 0.0, 0.0});
    run.text("c");
    CHECK(run.prompt() == PromptId::ArcCenter);
    run.point(Vec3::Zero());
    CHECK(run.prompt() == PromptId::ArcEnd);
    CHECK(run.options() == std::vector{OptionId::Angle, OptionId::Length});
    CHECK(run.session.referencePoint() == Vec3::Zero());

    SECTION("end")
    {
        run.point({0.0, -5.0, 0.0});
        const auto& arc = run.only<ArcEntity>();
        CHECK(near(arcPoint(arc, arc.startAngle), Vec3(2.0, 0.0, 0.0)));
        CHECK(near(sweepOf(arc), 1.5 * kPi));
    }
    SECTION("typed angle, clockwise when negative")
    {
        run.text("A");
        CHECK(run.prompt() == PromptId::IncludedAngle);
        CHECK(run.session.inputKind() == InputKind::Angle);
        run.text("-90");
        const auto& arc = run.only<ArcEntity>();
        CHECK(near(arcPoint(arc, arc.startAngle), Vec3(0.0, -2.0, 0.0)));
        CHECK(near(arcPoint(arc, arc.endAngle), Vec3(2.0, 0.0, 0.0)));
    }
    SECTION("picked angle: the arc ends on the ray of the point")
    {
        run.text("a");
        run.point({-3.0, 3.0, 0.0});
        const auto& arc = run.only<ArcEntity>();
        CHECK(near(sweepOf(arc), 0.75 * kPi));
        CHECK(near(arcPoint(arc, arc.endAngle), Vec3(-1.0, 1.0, 0.0) * std::numbers::sqrt2));
    }
    SECTION("chord length, the major arc when negative")
    {
        run.text("L");
        CHECK(run.prompt() == PromptId::ChordLength);
        CHECK(run.session.inputKind() == InputKind::Number);
        CHECK(run.session.referencePoint() == Vec3(2.0, 0.0, 0.0));
        run.text("-4");
        const auto& arc = run.only<ArcEntity>();
        CHECK(near(sweepOf(arc), kPi));
    }
    SECTION("a chord longer than the diameter is refused")
    {
        run.text("L");
        run.text("5");
        CHECK(run.said(MessageId::BadRatio));
        CHECK(run.prompt() == PromptId::ChordLength);
        run.point({2.0, 2.0, 0.0}); // a chord of 2: a sixth of the turn
        CHECK(near(sweepOf(run.only<ArcEntity>()), kPi / 3.0));
    }
}

TEST_CASE("ARC center, start and end", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Arc);
    run.text("C");
    CHECK(run.prompt() == PromptId::ArcCenter);
    CHECK(run.session.inputKind() == InputKind::Point);
    run.point({1.0, 1.0, 0.0});
    CHECK(run.prompt() == PromptId::ArcStart);
    CHECK(run.options().empty());
    run.point({2.0, 1.0, 0.0});
    CHECK(run.prompt() == PromptId::ArcEnd);
    run.point({1.0, 3.0, 0.0});
    const auto& arc = run.only<ArcEntity>();
    CHECK(near(arc.center, Vec3(1.0, 1.0, 0.0)));
    CHECK(near(arc.radius, 1.0));
    CHECK(near(sweepOf(arc), kPi / 2.0));
}

TEST_CASE("ARC start, end, then center, angle, direction or radius", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Arc);
    run.point({0.0, 0.0, 0.0});
    run.text("E");
    CHECK(run.prompt() == PromptId::ArcEnd);
    run.point({2.0, 0.0, 0.0});
    CHECK(run.prompt() == PromptId::ArcCenter);
    CHECK(run.options() == std::vector{OptionId::Angle, OptionId::Direction, OptionId::Radius});

    SECTION("center")
    {
        run.point({1.0, 0.0, 0.0});
        const auto& arc = run.only<ArcEntity>();
        CHECK(near(arc.center, Vec3(1.0, 0.0, 0.0)));
        CHECK(near(sweepOf(arc), kPi));
        CHECK(near(arcPoint(arc, arc.startAngle), Vec3::Zero()));
    }
    SECTION("angle")
    {
        run.text("A");
        CHECK(run.prompt() == PromptId::IncludedAngle);
        run.text("90");
        const auto& arc = run.only<ArcEntity>();
        CHECK(near(arc.center, Vec3(1.0, 1.0, 0.0)));
        CHECK(near(sweepOf(arc), kPi / 2.0));
    }
    SECTION("direction, typed and picked")
    {
        run.text("d");
        CHECK(run.prompt() == PromptId::TangentDirection);
        CHECK(run.session.inputKind() == InputKind::Angle);
        CHECK(run.session.referencePoint() == Vec3::Zero());
        const bool typed = GENERATE(true, false);
        if (typed) {
            run.text("90");
        } else {
            run.point({0.0, 7.0, 0.0});
        }
        // Up from the start, to the end on the right: clockwise, the half
        // circle about (1, 0).
        const auto& arc = run.only<ArcEntity>();
        CHECK(near(arc.center, Vec3(1.0, 0.0, 0.0)));
        CHECK(near(arcPoint(arc, arc.startAngle), Vec3(2.0, 0.0, 0.0)));
    }
    SECTION("radius, the major arc when negative")
    {
        run.text("R");
        CHECK(run.prompt() == PromptId::ArcRadius);
        CHECK(run.session.inputKind() == InputKind::Number);
        run.text("-1.4142135623730951");
        const auto& arc = run.only<ArcEntity>();
        CHECK(near(arc.center, Vec3(1.0, -1.0, 0.0), 1e4));
        CHECK(near(sweepOf(arc), 1.5 * kPi, 1e4));
    }
    SECTION("a radius below half the chord is refused")
    {
        run.text("R");
        run.text("0.5");
        CHECK(run.said(MessageId::BadRatio));
        CHECK(run.prompt() == PromptId::ArcRadius);
        CHECK(run.drawing.entities().empty());
    }
    SECTION("the preview follows the cursor as the center")
    {
        const auto preview = run.session.preview(Vec3(1.0, -3.0, 0.0));
        REQUIRE(preview.ghosts.size() == 1);
        const auto* arc = std::get_if<ArcEntity>(&preview.ghosts.front().shape);
        REQUIRE(arc != nullptr);
        CHECK(near(arc->center, Vec3(1.0, -3.0, 0.0)));
        CHECK(run.drawing.entities().empty());
    }
}

TEST_CASE("ARC refuses coincident points and stays", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Arc);
    run.point({1.0, 1.0, 0.0});
    run.point({2.0, 2.0, 0.0});
    run.point({3.0, 3.0, 0.0});
    CHECK(run.said(MessageId::Collinear));
    CHECK(run.prompt() == PromptId::ArcEnd);
    run.point({1.0, 1.0, 0.0});
    CHECK(run.said(MessageId::Coincident));
    run.point({3.0, 1.0, 0.0});
    CHECK(std::holds_alternative<ArcEntity>(run.drawing.entities().front().shape));
    CHECK(run.edits == 1);
}

TEST_CASE("A number at a point prompt is still a direct distance", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Arc);
    run.point({1.0, 0.0, 0.0});
    run.session.feedText("2", Vec3::UnitY());
    run.drain();
    CHECK(run.prompt() == PromptId::ArcEnd);
    CHECK(run.session.referencePoint() == Vec3(1.0, 2.0, 0.0));
}

TEST_CASE("Each CIRCLE and ARC is one undo step", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Circle);
    run.point(Vec3::Zero());
    run.text("1");
    run.start(CommandName::Arc);
    run.point({0.0, 0.0, 0.0});
    run.point({1.0, 1.0, 0.0});
    run.point({2.0, 0.0, 0.0});
    CHECK(run.drawing.entities().size() == 2);
    CHECK(run.edits == 2);
    // Enter repeats ARC.
    run.text("");
    CHECK(run.session.activeCommand() == CommandName::Arc);
}

// Feature 016, T18 (design §5.5; REQ-016-06, 09, 11, 12, 14): ELLIPSE,
// RECTANG and POLYGON.

namespace {

using fem::geom::Color;
using fem::geom::EllipseEntity;
using fem::geom::EntityId;
using fem::geom::Layer;
using fem::geom::LayerId;
using fem::geom::PolylineEntity;

Vec3 ellipsePoint(const EllipseEntity& e, double t)
{
    const Vec3 x = e.majorAxis.normalized();
    const Vec3 y = e.normal.normalized().cross(x);
    const double a = e.majorAxis.norm();
    return e.center + a * std::cos(t) * x + e.ratio * a * std::sin(t) * y;
}

} // namespace

TEST_CASE("ELLIPSE by the ends of an axis and the other half", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Ellipse);
    CHECK(run.prompt() == PromptId::AxisEnd);
    CHECK(run.options() == std::vector{OptionId::Arc, OptionId::Center});
    run.point({0.0, 0.0, 1.0});
    CHECK(run.prompt() == PromptId::OtherAxisEnd);
    run.point({6.0, 0.0, 1.0});
    CHECK(run.prompt() == PromptId::OtherHalfAxis);
    CHECK(run.session.inputKind() == InputKind::Number);
    CHECK(run.session.referencePoint() == Vec3(3.0, 0.0, 1.0));

    SECTION("typed, shorter: the axis drawn is the major one")
    {
        run.text("1.5");
        const auto& e = run.only<EllipseEntity>();
        CHECK(e.center == Vec3(3.0, 0.0, 1.0));
        CHECK(near(e.majorAxis, Vec3(3.0, 0.0, 0.0)));
        CHECK(e.ratio == 0.5);
        CHECK(e.startParameter == 0.0);
        CHECK(e.endParameter == 2.0 * kPi);
        CHECK(run.said(MessageId::EllipseCreated));
        CHECK(run.edits == 1);
    }
    SECTION("picked, longer: the axes swap")
    {
        run.point({3.0, 4.0, 1.0});
        const auto& e = run.only<EllipseEntity>();
        CHECK(near(e.majorAxis.norm(), 4.0));
        CHECK(near(e.ratio, 0.75));
    }
    SECTION("the preview, and a zero half refused")
    {
        CHECK(run.session.preview(Vec3(3.0, 2.0, 1.0)).ghosts.size() == 1);
        CHECK(run.session.preview(Vec3(3.0, 0.0, 1.0)).ghosts.empty());
        run.text("0");
        CHECK(run.said(MessageId::ZeroLength));
        CHECK(run.prompt() == PromptId::OtherHalfAxis);
        CHECK(run.drawing.entities().empty());
    }
}

TEST_CASE("ELLIPSE Center takes the center, one axis end and the other half",
          "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Ellipse);
    run.text("C");
    CHECK(run.prompt() == PromptId::CenterPoint);
    run.point({1.0, 1.0, 0.0});
    CHECK(run.prompt() == PromptId::AxisEnd);
    CHECK(run.session.referencePoint() == Vec3(1.0, 1.0, 0.0));
    run.point({1.0, 5.0, 0.0});
    CHECK(run.session.referencePoint() == Vec3(1.0, 1.0, 0.0));
    run.text("2");
    const auto& e = run.only<EllipseEntity>();
    CHECK(e.center == Vec3(1.0, 1.0, 0.0));
    CHECK(near(e.majorAxis, Vec3(0.0, 4.0, 0.0)));
    CHECK(e.ratio == 0.5);
}

TEST_CASE("ELLIPSE Arc asks the angles from the major axis after the ellipse",
          "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Ellipse);
    run.text("a");
    CHECK(run.prompt() == PromptId::AxisEnd);
    CHECK(run.options() == std::vector{OptionId::Center});
    run.point({-4.0, 0.0, 0.0});
    run.point({4.0, 0.0, 0.0});
    run.text("2");
    CHECK(run.prompt() == PromptId::StartAngle);
    CHECK(run.session.inputKind() == InputKind::Angle);
    CHECK(run.drawing.entities().empty());
    // The whole ellipse is shown while the start is asked.
    CHECK(run.session.preview(Vec3(1.0, 1.0, 0.0)).ghosts.size() == 1);
    run.text("0");
    CHECK(run.prompt() == PromptId::EndAngle);

    SECTION("typed end")
    {
        run.text("90");
        const auto& e = run.only<EllipseEntity>();
        CHECK(near(ellipsePoint(e, e.startParameter), Vec3(4.0, 0.0, 0.0)));
        CHECK(near(ellipsePoint(e, e.endParameter), Vec3(0.0, 2.0, 0.0)));
        CHECK(run.said(MessageId::EllipseCreated));
        CHECK(run.edits == 1);
    }
    SECTION("picked end: on the ray of the point")
    {
        run.point({-1.0, 1.0, 0.0});
        const auto& e = run.only<EllipseEntity>();
        const Vec3 end = ellipsePoint(e, e.endParameter);
        CHECK(near(end.x(), -end.y(), 10.0));
        CHECK(end.x() < 0.0);
    }
    SECTION("an end on the start is refused")
    {
        run.text("360");
        CHECK(run.said(MessageId::BadAngle));
        CHECK(run.prompt() == PromptId::EndAngle);
        CHECK(run.drawing.entities().empty());
    }
}

TEST_CASE("RECTANG by two corners", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Rectang);
    CHECK(run.prompt() == PromptId::FirstCorner);
    CHECK(run.session.inputKind() == InputKind::Point);
    run.point({1.0, 1.0, 2.0});
    CHECK(run.prompt() == PromptId::OtherCorner);
    CHECK(run.session.inputKind() == InputKind::PointFromPrevious);
    CHECK(run.session.preview(Vec3(3.0, 4.0, 2.0)).ghosts.size() == 1);
    CHECK(run.session.preview(Vec3(1.0, 4.0, 2.0)).ghosts.empty());

    run.text("@3,-2");
    const auto& rect = run.only<PolylineEntity>();
    CHECK(rect.closed);
    REQUIRE(rect.vertices.size() == 4);
    CHECK(rect.vertices[0] == Vec3(1.0, 1.0, 2.0));
    CHECK(rect.vertices[2] == Vec3(4.0, -1.0, 2.0));
    CHECK(run.said(MessageId::RectangleCreated));
    CHECK(run.edits == 1);
}

TEST_CASE("RECTANG refuses a flat rectangle and stays", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Rectang);
    run.point({1.0, 1.0, 0.0});
    run.point({5.0, 1.0, 0.0});
    CHECK(run.said(MessageId::ZeroLength));
    CHECK(run.prompt() == PromptId::OtherCorner);
    CHECK(run.drawing.entities().empty());
}

TEST_CASE("POLYGON by the center, inscribed or circumscribed", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Polygon);
    CHECK(run.prompt() == PromptId::SideCount);
    CHECK(run.session.inputKind() == InputKind::Number);
    CHECK_FALSE(run.session.wantsPoint());
    run.text("6");
    CHECK(run.prompt() == PromptId::PolygonCenter);
    CHECK(run.options() == std::vector{OptionId::Edge});
    run.point({10.0, 0.0, 0.0});
    CHECK(run.prompt() == PromptId::PolygonRadius);
    CHECK(run.options() == std::vector{OptionId::Inscribed, OptionId::Circumscribed});
    CHECK(run.session.inputKind() == InputKind::Number);

    SECTION("inscribed by a point: the first vertex")
    {
        run.point({12.0, 0.0, 0.0});
        const auto& p = run.only<PolylineEntity>();
        REQUIRE(p.vertices.size() == 6);
        CHECK(p.closed);
        CHECK(p.vertices[0] == Vec3(12.0, 0.0, 0.0));
        CHECK(run.said(MessageId::PolygonCreated));
        CHECK(run.edits == 1);
    }
    SECTION("circumscribed by a point: the middle of the first side")
    {
        run.text("c");
        CHECK(run.prompt() == PromptId::PolygonRadius);
        run.point({12.0, 0.0, 0.0});
        const auto& p = run.only<PolylineEntity>();
        CHECK(near((p.vertices[0] + p.vertices[1]) / 2.0, Vec3(12.0, 0.0, 0.0), 10.0));
    }
    SECTION("a typed radius: the bottom side horizontal")
    {
        const bool circumscribed = GENERATE(false, true);
        if (circumscribed) {
            run.text("C");
        }
        run.text("2");
        const auto& p = run.only<PolylineEntity>();
        const auto lowest = std::ranges::min(p.vertices, {}, [](const Vec3& v) { return v.y(); });
        const auto count = std::ranges::count_if(
            p.vertices, [&](const Vec3& v) { return std::abs(v.y() - lowest.y()) < 1e-12; });
        CHECK(count == 2);
        const double expected = circumscribed ? 2.0 : 2.0 * std::cos(kPi / 6.0);
        CHECK(near(lowest.y(), -expected, 10.0));
    }
    SECTION("the preview follows the cursor")
    {
        CHECK(run.session.preview(Vec3(11.0, 1.0, 0.0)).ghosts.size() == 1);
        CHECK(run.session.preview(Vec3(10.0, 0.0, 0.0)).ghosts.empty());
    }
}

TEST_CASE("POLYGON Edge builds it on the left of the edge", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Polygon);
    run.text("4");
    run.text("E");
    CHECK(run.prompt() == PromptId::EdgeStart);
    run.point({0.0, 0.0, 0.0});
    CHECK(run.prompt() == PromptId::EdgeEnd);
    CHECK(run.session.referencePoint() == Vec3::Zero());
    run.point({2.0, 0.0, 0.0});
    const auto& p = run.only<PolylineEntity>();
    REQUIRE(p.vertices.size() == 4);
    CHECK(near(p.vertices[2], Vec3(2.0, 2.0, 0.0)));
}

TEST_CASE("POLYGON refuses a side count out of 3 to 1024 or not whole", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Polygon);
    for (const std::string_view bad : {"2", "1025", "4.5", "-6"}) {
        INFO(bad);
        run.messages.clear();
        run.text(bad);
        CHECK(run.said(MessageId::BadSides));
        CHECK(run.prompt() == PromptId::SideCount);
    }
    run.text("1024");
    CHECK(run.prompt() == PromptId::PolygonCenter);
}

// Feature 016, T19 (design §5.5; REQ-016-06, 10, 14): SPLINE.

namespace {

using fem::geom::SplineEntity;

void feed(Run& run, const std::vector<Vec3>& points)
{
    for (const Vec3& p : points) {
        run.point(p);
    }
}

const std::vector<Vec3> kFour{{0.0, 0.0, 0.0}, {1.0, 2.0, 0.0}, {3.0, 2.0, 0.0}, {4.0, 0.0, 0.0}};

} // namespace

TEST_CASE("SPLINE through points, ended by Enter", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Spline);
    CHECK(run.prompt() == PromptId::FirstFitPoint);
    CHECK(run.options() == std::vector{OptionId::Method});
    feed(run, {kFour[0], kFour[1]});
    CHECK(run.prompt() == PromptId::NextFitPoint);
    CHECK(run.options() == std::vector{OptionId::Undo});
    CHECK(run.session.inputKind() == InputKind::PointFromPrevious);
    feed(run, {kFour[2], kFour[3]});
    CHECK(run.options() == std::vector{OptionId::Undo, OptionId::Close});
    CHECK(run.drawing.entities().empty());

    run.text("");
    const auto& spline = run.only<SplineEntity>();
    CHECK(spline.degree == 3);
    CHECK_FALSE(spline.closed);
    CHECK(spline.fitPoints == kFour);
    CHECK(run.said(MessageId::SplineCreated));
    CHECK_FALSE(run.session.isActive());
    CHECK(run.edits == 1);
}

TEST_CASE("SPLINE Close makes the periodic spline through the points", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Spline);
    feed(run, {kFour[0], kFour[1], kFour[2]});
    run.text("c");
    const auto& spline = run.only<SplineEntity>();
    CHECK(spline.closed);
    CHECK(spline.fitPoints.size() == 3);
    CHECK(run.edits == 1);
}

TEST_CASE("SPLINE Undo takes the last point back", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Spline);
    feed(run, {kFour[0], kFour[1], {9.0, 9.0, 0.0}});
    run.text("U");
    CHECK(run.session.referencePoint() == kFour[1]);
    feed(run, {kFour[2], kFour[3]});
    run.text("");
    CHECK(run.only<SplineEntity>().fitPoints == kFour);

    Run back;
    back.start(CommandName::Spline);
    back.point(kFour[0]);
    back.text("u");
    CHECK(back.prompt() == PromptId::FirstFitPoint);
}

TEST_CASE("SPLINE CV with the degree", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Spline);
    run.text("M");
    CHECK(run.prompt() == PromptId::SplineMethod);
    CHECK(run.options() == std::vector{OptionId::Fit, OptionId::ControlVertices});
    CHECK(run.session.inputKind() == InputKind::Text);
    CHECK_FALSE(run.session.wantsPoint());
    run.text("cv");
    CHECK(run.prompt() == PromptId::FirstControlPoint);
    CHECK(run.options() == std::vector{OptionId::Method, OptionId::Degree});

    SECTION("degree 2, open")
    {
        run.text("D");
        CHECK(run.prompt() == PromptId::SplineDegree);
        CHECK(run.session.inputKind() == InputKind::Number);
        run.text("2");
        CHECK(run.prompt() == PromptId::FirstControlPoint);
        feed(run, {kFour[0], kFour[1]});
        CHECK(run.options() == std::vector{OptionId::Undo});
        run.point(kFour[2]);
        CHECK(run.options() == std::vector{OptionId::Undo, OptionId::Close});
        run.text("");
        const auto& spline = run.only<SplineEntity>();
        CHECK(spline.degree == 2);
        CHECK_FALSE(spline.closed);
        CHECK(spline.controlPoints == std::vector<Vec3>{kFour[0], kFour[1], kFour[2]});
        CHECK(spline.fitPoints.empty());
    }
    SECTION("the default degree 3, closed")
    {
        feed(run, kFour);
        run.text("C");
        const auto& spline = run.only<SplineEntity>();
        CHECK(spline.degree == 3);
        CHECK(spline.closed);
        CHECK(spline.controlPoints.size() == kFour.size() + 3);
    }
    SECTION("a degree out of 1 to 5 or not whole is refused")
    {
        run.text("D");
        for (const std::string_view bad : {"0", "6", "2.5"}) {
            INFO(bad);
            run.messages.clear();
            run.text(bad);
            CHECK(run.said(MessageId::InvalidInput));
            CHECK(run.prompt() == PromptId::SplineDegree);
        }
        run.text("5");
        CHECK(run.prompt() == PromptId::FirstControlPoint);
    }
    SECTION("back to Fit")
    {
        run.text("m");
        run.text("F");
        CHECK(run.prompt() == PromptId::FirstFitPoint);
    }
}

TEST_CASE("SPLINE refuses too few points and coincident ones, and stays", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Spline);
    run.point(kFour[0]);
    run.text("");
    CHECK(run.said(MessageId::TooFewPoints));
    CHECK(run.prompt() == PromptId::NextFitPoint);
    CHECK(run.session.isActive());

    run.point(kFour[0] + Vec3(0.0, 0.0, 3.0)); // the same point on the plane
    CHECK(run.said(MessageId::Coincident));
    CHECK(run.session.referencePoint() == kFour[0]);

    run.point(kFour[1]);
    run.text("C"); // two points cannot close
    CHECK(run.said(MessageId::TooFewPoints));
    CHECK(run.session.isActive());
    CHECK(run.drawing.entities().empty());

    // Enter without points only ends the command.
    Run empty;
    empty.start(CommandName::Spline);
    empty.text("");
    CHECK_FALSE(empty.session.isActive());
    CHECK(empty.drawing.entities().empty());
    CHECK(empty.edits == 0);
}

TEST_CASE("SPLINE previews the spline with the cursor as the next point", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Spline);
    CHECK(run.session.preview(Vec3(1.0, 1.0, 0.0)).ghosts.empty());
    run.point(kFour[0]);
    auto preview = run.session.preview(kFour[1]);
    REQUIRE(preview.ghosts.size() == 1);
    CHECK(std::holds_alternative<SplineEntity>(preview.ghosts.front().shape));
    // The cursor on the last point: nothing to show.
    CHECK(run.session.preview(kFour[0]).ghosts.empty());

    Run cv;
    cv.start(CommandName::Spline);
    cv.text("M");
    cv.text("CV");
    cv.point(kFour[0]);
    // Two control points are too few for degree 3: only the control polygon.
    preview = cv.session.preview(kFour[1]);
    REQUIRE(preview.ghosts.size() == 1);
    CHECK(std::holds_alternative<PolylineEntity>(preview.ghosts.front().shape));
    feed(cv, {kFour[1], kFour[2]});
    CHECK(cv.session.preview(kFour[3]).ghosts.size() == 2);
    CHECK(cv.drawing.entities().empty());
}

// T20 (REQ-016-04, 13, 14): the PLINE arc mode.

TEST_CASE("PLINE arc mode: an arc tangent to the line before it", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Pline);
    run.point({0.0, 0.0, 0.0});
    CHECK(run.prompt() == PromptId::NextPoint);
    CHECK(run.options() == std::vector{OptionId::Arc, OptionId::Undo});
    run.point({2.0, 0.0, 0.0});
    run.text("A");
    CHECK(run.prompt() == PromptId::ArcSegmentEnd);
    CHECK(run.options() ==
          std::vector{OptionId::Line, OptionId::SecondPoint, OptionId::Undo, OptionId::Close});
    CHECK(run.session.inputKind() == InputKind::PointFromPrevious);

    run.point({4.0, 2.0, 0.0}); // a quarter turn left, center (2, 2)
    // The next arc goes on tangent: another quarter turn, center (2, 2).
    run.point({2.0, 4.0, 0.0});
    run.text("L");
    CHECK(run.prompt() == PromptId::NextPoint);
    run.point({0.0, 4.0, 0.0});
    run.text("");

    const auto& polyline = run.only<PolylineEntity>();
    REQUIRE(polyline.vertices.size() == 5);
    REQUIRE(polyline.bulges.size() == 4);
    const double quarter = std::tan(kPi / 8.0);
    CHECK(polyline.bulges[0] == 0.0);
    CHECK(near(polyline.bulges[1], quarter));
    CHECK(near(polyline.bulges[2], quarter));
    CHECK(polyline.bulges[3] == 0.0);
    CHECK_FALSE(polyline.closed);
    CHECK(polyline.normal == Vec3::UnitZ());
    CHECK(run.said(MessageId::PolylineCreated));
    CHECK(run.edits == 1);
}

TEST_CASE("PLINE arc mode: the first arc asks its direction", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Pline);
    run.point({0.0, 0.0, 0.0});
    run.text("ARC");
    CHECK(run.prompt() == PromptId::TangentDirection);
    CHECK(run.options() == std::vector{OptionId::Line, OptionId::SecondPoint, OptionId::Undo});
    CHECK(run.session.inputKind() == InputKind::Angle);
    CHECK(run.session.referencePoint() == Vec3(0.0, 0.0, 0.0));

    SECTION("typed in degrees")
    {
        run.text("90");
        CHECK(run.prompt() == PromptId::ArcSegmentEnd);
        run.point({2.0, 0.0, 0.0}); // up, then a half turn clockwise
        run.text("");
        CHECK(near(run.only<PolylineEntity>().bulges.at(0), -1.0));
    }
    SECTION("from a point")
    {
        run.point({0.0, -5.0, 0.0}); // down: a half turn counterclockwise
        run.point({2.0, 0.0, 0.0});
        run.text("");
        CHECK(near(run.only<PolylineEntity>().bulges.at(0), 1.0));
    }
    SECTION("a point on the start gives no direction")
    {
        run.point({0.0, 0.0, 4.0});
        CHECK(run.said(MessageId::ZeroLength));
        CHECK(run.prompt() == PromptId::TangentDirection);
    }
    SECTION("Undo takes the first point back")
    {
        run.text("U");
        CHECK(run.prompt() == PromptId::FirstPoint);
        run.point({1.0, 0.0, 0.0});
        CHECK(run.prompt() == PromptId::NextPoint); // back in line mode
    }
}

TEST_CASE("PLINE arc mode: Second pt draws the arc through a point", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Pline);
    run.point({0.0, 0.0, 0.0});
    run.text("A");
    run.text("S"); // no direction needed
    CHECK(run.prompt() == PromptId::ArcSegmentSecond);
    CHECK(run.options().empty());
    run.point({1.0, -1.0, 0.0});
    CHECK(run.prompt() == PromptId::ArcSegmentThird);
    CHECK(run.session.referencePoint() == Vec3(1.0, -1.0, 0.0));

    SECTION("then its end")
    {
        run.point({2.0, 0.0, 0.0});
        CHECK(run.prompt() == PromptId::ArcSegmentEnd); // the next arc is tangent
        run.point({4.0, 0.0, 0.0});                     // a half turn clockwise
        run.text("");
        const auto& polyline = run.only<PolylineEntity>();
        REQUIRE(polyline.bulges.size() == 2);
        CHECK(near(polyline.bulges[0], 1.0));
        CHECK(near(polyline.bulges[1], -1.0));
    }
    SECTION("an end in line with it is refused")
    {
        run.point({2.0, -2.0, 0.0});
        CHECK(run.said(MessageId::Collinear));
        CHECK(run.prompt() == PromptId::ArcSegmentThird);
    }
    SECTION("Undo drops the second point only")
    {
        run.text("U");
        CHECK(run.prompt() == PromptId::TangentDirection);
        CHECK(run.session.referencePoint() == Vec3(0.0, 0.0, 0.0));
    }
    SECTION("Close waits for the end")
    {
        run.text("C");
        CHECK(run.said(MessageId::InvalidInput));
        CHECK(run.prompt() == PromptId::ArcSegmentThird);
    }
}

TEST_CASE("PLINE arc mode: Undo, refusals and Close", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Pline);
    run.point({0.0, 0.0, 0.0});
    run.point({2.0, 0.0, 0.0});
    run.text("A");
    run.point({4.0, 2.0, 0.0});

    SECTION("Undo takes the arc back and stays in arc mode")
    {
        run.text("U");
        CHECK(run.prompt() == PromptId::ArcSegmentEnd);
        CHECK(run.session.referencePoint() == Vec3(2.0, 0.0, 0.0));
        run.text("U");
        // One point left: the first arc needs its direction again.
        CHECK(run.prompt() == PromptId::TangentDirection);
        run.text("0");
        run.point({2.0, 2.0, 0.0});
        run.text("");
        CHECK(near(run.only<PolylineEntity>().bulges.at(0), std::tan(kPi / 8.0)));
    }
    SECTION("an end straight back along the tangent is refused")
    {
        run.point({4.0, 0.0, 0.0});
        CHECK(run.said(MessageId::Collinear));
        CHECK(run.session.referencePoint() == Vec3(4.0, 2.0, 0.0));
    }
    SECTION("an end off the plane is refused")
    {
        run.point({4.0, 5.0, 1.0});
        CHECK(run.said(MessageId::OutOfPlane));
        CHECK(run.session.referencePoint() == Vec3(4.0, 2.0, 0.0));
    }
    SECTION("Close ends with an arc tangent back to the start")
    {
        run.text("C");
        const auto& polyline = run.only<PolylineEntity>();
        CHECK(polyline.closed);
        REQUIRE(polyline.vertices.size() == 3);
        REQUIRE(polyline.bulges.size() == 3);
        // From (4, 2) going up, around to (0, 0): theta from the tangent
        // to the chord (-4, -2) is pi - atan(2).
        CHECK(near(polyline.bulges[2], std::tan((kPi - std::atan(2.0)) / 2.0), 8.0));
        CHECK_FALSE(run.session.isActive());
        CHECK(run.edits == 1);
    }
}

TEST_CASE("PLINE: Close in arc mode needs two points, in line mode three", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Pline);
    run.point({0.0, 0.0, 0.0});
    run.point({2.0, 0.0, 0.0});
    CHECK(run.options() == std::vector{OptionId::Arc, OptionId::Undo});
    run.text("C");
    CHECK(run.said(MessageId::NeedTwoSegments));
    CHECK(run.session.isActive());

    run.text("U");
    run.text("A");
    run.text("90");
    run.point({2.0, 0.0, 0.0}); // a half turn clockwise
    CHECK(run.options().back() == OptionId::Close);
    run.text("C"); // and another one back to the start: a circle
    const auto& polyline = run.only<PolylineEntity>();
    CHECK(polyline.closed);
    REQUIRE(polyline.bulges.size() == 2);
    CHECK(near(polyline.bulges[0], -1.0));
    CHECK(near(polyline.bulges[1], -1.0));
}

TEST_CASE("PLINE: straight pieces only keep the polyline of feature 005", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Pline);
    run.point({0.0, 0.0, 0.0});
    run.point({1.0, 0.0, 0.0});
    run.text("A");
    run.text("L"); // into arc mode and back, without an arc
    run.point({1.0, 1.0, 0.0});
    run.text("C");
    const auto& polyline = run.only<PolylineEntity>();
    CHECK(polyline.closed);
    CHECK(polyline.vertices.size() == 3);
    CHECK(polyline.bulges.empty());
}

TEST_CASE("PLINE arc mode previews the arc in place of the rubber band", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Pline);
    run.point({0.0, 0.0, 0.0});
    run.point({2.0, 0.0, 0.0});
    auto preview = run.session.preview(Vec3(3.0, 1.0, 0.0));
    CHECK(preview.rubberBand.has_value()); // line mode: the rubber band

    run.text("A");
    preview = run.session.preview(Vec3(4.0, 2.0, 0.0));
    CHECK_FALSE(preview.rubberBand.has_value());
    REQUIRE(preview.ghosts.size() == 1);
    const auto* ghost = std::get_if<PolylineEntity>(&preview.ghosts.front().shape);
    REQUIRE(ghost != nullptr);
    REQUIRE(ghost->bulges.size() == 2);
    CHECK(near(ghost->bulges[1], std::tan(kPi / 8.0)));

    // No arc to a cursor straight back: the rubber band stays.
    preview = run.session.preview(Vec3(1.0, 0.0, 0.0));
    CHECK(preview.rubberBand.has_value());
    CHECK(run.drawing.entities().empty());
}

// T21 (REQ-016-22, 25, 29): the layers in the commands.

namespace {

constexpr Color kRed{.r = 255, .g = 0, .b = 0};

// Adds the layer `name` to the drawing and returns its id.
LayerId addLayer(Drawing& drawing, const char* name)
{
    const auto edit = fem::geom::addLayer(drawing, name, Color{});
    REQUIRE(edit.has_value());
    drawing.apply(*edit);
    return edit->layersAdded.front().id;
}

void makeCurrent(Drawing& drawing, LayerId id)
{
    const auto edit = fem::geom::setCurrentLayer(drawing, id);
    REQUIRE(edit.has_value());
    drawing.apply(*edit);
}

// Locks or hides a layer that is not current.
void setLayer(Drawing& drawing, LayerId id, bool visible, bool locked)
{
    Layer changed = *drawing.findLayer(id);
    changed.visible = visible;
    changed.locked = locked;
    const auto edit = fem::geom::changeLayer(drawing, changed);
    REQUIRE(edit.has_value());
    drawing.apply(*edit);
}

// One entity of each kind the commands make: a circle, an arc, an ellipse,
// a spline and a polyline with an arc.
void drawEveryShape(Run& run)
{
    run.start(CommandName::Circle);
    run.point({0.0, 0.0, 0.0});
    run.text("1");
    run.start(CommandName::Arc);
    run.point({2.0, 0.0, 0.0});
    run.point({3.0, 1.0, 0.0});
    run.point({4.0, 0.0, 0.0});
    run.start(CommandName::Ellipse);
    run.point({0.0, 5.0, 0.0});
    run.point({4.0, 5.0, 0.0});
    run.text("1");
    run.start(CommandName::Spline);
    for (const Vec3& p : {Vec3(0, 10, 0), Vec3(1, 11, 0), Vec3(2, 10, 0), Vec3(3, 12, 0)}) {
        run.point(p);
    }
    run.text("");
    run.start(CommandName::Pline);
    run.point({0.0, -5.0, 0.0});
    run.point({2.0, -5.0, 0.0});
    run.text("A");
    run.point({4.0, -3.0, 0.0});
    run.text("");
    REQUIRE(run.drawing.entities().size() == 5);
}

// The same kind of shape through the same points.
bool sameShape(const Entity& a, const Entity& b)
{
    if (a.shape.index() != b.shape.index()) {
        return false;
    }
    const auto pa = fem::geom::verticesOf(a);
    const auto pb = fem::geom::verticesOf(b);
    return std::ranges::equal(pa, pb,
                              [](const Vec3& p, const Vec3& q) { return near(p, q, 10.0); });
}

Vec3 positionOf(const Drawing& drawing, EntityId id)
{
    return std::get<fem::geom::PointEntity>(drawing.find(id)->shape).position;
}

std::vector<EntityId> idsOf(const Drawing& drawing)
{
    std::vector<EntityId> ids;
    for (const Entity& entity : drawing.entities()) {
        ids.push_back(entity.id);
    }
    return ids;
}

} // namespace

TEST_CASE("the commands put the new entities on the current layer", "[geom][draw_commands]")
{
    Run run;
    const LayerId walls = addLayer(run.drawing, "walls");
    makeCurrent(run.drawing, walls);
    drawEveryShape(run);
    run.start(CommandName::Point);
    run.point({9.0, 9.0, 0.0});
    run.start(CommandName::Line);
    run.point({0.0, 0.0, 0.0});
    run.point({1.0, 0.0, 0.0});
    run.start(CommandName::Rectang);
    run.point({5.0, 5.0, 0.0});
    run.point({6.0, 6.0, 0.0});
    run.start(CommandName::Polygon);
    run.text("5");
    run.point({8.0, 0.0, 0.0});
    run.text("1");
    run.session.cancel();
    run.drain();

    REQUIRE(run.drawing.entities().size() == 9);
    for (const Entity& entity : run.drawing.entities()) {
        CHECK(entity.layer == walls);
        CHECK_FALSE(entity.color.has_value());
    }
}

TEST_CASE("MOVE, COPY and ERASE take every shape, with its layer and color",
          "[geom][draw_commands]")
{
    Run run;
    const LayerId walls = addLayer(run.drawing, "walls");
    makeCurrent(run.drawing, walls);
    drawEveryShape(run);
    makeCurrent(run.drawing, LayerId{});
    const std::vector<EntityId> ids = idsOf(run.drawing);
    run.drawing.apply(fem::geom::assignColor(run.drawing, ids, kRed));
    const std::vector<Entity> before(run.drawing.entities().begin(), run.drawing.entities().end());
    const Vec3 by(1.0, 2.0, 0.0);

    SECTION("MOVE keeps the ids, the layer and the color")
    {
        run.session.start(CommandName::Move, ids);
        run.drain();
        run.point({0.0, 0.0, 0.0});
        CHECK(run.session.preview(by).ghosts.size() == ids.size());
        run.point(by);
        REQUIRE(run.drawing.entities().size() == before.size());
        for (const Entity& old : before) {
            const Entity* moved = run.drawing.find(old.id);
            REQUIRE(moved != nullptr);
            CHECK(sameShape(*moved, fem::geom::translated(old, by, old.id)));
            CHECK(moved->layer == walls);
            CHECK(moved->color == kRed);
        }
        CHECK(run.said(MessageId::EntitiesMoved));
    }
    SECTION("COPY puts the copies on the layer of the originals")
    {
        run.session.start(CommandName::Copy, ids);
        run.drain();
        run.point({0.0, 0.0, 0.0});
        run.point(by);
        run.text("");
        REQUIRE(run.drawing.entities().size() == 2 * before.size());
        for (std::size_t i = 0; i < before.size(); ++i) {
            const Entity& copy = run.drawing.entities()[before.size() + i];
            CHECK(copy.id != before[i].id);
            CHECK(sameShape(copy, fem::geom::translated(before[i], by, copy.id)));
            CHECK(copy.layer == walls);
            CHECK(copy.color == kRed);
        }
        CHECK(sameShape(*run.drawing.find(before.front().id), before.front())); // left as it was
    }
    SECTION("ERASE takes them all")
    {
        run.session.start(CommandName::Erase, ids);
        run.drain();
        CHECK(run.drawing.entities().empty());
        CHECK(run.said(MessageId::EntitiesErased));
    }
    CHECK(run.edits == 6);
}

TEST_CASE("the edits leave out the entities of locked and hidden layers", "[geom][draw_commands]")
{
    Run run;
    const LayerId locked = addLayer(run.drawing, "locked");
    const LayerId hidden = addLayer(run.drawing, "hidden");
    for (const LayerId layer : {locked, hidden, LayerId{}}) {
        makeCurrent(run.drawing, layer);
        run.start(CommandName::Point);
        run.point({1.0, 1.0, 0.0});
        run.text("");
    }
    setLayer(run.drawing, locked, true, true);
    setLayer(run.drawing, hidden, false, false);
    const std::vector<EntityId> ids = idsOf(run.drawing);
    REQUIRE(ids.size() == 3);
    const auto count = [&](MessageId id) {
        return std::ranges::find_if(run.messages, [id](const auto& m) { return m.id == id; });
    };

    SECTION("ERASE")
    {
        run.session.start(CommandName::Erase, ids);
        run.drain();
        REQUIRE(count(MessageId::LockedSkipped) != run.messages.end());
        CHECK(count(MessageId::LockedSkipped)->count == 2);
        REQUIRE(run.drawing.entities().size() == 2);
        CHECK(run.drawing.find(ids[2]) == nullptr);
    }
    SECTION("MOVE, with the objects picked in the command")
    {
        run.start(CommandName::Move);
        run.session.feedSelection(ids);
        run.text("");
        CHECK(count(MessageId::LockedSkipped)->count == 2);
        run.point({0.0, 0.0, 0.0});
        run.point({0.0, 3.0, 0.0});
        CHECK(positionOf(run.drawing, ids[0]) == Vec3(1.0, 1.0, 0.0));
        CHECK(positionOf(run.drawing, ids[1]) == Vec3(1.0, 1.0, 0.0));
        CHECK(positionOf(run.drawing, ids[2]) == Vec3(1.0, 4.0, 0.0));
    }
    SECTION("only locked ones: nothing is selected")
    {
        run.session.start(CommandName::Copy, std::vector{ids[0], ids[1]});
        run.drain();
        CHECK(run.said(MessageId::LockedSkipped));
        CHECK(run.said(MessageId::NothingSelected));
        CHECK_FALSE(run.session.isActive());
        CHECK(run.drawing.entities().size() == 3);
    }
}

TEST_CASE("LAYER is a request to the application", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Line);
    run.point({0.0, 0.0, 0.0});
    run.start(CommandName::Layer);
    CHECK_FALSE(run.session.isActive()); // the running command is cancelled
    CHECK(run.session.takeApplicationRequest() == CommandName::Layer);
    CHECK_FALSE(run.session.takeApplicationRequest().has_value());
    CHECK(run.drawing.entities().empty());
}

// Feature 017, T02 (design §4.3; REQ-017-14, 15): a pick or a fence ray is
// taken only where the prompt asks for one.
TEST_CASE("a pick or a ray where none is asked is refused", "[geom][draw_commands]")
{
    Run run;
    const fem::geom::Ray ray{.origin = {0.0, 0.0, 10.0}, .direction = -Vec3::UnitZ()};

    SECTION("with no command running")
    {
        run.session.feedPick(EntityId{1}, ray);
        run.session.feedRay(ray);
        run.drain();
        CHECK(std::ranges::count_if(run.messages, [](const auto& m) {
                  return m.id == MessageId::InvalidInput;
              }) == 2);
        CHECK_FALSE(run.session.isActive());
    }
    SECTION("in a command that asks for points")
    {
        run.start(CommandName::Line);
        run.point({0.0, 0.0, 0.0});
        run.point({1.0, 0.0, 0.0});
        const EntityId line = run.drawing.entities().front().id;
        run.messages.clear();

        run.session.feedPick(line, ray);
        run.session.feedRay(ray);
        run.drain();
        CHECK(std::ranges::count_if(run.messages, [](const auto& m) {
                  return m.id == MessageId::InvalidInput;
              }) == 2);
        CHECK(run.session.activeCommand() == CommandName::Line);
        CHECK(run.prompt() == PromptId::NextPoint);
        CHECK(run.session.inputKind() == InputKind::PointFromPrevious);
        CHECK(run.session.referencePoint() == Vec3(1.0, 0.0, 0.0));
        CHECK(run.drawing.entities().size() == 1);
        CHECK(run.edits == 0);

        run.text(""); // the command goes on as before
        CHECK(run.edits == 1);
    }
}

TEST_CASE("the edit defaults start from their documented values", "[geom][draw_commands]")
{
    const Run run;
    const fem::geom::EditDefaults& defaults = run.session.editDefaults();
    CHECK(defaults == fem::geom::EditDefaults{});
    CHECK(defaults.arrayLevels == 1);
    CHECK(defaults.polarFillAngleDeg == 360.0);
    CHECK(defaults.polarRotateItems);
}

// Feature 017, T21 (design §5.5; REQ-017-23): RECTANG with Fillet and
// Chamfer: the corners made, the values remembered for the next one, and a
// rectangle whose corners do not fit refused.
namespace {

int arcPieces(const PolylineEntity& p)
{
    return static_cast<int>(std::ranges::count_if(p.bulges, [](double b) { return b != 0.0; }));
}

} // namespace

TEST_CASE("RECTANG with Fillet and Chamfer", "[geom][draw_commands]")
{
    Run run;
    run.start(CommandName::Rectang);
    CHECK(run.options() == std::vector{OptionId::Chamfer, OptionId::Fillet});
    run.text("f");
    CHECK(run.prompt() == PromptId::FilletRadius);
    CHECK(run.session.inputKind() == InputKind::Number);
    run.point({1.0, 1.0, 0.0});
    CHECK(run.said(MessageId::InvalidInput));
    run.text("1");
    CHECK(run.prompt() == PromptId::FirstCorner);
    run.point({0.0, 0.0, 0.0});
    CHECK(run.session.preview(Vec3(6.0, 4.0, 0.0)).ghosts.size() == 1);
    // Corners of radius 1 do not fit a 1.5 high rectangle: no ghost.
    CHECK(run.session.preview(Vec3(6.0, 1.5, 0.0)).ghosts.empty());
    run.point({6.0, 1.5, 0.0});
    CHECK(run.said(MessageId::TooLarge));
    CHECK(run.prompt() == PromptId::OtherCorner);
    CHECK(run.drawing.entities().empty());
    run.point({6.0, 4.0, 0.0});
    CHECK(run.said(MessageId::RectangleCreated));
    {
        const auto& rect = run.only<PolylineEntity>();
        CHECK(rect.closed);
        CHECK(rect.vertices.size() == 8);
        CHECK(arcPieces(rect) == 4);
        for (const double b : rect.bulges) {
            CHECK((b == 0.0 || near(std::abs(b), std::tan(kPi / 8.0))));
        }
    }
    CHECK(run.session.editDefaults().rectangFillet == 1.0);

    SECTION("the radius stays for the next one; half the short side uses it up")
    {
        run.start(CommandName::Rectang);
        run.text("f");
        run.text("2");
        run.point({10.0, 0.0, 0.0});
        run.point({16.0, 4.0, 0.0});
        REQUIRE(run.drawing.entities().size() == 2);
        const auto* rect = std::get_if<PolylineEntity>(&run.drawing.entities().back().shape);
        REQUIRE(rect != nullptr);
        CHECK(rect->vertices.size() == 6);
        CHECK(arcPieces(*rect) == 4);
    }
    SECTION("a chamfer sets the radius to 0, Enter keeps the first distance")
    {
        run.start(CommandName::Rectang);
        run.text("c");
        CHECK(run.prompt() == PromptId::ChamferFirst);
        run.text("1");
        CHECK(run.prompt() == PromptId::ChamferSecond);
        run.text("");
        CHECK(run.prompt() == PromptId::FirstCorner);
        CHECK(run.session.editDefaults().rectangFillet == 0.0);
        CHECK(run.session.editDefaults().rectangChamferSecond == 1.0);
        run.point({10.0, 0.0, 0.0});
        run.point({16.0, 4.0, 0.0});
        REQUIRE(run.drawing.entities().size() == 2);
        const auto* rect = std::get_if<PolylineEntity>(&run.drawing.entities().back().shape);
        REQUIRE(rect != nullptr);
        CHECK(rect->vertices.size() == 8);
        CHECK(arcPieces(*rect) == 0);
        CHECK(std::ranges::any_of(
            rect->vertices, [](const Vec3& p) { return near(p, Vec3(11.0, 0.0, 0.0), 10.0); }));
    }
}

// Feature 019, T07 (design §5.2; REQ-019-08): the planar entities are made
// in the work plane of the current UCS, with its X; the points typed are
// read in the UCS (REQ-019-06).
namespace {

fem::geom::Ucs inclinedUcs()
{
    const Eigen::Matrix3d r =
        (Eigen::AngleAxisd(0.6, Vec3::UnitX()) * Eigen::AngleAxisd(-0.3, Vec3::UnitY()) *
         Eigen::AngleAxisd(1.2, Vec3::UnitZ()))
            .toRotationMatrix();
    return {.origin = Vec3(10.0, -20.0, 30.0), .x = r.col(0), .y = r.col(1)};
}

// In the plane of the UCS, at (x, y).
bool atLocal(const fem::geom::Ucs& ucs, const Vec3& world, double x, double y)
{
    return near(ucs.toLocal(world), Vec3(x, y, 0.0), 100.0);
}

bool sameDirection(const Vec3& a, const Vec3& b)
{
    return near(a.normalized(), b.normalized(), 10.0);
}

} // namespace

TEST_CASE("CIRCLE, ARC and ELLIPSE in an inclined UCS", "[geom][draw_commands][ucs]")
{
    Run run;
    const fem::geom::Ucs ucs = inclinedUcs();
    run.drawing.setCurrentUcs(ucs);

    SECTION("circle by center and radius")
    {
        run.start(CommandName::Circle);
        run.text("2,3");
        CHECK(atLocal(ucs, run.session.referencePoint().value_or(Vec3::Zero()), 2.0, 3.0));
        run.text("1.5");
        const auto& c = run.only<CircleEntity>();
        CHECK(atLocal(ucs, c.center, 2.0, 3.0));
        CHECK(sameDirection(c.normal, ucs.z()));
        CHECK(near(c.radius, 1.5));
    }
    SECTION("circle by two points")
    {
        run.start(CommandName::Circle);
        run.text("2P");
        run.text("0,0");
        run.text("4,0");
        const auto& c = run.only<CircleEntity>();
        CHECK(atLocal(ucs, c.center, 2.0, 0.0));
        CHECK(sameDirection(c.normal, ucs.z()));
    }
    SECTION("arc by center, start and end")
    {
        run.start(CommandName::Arc);
        run.text("C");
        run.text("1,1");
        run.text("2,1");
        run.text("1,3");
        const auto& arc = run.only<ArcEntity>();
        CHECK(atLocal(ucs, arc.center, 1.0, 1.0));
        CHECK(sameDirection(arc.normal, ucs.z()));
        CHECK(atLocal(ucs, arcPoint(arc, arc.startAngle), 2.0, 1.0));
        CHECK(atLocal(ucs, arcPoint(arc, arc.endAngle), 1.0, 2.0));
        CHECK(near(sweepOf(arc), kPi / 2.0));
    }
    SECTION("ellipse by the ends of an axis")
    {
        run.start(CommandName::Ellipse);
        run.text("0,0");
        run.text("4,0");
        run.text("1");
        const auto& e = run.only<fem::geom::EllipseEntity>();
        CHECK(atLocal(ucs, e.center, 2.0, 0.0));
        CHECK(near(e.majorAxis, 2.0 * ucs.x, 100.0));
        CHECK(sameDirection(e.normal, ucs.z()));
    }
}

TEST_CASE("RECTANG, POLYGON and a PLINE arc in an inclined UCS", "[geom][draw_commands][ucs]")
{
    Run run;
    const fem::geom::Ucs ucs = inclinedUcs();
    run.drawing.setCurrentUcs(ucs);

    SECTION("rectangle along the axes of the UCS")
    {
        run.start(CommandName::Rectang);
        run.text("0,0");
        run.text("3,2");
        const auto& p = run.only<PolylineEntity>();
        REQUIRE(p.vertices.size() == 4);
        CHECK(atLocal(ucs, p.vertices[0], 0.0, 0.0));
        CHECK(atLocal(ucs, p.vertices[1], 3.0, 0.0));
        CHECK(atLocal(ucs, p.vertices[2], 3.0, 2.0));
        CHECK(atLocal(ucs, p.vertices[3], 0.0, 2.0));
    }
    SECTION("polygon by an edge, on its left in the UCS")
    {
        run.start(CommandName::Polygon);
        run.text("4");
        run.text("E");
        run.text("0,0");
        run.text("2,0");
        const auto& p = run.only<PolylineEntity>();
        REQUIRE(p.vertices.size() == 4);
        CHECK(atLocal(ucs, p.vertices[2], 2.0, 2.0));
    }
    SECTION("a tangent arc of a polyline turns about the Z of the UCS")
    {
        run.start(CommandName::Pline);
        run.text("0,0");
        run.text("2,0");
        run.text("A");
        run.text("4,2"); // a quarter turn left, center (2, 2)
        run.text("");
        const auto& p = run.only<PolylineEntity>();
        REQUIRE(p.vertices.size() == 3);
        CHECK(sameDirection(p.normal, ucs.z()));
        REQUIRE(p.bulges.size() == 2);
        CHECK(near(p.bulges[1], std::tan(kPi / 8.0)));
        CHECK(atLocal(ucs, p.vertices[2], 4.0, 2.0));
    }
}

TEST_CASE("in the World and no standard view, the entities stay in the XY",
          "[geom][draw_commands][ucs]")
{
    Run run;
    run.start(CommandName::Circle);
    run.point({1.0, 2.0, 3.0});
    run.text("2");
    const auto& c = run.only<CircleEntity>();
    CHECK(c.normal == Vec3::UnitZ());
    CHECK(c.center == Vec3(1.0, 2.0, 3.0));
}
