// Feature 018, T18 to T21 (REQ-018-07 to 12, 19, 24, 33; design §5.7): the
// dimension commands through the session.

#include <fem/geom/associate.hpp>
#include <fem/geom/commands.hpp>
#include <fem/geom/dimension.hpp>
#include <fem/geom/drawing.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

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

using fem::geom::Anchor;
using fem::geom::CommandName;
using fem::geom::CommandSession;
using fem::geom::DimensionEntity;
using fem::geom::DimensionKind;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::EntityShape;
using fem::geom::LineEntity;
using fem::geom::MessageId;
using fem::geom::OptionId;
using fem::geom::PromptId;
using fem::geom::Vec3;
using Kind = fem::geom::Grip::Kind;

constexpr double kPi = std::numbers::pi;

bool near(const Vec3& a, const Vec3& b, double tol = 1e-9)
{
    return (a - b).norm() <= tol;
}
bool near(double a, double b, double tol = 1e-9)
{
    return std::abs(a - b) <= tol;
}

Anchor grip(EntityId entity, Kind kind, std::size_t index = 0)
{
    return {.kind = Anchor::Kind::Grip, .entity = entity, .grip = kind, .index = index};
}

struct Run
{
    Drawing drawing;
    CommandSession session{drawing};
    std::vector<fem::geom::Message> messages;
    std::vector<DrawingEdit> edits;

    EntityId add(EntityShape shape)
    {
        const EntityId id = drawing.nextId();
        drawing.apply({.removed = {}, .added = {{.id = id, .shape = std::move(shape)}}});
        return id;
    }
    EntityId line(const Vec3& a, const Vec3& b) { return add(LineEntity{.start = a, .end = b}); }
    void start(CommandName name, std::vector<EntityId> selection = {})
    {
        session.start(name, selection);
        drain();
    }
    void text(std::string_view t)
    {
        session.feedText(t);
        drain();
    }
    void point(const Vec3& p, const std::optional<Anchor>& anchor = std::nullopt)
    {
        session.feedPoint(p, anchor);
        drain();
    }
    void pick(EntityId id, const Vec3& p)
    {
        session.feedPick(id, {.origin = p + Vec3(0, 0, 10), .direction = -Vec3::UnitZ()});
        drain();
    }
    void drain()
    {
        for (auto& m : session.takeMessages()) {
            messages.push_back(std::move(m));
        }
        for (auto& e : session.takeFinishedEdits()) {
            edits.push_back(std::move(e));
        }
    }
    [[nodiscard]] PromptId prompt() const { return session.prompt().id; }
    [[nodiscard]] bool said(MessageId id) const
    {
        return std::ranges::any_of(messages, [id](const auto& m) { return m.id == id; });
    }
    [[nodiscard]] int countOf(MessageId id) const
    {
        const auto it = std::ranges::find_if(messages, [id](const auto& m) { return m.id == id; });
        return it == messages.end() ? -1 : it->count;
    }
    // The dimension the last command made.
    [[nodiscard]] const DimensionEntity& made() const
    {
        REQUIRE_FALSE(edits.empty());
        REQUIRE(edits.back().added.size() == 1);
        const Entity* entity = drawing.find(edits.back().added.front().id);
        REQUIRE(entity != nullptr);
        return std::get<DimensionEntity>(entity->shape);
    }
    [[nodiscard]] double measure() const
    {
        return fem::geom::measureOf(made(), drawing.dimStyles().front());
    }
    [[nodiscard]] const DimensionEntity& dim(EntityId id) const
    {
        return std::get<DimensionEntity>(drawing.find(id)->shape);
    }
};

} // namespace

// --- T18 --------------------------------------------------------------------------

TEST_CASE("DIMLINEAR by points: horizontal or vertical by the cursor", "[geom][dimension_commands]")
{
    Run run;
    run.start(CommandName::DimLinear);
    CHECK(run.prompt() == PromptId::FirstOrigin);
    run.point(Vec3(0, 0, 0));
    CHECK(run.prompt() == PromptId::SecondOrigin);
    // The same point again: no length.
    run.point(Vec3(0, 0, 0));
    CHECK(run.said(MessageId::ZeroLength));
    CHECK(run.prompt() == PromptId::SecondOrigin);
    run.point(Vec3(4, 3, 0));
    CHECK(run.prompt() == PromptId::DimensionLine);
    CHECK(run.session.prompt().options == std::vector{OptionId::Text, OptionId::Angle,
                                                      OptionId::Horizontal, OptionId::Vertical,
                                                      OptionId::Rotated});
    // The preview is the dimension.
    const auto ghosts = run.session.preview(Vec3(2, 6, 0)).ghosts;
    REQUIRE(ghosts.size() == 1);
    CHECK(fem::geom::isDimension(ghosts.front()));

    SECTION("above: horizontal")
    {
        run.point(Vec3(2, 6, 0));
        CHECK_FALSE(run.session.isActive());
        REQUIRE(run.edits.size() == 1);
        CHECK(run.made().kind == DimensionKind::Linear);
        CHECK(near(run.made().rotation, 0.0));
        CHECK(near(run.measure(), 4.0));
        const auto it = std::ranges::find_if(
            run.messages, [](const auto& m) { return m.id == MessageId::DimensionCreated; });
        REQUIRE(it != run.messages.end());
        CHECK(it->values ==
              std::vector{4.0, static_cast<double>(fem::geom::DimensionKind::Linear)});
        CHECK_FALSE(run.made().graphics.lines.empty());
    }
    SECTION("to the side: vertical")
    {
        run.point(Vec3(8, 1.5, 0));
        CHECK(near(run.made().rotation, kPi / 2.0));
        CHECK(near(run.measure(), 3.0));
    }
    SECTION("Horizontal fixes it")
    {
        run.text("H");
        run.point(Vec3(8, 1.5, 0));
        CHECK(near(run.measure(), 4.0));
    }
    SECTION("Rotated, Text and Angle")
    {
        run.text("R");
        CHECK(run.prompt() == PromptId::DimRotation);
        run.text("90");
        run.text("T");
        CHECK(run.prompt() == PromptId::DimText);
        run.text("<> mm");
        CHECK(run.prompt() == PromptId::DimensionLine);
        run.text("A");
        CHECK(run.prompt() == PromptId::TextAngle);
        run.text("30");
        run.point(Vec3(2, 6, 0));
        CHECK(near(run.measure(), 3.0));
        CHECK(run.made().text == "<> mm");
        REQUIRE(run.made().textAngle.has_value());
        CHECK(near(checked(run.made().textAngle), kPi / 6.0));
        CHECK(fem::geom::textOf(run.made(), run.drawing.dimStyles().front()) == "3.00 mm");
    }
}

TEST_CASE("DIMALIGNED, with the anchors of the snaps", "[geom][dimension_commands]")
{
    Run run;
    const EntityId l = run.line(Vec3(0, 0, 0), Vec3(4, 3, 0));
    run.start(CommandName::DimAligned);
    CHECK(run.prompt() == PromptId::FirstOrigin);
    run.point(Vec3(0, 0, 0), grip(l, Kind::End, 0));
    run.point(Vec3(4, 3, 0), grip(l, Kind::End, 1));
    CHECK(run.session.prompt().options == std::vector{OptionId::Text, OptionId::Angle});
    run.point(Vec3(0, 5, 0));
    CHECK(run.made().kind == DimensionKind::Aligned);
    CHECK(near(run.measure(), 5.0));
    CHECK(run.made().anchors[0] == grip(l, Kind::End, 0));
    CHECK(run.made().anchors[1] == grip(l, Kind::End, 1));
    // One undo step.
    REQUIRE(run.edits.size() == 1);
    run.drawing.revert(run.edits.back());
    CHECK(run.drawing.entities().size() == 1);
}

TEST_CASE("DIMLINEAR and DIMALIGNED by object", "[geom][dimension_commands]")
{
    Run run;
    const EntityId l = run.line(Vec3(0, 0, 0), Vec3(6, 0, 0));
    const EntityId p = run.add(fem::geom::PolylineEntity{
        .vertices = {Vec3(0, 10, 0), Vec3(4, 10, 0), Vec3(4, 13, 0)}, .bulges = {}});
    const EntityId a = run.add(fem::geom::ArcEntity{
        .center = Vec3(20, 0, 0), .radius = 2, .startAngle = 0, .endAngle = kPi});

    run.start(CommandName::DimLinear);
    run.text("");
    CHECK(run.prompt() == PromptId::SelectObject);
    run.pick(l, Vec3(3, 0, 0));
    CHECK(run.prompt() == PromptId::DimensionLine);
    run.point(Vec3(3, 2, 0));
    CHECK(near(run.measure(), 6.0));
    CHECK(run.made().anchors[0] == grip(l, Kind::End, 0));
    CHECK(run.made().anchors[1] == grip(l, Kind::End, 1));

    run.start(CommandName::DimAligned);
    run.text("");
    run.pick(p, Vec3(4, 12, 0));
    run.point(Vec3(6, 11, 0));
    CHECK(near(run.measure(), 3.0));
    CHECK(run.made().anchors[0] == grip(p, Kind::Vertex, 1));
    CHECK(run.made().anchors[1] == grip(p, Kind::Vertex, 2));

    run.start(CommandName::DimAligned);
    run.text("");
    run.pick(a, Vec3(20, 2, 0));
    run.point(Vec3(20, -3, 0));
    CHECK(near(run.measure(), 4.0));
    CHECK(run.made().anchors[0] == grip(a, Kind::End, 0));
    CHECK(run.made().anchors[1] == grip(a, Kind::End, 1));

    // A point is no object: asked again.
    const EntityId point = run.add(fem::geom::PointEntity{.position = Vec3(50, 0, 0)});
    run.start(CommandName::DimLinear);
    run.text("");
    run.pick(point, Vec3(50, 0, 0));
    CHECK(run.said(MessageId::NotACurve));
    CHECK(run.prompt() == PromptId::SelectObject);
}

TEST_CASE("a dimension is in the plane of the view", "[geom][dimension_commands]")
{
    Run run;
    run.session.setViewOrientation({.standard = fem::geom::StandardPlane::Front});
    run.start(CommandName::DimAligned);
    run.point(Vec3(0, 0, 0));
    // Off the plane XZ through the first origin: projected on it.
    run.point(Vec3(3, 7, 4));
    run.point(Vec3(0, 0, 9));
    const auto [normal, x] = fem::geom::dimensionPlane(fem::geom::StandardPlane::Front);
    CHECK(near(run.made().normal, normal));
    CHECK(near(run.made().xAxis, x));
    CHECK(near(run.made().origins[1], Vec3(3, 0, 4)));
    CHECK(near(run.measure(), 5.0));
}

// --- T19 --------------------------------------------------------------------------

TEST_CASE("DIMANGULAR between two lines, in each of the four sectors", "[geom][dimension_commands]")
{
    Run run;
    const EntityId h = run.line(Vec3(-10, 0, 0), Vec3(10, 0, 0));
    const EntityId d = run.line(Vec3(-10, -10, 0), Vec3(10, 10, 0));
    struct Case
    {
        Vec3 at;
        double degrees;
    };
    for (const Case& c :
         {Case{.at = Vec3(5, 1, 0), .degrees = 45.0}, Case{.at = Vec3(-1, 5, 0), .degrees = 135.0},
          Case{.at = Vec3(-5, -1, 0), .degrees = 45.0},
          Case{.at = Vec3(1, -5, 0), .degrees = 135.0}}) {
        INFO("at " << c.at.transpose());
        run.start(CommandName::DimAngular);
        CHECK(run.prompt() == PromptId::SelectArcLineOrVertex);
        run.pick(h, Vec3(8, 0, 0));
        CHECK(run.prompt() == PromptId::SecondLine);
        run.pick(d, Vec3(8, 8, 0));
        CHECK(run.prompt() == PromptId::ArcLocation);
        run.point(c.at);
        CHECK(near(run.measure() * 180.0 / kPi, c.degrees, 1e-9));
        const auto& made = run.made();
        CHECK(made.anchors[0] ==
              Anchor{.kind = Anchor::Kind::Intersection, .entity = h, .other = d});
        REQUIRE(made.anchors[1].has_value());
        CHECK(checked(made.anchors[1]).entity == h);
        REQUIRE(made.anchors[2].has_value());
        CHECK(checked(made.anchors[2]).entity == d);
    }
}

TEST_CASE("DIMANGULAR of an arc, a circle, and by vertex", "[geom][dimension_commands]")
{
    Run run;
    const EntityId a = run.add(fem::geom::ArcEntity{
        .center = Vec3(0, 20, 0), .radius = 2, .startAngle = 0, .endAngle = kPi / 2});
    const EntityId c = run.add(fem::geom::CircleEntity{.center = Vec3(20, 0, 0), .radius = 2});

    run.start(CommandName::DimAngular);
    run.pick(a, Vec3(0, 22, 0));
    run.point(Vec3(1, 21, 0));
    CHECK(near(run.measure(), kPi / 2.0));
    CHECK(run.made().anchors[0] == grip(a, Kind::Center));
    CHECK(run.made().anchors[1] == grip(a, Kind::End, 0));
    CHECK(run.made().anchors[2] == grip(a, Kind::End, 1));

    run.start(CommandName::DimAngular);
    run.pick(c, Vec3(22, 0, 0));
    CHECK(run.prompt() == PromptId::AngleSecondEnd);
    run.point(Vec3(20, 2, 0));
    run.point(Vec3(21, 1, 0));
    CHECK(near(run.measure(), kPi / 2.0));
    REQUIRE(run.made().anchors[1].has_value());
    CHECK(checked(run.made().anchors[1]).kind == Anchor::Kind::Radial);

    // Vertex and two points, up to 360 degrees.
    run.start(CommandName::DimAngular);
    run.text("");
    CHECK(run.prompt() == PromptId::AngleVertex);
    run.point(Vec3(0, 0, 0));
    run.point(Vec3(1, 0, 0));
    run.point(Vec3(0, 1, 0));
    run.point(Vec3(-1, -1, 0));
    CHECK(near(run.measure(), 1.5 * kPi));
}

TEST_CASE("DIMANGULAR refuses parallel lines", "[geom][dimension_commands]")
{
    Run run;
    const EntityId a = run.line(Vec3(0, 0, 0), Vec3(10, 0, 0));
    const EntityId b = run.line(Vec3(0, 2, 0), Vec3(10, 2, 0));
    run.start(CommandName::DimAngular);
    run.pick(a, Vec3(5, 0, 0));
    run.pick(b, Vec3(5, 2, 0));
    CHECK(run.said(MessageId::Parallel));
    CHECK(run.prompt() == PromptId::SecondLine);
}

// --- T20 --------------------------------------------------------------------------

TEST_CASE("DIMRADIUS and DIMDIAMETER", "[geom][dimension_commands]")
{
    Run run;
    const EntityId c = run.add(fem::geom::CircleEntity{.center = Vec3(20, 0, 0), .radius = 2});
    const EntityId a = run.add(fem::geom::ArcEntity{
        .center = Vec3(0, 20, 0), .radius = 3, .startAngle = 0, .endAngle = kPi});
    const EntityId p = run.add(fem::geom::PolylineEntity{
        .vertices = {Vec3(0, 40, 0), Vec3(4, 40, 0), Vec3(8, 40, 0)}, .bulges = {0, 1}});
    const EntityId l = run.line(Vec3(0, -10, 0), Vec3(5, -10, 0));

    run.start(CommandName::DimRadius);
    CHECK(run.prompt() == PromptId::SelectArcOrCircle);
    run.pick(l, Vec3(2, -10, 0));
    CHECK(run.said(MessageId::NotACurve));
    run.pick(c, Vec3(22, 0, 0));
    CHECK(run.prompt() == PromptId::DimensionLine);
    run.point(Vec3(20, 5, 0));
    CHECK(run.made().kind == DimensionKind::Radius);
    CHECK(near(run.measure(), 2.0));
    // The point of the curve toward the cursor.
    CHECK(near(run.made().origins[1], Vec3(20, 2, 0)));
    CHECK(run.made().anchors[0] == grip(c, Kind::Center));
    REQUIRE(run.made().anchors[1].has_value());
    CHECK(checked(run.made().anchors[1]).kind == Anchor::Kind::Radial);
    CHECK(fem::geom::textOf(run.made(), run.drawing.dimStyles().front()) == "R2.00");
    const EntityId radius = run.edits.back().added.front().id;

    run.start(CommandName::DimDiameter);
    run.pick(a, Vec3(0, 23, 0));
    run.point(Vec3(0, 26, 0));
    CHECK(run.made().kind == DimensionKind::Diameter);
    CHECK(near(run.measure(), 6.0));

    run.start(CommandName::DimRadius);
    run.pick(p, Vec3(6, 38, 0));
    run.point(Vec3(6, 35, 0));
    CHECK(near(run.measure(), 2.0));

    // The radial anchor follows the circle scaled.
    run.start(CommandName::Scale, {c});
    run.point(Vec3(20, 0, 0));
    run.text("2");
    CHECK(near(run.dim(radius).origins[1], Vec3(20, 4, 0)));
    CHECK(near(fem::geom::measureOf(run.dim(radius), run.drawing.dimStyles().front()), 4.0));
}

// --- T21 --------------------------------------------------------------------------

TEST_CASE("DIMREASSOCIATE, DIMDISASSOCIATE and the grip of an origin", "[geom][dimension_commands]")
{
    Run run;
    const EntityId l = run.line(Vec3(0, 0, 0), Vec3(10, 0, 0));
    const EntityId other = run.line(Vec3(0, 5, 0), Vec3(10, 5, 0));
    run.start(CommandName::DimAligned);
    run.point(Vec3(0, 0, 0), grip(l, Kind::End, 0));
    run.point(Vec3(10, 0, 0), grip(l, Kind::End, 1));
    run.point(Vec3(5, -3, 0));
    const EntityId dimension = run.edits.back().added.front().id;

    SECTION("DIMDISASSOCIATE lets go of all")
    {
        run.start(CommandName::DimDisassociate, {dimension, l});
        CHECK_FALSE(run.session.isActive());
        CHECK(run.countOf(MessageId::DimensionsDisassociated) == 1);
        CHECK_FALSE(run.dim(dimension).anchors[0].has_value());
        CHECK_FALSE(run.dim(dimension).anchors[1].has_value());

        // DIMREASSOCIATE: the first origin by a snap, Enter for the second.
        run.start(CommandName::DimReassociate);
        CHECK(run.prompt() == PromptId::SelectObjects);
        run.session.feedSelection(std::vector{dimension});
        run.text("");
        CHECK(run.prompt() == PromptId::ReassociateOrigin);
        CHECK(run.session.preview(Vec3(1, 1, 0)).rubberBand.has_value());
        run.point(Vec3(0, 5, 0), grip(other, Kind::End, 0));
        CHECK(run.prompt() == PromptId::ReassociateOrigin);
        run.text("");
        CHECK_FALSE(run.session.isActive());
        CHECK(run.countOf(MessageId::DimensionsReassociated) == 1);
        CHECK(run.dim(dimension).anchors[0] == grip(other, Kind::End, 0));
        CHECK(near(run.dim(dimension).origins[0], Vec3(0, 5, 0)));
        CHECK_FALSE(run.dim(dimension).anchors[1].has_value());
        // And it follows that line now.
        run.start(CommandName::Move, {other});
        run.point(Vec3(0, 0, 0));
        run.point(Vec3(0, 1, 0));
        CHECK(near(run.dim(dimension).origins[0], Vec3(0, 6, 0)));
    }
    SECTION("the grip of an origin: to a snap, or to nothing")
    {
        run.session.startGrip(std::vector{dimension}, Vec3(10, 0, 0));
        run.point(Vec3(10, 5, 0), grip(other, Kind::End, 1));
        CHECK(run.dim(dimension).anchors[1] == grip(other, Kind::End, 1));
        CHECK(near(run.dim(dimension).origins[1], Vec3(10, 5, 0)));
        CHECK(run.dim(dimension).anchors[0] == grip(l, Kind::End, 0));
        run.session.startGrip(std::vector{dimension}, Vec3(10, 5, 0));
        run.point(Vec3(12, 7, 0));
        CHECK_FALSE(run.dim(dimension).anchors[1].has_value());
        CHECK(near(run.dim(dimension).origins[1], Vec3(12, 7, 0)));
    }
}

// Feature 019, T07 (REQ-019-08): a linear dimension in an inclined UCS is
// in its plane, "horizontal" along its X.
TEST_CASE("DIMLINEAR in an inclined UCS", "[geom][dimension_commands][ucs]")
{
    Run run;
    const fem::geom::Ucs ucs{
        .origin = Vec3(5, 5, 5), .x = Vec3(0, 1, 0), .y = Vec3(0, 0, 1)}; // Z along +X
    run.drawing.setCurrentUcs(ucs);
    run.start(CommandName::DimLinear);
    run.text("0,0");
    run.text("3,4");
    run.text("1.5,6"); // above: horizontal
    CHECK(near(run.made().normal, ucs.z()));
    CHECK(near(run.made().xAxis, ucs.x));
    CHECK(near(run.measure(), 3.0));
}
