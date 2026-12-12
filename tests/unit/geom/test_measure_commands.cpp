// Feature 018, T17 (REQ-018-01 to 05; design §5.6): DIST, MEASUREGEOM and
// AREA through the session: the numbers in the messages, and nothing
// changed in the drawing.

#include <fem/geom/commands.hpp>
#include <fem/geom/drawing.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>
#include <string_view>
#include <utility>
#include <vector>

namespace {

using fem::geom::CommandName;
using fem::geom::CommandSession;
using fem::geom::Drawing;
using fem::geom::EntityId;
using fem::geom::EntityShape;
using fem::geom::LineEntity;
using fem::geom::MessageId;
using fem::geom::OptionId;
using fem::geom::PromptId;
using fem::geom::Vec3;

constexpr double kPi = std::numbers::pi;

struct Run
{
    Drawing drawing;
    CommandSession session{drawing};
    std::vector<fem::geom::Message> messages;
    std::size_t edits = 0;

    EntityId add(EntityShape shape)
    {
        const EntityId id = drawing.nextId();
        drawing.apply({.removed = {}, .added = {{.id = id, .shape = std::move(shape)}}});
        return id;
    }
    void start(CommandName name)
    {
        session.start(name);
        drain();
    }
    void text(std::string_view t)
    {
        session.feedText(t);
        drain();
    }
    void point(const Vec3& p)
    {
        session.feedPoint(p);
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
        edits += session.takeFinishedEdits().size();
    }
    [[nodiscard]] PromptId prompt() const { return session.prompt().id; }
    // The values of the last message `id`; empty when it was not said.
    [[nodiscard]] std::vector<double> last(MessageId id) const
    {
        const auto it = std::ranges::find_if(messages.rbegin(), messages.rend(),
                                             [id](const auto& m) { return m.id == id; });
        return it == messages.rend() ? std::vector<double>{} : it->values;
    }
    [[nodiscard]] bool said(MessageId id) const
    {
        return std::ranges::any_of(messages, [id](const auto& m) { return m.id == id; });
    }
};

bool same(const std::vector<double>& got, const std::vector<double>& want, double tol = 1e-9)
{
    return got.size() == want.size() && std::ranges::equal(got, want, [tol](double a, double b) {
               return std::abs(a - b) <= tol;
           });
}

} // namespace

TEST_CASE("DIST says the distance, the deltas and the angles", "[geom][measure_commands]")
{
    Run run;
    const auto revision = run.drawing.revision();
    run.start(CommandName::Dist);
    CHECK(run.prompt() == PromptId::FirstPoint);
    run.point(Vec3(1, 2, 3));
    CHECK(run.prompt() == PromptId::SecondPoint);
    CHECK(run.session.referencePoint() == Vec3(1, 2, 3));
    run.text("@3,-4,12");
    CHECK_FALSE(run.session.isActive());
    const double inXY = 360.0 - std::atan2(4.0, 3.0) * 180.0 / kPi;
    const double fromXY = std::atan2(12.0, 5.0) * 180.0 / kPi;
    CHECK(same(run.last(MessageId::DistanceMeasured), {13.0, 3.0, -4.0, 12.0, inXY, fromXY}));
    // REQ-018-05: nothing in the drawing nor in the undo.
    CHECK(run.edits == 0);
    CHECK(run.drawing.revision() == revision);
}

TEST_CASE("MEASUREGEOM measures until Exit", "[geom][measure_commands]")
{
    Run run;
    const EntityId circle = run.add(fem::geom::CircleEntity{.center = Vec3(20, 0, 0), .radius = 3});
    const EntityId h = run.add(LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(10, 0, 0)});
    const EntityId d = run.add(LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(10, 10, 0)});
    const EntityId polyline = run.add(fem::geom::PolylineEntity{
        .vertices = {Vec3(0, 20, 0), Vec3(4, 20, 0), Vec3(8, 20, 0)}, .bulges = {0, 1}});
    const auto revision = run.drawing.revision();
    run.start(CommandName::MeasureGeom);
    CHECK(run.prompt() == PromptId::MeasureOption);
    CHECK(run.session.prompt().options == std::vector{OptionId::Distance, OptionId::Radius,
                                                      OptionId::Angle, OptionId::Area,
                                                      OptionId::Exit});
    // Enter: Distance.
    run.text("");
    CHECK(run.prompt() == PromptId::FirstPoint);
    run.point(Vec3(0, 0, 0));
    run.point(Vec3(0, 2, 0));
    CHECK(same(run.last(MessageId::DistanceMeasured), {2.0, 0.0, 2.0, 0.0, 90.0, 0.0}));
    CHECK(run.prompt() == PromptId::MeasureOption);

    run.text("R");
    CHECK(run.prompt() == PromptId::SelectArcOrCircle);
    // A line has no radius: asked again.
    run.pick(h, Vec3(5, 0, 0));
    CHECK(run.said(MessageId::NotACurve));
    CHECK(run.prompt() == PromptId::SelectArcOrCircle);
    run.pick(circle, Vec3(23, 0, 0));
    CHECK(same(run.last(MessageId::RadiusMeasured), {3.0, 6.0}));
    // The arc piece of a polyline.
    run.text("R");
    run.pick(polyline, Vec3(6, 18, 0));
    CHECK(same(run.last(MessageId::RadiusMeasured), {2.0, 4.0}));

    run.text("A");
    CHECK(run.prompt() == PromptId::SelectArcLineOrVertex);
    run.pick(h, Vec3(8, 0, 0));
    CHECK(run.prompt() == PromptId::SecondLine);
    run.pick(d, Vec3(8, 8, 0));
    CHECK(same(run.last(MessageId::AngleMeasured), {45.0}));
    // By vertex and two points.
    run.text("A");
    run.text("");
    CHECK(run.prompt() == PromptId::AngleVertex);
    run.point(Vec3(0, 0, 0));
    run.point(Vec3(1, 0, 0));
    run.point(Vec3(-1, 0.0, 0));
    CHECK(same(run.last(MessageId::AngleMeasured), {180.0}));

    run.text("AR");
    CHECK(run.prompt() == PromptId::AreaFirstCorner);
    for (const Vec3& p : {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 3, 0), Vec3(0, 3, 0)}) {
        run.point(p);
    }
    run.text("");
    CHECK(same(run.last(MessageId::AreaMeasured), {12.0, 14.0}));
    CHECK(run.prompt() == PromptId::MeasureOption);
    // Enter after a measurement: the end.
    run.text("");
    CHECK_FALSE(run.session.isActive());
    CHECK(run.edits == 0);
    CHECK(run.drawing.revision() == revision);

    SECTION("Exit")
    {
        run.start(CommandName::MeasureGeom);
        run.text("X");
        CHECK_FALSE(run.session.isActive());
    }
}

TEST_CASE("AREA by points, by object, adding and subtracting", "[geom][measure_commands]")
{
    Run run;
    const EntityId circle = run.add(fem::geom::CircleEntity{.center = Vec3(20, 0, 0), .radius = 2});
    const EntityId arc = run.add(fem::geom::ArcEntity{
        .center = Vec3(0, 20, 0), .radius = 1, .startAngle = 0, .endAngle = kPi});

    SECTION("one area by points")
    {
        run.start(CommandName::Area);
        CHECK(run.session.prompt().options ==
              std::vector{OptionId::Object, OptionId::AddArea, OptionId::SubtractArea});
        run.point(Vec3(0, 0, 0));
        CHECK(run.prompt() == PromptId::AreaNextCorner);
        run.point(Vec3(2, 0, 0));
        // The outline is drawn as it grows.
        CHECK(run.session.preview(Vec3(2, 2, 0)).ghosts.size() == 1);
        run.point(Vec3(2, 2, 0));
        run.text("");
        CHECK_FALSE(run.session.isActive());
        CHECK(same(run.last(MessageId::AreaMeasured), {2.0, 4.0 + std::sqrt(8.0)}));
    }
    SECTION("refused: on a line, out of a plane")
    {
        run.start(CommandName::Area);
        run.point(Vec3(0, 0, 0));
        run.point(Vec3(1, 0, 0));
        run.text("");
        CHECK(run.said(MessageId::NoArea));
        CHECK(run.prompt() == PromptId::AreaFirstCorner);
        for (const Vec3& p : {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0), Vec3(0, 1, 1)}) {
            run.point(p);
        }
        run.text("");
        CHECK(run.said(MessageId::NotPlanar));
        CHECK(run.prompt() == PromptId::AreaFirstCorner);
    }
    SECTION("an object; Enter at the start is Object; an open one by its chord")
    {
        run.start(CommandName::Area);
        run.text("");
        CHECK(run.prompt() == PromptId::AreaObject);
        run.pick(circle, Vec3(22, 0, 0));
        CHECK(same(run.last(MessageId::AreaMeasured), {4.0 * kPi, 4.0 * kPi}));
        CHECK_FALSE(run.session.isActive());
        run.start(CommandName::Area);
        run.text("O");
        run.pick(arc, Vec3(0, 21, 0));
        CHECK(run.said(MessageId::ClosedByChord));
        CHECK(same(run.last(MessageId::AreaMeasured), {kPi / 2.0, kPi + 2.0}));
    }
    SECTION("Add and Subtract keep a total until Enter")
    {
        run.start(CommandName::Area);
        run.text("A");
        CHECK(run.session.prompt().options ==
              std::vector{OptionId::Object, OptionId::SubtractArea, OptionId::Exit});
        for (const Vec3& p : {Vec3(0, 0, 0), Vec3(10, 0, 0), Vec3(10, 10, 0), Vec3(0, 10, 0)}) {
            run.point(p);
        }
        run.text("");
        CHECK(same(run.last(MessageId::AreaTotal), {100.0}));
        CHECK(run.session.isActive());
        run.text("S");
        run.text("O");
        run.pick(circle, Vec3(22, 0, 0));
        CHECK(same(run.last(MessageId::AreaTotal), {100.0 - 4.0 * kPi}));
        run.text("");
        CHECK_FALSE(run.session.isActive());
        CHECK(run.edits == 0);
    }
}

TEST_CASE("AREA and MEASUREGEOM take a region with a hole", "[geom][measure_commands][region]")
{
    // REQ-019-19: the area without the hole, the perimeter of both loops.
    Run run;
    const auto edge = [](const Vec3& a, const Vec3& b) {
        return fem::geom::RegionEdge{.shape = LineEntity{.start = a, .end = b}, .reversed = false};
    };
    const fem::geom::RegionLoop outer{
        edge(Vec3(0, 0, 0), Vec3(10, 0, 0)), edge(Vec3(10, 0, 0), Vec3(10, 10, 0)),
        edge(Vec3(10, 10, 0), Vec3(0, 10, 0)), edge(Vec3(0, 10, 0), Vec3(0, 0, 0))};
    const fem::geom::RegionLoop hole{
        {.shape = fem::geom::CircleEntity{.center = Vec3(5, 5, 0), .radius = 2}, .reversed = true}};
    const EntityId region =
        run.add(fem::geom::RegionEntity{.normal = Vec3::UnitZ(), .loops = {outer, hole}});
    const std::vector<double> want{100.0 - 4.0 * kPi, 40.0 + 4.0 * kPi};

    run.start(CommandName::Area);
    run.text("O");
    run.pick(region, Vec3(1, 1, 0));
    CHECK(same(run.last(MessageId::AreaMeasured), want));
    CHECK_FALSE(run.said(MessageId::ClosedByChord));

    run.start(CommandName::MeasureGeom);
    run.text("AR");
    run.text("O");
    run.pick(region, Vec3(1, 1, 0));
    CHECK(same(run.last(MessageId::AreaMeasured), want));
    CHECK(run.edits == 0);
}
