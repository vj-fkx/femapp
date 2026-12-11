#include <fem/geom/commands.hpp>
#include <fem/geom/ucs.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

// Feature 019, T09 to T11 (design §5.3; REQ-019-02 to 05, 10, 11, 34): the
// UCS and PLAN commands through the session.

namespace {

using fem::geom::CommandName;
using fem::geom::CommandSession;
using fem::geom::Drawing;
using fem::geom::EntityId;
using fem::geom::Message;
using fem::geom::MessageId;
using fem::geom::PromptId;
using fem::geom::Ucs;
using fem::geom::Vec3;

bool near(const Vec3& a, const Vec3& b)
{
    return (a - b).norm() <= 1e-12 * std::max(1.0, b.norm());
}

bool sameUcs(const Ucs& a, const Ucs& b)
{
    return near(a.origin, b.origin) && near(a.x, b.x) && near(a.y, b.y);
}

struct Run
{
    Drawing drawing;
    CommandSession session{drawing};
    std::vector<Message> messages;
    std::vector<fem::geom::DrawingEdit> edits;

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
    void enter()
    {
        session.enter();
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
    [[nodiscard]] bool said(MessageId id) const
    {
        return std::ranges::any_of(messages, [id](const auto& m) { return m.id == id; });
    }
    [[nodiscard]] PromptId prompt() const { return session.prompt().id; }
    [[nodiscard]] const Ucs& ucs() const { return drawing.currentUcs(); }
    // Runs "UCS" then the lines.
    void ucsCommand(std::initializer_list<std::string_view> lines)
    {
        start(CommandName::Ucs);
        for (const std::string_view line : lines) {
            text(line);
        }
    }
};

} // namespace

TEST_CASE("UCS by an origin, then Enter for the World", "[geom][ucs_commands]")
{
    Run run;
    run.start(CommandName::Ucs);
    CHECK(run.prompt() == PromptId::UcsOrigin);
    CHECK(run.session.wantsPoint());
    run.point(Vec3(1, 2, 3));
    CHECK_FALSE(run.session.isActive());
    CHECK(run.ucs().origin == Vec3(1, 2, 3));
    CHECK(run.ucs().x == Vec3::UnitX());
    // REQ-019-11: no undo step.
    CHECK(run.edits.empty());

    run.start(CommandName::Ucs);
    run.enter();
    CHECK(run.ucs() == Ucs{});
}

TEST_CASE("UCS Origin, 3point and ZAxis", "[geom][ucs_commands]")
{
    Run run;
    run.ucsCommand({"O", "5,0,0"});
    CHECK(run.ucs().origin == Vec3(5, 0, 0));

    run.ucsCommand({"W"});
    run.ucsCommand({"3P"});
    CHECK(run.prompt() == PromptId::UcsNewOrigin);
    run.text("0,0,1");
    CHECK(run.prompt() == PromptId::UcsXAxisPoint);
    // The same point as the origin: refused, asked again.
    run.text("0,0,1");
    CHECK(run.said(MessageId::UcsPointsInvalid));
    CHECK(run.prompt() == PromptId::UcsXAxisPoint);
    run.text("0,1,1");
    CHECK(run.prompt() == PromptId::UcsXYPoint);
    // On the X axis: refused.
    run.messages.clear();
    run.text("0,5,1");
    CHECK(run.said(MessageId::UcsPointsInvalid));
    run.text("0,0,4");
    CHECK_FALSE(run.session.isActive());
    CHECK(sameUcs(run.ucs(), Ucs{.origin = Vec3(0, 0, 1), .x = Vec3::UnitY(), .y = Vec3::UnitZ()}));

    // Typed points are read in the current UCS: "0,0,2" is 2 along its Z.
    run.ucsCommand({"ZA", "0,0,0", "0,0,2"});
    CHECK(near(run.ucs().z(), Vec3::UnitX()));
    CHECK(near(run.ucs().origin, Vec3(0, 0, 1)));

    // ZAxis: Enter takes the current Z.
    run.ucsCommand({"W"});
    run.ucsCommand({"ZA", "3,3,3"});
    run.enter();
    CHECK(near(run.ucs().origin, Vec3(3, 3, 3)));
    CHECK(near(run.ucs().z(), Vec3::UnitZ()));
}

TEST_CASE("UCS X, Y, Z and View", "[geom][ucs_commands]")
{
    Run run;
    run.ucsCommand({"Z", "90"});
    CHECK(near(run.ucs().x, Vec3::UnitY()));
    run.ucsCommand({"X"});
    CHECK(run.prompt() == PromptId::UcsRotation);
    run.enter(); // 90
    CHECK(near(run.ucs().z(), Vec3::UnitX()));

    run.session.setViewOrientation({.standard = std::nullopt,
                                    .right = -Vec3::UnitY(),
                                    .up = Vec3::UnitZ(),
                                    .toward = -Vec3::UnitX()});
    run.ucsCommand({"V"});
    CHECK(near(run.ucs().x, -Vec3::UnitY()));
    CHECK(near(run.ucs().z(), -Vec3::UnitX()));
}

TEST_CASE("UCS Object, and its refusal", "[geom][ucs_commands]")
{
    Run run;
    const EntityId circle = run.drawing.nextId();
    const EntityId point = run.drawing.nextId();
    run.drawing.apply(
        {.removed = {},
         .added = {{.id = circle,
                    .shape = fem::geom::CircleEntity{.center = Vec3(1, 1, 1),
                                                     .radius = 2.0,
                                                     .normal = Vec3::UnitY()}},
                   {.id = point, .shape = fem::geom::PointEntity{.position = Vec3::Zero()}}}});
    run.ucsCommand({"OB"});
    CHECK(run.prompt() == PromptId::UcsObject);
    CHECK(run.session.inputKind() == fem::geom::InputKind::Pick);
    run.session.feedPick(point, {.origin = Vec3(0, 0, 10), .direction = -Vec3::UnitZ()});
    run.drain();
    CHECK(run.said(MessageId::UcsObjectNotPlanar));
    CHECK(run.prompt() == PromptId::UcsObject);
    run.session.feedPick(circle, {.origin = Vec3(1, 1, 10), .direction = -Vec3::UnitZ()});
    run.drain();
    CHECK_FALSE(run.session.isActive());
    CHECK(run.ucs().origin == Vec3(1, 1, 1));
    CHECK(near(run.ucs().z(), Vec3::UnitY()));
}

TEST_CASE("UCS Previous goes back up to 10 UCS", "[geom][ucs_commands]")
{
    Run run;
    run.ucsCommand({"P"});
    CHECK(run.said(MessageId::NoPreviousUcs));
    for (int i = 1; i <= 11; ++i) {
        run.start(CommandName::Ucs);
        run.point(Vec3(i, 0, 0));
    }
    CHECK(run.ucs().origin == Vec3(11, 0, 0));
    for (int i = 10; i >= 1; --i) {
        run.ucsCommand({"P"});
        CHECK(run.ucs().origin == Vec3(i, 0, 0));
    }
    // The World before the first one was dropped: only 10 are kept.
    run.messages.clear();
    run.ucsCommand({"P"});
    CHECK(run.said(MessageId::NoPreviousUcs));
    CHECK(run.ucs().origin == Vec3(1, 0, 0));
}

TEST_CASE("UCS Named: Save, Restore, Delete and the list", "[geom][ucs_commands]")
{
    Run run;
    run.ucsCommand({"Z", "45"});
    const Ucs turned = run.ucs();
    run.ucsCommand({"NA"});
    CHECK(run.prompt() == PromptId::UcsNamedOption);
    run.text("S");
    CHECK(run.prompt() == PromptId::UcsName);
    run.text("World");
    CHECK(run.said(MessageId::UcsNameReserved));
    CHECK(run.prompt() == PromptId::UcsName);
    run.text("a:b");
    CHECK(run.said(MessageId::UcsNameInvalid));
    run.text("Roof 1");
    CHECK_FALSE(run.session.isActive());
    REQUIRE(run.drawing.namedUcs().size() == 1);
    CHECK(run.drawing.namedUcs()[0].ucs == turned);
    // REQ-019-34: the Save is an undo step.
    REQUIRE(run.edits.size() == 1);
    CHECK(run.edits[0].ucsAdded.size() == 1);

    // Save under the same name asks; No asks the name again, Yes replaces.
    run.ucsCommand({"W"});
    run.ucsCommand({"NA", "S", "roof 1"});
    CHECK(run.prompt() == PromptId::UcsReplace);
    run.text("N");
    CHECK(run.prompt() == PromptId::UcsName);
    run.text("ROOF 1");
    run.text("Y");
    CHECK_FALSE(run.session.isActive());
    CHECK(run.drawing.namedUcs()[0].ucs == Ucs{});
    CHECK(run.drawing.namedUcs()[0].name == "ROOF 1");

    run.ucsCommand({"NA", "R", "nothing"});
    CHECK(run.said(MessageId::UcsUnknown));
    CHECK(run.messages.back().names == std::vector<std::string>{"nothing"});
    run.text("roof 1");
    CHECK_FALSE(run.session.isActive());
    CHECK(run.ucs() == Ucs{});

    run.ucsCommand({"NA", "?"});
    CHECK(run.messages.back().id == MessageId::UcsList);
    CHECK(run.messages.back().names == std::vector<std::string>{"ROOF 1"});

    const std::size_t before = run.edits.size();
    run.ucsCommand({"NA", "D", "Roof 1"});
    CHECK(run.drawing.namedUcs().empty());
    REQUIRE(run.edits.size() == before + 1);
    run.drawing.revert(run.edits.back());
    CHECK(run.drawing.namedUcs().size() == 1);
}

TEST_CASE("PLAN asks the application to look at a UCS", "[geom][ucs_commands]")
{
    Run run;
    run.drawing.apply(
        fem::geom::saveUcs(run.drawing, "Side",
                           Ucs{.origin = Vec3(1, 0, 0), .x = Vec3::UnitY(), .y = Vec3::UnitZ()})
            .value());
    run.ucsCommand({"Z", "30"});
    const Ucs current = run.ucs();

    run.start(CommandName::Plan);
    CHECK(run.prompt() == PromptId::PlanOption);
    run.enter();
    CHECK(run.session.takeApplicationRequest() == CommandName::Plan);
    CHECK(run.session.takePlanRequest() == current);

    run.start(CommandName::Plan);
    run.text("W");
    CHECK(run.session.takeApplicationRequest() == CommandName::Plan);
    CHECK(run.session.takePlanRequest() == Ucs{});

    run.start(CommandName::Plan);
    run.text("NA");
    CHECK(run.prompt() == PromptId::PlanName);
    run.text("none");
    CHECK(run.said(MessageId::UcsUnknown));
    CHECK_FALSE(run.session.takeApplicationRequest().has_value());
    run.text("side");
    CHECK(run.session.takeApplicationRequest() == CommandName::Plan);
    CHECK(run.session.takePlanRequest().value_or(Ucs{}).origin == Vec3(1, 0, 0));
    CHECK(run.ucs() == current); // PLAN does not change the UCS
}
