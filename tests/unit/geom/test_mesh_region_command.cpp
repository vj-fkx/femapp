#include <fem/geom/command_input.hpp>
#include <fem/geom/commands.hpp>
#include <fem/geom/drawing.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

// Feature 021, T09 (design §5.10; REQ-021-20, 22, 23): MESHREGION through
// the session; feature 022, T11 (design §5.11, REQ-022-15): its Method and
// Size.

namespace {

using fem::geom::CommandName;
using fem::geom::CommandSession;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::EntityShape;
using fem::geom::LineEntity;
using fem::geom::Message;
using fem::geom::MessageId;
using fem::geom::OptionId;
using fem::geom::PointEntity;
using fem::geom::PromptId;
using fem::geom::RegionEdge;
using fem::geom::RegionElement;
using fem::geom::RegionEntity;
using fem::geom::RegionLoop;
using fem::geom::RegionMeshOptions;
using fem::geom::RegionMethod;
using fem::geom::Vec3;

// A closed polygon of lines through `points`.
RegionLoop polygon(const std::vector<Vec3>& points)
{
    RegionLoop loop;
    for (std::size_t i = 0; i < points.size(); ++i) {
        loop.push_back(RegionEdge{
            .shape = LineEntity{.start = points[i], .end = points[(i + 1) % points.size()]}});
    }
    return loop;
}

// The rectangle 4 x 2 from `origin`, counterclockwise about +Z.
RegionEntity rectangle(const Vec3& origin = Vec3::Zero())
{
    return RegionEntity{.normal = Vec3::UnitZ(),
                        .loops = {polygon({origin, origin + Vec3(4, 0, 0), origin + Vec3(4, 2, 0),
                                           origin + Vec3(0, 2, 0)})}};
}

bool near(const Vec3& a, const Vec3& b)
{
    return (a - b).norm() <= 1e-9;
}

struct Run
{
    Drawing drawing;
    CommandSession session{drawing};
    std::vector<Message> messages;
    std::vector<DrawingEdit> edits;

    EntityId add(EntityShape shape)
    {
        const Entity entity{.id = drawing.nextId(),
                            .shape = std::move(shape),
                            .layer = drawing.currentLayer(),
                            .color = std::nullopt};
        drawing.apply({.removed = {}, .added = {entity}});
        return entity.id;
    }
    void start(CommandName name, std::span<const EntityId> preselected = {})
    {
        session.start(name, preselected);
        drain();
    }
    void type(std::initializer_list<std::string_view> lines)
    {
        for (const std::string_view line : lines) {
            session.feedText(line);
            drain();
        }
    }
    void point(const Vec3& p)
    {
        session.feedPoint(p);
        drain();
    }
    void select(std::span<const EntityId> ids)
    {
        session.feedSelection(ids);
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
    [[nodiscard]] PromptId prompt() const { return session.prompt().id; }
    [[nodiscard]] int count(MessageId id) const
    {
        const auto found =
            std::ranges::find_if(messages, [id](const Message& m) { return m.id == id; });
        return found == messages.end() ? -1 : found->count;
    }
    [[nodiscard]] bool said(MessageId id) const { return count(id) >= 0; }
    [[nodiscard]] const RegionMeshOptions& mesh(EntityId id) const
    {
        return std::get<RegionEntity>(drawing.find(id)->shape).mesh;
    }
    // The point ghosts of the preview: the corners marked.
    [[nodiscard]] std::vector<Vec3> marked() const
    {
        std::vector<Vec3> points;
        for (const Entity& ghost : session.preview(std::nullopt).ghosts) {
            if (const auto* p = std::get_if<PointEntity>(&ghost.shape)) {
                points.push_back(p->position);
            }
        }
        return points;
    }
};

bool hasPoint(const std::vector<Vec3>& points, const Vec3& p)
{
    return std::ranges::any_of(points, [&](const Vec3& q) { return near(q, p); });
}

} // namespace

TEST_CASE("MESHREGION is a command with the alias MR", "[region][meshregion]")
{
    CHECK(fem::geom::findCommand("meshregion") == CommandName::MeshRegion);
    CHECK(fem::geom::findCommand("MR") == CommandName::MeshRegion);
    CHECK(fem::geom::commandText(CommandName::MeshRegion) == "MESHREGION");
}

TEST_CASE("MESHREGION selects only regions", "[region][meshregion]")
{
    Run run;
    const EntityId region = run.add(rectangle());
    const EntityId line = run.add(LineEntity{.start = Vec3(0, 5, 0), .end = Vec3(1, 5, 0)});
    run.start(CommandName::MeshRegion);
    CHECK(run.prompt() == PromptId::SelectRegions);
    CHECK(run.session.wantsSelection());

    SECTION("The others are left out with a message")
    {
        const std::array ids = {region, line};
        run.select(ids);
        run.enter();
        CHECK(run.count(MessageId::NotRegionsSkipped) == 1);
        CHECK(run.prompt() == PromptId::MeshRegionOption);
        CHECK(run.session.prompt().options == std::vector{OptionId::Corners, OptionId::Divisions,
                                                          OptionId::ElementType, OptionId::Method,
                                                          OptionId::Size});
        run.enter(); // <exit>
        CHECK_FALSE(run.session.isActive());
        CHECK(run.edits.empty());
    }
    SECTION("No region: nothing to do")
    {
        const std::array ids = {line};
        run.select(ids);
        run.enter();
        CHECK(run.said(MessageId::NothingSelected));
        CHECK_FALSE(run.session.isActive());
    }
    SECTION("A selection made before skips the question")
    {
        run.session.cancel();
        const std::array ids = {region};
        run.start(CommandName::MeshRegion, ids);
        CHECK(run.prompt() == PromptId::MeshRegionOption);
    }
}

TEST_CASE("MESHREGION Type sets the element", "[region][meshregion]")
{
    Run run;
    const EntityId region = run.add(rectangle());
    const std::array ids = {region};
    run.start(CommandName::MeshRegion, ids);

    run.type({"T"});
    CHECK(run.prompt() == PromptId::MeshElementType);
    CHECK(run.session.prompt().options == std::vector{OptionId::Quad, OptionId::Tri});
    run.type({"TRI"});
    CHECK(run.mesh(region).element == RegionElement::Tri);
    CHECK(run.count(MessageId::MeshOptionsSet) == 1);
    CHECK(run.prompt() == PromptId::MeshRegionOption);
    // REQ-021-20: one undo step, while the command still runs.
    REQUIRE(run.edits.size() == 1);
    CHECK(run.session.isActive());

    // Enter takes the default, Quad.
    run.type({"T"});
    run.enter();
    CHECK(run.mesh(region).element == RegionElement::Quad);
    CHECK(run.edits.size() == 2);

    // The same type again changes nothing, and makes no step.
    run.type({"T", "Q"});
    CHECK(run.edits.size() == 2);
}

TEST_CASE("MESHREGION Divisions sets both directions", "[region][meshregion]")
{
    Run run;
    const EntityId region = run.add(rectangle());
    const std::array ids = {region};
    run.start(CommandName::MeshRegion, ids);

    run.type({"D"});
    CHECK(run.prompt() == PromptId::MeshDivisions1);
    CHECK(run.session.inputKind() == fem::geom::InputKind::Number);
    CHECK(run.session.prompt().options == std::vector{OptionId::Auto});

    SECTION("Whole numbers of 1 or more")
    {
        run.type({"0"});
        CHECK(run.said(MessageId::BadDivisions));
        CHECK(run.prompt() == PromptId::MeshDivisions1);
        run.messages.clear();
        run.type({"2.5"});
        CHECK(run.said(MessageId::BadDivisions));
        run.type({"3"});
        CHECK(run.prompt() == PromptId::MeshDivisions2);
        run.type({"-1"});
        CHECK(run.prompt() == PromptId::MeshDivisions2);
        run.type({"5"});
        CHECK(run.mesh(region).divisions == std::array{3, 5});
        CHECK(run.prompt() == PromptId::MeshRegionOption);
        CHECK(run.edits.size() == 1);

        // Auto takes them away.
        run.type({"D", "A"});
        CHECK_FALSE(run.mesh(region).divisions.has_value());
        CHECK(run.edits.size() == 2);
    }
    SECTION("Enter goes back with nothing changed")
    {
        run.type({"3"});
        run.enter();
        CHECK(run.prompt() == PromptId::MeshRegionOption);
        CHECK_FALSE(run.mesh(region).divisions.has_value());
        CHECK(run.edits.empty());
    }
}

TEST_CASE("MESHREGION applies Type and Divisions to every region chosen", "[region][meshregion]")
{
    Run run;
    const EntityId a = run.add(rectangle());
    const EntityId b = run.add(rectangle(Vec3(10, 0, 0)));
    const std::array ids = {a, b};
    run.start(CommandName::MeshRegion, ids);

    run.type({"T", "T"});
    REQUIRE(run.edits.size() == 1);
    CHECK(run.edits.front().added.size() == 2);
    CHECK(run.count(MessageId::MeshOptionsSet) == 2);
    CHECK(run.mesh(a).element == RegionElement::Tri);
    CHECK(run.mesh(b).element == RegionElement::Tri);

    run.type({"D", "2", "4"});
    CHECK(run.mesh(a).divisions == std::array{2, 4});
    CHECK(run.mesh(b).divisions == std::array{2, 4});

    // Design §5.10: the corners of one region at a time.
    run.type({"C"});
    CHECK(run.said(MessageId::MeshCornersOneRegion));
    CHECK(run.prompt() == PromptId::MeshRegionOption);
}

TEST_CASE("MESHREGION Corners picks points on the outer loop", "[region][meshregion]")
{
    Run run;
    const EntityId region = run.add(rectangle());
    const std::array ids = {region};
    run.start(CommandName::MeshRegion, ids);

    run.type({"C"});
    CHECK(run.prompt() == PromptId::MeshCorner1);
    CHECK(run.session.wantsPoint());
    CHECK(run.session.prompt().options == std::vector{OptionId::Auto});

    SECTION("Four corners")
    {
        run.point(Vec3(0, 0, 0));
        CHECK(run.prompt() == PromptId::MeshCorner2);
        run.point(Vec3(4, 0, 0));
        CHECK(run.prompt() == PromptId::MeshCorner3);
        run.point(Vec3(4, 2, 0));
        CHECK(run.prompt() == PromptId::MeshCorner4);
        run.point(Vec3(0, 2, 0));
        CHECK(run.prompt() == PromptId::MeshRegionOption);
        const auto& corners = run.mesh(region).corners;
        REQUIRE(corners.size() == 4);
        CHECK(near(corners[2], Vec3(4, 2, 0)));
        CHECK(run.edits.size() == 1);

        // Auto takes the corners picked away.
        run.type({"C", "A"});
        CHECK(run.mesh(region).corners.empty());
        CHECK(run.prompt() == PromptId::MeshRegionOption);
        CHECK(run.edits.size() == 2);
    }
    SECTION("Three corners, with Enter at the fourth")
    {
        run.point(Vec3(0, 0, 0));
        run.point(Vec3(4, 0, 0));
        run.point(Vec3(2, 2, 0)); // on a side: a corner may be anywhere on the loop
        run.enter();
        REQUIRE(run.mesh(region).corners.size() == 3);
        CHECK(run.prompt() == PromptId::MeshRegionOption);
    }
    SECTION("A point off the loop is refused and asked again")
    {
        run.point(Vec3(2, 1, 0));
        CHECK(run.said(MessageId::MeshCornerOffBoundary));
        CHECK(run.prompt() == PromptId::MeshCorner1);
        // Near the loop, it is put on it.
        run.point(Vec3(1, 1e-12, 0));
        CHECK(run.prompt() == PromptId::MeshCorner2);
        // The same corner twice is refused.
        run.point(Vec3(1, 0, 0));
        CHECK(run.said(MessageId::InvalidInput));
        CHECK(run.prompt() == PromptId::MeshCorner2);
    }
    SECTION("Enter before the third changes nothing")
    {
        run.point(Vec3(0, 0, 0));
        run.point(Vec3(4, 0, 0));
        run.enter();
        CHECK(run.prompt() == PromptId::MeshRegionOption);
        CHECK(run.mesh(region).corners.empty());
        CHECK(run.edits.empty());
    }
    SECTION("Esc while picking changes nothing")
    {
        run.point(Vec3(0, 0, 0));
        run.session.cancel();
        run.drain();
        CHECK_FALSE(run.session.isActive());
        CHECK(run.mesh(region).corners.empty());
        CHECK(run.edits.empty());
    }
}

TEST_CASE("MESHREGION: each option is undone by its edit", "[region][meshregion]")
{
    Run run;
    const EntityId region = run.add(rectangle());
    const std::array ids = {region};
    run.start(CommandName::MeshRegion, ids);
    run.type({"T", "T", "D", "2", "3", "C"});
    run.point(Vec3(0, 0, 0));
    run.point(Vec3(4, 0, 0));
    run.point(Vec3(4, 2, 0));
    run.enter();
    run.enter(); // <exit>
    CHECK_FALSE(run.session.isActive());
    REQUIRE(run.edits.size() == 3);

    // The last undone first: the corners, then the divisions, then the type.
    run.drawing.revert(run.edits[2]);
    CHECK(run.mesh(region).corners.empty());
    CHECK(run.mesh(region).divisions == std::array{2, 3});
    run.drawing.revert(run.edits[1]);
    CHECK_FALSE(run.mesh(region).divisions.has_value());
    CHECK(run.mesh(region).element == RegionElement::Tri);
    run.drawing.revert(run.edits[0]);
    CHECK(run.mesh(region) == RegionMeshOptions{});

    // And done again.
    for (const DrawingEdit& edit : run.edits) {
        run.drawing.apply(edit);
    }
    CHECK(run.mesh(region).corners.size() == 3);
}

TEST_CASE("MESHREGION previews the corners numbered", "[region][meshregion]")
{
    Run run;
    const EntityId region = run.add(rectangle());
    const std::array ids = {region};
    run.start(CommandName::MeshRegion, ids);

    // REQ-021-22: the automatic corners, each with its number.
    const std::vector<Vec3> automatic = run.marked();
    CHECK(automatic.size() == 4);
    for (const Vec3& corner : {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 2, 0), Vec3(0, 2, 0)}) {
        CHECK(hasPoint(automatic, corner));
    }
    const auto ghosts = run.session.preview(std::nullopt).ghosts;
    const auto strokes = std::ranges::count_if(
        ghosts, [](const Entity& g) { return std::holds_alternative<LineEntity>(g.shape); });
    CHECK(strokes >= 4); // the digits 1 to 4

    // While picking: the corners picked so far.
    run.type({"C"});
    CHECK(run.marked().empty());
    run.point(Vec3(2, 0, 0));
    run.point(Vec3(4, 2, 0));
    const std::vector<Vec3> picked = run.marked();
    REQUIRE(picked.size() == 2);
    CHECK(near(picked[0], Vec3(2, 0, 0)));
    CHECK(near(picked[1], Vec3(4, 2, 0)));
}

TEST_CASE("MESHREGION says why a region has no corners to use", "[region][meshregion]")
{
    Run run;
    RegionEntity holed = rectangle();
    holed.loops.push_back(
        polygon({Vec3(1, 0.5, 0), Vec3(1, 1.5, 0), Vec3(3, 1.5, 0), Vec3(3, 0.5, 0)}));
    const EntityId region = run.add(holed);
    const std::array ids = {region};
    run.start(CommandName::MeshRegion, ids);
    CHECK(run.count(MessageId::MeshRegionHoles) == 1);
    CHECK(run.marked().empty());
}

TEST_CASE("MESHREGION corners follow a MOVE", "[region][meshregion]")
{
    Run run;
    const EntityId region = run.add(rectangle());
    const std::array ids = {region};
    run.start(CommandName::MeshRegion, ids);
    run.type({"C"});
    run.point(Vec3(0, 0, 0));
    run.point(Vec3(4, 0, 0));
    run.point(Vec3(4, 2, 0));
    run.enter();
    run.enter();

    // REQ-021-23: the options go with the region.
    run.start(CommandName::Move, ids);
    run.point(Vec3(0, 0, 0));
    run.point(Vec3(1, 1, 0));
    const auto& corners = run.mesh(region).corners;
    REQUIRE(corners.size() == 3);
    CAPTURE(corners[0].x(), corners[0].y(), corners[1].x(), corners[1].y(), corners[2].x(),
            corners[2].y());
    CHECK(near(corners[0], Vec3(1, 1, 0)));
    CHECK(near(corners[2], Vec3(5, 3, 0)));
}

// T11 (REQ-022-15): Method sets Free or Structured, one undo step each;
// Enter keeps what each region has.
TEST_CASE("MESHREGION Method sets the mesh method", "[region][meshregion]")
{
    Run run;
    const EntityId region = run.add(rectangle());
    const std::array ids = {region};
    run.start(CommandName::MeshRegion, ids);
    CHECK(run.mesh(region).method == RegionMethod::Free);

    run.type({"M"});
    CHECK(run.prompt() == PromptId::MeshMethod);
    CHECK(run.session.prompt().options == std::vector{OptionId::Free, OptionId::Structured});
    run.type({"S"});
    CHECK(run.mesh(region).method == RegionMethod::Structured);
    CHECK(run.prompt() == PromptId::MeshRegionOption);
    CHECK(run.count(MessageId::MeshOptionsSet) == 1);
    REQUIRE(run.edits.size() == 1);

    SECTION("Enter keeps it")
    {
        run.type({"M"});
        run.enter();
        CHECK(run.prompt() == PromptId::MeshRegionOption);
        CHECK(run.mesh(region).method == RegionMethod::Structured);
        CHECK(run.edits.size() == 1);
    }
    SECTION("The same again changes nothing; Free does")
    {
        run.type({"M", "STRUCTURED"});
        CHECK(run.edits.size() == 1);
        run.type({"M", "F"});
        CHECK(run.mesh(region).method == RegionMethod::Free);
        REQUIRE(run.edits.size() == 2);
        // Undone, one step each.
        run.drawing.revert(run.edits[1]);
        CHECK(run.mesh(region).method == RegionMethod::Structured);
        run.drawing.revert(run.edits[0]);
        CHECK(run.mesh(region).method == RegionMethod::Free);
    }
}

// T11 (REQ-022-15): Size takes a length > 0; Auto clears it; anything else
// is refused and asked again.
TEST_CASE("MESHREGION Size sets the element size", "[region][meshregion]")
{
    Run run;
    const EntityId region = run.add(rectangle());
    const std::array ids = {region};
    run.start(CommandName::MeshRegion, ids);

    run.type({"S"});
    CHECK(run.prompt() == PromptId::MeshSize);
    CHECK(run.session.inputKind() == fem::geom::InputKind::Number);
    CHECK(run.session.prompt().options == std::vector{OptionId::Auto});

    SECTION("Refused, then set")
    {
        run.type({"0"});
        CHECK(run.said(MessageId::BadSize));
        CHECK(run.prompt() == PromptId::MeshSize);
        run.messages.clear();
        run.type({"-2"});
        CHECK(run.said(MessageId::BadSize));
        CHECK(run.edits.empty());
        run.type({"0.25"});
        REQUIRE(run.mesh(region).size.has_value());
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
        CHECK(*run.mesh(region).size == 0.25);
        CHECK(run.prompt() == PromptId::MeshRegionOption);
        CHECK(run.edits.size() == 1);

        // Auto takes it away, a step of its own.
        run.type({"S", "A"});
        CHECK_FALSE(run.mesh(region).size.has_value());
        REQUIRE(run.edits.size() == 2);
        run.drawing.revert(run.edits[1]);
        CHECK(run.mesh(region).size == std::optional{0.25});
    }
    SECTION("Enter keeps it")
    {
        run.enter();
        CHECK(run.prompt() == PromptId::MeshRegionOption);
        CHECK_FALSE(run.mesh(region).size.has_value());
        CHECK(run.edits.empty());
    }
}

// T11 (REQ-022-15): the method and the size go to every region chosen,
// one step for all.
TEST_CASE("MESHREGION Method and Size apply to every region chosen", "[region][meshregion]")
{
    Run run;
    const EntityId a = run.add(rectangle());
    const EntityId b = run.add(rectangle(Vec3(10, 0, 0)));
    const std::array ids = {a, b};
    run.start(CommandName::MeshRegion, ids);
    run.type({"M", "S", "S", "1.5"});
    REQUIRE(run.edits.size() == 2);
    CHECK(run.edits[0].added.size() == 2);
    CHECK(run.edits[1].added.size() == 2);
    for (const EntityId id : ids) {
        CHECK(run.mesh(id).method == RegionMethod::Structured);
        CHECK(run.mesh(id).size == std::optional{1.5});
    }
    CHECK(run.count(MessageId::MeshOptionsSet) == 2);
}

// T11 (REQ-022-02, 15): MOVE keeps the method and the size; SCALE scales the
// size with the region.
TEST_CASE("MESHREGION method and size follow MOVE and SCALE", "[region][meshregion]")
{
    Run run;
    const EntityId region = run.add(rectangle());
    const std::array ids = {region};
    run.start(CommandName::MeshRegion, ids);
    run.type({"M", "S", "S", "0.5"});
    run.enter(); // <exit>
    REQUIRE_FALSE(run.session.isActive());

    run.start(CommandName::Move, ids);
    run.point(Vec3(0, 0, 0));
    run.point(Vec3(1, 1, 0));
    CHECK(run.mesh(region).method == RegionMethod::Structured);
    CHECK(run.mesh(region).size == std::optional{0.5});

    run.start(CommandName::Scale, ids);
    run.point(Vec3(1, 1, 0));
    run.type({"3"});
    REQUIRE(run.mesh(region).size.has_value());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    CHECK(std::abs(*run.mesh(region).size - 1.5) <= 1e-12);
    CHECK(run.mesh(region).method == RegionMethod::Structured);
}
