#include <fem/geom/command_input.hpp>
#include <fem/geom/commands.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/mesh_options.hpp>
#include <fem/geom/region.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <numbers>
#include <optional>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

// Feature 026, T05 (REQ-026-05, 08, 18): MESHSWEEP through the session, and
// the edits of the options of regions.

namespace {

using fem::geom::CommandName;
using fem::geom::CommandSession;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::EntityShape;
using fem::geom::InputKind;
using fem::geom::LayerOptions;
using fem::geom::LineEntity;
using fem::geom::Message;
using fem::geom::MessageId;
using fem::geom::OptionId;
using fem::geom::PromptId;
using fem::geom::RegionEdge;
using fem::geom::RegionEntity;
using fem::geom::RegionLoop;
using fem::geom::RegionMeshOptions;
using fem::geom::RegionSweep;
using fem::geom::SweepKind;
using fem::geom::Vec3;

constexpr double kPi = std::numbers::pi;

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
RegionEntity flat(const Vec3& origin)
{
    return RegionEntity{.normal = Vec3::UnitZ(),
                        .loops = {polygon({origin, origin + Vec3(4, 0, 0), origin + Vec3(4, 2, 0),
                                           origin + Vec3(0, 2, 0)})}};
}

// The same standing: 4 along x and 2 along z, about -Y.
RegionEntity standing(const Vec3& origin)
{
    return RegionEntity{.normal = -Vec3::UnitY(),
                        .loops = {polygon({origin, origin + Vec3(4, 0, 0), origin + Vec3(4, 0, 2),
                                           origin + Vec3(0, 0, 2)})}};
}

struct Run
{
    Drawing drawing;
    CommandSession session{drawing};
    std::vector<Message> messages;
    std::vector<DrawingEdit> edits;

    EntityId add(EntityShape shape)
    {
        const Entity entity{
            .id = drawing.nextId(), .shape = std::move(shape), .layer = drawing.currentLayer()};
        drawing.apply({.removed = {}, .added = {entity}});
        return entity.id;
    }
    void start(std::initializer_list<EntityId> preselected = {},
               CommandName name = CommandName::MeshSweep)
    {
        session.start(name, std::vector(preselected));
        drain();
    }
    void type(std::initializer_list<std::string_view> lines)
    {
        for (const std::string_view line : lines) {
            session.feedText(line);
            drain();
        }
    }
    void select(std::initializer_list<EntityId> ids)
    {
        session.feedSelection(std::vector(ids));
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
    [[nodiscard]] std::vector<OptionId> options() const { return session.prompt().options; }
    [[nodiscard]] int count(MessageId id) const
    {
        int n = -1;
        for (const Message& m : messages) {
            n = m.id == id ? m.count : n;
        }
        return n;
    }
    [[nodiscard]] const std::optional<RegionSweep>& sweep(EntityId id) const
    {
        return std::get<RegionEntity>(drawing.find(id)->shape).mesh.sweep;
    }
};

RegionSweep extrusion(const Vec3& vector, const LayerOptions& layers = {})
{
    return {.kind = SweepKind::Extrusion, .vector = vector, .layers = layers};
}

bool isRevolution(const std::optional<RegionSweep>& sweep, const Vec3& point, const Vec3& direction,
                  double angle)
{
    return sweep && sweep->kind == SweepKind::Revolution &&
           (sweep->axisPoint - point).norm() < 1e-12 &&
           (sweep->axisDirection - direction).norm() < 1e-12 &&
           std::abs(sweep->angle - angle) < 1e-12;
}

} // namespace

TEST_CASE("MESHSWEEP is a command with the alias MSW", "[meshsweep]")
{
    CHECK(fem::geom::findCommand("meshsweep") == CommandName::MeshSweep);
    CHECK(fem::geom::findCommand("MSW") == CommandName::MeshSweep);
}

TEST_CASE("MESHSWEEP selects only regions", "[meshsweep]")
{
    Run run;
    const EntityId region = run.add(flat(Vec3::Zero()));
    const EntityId line = run.add(LineEntity{.start = Vec3(0, 5, 0), .end = Vec3(1, 5, 0)});
    run.start();
    CHECK(run.prompt() == PromptId::SelectRegions);

    SECTION("the others are left out with a message")
    {
        run.select({region, line});
        run.enter();
        CHECK(run.count(MessageId::NotRegionsSkipped) == 1);
        CHECK(run.prompt() == PromptId::MeshSweepOption);
        CHECK(run.options() == std::vector{OptionId::Extrusion, OptionId::Revolution,
                                           OptionId::Layers, OptionId::Grading,
                                           OptionId::RemoveSweep});
        run.type({"EXIT"});
        CHECK_FALSE(run.session.isActive());
        CHECK(run.edits.empty());
    }
    SECTION("no region: nothing to do")
    {
        run.select({line});
        run.enter();
        CHECK(run.count(MessageId::NothingSelected) == 0);
        CHECK_FALSE(run.session.isActive());
    }
}

TEST_CASE("MESHSWEEP Extrusion takes a height or a direction", "[meshsweep]")
{
    Run run;
    const EntityId a = run.add(flat(Vec3(1, 1, 3)));
    const EntityId b = run.add(standing(Vec3(10, 0, 0)));
    run.start({a, b});
    run.type({"E"});
    CHECK(run.prompt() == PromptId::SolidHeight);
    CHECK(run.session.inputKind() == InputKind::Number);
    CHECK(run.options() == std::vector{OptionId::Direction});

    SECTION("a height along the normal of each")
    {
        run.type({"0"});
        CHECK(run.count(MessageId::ZeroLength) == 0);
        CHECK(run.prompt() == PromptId::SolidHeight);
        run.type({"5"});
        CHECK(run.sweep(a) == extrusion(Vec3(0, 0, 5)));
        CHECK(run.sweep(b) == extrusion(Vec3(0, -5, 0)));
        CHECK(run.count(MessageId::SweepsSet) == 2);
        CHECK(run.prompt() == PromptId::MeshSweepOption);
        REQUIRE(run.edits.size() == 1);

        // One step, undone and done again.
        run.enter();
        run.drawing.revert(run.edits[0]);
        CHECK_FALSE(run.sweep(a).has_value());
        run.drawing.apply(run.edits[0]);
        CHECK(run.sweep(a) == extrusion(Vec3(0, 0, 5)));
    }
    SECTION("a negative height")
    {
        run.type({"-2.5"});
        CHECK(run.sweep(a) == extrusion(Vec3(0, 0, -2.5)));
    }
    SECTION("a height by a point, over the first region")
    {
        CHECK(run.session.referencePoint() == Vec3(1, 1, 3));
        const auto preview = run.session.preview(Vec3(7, 7, 7));
        REQUIRE(preview.ghosts.size() == 2);
        const auto& end = std::get<RegionEntity>(preview.ghosts[0].shape);
        CHECK((fem::geom::edgeStart(end.loops[0][0]) - Vec3(1, 1, 7)).norm() < 1e-12);
        run.type({"7,7,7"});
        CHECK(run.sweep(a) == extrusion(Vec3(0, 0, 4)));
        CHECK(run.sweep(b) == extrusion(Vec3(0, -4, 0)));
    }
    SECTION("a direction, refused where it lies in the plane")
    {
        run.type({"D"});
        CHECK(run.prompt() == PromptId::FirstPoint);
        run.type({"0,0,0"});
        CHECK(run.prompt() == PromptId::SecondPoint);
        run.type({"1,0,3"}); // oblique for a, in the plane of b
        CHECK(run.sweep(a) == extrusion(Vec3(1, 0, 3)));
        CHECK_FALSE(run.sweep(b).has_value());
        CHECK(run.count(MessageId::SweepsSet) == 1);
        CHECK(run.count(MessageId::SweepDirectionInPlane) == 1);
        CHECK(run.edits.size() == 1);
    }
    SECTION("Enter goes back to the options")
    {
        run.enter();
        CHECK(run.prompt() == PromptId::MeshSweepOption);
        CHECK(run.edits.empty());
    }
}

TEST_CASE("MESHSWEEP Revolution takes an axis and an angle", "[meshsweep]")
{
    Run run;
    const EntityId a = run.add(flat(Vec3(1, 0, 0)));
    run.start({a});
    run.type({"R"});
    CHECK(run.prompt() == PromptId::AxisStart);
    run.type({"0,1,0"});
    CHECK(run.prompt() == PromptId::AxisEndpoint);
    run.type({"0,1,0"});
    CHECK(run.count(MessageId::ZeroLength) == 0);
    run.type({"0,4,0"});
    CHECK(run.prompt() == PromptId::RevolveAngle);
    CHECK(run.session.inputKind() == InputKind::Angle);

    SECTION("degrees, by the right hand")
    {
        run.type({"90"});
        CHECK(isRevolution(run.sweep(a), Vec3(0, 1, 0), Vec3::UnitY(), kPi / 2.0));
        CHECK(run.count(MessageId::SweepsSet) == 1);
        CHECK(run.edits.size() == 1);
    }
    SECTION("a negative angle turns about the opposite axis")
    {
        run.type({"-45"});
        CHECK(isRevolution(run.sweep(a), Vec3(0, 1, 0), -Vec3::UnitY(), kPi / 4.0));
    }
    SECTION("Enter: a whole turn")
    {
        run.enter();
        CHECK(isRevolution(run.sweep(a), Vec3(0, 1, 0), Vec3::UnitY(), 2.0 * kPi));
    }
    SECTION("more than a turn is a whole turn, and none is asked again")
    {
        run.type({"0"});
        CHECK(run.prompt() == PromptId::RevolveAngle);
        run.type({"400"});
        CHECK(isRevolution(run.sweep(a), Vec3(0, 1, 0), Vec3::UnitY(), 2.0 * kPi));
    }
}

TEST_CASE("MESHSWEEP Revolution refuses by reason, and sets the others", "[meshsweep]")
{
    Run run;
    const EntityId beside = run.add(flat(Vec3(1, 0, 0)));
    const EntityId across = run.add(flat(Vec3(-2, 0, 0)));
    const EntityId above1 = run.add(flat(Vec3(1, 0, 3)));
    const EntityId above2 = run.add(flat(Vec3(1, 5, 3)));
    run.start({beside, across, above1, above2});
    run.type({"R", "0,0,0", "0,1,0", "180"});
    CHECK(isRevolution(run.sweep(beside), Vec3::Zero(), Vec3::UnitY(), kPi));
    CHECK_FALSE(run.sweep(across).has_value());
    CHECK_FALSE(run.sweep(above1).has_value());
    CHECK_FALSE(run.sweep(above2).has_value());
    CHECK(run.count(MessageId::SweepsSet) == 1);
    CHECK(run.count(MessageId::SweepAxisCrosses) == 1);
    CHECK(run.count(MessageId::SweepAxisOutOfPlane) == 2);
    CHECK(run.edits.size() == 1);
}

TEST_CASE("MESHSWEEP sets the layers and removes the sweep", "[meshsweep]")
{
    Run run;
    const EntityId a = run.add(flat(Vec3::Zero()));
    const EntityId b = run.add(flat(Vec3(10, 0, 0)));

    SECTION("of the regions with one")
    {
        run.start({a});
        run.type({"E", "3"});
        run.enter();
        run.edits.clear();
        run.start({a, b});
        run.type({"L", "4"});
        CHECK(run.sweep(a) == extrusion(Vec3(0, 0, 3), {.count = 4}));
        CHECK_FALSE(run.sweep(b).has_value());
        CHECK(run.count(MessageId::SweepsSet) == 1);
        run.type({"G", "B", "2"});
        const LayerOptions graded{.count = 4, .grading = LayerOptions::Grading::Both, .ratio = 2.0};
        CHECK(run.sweep(a) == extrusion(Vec3(0, 0, 3), graded));
        CHECK(run.edits.size() == 2);

        // Another sweep keeps the layers; the first one of b takes them.
        run.type({"E", "6"});
        CHECK(run.sweep(a) == extrusion(Vec3(0, 0, 6), graded));
        CHECK(run.sweep(b) == extrusion(Vec3(0, 0, 6), graded));

        run.type({"X"});
        CHECK_FALSE(run.sweep(a).has_value());
        CHECK_FALSE(run.sweep(b).has_value());
        CHECK(run.count(MessageId::SweepsRemoved) == 2);
        CHECK(run.edits.size() == 4);
        run.type({"REMOVE"}); // nothing left to remove
        CHECK(run.edits.size() == 4);
        run.enter();
        run.drawing.revert(run.edits.back());
        CHECK(run.sweep(a) == extrusion(Vec3(0, 0, 6), graded));
    }
    SECTION("a grading on a whole turn is taken")
    {
        run.start({b});
        run.type({"R", "0,0,0", "0,1,0", "360", "G", "S", "3"});
        const RegionSweep sweep = run.sweep(b).value_or(RegionSweep{});
        CHECK(sweep.layers.grading == LayerOptions::Grading::Start);
        CHECK(sweep.layers.ratio == 3.0);
    }
}

// REQ-021-23: a region made anew by a boolean has the default options.
TEST_CASE("a boolean of regions clears the sweep", "[meshsweep]")
{
    Run run;
    RegionEntity first = flat(Vec3::Zero());
    first.mesh.sweep = extrusion(Vec3(0, 0, 3), {.count = 5});
    RegionEntity second = flat(Vec3(2, 0, 0));
    second.mesh.sweep = extrusion(Vec3(0, 0, 9));
    const EntityId a = run.add(first);
    const EntityId b = run.add(second);
    run.start({a, b}, CommandName::Union);
    REQUIRE(run.drawing.entities().size() == 1);
    CHECK(std::get<RegionEntity>(run.drawing.entities().front().shape).mesh == RegionMeshOptions{});
    REQUIRE(run.edits.size() == 1);
    run.drawing.revert(run.edits.front());
    CHECK(run.sweep(a) == first.mesh.sweep);
}

TEST_CASE("changeRegionMesh leaves out what does not change", "[meshsweep]")
{
    Run run;
    const EntityId a = run.add(flat(Vec3::Zero()));
    RegionEntity sized = flat(Vec3(10, 0, 0));
    sized.mesh.size = 0.5;
    const EntityId b = run.add(sized);
    const EntityId line = run.add(LineEntity{.start = Vec3::Zero(), .end = Vec3(1, 0, 0)});
    const std::array ids = {a, b, line, EntityId{999}};
    const auto half = [](RegionMeshOptions& mesh) { mesh.size = 0.5; };

    const DrawingEdit edit = fem::geom::changeRegionMesh(run.drawing, ids, half);
    REQUIRE(edit.added.size() == 1);
    CHECK(edit.added.front().id == a);
    REQUIRE(edit.removed.size() == 1);
    CHECK(edit.removed.front().id == a);
    CHECK(std::get<RegionEntity>(edit.removed.front().shape).mesh == RegionMeshOptions{});
    run.drawing.apply(edit);
    CHECK(fem::geom::changeRegionMesh(run.drawing, ids, half).empty());
    CHECK(fem::geom::changeSolidMesh(run.drawing, ids, [](fem::geom::SolidMeshOptions& mesh) {
              mesh.size = 0.5;
          }).empty());
}

// REQ-026-23: the copy takes the face targets of the original, edge by edge,
// so the edit tells that its loops are reversed.
TEST_CASE("the mirrored copy of a swept region tells its loops reversed", "[meshsweep]")
{
    using fem::geom::Derivation;
    Run run;
    RegionEntity swept = flat(Vec3(1, 0, 0));
    swept.mesh.sweep = extrusion(Vec3(0, 0, 3));
    const EntityId plain = run.add(flat(Vec3(1, 5, 0)));
    const EntityId id = run.add(swept);

    SECTION("MIRROR keeping the original")
    {
        run.start({plain, id}, CommandName::Mirror);
        run.type({"0,0,0", "0,1,0", "N"});
    }
    SECTION("the mirror grip with Copy")
    {
        run.session.startGrip(std::vector{plain, id}, Vec3(3, 1, 0));
        REQUIRE(run.session.gripActive());
        for (int i = 0; i < 5 && run.prompt() != PromptId::GripMirror; ++i) {
            run.type({""});
        }
        REQUIRE(run.prompt() == PromptId::GripMirror);
        run.type({"B", "0,0,0", "C", "0,1,0"});
        run.enter();
    }
    REQUIRE(run.edits.size() == 1);
    const DrawingEdit& edit = run.edits.front();
    CHECK(edit.removed.empty());
    REQUIRE(edit.copies.size() == 2);
    CHECK(edit.copies[1].first == id);
    const EntityId copy = edit.copies[1].second;
    REQUIRE(edit.derived.size() == 1); // no targets go to the copy of `plain`
    CHECK(edit.derived[0] ==
          Derivation{.kind = Derivation::Kind::Reversed, .entity = copy, .from = {copy}});
    // Edge i of the copy is the image of edge 3 - i.
    const auto& loop = std::get<RegionEntity>(run.drawing.find(copy)->shape).loops[0];
    REQUIRE(loop.size() == 4);
    for (std::size_t i = 0; i < 4; ++i) {
        const Vec3 end = fem::geom::edgeEnd(swept.loops[0][3 - i]);
        CHECK((fem::geom::edgeStart(loop[i]) - Vec3(-end.x(), end.y(), 0)).norm() < 1e-9);
    }
}

TEST_CASE("a turned copy of a swept region has no loops reversed", "[meshsweep]")
{
    Run run;
    RegionEntity swept = flat(Vec3(1, 0, 0));
    swept.mesh.sweep = extrusion(Vec3(0, 0, 3));
    const EntityId id = run.add(swept);
    run.start({id}, CommandName::Rotate);
    run.type({"0,0,0", "C", "90"});
    REQUIRE(run.edits.size() == 1);
    CHECK(run.edits.front().copies.size() == 1);
    CHECK(run.edits.front().derived.empty());
}
