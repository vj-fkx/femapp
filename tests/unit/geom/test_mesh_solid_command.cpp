#include <fem/geom/command_input.hpp>
#include <fem/geom/commands.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <initializer_list>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

// Feature 026, T05 (REQ-026-08, 17, 18): MESHSOLID through the session.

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
using fem::geom::RegionElement;
using fem::geom::RegionMethod;
using fem::geom::SolidEntity;
using fem::geom::SolidMeshOptions;
using fem::geom::SweepKind;
using fem::geom::Vec3;

SolidEntity block(const Vec3& corner, const Vec3& size)
{
    auto solid = fem::geom::makeBox(fem::geom::WorkPlane{}, corner, size, 1e-9);
    REQUIRE(solid.has_value());
    return *solid;
}

SolidEntity cylinder()
{
    auto solid = fem::geom::makeCylinder(Vec3(20, 0, 0), Vec3(20, 0, 4), 1.0, Vec3::UnitX(), 1e-9);
    REQUIRE(solid.has_value());
    return *solid;
}

// Two blocks in steps: neither an extrusion nor a revolution.
SolidEntity steps()
{
    const std::array first = {block(Vec3(0, 0, 0), Vec3(4, 4, 2))};
    const std::array second = {block(Vec3(1, 1, 2), Vec3(2, 2, 2))};
    const auto result =
        fem::geom::solidBoolean(fem::geom::RegionBoolean::Union, first, second, 1e-9);
    REQUIRE(result.has_value());
    REQUIRE(result->size() == 1);
    return result->front();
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
    void start(std::initializer_list<EntityId> preselected = {})
    {
        session.start(CommandName::MeshSolid, std::vector(preselected));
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
    // The count of the last message `id`; -1 without one.
    [[nodiscard]] int count(MessageId id) const
    {
        int n = -1;
        for (const Message& m : messages) {
            n = m.id == id ? m.count : n;
        }
        return n;
    }
    [[nodiscard]] const SolidMeshOptions& mesh(EntityId id) const
    {
        return std::get<SolidEntity>(drawing.find(id)->shape).mesh;
    }
};

} // namespace

TEST_CASE("MESHSOLID is a command with the alias MSO", "[meshsolid]")
{
    CHECK(fem::geom::findCommand("meshsolid") == CommandName::MeshSolid);
    CHECK(fem::geom::findCommand("MSO") == CommandName::MeshSolid);
}

TEST_CASE("MESHSOLID selects only solids", "[meshsolid]")
{
    Run run;
    const EntityId box = run.add(block(Vec3::Zero(), Vec3(4, 2, 1)));
    const EntityId line = run.add(LineEntity{.start = Vec3(0, 5, 0), .end = Vec3(1, 5, 0)});
    run.start();
    CHECK(run.prompt() == PromptId::SelectSolids);
    CHECK(run.session.wantsSelection());

    SECTION("the others are left out with a message")
    {
        run.select({box, line});
        run.enter();
        CHECK(run.count(MessageId::NotSolidsSkipped) == 1);
        CHECK(run.prompt() == PromptId::MeshSolidOption);
        CHECK(run.options() == std::vector{OptionId::Size, OptionId::Element, OptionId::Method,
                                           OptionId::Layers, OptionId::Grading, OptionId::SweepMode,
                                           OptionId::MeshKind});
        run.enter();
        CHECK_FALSE(run.session.isActive());
        CHECK(run.edits.empty());
    }
    SECTION("no solid: nothing to do")
    {
        run.select({line});
        run.enter();
        CHECK(run.count(MessageId::NothingSelected) == 0);
        CHECK_FALSE(run.session.isActive());
    }
    SECTION("a selection made before skips the question")
    {
        run.session.cancel();
        run.start({box});
        CHECK(run.prompt() == PromptId::MeshSolidOption);
        run.type({"X"});
        CHECK_FALSE(run.session.isActive());
    }
}

TEST_CASE("MESHSOLID sets the size, the element and the method", "[meshsolid]")
{
    Run run;
    const EntityId a = run.add(block(Vec3::Zero(), Vec3(4, 2, 1)));
    const EntityId b = run.add(cylinder());
    const SolidEntity before = std::get<SolidEntity>(run.drawing.find(a)->shape);
    run.start({a, b});

    SECTION("size")
    {
        run.type({"S"});
        CHECK(run.prompt() == PromptId::MeshSize);
        CHECK(run.session.inputKind() == InputKind::Number);
        CHECK(run.options() == std::vector{OptionId::Auto});
        run.type({"0"});
        CHECK(run.count(MessageId::BadSize) == 0);
        CHECK(run.prompt() == PromptId::MeshSize);
        run.type({"0.25"});
        CHECK(run.mesh(a).size == 0.25);
        CHECK(run.mesh(b).size == 0.25);
        CHECK(run.count(MessageId::SolidMeshOptionsSet) == 2);
        CHECK(run.edits.size() == 1);
        run.type({"S"});
        run.enter(); // keeps it
        CHECK(run.mesh(a).size == 0.25);
        run.type({"SIZE", "AUTO"});
        CHECK_FALSE(run.mesh(a).size.has_value());
        CHECK(run.edits.size() == 2);
    }
    SECTION("element")
    {
        run.type({"E"});
        CHECK(run.prompt() == PromptId::MeshSolidElement);
        CHECK(run.options() == std::vector{OptionId::Hexahedra, OptionId::Prisms});
        run.type({"P"});
        CHECK(run.mesh(a).element == RegionElement::Tri);
        run.type({"ELEMENT"});
        run.enter(); // keeps it
        CHECK(run.mesh(a).element == RegionElement::Tri);
        CHECK(run.edits.size() == 1);
        run.type({"E", "H"});
        CHECK(run.mesh(a).element == RegionElement::Quad);
        CHECK(run.edits.size() == 2);
        // The same again changes nothing, and makes no step.
        run.type({"E", "H"});
        CHECK(run.edits.size() == 2);
    }
    SECTION("method")
    {
        run.type({"M"});
        CHECK(run.prompt() == PromptId::MeshMethod);
        run.type({"S"});
        CHECK(run.mesh(a).method == RegionMethod::Structured);
        run.type({"M", "F"});
        CHECK(run.mesh(a).method == RegionMethod::Free);
        CHECK(run.edits.size() == 2);
    }
    SECTION("each option is an undo step, and the shape stays")
    {
        run.type({"S", "0.5", "E", "P"});
        REQUIRE(run.edits.size() == 2);
        CHECK(std::get<SolidEntity>(run.drawing.find(a)->shape).shape == before.shape);
        run.enter();
        run.drawing.revert(run.edits[1]);
        CHECK(run.mesh(a) == SolidMeshOptions{.size = 0.5});
        run.drawing.revert(run.edits[0]);
        CHECK(run.mesh(a) == SolidMeshOptions{});
        run.drawing.apply(run.edits[0]);
        run.drawing.apply(run.edits[1]);
        CHECK(run.mesh(a) == SolidMeshOptions{.size = 0.5, .element = RegionElement::Tri});
        CHECK(run.mesh(b) == SolidMeshOptions{.size = 0.5, .element = RegionElement::Tri});
    }
    CHECK(run.count(MessageId::InvalidInput) == -1);
}

TEST_CASE("MESHSOLID sets the layers and their grading", "[meshsolid]")
{
    Run run;
    const EntityId a = run.add(block(Vec3::Zero(), Vec3(4, 2, 1)));
    run.start({a});

    SECTION("a whole number of layers, or automatic")
    {
        run.type({"L"});
        CHECK(run.prompt() == PromptId::MeshLayers);
        CHECK(run.options() == std::vector{OptionId::Auto});
        run.type({"2.5"});
        CHECK(run.count(MessageId::BadDivisions) == 0);
        run.type({"0"});
        CHECK(run.prompt() == PromptId::MeshLayers);
        run.type({"6"});
        CHECK(run.mesh(a).layers.count == 6);
        run.type({"L"});
        run.enter();
        CHECK(run.mesh(a).layers.count == 6);
        run.type({"L", "A"});
        CHECK_FALSE(run.mesh(a).layers.count.has_value());
        CHECK(run.edits.size() == 2);
    }
    SECTION("grading")
    {
        run.type({"G"});
        CHECK(run.prompt() == PromptId::MeshGrading);
        CHECK(run.options() == std::vector{OptionId::GradeNone, OptionId::GradeStart,
                                           OptionId::GradeEnd, OptionId::GradeBoth});
        run.type({"S"});
        CHECK(run.prompt() == PromptId::MeshGradingRatio);
        CHECK(run.session.inputKind() == InputKind::Number);
        CHECK(run.edits.empty()); // the ratio is part of the same step
        run.type({"0.5"});
        CHECK(run.count(MessageId::BadGradingRatio) == 0);
        run.type({"4"});
        CHECK(run.mesh(a).layers ==
              LayerOptions{.grading = LayerOptions::Grading::Start, .ratio = 4.0});
        run.type({"G", "E", "1"});
        CHECK(run.mesh(a).layers == LayerOptions{.grading = LayerOptions::Grading::End});
        run.type({"G", "B", "3"});
        CHECK(run.mesh(a).layers ==
              LayerOptions{.grading = LayerOptions::Grading::Both, .ratio = 3.0});
        run.type({"G", "S"});
        run.enter(); // no ratio: as it was
        CHECK(run.mesh(a).layers.grading == LayerOptions::Grading::Both);
        run.type({"G", "N"});
        CHECK(run.mesh(a).layers == LayerOptions{});
        CHECK(run.edits.size() == 4);
    }
}

TEST_CASE("MESHSOLID sets the mode and the direction where they exist", "[meshsolid]")
{
    Run run;
    const EntityId box = run.add(block(Vec3::Zero(), Vec3(4, 2, 1)));
    const EntityId round = run.add(cylinder());
    const EntityId tower = run.add(steps());

    SECTION("a mode and any direction")
    {
        run.start({box, round, tower});
        run.type({"W"});
        CHECK(run.prompt() == PromptId::MeshSweepMode);
        CHECK(run.options() ==
              std::vector{OptionId::Auto, OptionId::Extrusion, OptionId::Revolution});
        run.type({"R"});
        CHECK(run.prompt() == PromptId::SweepDirectionStart);
        CHECK(run.options() == std::vector{OptionId::Auto});
        run.type({"A"});
        // Only the cylinder turns; the steps are swept in no way.
        CHECK(run.mesh(box) == SolidMeshOptions{});
        CHECK(run.mesh(round) == SolidMeshOptions{.mode = SweepKind::Revolution});
        CHECK(run.mesh(tower) == SolidMeshOptions{});
        CHECK(run.count(MessageId::SolidMeshOptionsSet) == 1);
        CHECK(run.count(MessageId::SweepModeMissing) == 1);
        CHECK(run.count(MessageId::SolidsNotSweepable) == 1);
        CHECK(run.edits.size() == 1);
        CHECK(run.prompt() == PromptId::MeshSolidOption);

        run.type({"W", "A"});
        CHECK(run.mesh(round) == SolidMeshOptions{});
        CHECK(run.edits.size() == 2);
    }
    SECTION("a direction by two points, either way round")
    {
        run.start({box, round});
        run.type({"SWEEP", "EXTRUSION", "1,1,5"});
        CHECK(run.prompt() == PromptId::SecondPoint);
        CHECK(run.session.referencePoint() == Vec3(1, 1, 5));
        run.type({"1,1,5"});
        CHECK(run.count(MessageId::ZeroLength) == 0);
        CHECK(run.prompt() == PromptId::SecondPoint);
        run.type({"-2,1,5"}); // along -x: a side of the block, across the cylinder
        CHECK(run.mesh(box) ==
              SolidMeshOptions{.mode = SweepKind::Extrusion, .direction = -Vec3::UnitX()});
        CHECK(run.mesh(round) == SolidMeshOptions{});
        CHECK(run.count(MessageId::SweepModeMissing) == 1);
        CHECK(run.count(MessageId::SolidsNotSweepable) == -1);
        CHECK(run.edits.size() == 1);
    }
    SECTION("a direction that no solid has changes nothing")
    {
        run.start({box, round});
        run.type({"W", "E", "0,0,0", "1,1,1"});
        CHECK(run.count(MessageId::SweepModeMissing) == 2);
        CHECK(run.count(MessageId::SolidMeshOptionsSet) == -1);
        CHECK(run.edits.empty());
    }
    SECTION("Enter at the direction takes any; at the second point, nothing")
    {
        run.start({box});
        run.type({"W", "E"});
        run.enter();
        CHECK(run.mesh(box) == SolidMeshOptions{.mode = SweepKind::Extrusion});
        run.type({"W", "E", "0,0,0"});
        run.enter();
        CHECK(run.prompt() == PromptId::MeshSolidOption);
        CHECK(run.edits.size() == 1);
    }
}
