// Feature 028, T04 (REQ-028-13): the element order of the drawing and the
// command MESHORDER, with undo.

#include <fem/geom/command_input.hpp>
#include <fem/geom/commands.hpp>
#include <fem/geom/drawing.hpp>

#include <catch2/catch_test_macros.hpp>

#include <string_view>
#include <utility>
#include <vector>

using namespace fem::geom;

namespace {

struct Run
{
    Drawing drawing;
    CommandSession session{drawing};
    std::vector<Message> messages;
    std::vector<DrawingEdit> edits;

    void start()
    {
        session.start(CommandName::MeshOrder, std::vector<EntityId>{});
        drain();
    }
    void type(std::string_view line)
    {
        session.feedText(line);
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
    [[nodiscard]] ElementOrder order() const { return drawing.meshSettings().order; }
    [[nodiscard]] bool said(MessageId id) const
    {
        return !messages.empty() && messages.back().id == id;
    }
};

} // namespace

TEST_CASE("REQ-028-13: a new drawing meshes in linear elements", "[geom][mesh_order]")
{
    const Drawing drawing;
    CHECK(drawing.meshSettings().order == ElementOrder::Linear);
    CHECK(MeshSettings{} == MeshSettings{.order = ElementOrder::Linear});
    CHECK(findCommand("MESHORDER") == CommandName::MeshOrder);
    CHECK(findCommand("meshorder") == CommandName::MeshOrder);
    CHECK(commandText(CommandName::MeshOrder) == "MESHORDER");
}

TEST_CASE("REQ-028-13: the mesh settings change as an edit, undone and redone",
          "[geom][mesh_order]")
{
    Drawing drawing;
    const auto revision = drawing.revision();
    const auto geometry = drawing.geometryRevision();
    const MeshSettings quadratic{.order = ElementOrder::Quadratic};
    const DrawingEdit edit = changeMeshSettings(drawing, quadratic);
    REQUIRE_FALSE(edit.empty());
    CHECK(changeMeshSettings(drawing, MeshSettings{}).empty());
    drawing.apply(edit);
    CHECK(drawing.meshSettings() == quadratic);
    CHECK(drawing.revision() != revision);
    // The mesh depends on the order: it is out of date (REQ-009-15).
    CHECK(drawing.geometryRevision() != geometry);
    CHECK(changeMeshSettings(drawing, quadratic).empty());
    drawing.revert(edit);
    CHECK(drawing.meshSettings() == MeshSettings{});
    CHECK(drawing.revision() == revision);
    CHECK(drawing.geometryRevision() == geometry);
    drawing.apply(edit);
    CHECK(drawing.meshSettings() == quadratic);

    // Folded into one step, the first "before" and the last "after".
    const DrawingEdit back = changeMeshSettings(drawing, MeshSettings{});
    DrawingEdit both = edit;
    both.append(back);
    const auto& folded = both.meshSettings;
    REQUIRE(folded.has_value());
    if (folded) {
        CHECK(folded->first == MeshSettings{});
        CHECK(folded->second == MeshSettings{});
    }

    // Setting it directly (the project) is no edit; restore gives the default.
    drawing.setMeshSettings(quadratic);
    CHECK(drawing.meshSettings() == quadratic);
    drawing.restore({}, 0);
    CHECK(drawing.meshSettings() == MeshSettings{});
}

TEST_CASE("REQ-028-13: MESHORDER sets the order with one undo step", "[geom][mesh_order]")
{
    Run run;
    run.start();
    CHECK(run.session.isActive());
    CHECK(run.session.prompt().id == PromptId::MeshOrder);
    CHECK(run.session.prompt().options ==
          std::vector{OptionId::OrderLinear, OptionId::OrderQuadratic});
    run.type("Q");
    CHECK_FALSE(run.session.isActive());
    CHECK(run.order() == ElementOrder::Quadratic);
    CHECK(run.said(MessageId::MeshOrderQuadratic));
    REQUIRE(run.edits.size() == 1);
    const auto& settings = run.edits[0].meshSettings;
    REQUIRE(settings.has_value());
    if (settings) {
        CHECK(settings->first.order == ElementOrder::Linear);
        CHECK(settings->second.order == ElementOrder::Quadratic);
    }

    // Undo and redo.
    run.drawing.revert(run.edits[0]);
    CHECK(run.order() == ElementOrder::Linear);
    run.drawing.apply(run.edits[0]);
    CHECK(run.order() == ElementOrder::Quadratic);

    // The same order again changes nothing: no undo step.
    run.start();
    run.type("quadratic");
    CHECK(run.said(MessageId::MeshOrderQuadratic));
    CHECK(run.edits.size() == 1);

    // Back to linear.
    run.start();
    run.type("L");
    CHECK(run.order() == ElementOrder::Linear);
    CHECK(run.said(MessageId::MeshOrderLinear));
    CHECK(run.edits.size() == 2);
}

TEST_CASE("REQ-028-13: MESHORDER keeps the order on Enter and refuses a point",
          "[geom][mesh_order]")
{
    Run run;
    run.start();
    run.type("1,2");
    CHECK(run.said(MessageId::InvalidInput));
    CHECK(run.session.isActive());
    run.type("NOPE");
    CHECK(run.said(MessageId::InvalidInput));
    run.enter();
    CHECK_FALSE(run.session.isActive());
    CHECK(run.order() == ElementOrder::Linear);
    CHECK(run.edits.empty());
}
