// Feature 014 (T18, T24; design §5.4, §12 item 8): the project restored in
// the model controller, and its snapshot for saving (REQ-014-02, 03; AC-2).

#include "frame_document.hpp"
#include "model_controller.hpp"

#include <fem/io/project.hpp>
#include <fem/render/mesh_scene.hpp>
#include <fem/setup/build.hpp>

#include <QUndoCommand>
#include <QUndoStack>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstdint>
#include <memory>
#include <string_view>
#include <vector>

namespace {

namespace s = fem::setup;
namespace t = fem::setup::test;
using fem::app::kNeverRevision;
using fem::app::ModelController;
using fem::geom::Drawing;
using fem::geom::Vec3;

// The frame of 010 meshed by MESH in a controller, with two load cases: the
// first analysed and then out of date (an edit after it), the second
// analysed after the edit and current; and a support on a node picked in
// the mesh.
struct Opened
{
    t::Frame frame;
    s::ItemId first{};
    s::ItemId second{};
    s::ItemId picked{};
};

std::shared_ptr<const fem::render::MeshScene> sceneOf(const s::MeshContext& mesh)
{
    return fem::render::buildMeshScene(mesh.mesh);
}

void run(ModelController& controller, const Drawing& drawing, s::ItemId item)
{
    const s::CaseOutcome outcome =
        s::runCase(controller.document(), drawing, controller.mesh(), item, {});
    REQUIRE(outcome.result.has_value());
    controller.caseFinished(outcome);
}

void build(Opened& o, ModelController& controller)
{
    t::drawFrame(o.frame);
    t::Setup setup;
    t::prepare(setup, o.frame);
    s::DocumentEdit edit;
    for (const s::Item& item : setup.document.items()) {
        edit.added.push_back(item);
    }
    controller.push(std::move(edit), QStringLiteral("frame"));
    o.first = setup.loadCase;

    const s::MeshContext meshed = t::meshOf(o.frame.drawing);
    controller.meshGenerated(sceneOf(meshed), meshed.map, o.frame.drawing.revision());
    REQUIRE(controller.mesh().generation == 1);

    // A support on the first node, picked in this mesh.
    s::SupportItem support{.id = {}, .targets = {}, .held = {}};
    support.targets.nodes = {controller.mesh().mesh->nodeId(0)};
    support.targets.meshGeneration = controller.mesh().generation;
    support.held[0] = true;
    const s::EditResult assigned = s::assign(controller.documentForIds(), support);
    REQUIRE(assigned.has_value());
    REQUIRE_FALSE(assigned->added.empty());
    o.picked = s::idOf(assigned->added.front());
    REQUIRE(controller.push(assigned, QStringLiteral("support")));

    // A second case with the same load.
    const auto second =
        controller.add(s::LoadCase{.id = {}, .name = "copy", .standard = {}, .category = {}},
                       QStringLiteral("case"));
    REQUIRE(second.has_value());
    o.second = second.value_or(s::ItemId{});
    REQUIRE(controller
                .add(s::LoadItem{.id = {},
                                 .loadCase = o.second,
                                 .targets = t::entities({o.frame.top}),
                                 .action = fem::core::NodalForce{.nodes = {},
                                                                 .force = Vec3(5.0, 0.0, 0.0)}},
                     QStringLiteral("load"))
                .has_value());

    run(controller, o.frame.drawing, o.first);
    // An edit: the first result is out of date.
    REQUIRE(controller
                .add(s::MaterialItem{.id = {},
                                     .data = {.name = "concrete"},
                                     .standard = {},
                                     .grade = {},
                                     .properties = {}},
                     QStringLiteral("material"))
                .has_value());
    run(controller, o.frame.drawing, o.second);
}

bool isCurrent(const ModelController& controller, s::ItemId item)
{
    const s::AnalysisResult* result = controller.results().find(item);
    REQUIRE(result != nullptr);
    return s::ResultSet::isCurrent(*result, controller.state());
}

// The project through the file, as Open has it.
fem::io::Project throughFile(const fem::io::Project& project)
{
    auto read = fem::io::readProject(fem::io::writeProject(project, "0.1.0"));
    REQUIRE(read.has_value());
    return std::move(read).value_or(fem::io::Project{});
}

// What DraftingController::restore does to the drawing of the window.
void restoreDrawing(Drawing& drawing, const fem::io::Project& project)
{
    const Drawing& saved = project.drawing;
    drawing.restore({saved.entities().begin(), saved.entities().end()},
                    {saved.layers().begin(), saved.layers().end()}, saved.currentLayer(),
                    saved.lastId());
}

// A step on the stack that must go.
class Step : public QUndoCommand
{
public:
    void redo() override {}
    void undo() override {}
};

} // namespace

TEST_CASE("a project snapshot has the current state of the mesh and the results",
          "[app][project][restore]")
{
    Opened o;
    QUndoStack undo;
    ModelController controller(&undo, o.frame.drawing);
    build(o, controller);
    REQUIRE_FALSE(isCurrent(controller, o.first));
    REQUIRE(isCurrent(controller, o.second));

    const fem::io::Project project = controller.snapshot();
    CHECK(project.drawing.entities().size() == o.frame.drawing.entities().size());
    CHECK(project.document.items().size() == controller.document().items().size());
    REQUIRE(project.mesh == std::optional<std::size_t>(0));
    // The results were analysed on the current mesh: saved once.
    CHECK(project.meshes.size() == 1);
    CHECK(project.meshes.at(0).mesh == controller.mesh().mesh);
    CHECK(project.meshes.at(0).map == controller.mesh().map);
    CHECK(project.meshGeneration == 1);
    CHECK(project.meshCurrent);
    REQUIRE(project.results.size() == 2);
    for (const fem::io::ProjectResult& r : project.results) {
        CHECK(r.current == (r.result->item == o.second));
    }

    // An edit of the drawing: neither the mesh nor the results are current.
    t::addPoint(o.frame.drawing, Vec3(9.0, 9.0, 0.0));
    const fem::io::Project later = controller.snapshot();
    CHECK_FALSE(later.meshCurrent);
    CHECK(std::ranges::none_of(later.results,
                               [](const fem::io::ProjectResult& r) { return r.current; }));
}

TEST_CASE("a restored project has its results current or out of date as saved",
          "[app][project][restore]")
{
    Opened o;
    QUndoStack undo;
    ModelController controller(&undo, o.frame.drawing);
    build(o, controller);
    const fem::io::Project project = throughFile(controller.snapshot());

    // Another window, with something on its stack.
    Drawing drawing;
    t::addPoint(drawing, Vec3(1.0, 2.0, 3.0));
    QUndoStack otherUndo;
    otherUndo.push(std::make_unique<Step>().release());
    ModelController other(&otherUndo, drawing);
    int documents = 0;
    int meshes = 0;
    int results = 0;
    QObject::connect(&other, &ModelController::documentChanged, [&documents] { ++documents; });
    QObject::connect(&other, &ModelController::meshChanged, [&meshes] { ++meshes; });
    QObject::connect(&other, &ModelController::resultsChanged, [&results] { ++results; });

    restoreDrawing(drawing, project);
    const auto scene = fem::render::buildMeshScene(project.meshes.at(0).mesh);
    other.restore(project, scene);
    CHECK(otherUndo.count() == 0);
    CHECK(documents == 1);
    CHECK(meshes == 1);
    CHECK(results == 1);

    // The mesh: the scene's, with its map, generation and the new revision.
    CHECK(other.mesh().mesh == scene->sharedMesh());
    CHECK(other.mesh().map == project.meshes.at(0).map);
    CHECK(other.mesh().generation == 1);
    CHECK(other.mesh().drawingRevision == std::optional(drawing.revision()));

    // The results as they were.
    CHECK_FALSE(isCurrent(other, o.first));
    CHECK(isCurrent(other, o.second));
    // An edit makes the current one out of date; its undo, current again.
    REQUIRE(other
                .add(s::MaterialItem{.id = {},
                                     .data = {.name = "timber"},
                                     .standard = {},
                                     .grade = {},
                                     .properties = {}},
                     QStringLiteral("material"))
                .has_value());
    CHECK_FALSE(isCurrent(other, o.second));
    otherUndo.undo();
    CHECK(isCurrent(other, o.second));
    CHECK_FALSE(isCurrent(other, o.first));

    // Snapshot again: the same states.
    const fem::io::Project again = other.snapshot();
    CHECK(again.meshCurrent);
    REQUIRE(again.results.size() == 2);
    for (const fem::io::ProjectResult& r : again.results) {
        CHECK(r.current == (r.result->item == o.second));
    }
}

// Design §12, item 8: the snapshot shares the results; a restore takes over
// those that the project alone holds and copies the others.
TEST_CASE("the results are shared, not copied", "[app][project][restore]")
{
    Opened o;
    QUndoStack undo;
    ModelController controller(&undo, o.frame.drawing);
    build(o, controller);

    const fem::io::Project snapshot = controller.snapshot();
    REQUIRE(snapshot.results.size() == 2);
    for (const fem::io::ProjectResult& r : snapshot.results) {
        CHECK(r.result == controller.results().share(r.result->item));
    }

    // Opened: the project holds each result alone; taken over.
    const fem::io::Project opened = throughFile(snapshot);
    std::vector<const s::AnalysisResult*> read;
    for (const fem::io::ProjectResult& r : opened.results) {
        REQUIRE(r.result.use_count() == 1);
        read.push_back(r.result.get());
    }
    Drawing drawing;
    QUndoStack otherUndo;
    ModelController other(&otherUndo, drawing);
    restoreDrawing(drawing, opened);
    other.restore(opened, sceneOf(controller.mesh()));
    for (const s::AnalysisResult* result : read) {
        CHECK(other.results().find(result->item) == result);
    }
    CHECK(isCurrent(other, o.second));
    CHECK_FALSE(isCurrent(other, o.first));

    // Shared with the first controller: copied, which keeps its own state.
    QUndoStack thirdUndo;
    ModelController third(&thirdUndo, drawing);
    third.restore(snapshot, sceneOf(controller.mesh()));
    for (const fem::io::ProjectResult& r : snapshot.results) {
        CHECK(third.results().find(r.result->item) != r.result.get());
    }
    CHECK(isCurrent(controller, o.second));
    CHECK_FALSE(isCurrent(controller, o.first));
}

TEST_CASE("the picks of a restored project stay valid", "[app][project][restore]")
{
    Opened o;
    QUndoStack undo;
    ModelController controller(&undo, o.frame.drawing);
    build(o, controller);
    const fem::io::Project project = throughFile(controller.snapshot());

    Drawing drawing;
    QUndoStack otherUndo;
    ModelController other(&otherUndo, drawing);
    // Many meshes before: the generation of the window is far ahead.
    const auto scene = fem::render::buildMeshScene(project.meshes.at(0).mesh);
    for (int k = 0; k < 5; ++k) {
        other.meshImported(scene);
    }
    restoreDrawing(drawing, project);
    other.restore(project, scene);

    const auto* support = other.document().find(o.picked);
    REQUIRE(support != nullptr);
    const s::Targets& targets = std::get<s::SupportItem>(*support).targets;
    CHECK(s::targetState(targets, drawing, other.mesh()) == s::TargetState::Valid);
    // A new mesh makes them stale, as before saving.
    other.meshImported(scene);
    CHECK(s::targetState(targets, drawing, other.mesh()) == s::TargetState::StaleSelection);
}

TEST_CASE("an imported or out of date mesh is restored as such", "[app][project][restore]")
{
    Opened o;
    QUndoStack undo;
    ModelController controller(&undo, o.frame.drawing);
    build(o, controller);

    SECTION("out of date")
    {
        t::addPoint(o.frame.drawing, Vec3(9.0, 9.0, 0.0));
        const fem::io::Project project = throughFile(controller.snapshot());
        REQUIRE_FALSE(project.meshCurrent);
        Drawing drawing;
        QUndoStack otherUndo;
        ModelController other(&otherUndo, drawing);
        restoreDrawing(drawing, project);
        other.restore(project, nullptr);
        CHECK(other.mesh().mesh != nullptr);
        CHECK(other.mesh().map != nullptr);
        CHECK(other.mesh().drawingRevision == std::optional(kNeverRevision));
        CHECK_FALSE(isCurrent(other, o.second));
        CHECK_FALSE(other.snapshot().meshCurrent);
    }

    SECTION("imported: without the drawing")
    {
        controller.meshImported(fem::render::buildMeshScene(controller.mesh().mesh));
        const fem::io::Project project = throughFile(controller.snapshot());
        CHECK_FALSE(project.meshCurrent);
        REQUIRE(project.mesh.has_value());
        CHECK(project.meshes.at(project.mesh.value_or(0)).map == nullptr);
        // The results were analysed on the mesh before: the same mesh, one
        // entry.
        CHECK(project.meshes.size() == 1);

        Drawing drawing;
        QUndoStack otherUndo;
        ModelController other(&otherUndo, drawing);
        restoreDrawing(drawing, project);
        other.restore(project, nullptr);
        CHECK(other.mesh().mesh != nullptr);
        CHECK(other.mesh().map == nullptr);
        CHECK_FALSE(other.mesh().drawingRevision.has_value());
        CHECK(other.mesh().generation == 2);
        // Analysed on generation 1: out of date, as when saved.
        CHECK_FALSE(isCurrent(other, o.second));
    }

    SECTION("none")
    {
        const Drawing drawing;
        QUndoStack emptyUndo;
        const ModelController empty(&emptyUndo, drawing);
        const fem::io::Project project = throughFile(empty.snapshot());
        CHECK(project.meshes.empty());
        CHECK_FALSE(project.mesh.has_value());
        // New: an empty project over a full one.
        controller.restore(fem::io::Project{}, nullptr);
        CHECK(controller.mesh().mesh == nullptr);
        CHECK(controller.mesh().generation == 0);
        CHECK(controller.results().all().empty());
        CHECK(controller.document().items().empty());
        CHECK(undo.count() == 0);
    }
}

TEST_CASE("new entities and items of a restored project get larger ids", "[app][project][restore]")
{
    Opened o;
    QUndoStack undo;
    ModelController controller(&undo, o.frame.drawing);
    build(o, controller);
    const fem::io::Project project = throughFile(controller.snapshot());

    std::uint64_t largestEntity = 0;
    for (const fem::geom::Entity& e : project.drawing.entities()) {
        largestEntity = std::max(largestEntity, static_cast<std::uint64_t>(e.id));
    }
    std::uint64_t largestItem = 0;
    for (const s::Item& item : project.document.items()) {
        largestItem = std::max(largestItem, static_cast<std::uint64_t>(s::idOf(item)));
    }

    Drawing drawing;
    QUndoStack otherUndo;
    ModelController other(&otherUndo, drawing);
    restoreDrawing(drawing, project);
    other.restore(project, nullptr);
    CHECK(static_cast<std::uint64_t>(drawing.nextId()) > largestEntity);
    CHECK(static_cast<std::uint64_t>(other.documentForIds().nextId()) > largestItem);
    // The items with their ids.
    for (const s::Item& item : project.document.items()) {
        CHECK(other.document().find(s::idOf(item)) != nullptr);
    }
}
