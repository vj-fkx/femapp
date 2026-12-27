// Feature 012 (design §6): the display of a result, with the viewport
// replaced by a sink that records what it gets.

#include "frame_document.hpp"
#include "model_controller.hpp"
#include "result_view.hpp"
#include "symbol_builder.hpp"
#include "test_application.hpp"
#include "transient_ranges.hpp"
#include "transient_results.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/mesher/line_mesher.hpp>
#include <fem/render/mesh_scene.hpp>
#include <fem/setup/editing.hpp>

#include <QEventLoop>
#include <QTimer>
#include <QUndoStack>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

namespace {

namespace s = fem::setup;
namespace c = fem::core;
using fem::app::ResultView;
using fem::core::ResultQuantity;

struct Sink : fem::app::ResultSink
{
    int scenes = 0;
    int values = 0;
    bool shown = false;
    std::shared_ptr<const fem::render::ResultScene> scene;
    std::optional<fem::render::ResultDisplay> display;
    fem::render::ResultAnnotations annotations;

    void setResultScene(std::shared_ptr<const fem::render::ResultScene> s,
                        std::shared_ptr<const std::vector<float>> /*values*/) override
    {
        ++scenes;
        scene = std::move(s);
    }
    void setResultValues(std::shared_ptr<const std::vector<float>> /*values*/) override
    {
        ++values;
    }
    void setResultDisplay(const fem::render::ResultDisplay& d) override { display = d; }
    void setResultAnnotations(fem::render::ResultAnnotations a) override
    {
        annotations = std::move(a);
    }
    void setResultsShown(bool on) override { shown = on; }

    // Feature 013.
    int diagrams = 0;
    int sectionScenes = 0;
    int sectionValueSets = 0;
    std::shared_ptr<const fem::render::DiagramScene> diagram;
    std::optional<fem::render::DiagramDisplay> diagramDisplay;
    std::shared_ptr<const fem::render::SectionScene> sections;
    std::shared_ptr<const std::vector<float>> sectionValues;
    void setDiagramScene(std::shared_ptr<const fem::render::DiagramScene> d) override
    {
        ++diagrams;
        diagram = std::move(d);
    }
    void setDiagramDisplay(const fem::render::DiagramDisplay& d) override { diagramDisplay = d; }
    void setSectionScene(std::shared_ptr<const fem::render::SectionScene> s,
                         std::shared_ptr<const std::vector<float>> v) override
    {
        ++sectionScenes;
        sections = std::move(s);
        sectionValues = std::move(v);
    }
    void setSectionValues(std::shared_ptr<const std::vector<float>> v) override
    {
        ++sectionValueSets;
        sectionValues = std::move(v);
    }
    // Feature 024.
    int planeScenes = 0;
    int planeValueSets = 0;
    std::shared_ptr<const fem::render::PlaneScene> planeScene;
    std::shared_ptr<const std::vector<float>> planeValues;
    void setPlaneScene(std::shared_ptr<const fem::render::PlaneScene> s,
                       std::shared_ptr<const std::vector<float>> v) override
    {
        ++planeScenes;
        planeScene = std::move(s);
        planeValues = std::move(v);
    }
    void setPlaneValues(std::shared_ptr<const std::vector<float>> v) override
    {
        ++planeValueSets;
        planeValues = std::move(v);
    }
};

const fem::render::ResultDisplay& displayOf(const Sink& sink)
{
    if (!sink.display) {
        throw std::logic_error("no display");
    }
    return *sink.display;
}

// The frame of 010 in the controller, with a second load case, both
// analysed.
struct Analysed
{
    fem::setup::test::Frame frame;
    fem::setup::test::Setup setup;
    s::ItemId vertical{};
};

void fill(Analysed& a, fem::app::ModelController& controller)
{
    fem::setup::test::drawFrame(a.frame);
    fem::setup::test::prepare(a.setup, a.frame);
    s::Document& d = a.setup.document;
    a.vertical = fem::setup::test::added(
        d,
        s::addItem(d, s::LoadCase{.id = {}, .name = "vertical", .standard = {}, .category = {}}));
    fem::setup::test::added(
        d, s::addItem(d, s::LoadItem{.id = {},
                                     .loadCase = a.vertical,
                                     .targets = fem::setup::test::entities({a.frame.top}),
                                     .action = c::NodalForce{
                                         .nodes = {}, .force = fem::geom::Vec3(0, -50, 0)}}));
    s::DocumentEdit edit;
    for (const s::Item& item : d.items()) {
        edit.added.push_back(item);
    }
    controller.push(std::move(edit), QStringLiteral("frame"));
    // The mesh of the controller, so that the results are current.
    auto meshed = fem::mesher::meshLines(a.frame.drawing);
    REQUIRE(meshed.has_value());
    controller.meshGenerated(
        fem::render::buildMeshScene(std::make_shared<const c::Mesh>(std::move(meshed->mesh))),
        std::make_shared<const fem::mesher::LineMeshMap>(std::move(meshed->map)),
        a.frame.drawing.revision());
    for (const s::ItemId item : {a.setup.loadCase, a.vertical}) {
        const s::CaseOutcome outcome =
            s::runCase(controller.document(), a.frame.drawing, controller.mesh(), item, {});
        REQUIRE(outcome.result.has_value());
        controller.caseFinished(outcome);
    }
    REQUIRE(controller.results().find(a.vertical) != nullptr);
    REQUIRE(s::ResultSet::isCurrent(*controller.results().find(a.vertical), controller.state()));
}

// Runs the event loop until the view says it is ready.
void waitReady(ResultView& view)
{
    QEventLoop loop;
    QObject::connect(&view, &ResultView::ready, &loop, &QEventLoop::quit);
    QTimer::singleShot(60000, &loop, &QEventLoop::quit);
    bool done = false;
    QObject::connect(&view, &ResultView::ready, [&done] { done = true; });
    loop.exec();
    REQUIRE(done);
}

} // namespace

// REQ-012-01, 02, 04, 08, 13, AC-7.
TEST_CASE("the display of a result follows the dock and the settings", "[app][result][view]")
{
    fem::app::test::application();
    Analysed a;
    QUndoStack undo;
    fem::app::ModelController controller(&undo, a.frame.drawing);
    fill(a, controller);
    Sink sink;
    ResultView view(&controller, &sink);

    // Nothing chosen: no display.
    view.setShown(true);
    CHECK_FALSE(view.isShown());
    CHECK_FALSE(sink.shown);

    view.showResult(a.setup.loadCase, 0);
    CHECK(view.isAvailable());
    view.setShown(true);
    CHECK(sink.shown);
    waitReady(view);
    CHECK(view.sceneBuilds() == 1);
    CHECK(sink.scenes == 1);
    REQUIRE(sink.scene);
    CHECK_FALSE(sink.scene->segmentStarts().empty());
    // REQ-012-03: the loads go, the reactions come.
    CHECK_FALSE(controller.symbolOptions().loadsShown);
    CHECK_FALSE(controller.symbolOptions().reactionForces.empty());

    // Another quantity and the user's factor: the values only.
    fem::app::ResultDisplaySettings settings = view.settings();
    settings.quantity = ResultQuantity::Mz;
    settings.scaleMode = fem::app::ScaleMode::User;
    settings.userScale = 40.0;
    view.setSettings(settings);
    waitReady(view);
    CHECK(view.sceneBuilds() == 1);
    CHECK(view.valueBuilds() == 1);
    CHECK(sink.scenes == 1);
    CHECK(sink.values == 1);
    CHECK(displayOf(sink).scale == 40.0);

    // REQ-012-08: the factor, the bands, the original: no job.
    settings.userScale = 80.0;
    settings.bands = 5;
    settings.original = true;
    view.setSettings(settings);
    CHECK(view.sceneBuilds() == 1);
    CHECK(view.valueBuilds() == 1);
    CHECK(displayOf(sink).scale == 80.0);
    CHECK(displayOf(sink).bands == 5);
    CHECK(displayOf(sink).original);

    // REQ-012-04: another case keeps the quantity and the factor.
    view.showResult(a.vertical, 0);
    waitReady(view);
    CHECK(view.sceneBuilds() == 2);
    CHECK(sink.scenes == 2);
    CHECK(displayOf(sink).scale == 80.0);
    REQUIRE(view.prepared());
    CHECK(view.prepared()->field.quantity == ResultQuantity::Mz);
    REQUIRE(sink.annotations.legend.has_value());
    CHECK(sink.annotations.headline.front().startsWith(QStringLiteral("vertical")));
    CHECK_FALSE(sink.annotations.warning);

    // REQ-012-02: an edit of the model: the warning, on the same scene.
    const auto drawn = sink.scene;
    controller.push(s::setActiveCase(controller.document(), a.setup.loadCase),
                    QStringLiteral("active"));
    CHECK(sink.annotations.warning);
    CHECK(sink.scene == drawn);
    CHECK(view.sceneBuilds() == 2);
    undo.undo();
    CHECK_FALSE(sink.annotations.warning);

    // Hidden: the model symbols again.
    view.setShown(false);
    CHECK_FALSE(sink.shown);
    CHECK(controller.symbolOptions().loadsShown);
    CHECK(controller.symbolOptions().reactionForces.empty());

    // The item removed: no result to show.
    view.setShown(true);
    CHECK(sink.shown);
    controller.push(s::removeItem(controller.document(), a.vertical), QStringLiteral("remove"));
    CHECK_FALSE(view.isAvailable());
    CHECK_FALSE(view.isShown());
    CHECK_FALSE(sink.shown);
}

// Design §6: a request made while a job runs waits for it; the job of an
// older request is dropped.
TEST_CASE("an older request of the result display is dropped", "[app][result][view]")
{
    fem::app::test::application();
    Analysed a;
    QUndoStack undo;
    fem::app::ModelController controller(&undo, a.frame.drawing);
    fill(a, controller);
    Sink sink;
    ResultView view(&controller, &sink);
    view.showResult(a.setup.loadCase, 0);
    view.setShown(true);            // a job starts for the first case
    view.showResult(a.vertical, 0); // waits for it
    int readies = 0;
    QObject::connect(&view, &ResultView::ready, [&readies] { ++readies; });
    waitReady(view);
    CHECK(readies == 1);
    CHECK(view.sceneBuilds() == 2);
    // Only the last one reached the viewport.
    CHECK(sink.scenes == 1);
    REQUIRE(view.prepared());
    CHECK(view.prepared()->result->item == a.vertical);
}

// REQ-013-01, 04, 09, AC-6: the diagram and the sections of the result: the
// factor of the diagram makes nothing; another force, the diagram only;
// another quantity, the values of the sections only.
TEST_CASE("the diagram and the sections of a result", "[app][result][view][diagram]")
{
    using Kind = fem::render::ResultLabel::Kind;
    fem::app::test::application();
    Analysed a;
    QUndoStack undo;
    fem::app::ModelController controller(&undo, a.frame.drawing);
    fill(a, controller);
    Sink sink;
    ResultView view(&controller, &sink);
    view.showResult(a.setup.loadCase, 0);
    view.setShown(true);
    waitReady(view);
    CHECK(view.sceneBuilds() == 1);
    CHECK(sink.diagrams == 0);
    REQUIRE(view.prepared());
    CHECK_FALSE(fem::app::hasFrames(*view.prepared()));

    const auto diagramLabels = [&] {
        return std::ranges::count_if(sink.annotations.labels,
                                     [](const auto& l) { return l.kind == Kind::Diagram; });
    };

    // The first diagram: the samples need their frames.
    fem::app::ResultDisplaySettings settings = view.settings();
    settings.diagram = ResultQuantity::Mz;
    view.setSettings(settings);
    waitReady(view);
    CHECK(view.sceneBuilds() == 2);
    REQUIRE(sink.diagram);
    CHECK(sink.diagram->quantity() == ResultQuantity::Mz);
    CHECK(sink.diagramDisplay.value_or(fem::render::DiagramDisplay{.scale = -1.0, .labels = true})
              .scale == view.prepared()->diagramAutoScale);
    CHECK(diagramLabels() > 0);

    // Another force: the diagram only.
    settings.diagram = ResultQuantity::Vy;
    view.setSettings(settings);
    waitReady(view);
    CHECK(view.sceneBuilds() == 2);
    CHECK(view.diagramBuilds() == 1);
    REQUIRE(sink.diagram);
    CHECK(sink.diagram->quantity() == ResultQuantity::Vy);

    // REQ-013-04: the factor and the labels: no job, nothing sent again.
    const int diagrams = sink.diagrams;
    settings.diagramScaleMode = fem::app::ScaleMode::User;
    settings.diagramUserScale = 0.5;
    settings.diagramLabels = false;
    view.setSettings(settings);
    CHECK(view.sceneBuilds() == 2);
    CHECK(view.diagramBuilds() == 1);
    CHECK(sink.diagrams == diagrams);
    CHECK(sink.diagramDisplay.value_or(fem::render::DiagramDisplay{.scale = -1.0, .labels = true})
              .scale == 0.5);
    CHECK(diagramLabels() == 0);

    // REQ-013-07: the sections of the result.
    view.setSectionsShown(true);
    waitReady(view);
    CHECK(view.sceneBuilds() == 2);
    CHECK(view.sectionBuilds() == 1);
    CHECK(sink.sectionScenes == 1);
    REQUIRE(sink.sections);
    CHECK_FALSE(sink.sections->triangles().empty());
    REQUIRE(sink.sectionValues);
    CHECK(sink.sectionValues->size() == sink.sections->vertices().size());

    // REQ-013-09: another quantity: the values, of the lines and the sections.
    const auto drawn = sink.sections;
    settings.quantity = ResultQuantity::Mz;
    view.setSettings(settings);
    waitReady(view);
    CHECK(view.sceneBuilds() == 2);
    CHECK(view.valueBuilds() == 1);
    CHECK(view.sectionBuilds() == 1);
    CHECK(sink.sectionScenes == 1);
    CHECK(sink.sectionValueSets == 1);
    CHECK(sink.sections == drawn);

    // No diagram: it goes, nothing is made.
    settings.diagram.reset();
    view.setSettings(settings);
    CHECK_FALSE(sink.diagram);
    CHECK(view.diagramBuilds() == 1);

    // Another case: all of it again, the diagram none, the sections on.
    view.showResult(a.vertical, 0);
    waitReady(view);
    CHECK(view.sceneBuilds() == 3);
    CHECK(sink.sectionScenes == 2);
    REQUIRE(sink.sections);
    CHECK(sink.sections != drawn);
}

namespace {

// The role of each element by its dimension: the lines are trusses, but for
// `idle` (ids).
std::vector<c::ElementRole> rolesOf(const c::Mesh& mesh, const std::vector<c::ExternalId>& idle)
{
    std::vector<c::ElementRole> roles;
    for (c::ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        const int dimension = c::elementTypeInfo(mesh.elementType(e)).dimension;
        const bool out = dimension == 0 || std::ranges::count(idle, mesh.elementId(e)) > 0;
        roles.push_back(out              ? c::ElementRole::None
                        : dimension == 1 ? c::ElementRole::Truss
                                         : c::ElementRole::Plane);
    }
    return roles;
}

// A result with two modes made by hand: mode m moves every node by m + 1
// along y.
s::AnalysisResult modalResult(s::ItemId item, const std::shared_ptr<const c::Mesh>& mesh,
                              std::vector<c::ElementRole> roles)
{
    c::ModalResult modal;
    modal.roles = std::move(roles);
    for (int m = 0; m < 2; ++m) {
        c::VibrationMode mode;
        mode.frequency = 5.0 * (m + 1);
        mode.displacements.assign(static_cast<std::size_t>(mesh->nodeCount()),
                                  Eigen::Vector3d(0.0, m + 1.0, 0.0));
        mode.rotations.assign(mode.displacements.size(), Eigen::Vector3d::Zero());
        mode.beams.resize(static_cast<std::size_t>(mesh->elementCount()));
        modal.modes.push_back(std::move(mode));
    }
    s::AnalysisResult result;
    result.item = item;
    result.settings.type = s::AnalysisType::Modal;
    result.mesh = mesh;
    result.data = std::move(modal);
    return result;
}

// Nodes 1 to 6 on [0, 2] x [0, 1], two Quad4, the border y = 0 as Line2 and
// a bar from (2, 1) to (3, 1); a truss on the border y = 1 of the second.
std::shared_ptr<const c::Mesh> plateMesh()
{
    c::MeshBuilder builder;
    c::ExternalId id = 1;
    for (int j = 0; j < 2; ++j) {
        for (int i = 0; i < 3; ++i) {
            REQUIRE(builder.addNode(id++, Eigen::Vector3d(i, j, 0)).has_value());
        }
    }
    REQUIRE(builder.addNode(id, Eigen::Vector3d(3, 1, 0)).has_value());
    const auto add = [&](c::ElementType type, c::ExternalId element,
                         const std::vector<c::ExternalId>& nodes) {
        REQUIRE(builder.addElement(type, element, nodes).has_value());
    };
    add(c::ElementType::Quad4, 1, {1, 2, 5, 4});
    add(c::ElementType::Quad4, 2, {2, 3, 6, 5});
    add(c::ElementType::Line2, 3, {1, 2});
    add(c::ElementType::Line2, 4, {2, 3});
    add(c::ElementType::Line2, 5, {6, 7});
    add(c::ElementType::Line2, 6, {5, 6});
    auto mesh = builder.build();
    REQUIRE(mesh.has_value());
    return std::make_shared<const c::Mesh>(std::move(*mesh));
}

} // namespace

TEST_CASE("REQ-033-12: the modes of a modal result in the viewport", "[app][result][view][modal]")
{
    fem::app::test::application();
    Analysed a;
    QUndoStack undo;
    fem::app::ModelController controller(&undo, a.frame.drawing);
    fill(a, controller);
    Sink sink;
    ResultView view(&controller, &sink);
    fem::app::ResultDisplaySettings settings = view.settings();
    settings.quantity = ResultQuantity::Uy;
    settings.diagram = ResultQuantity::Mz;
    view.setSettings(settings);
    s::CaseOutcome outcome;
    outcome.result =
        modalResult(a.vertical, controller.mesh().mesh, rolesOf(*controller.mesh().mesh, {}));
    controller.caseFinished(outcome);
    view.showResult(a.vertical, 1);
    view.setShown(true);
    waitReady(view);
    REQUIRE(sink.scene);
    CHECK_FALSE(sink.scene->segmentStarts().empty());
    CHECK(displayOf(sink).animation == fem::render::Animation::Mode);
    CHECK(sink.annotations.headline.contains(QStringLiteral("Mode 2: 10 Hz")));
    CHECK(sink.annotations.headline.front() == QStringLiteral("vertical (modal)"));
    CHECK(sink.annotations.legend.value_or(fem::render::ResultLegend{}).title ==
          QStringLiteral("v (normalized)"));
    CHECK(sink.diagram == nullptr);
    CHECK(sink.planeScene == nullptr);
    CHECK(controller.symbolOptions().reactionForces.empty());
    CHECK(view.prepared()->field.max.value == 2.0);

    // Another mode, as the table of the modes asks.
    view.showResult(a.vertical, 0);
    waitReady(view);
    CHECK(sink.annotations.headline.contains(QStringLiteral("Mode 1: 5 Hz")));
    CHECK(view.prepared()->field.max.value == 1.0);
}

TEST_CASE("REQ-033-12: the 2D elements of a mode", "[app][result][view][modal]")
{
    fem::app::test::application();
    const auto mesh = plateMesh();
    const auto result = std::make_shared<const s::AnalysisResult>(
        modalResult(s::ItemId{1}, mesh, rolesOf(*mesh, {3, 4})));
    const auto prepared = fem::app::prepareResult(result, 1, ResultQuantity::Uy);
    REQUIRE(prepared->modeShape);
    REQUIRE(prepared->planeScene);
    CHECK(prepared->planeScene->corners().elements.size() == 2);
    CHECK(prepared->planeField.max.value == 2.0);
    CHECK(prepared->solidScene == nullptr);
    CHECK(prepared->autoScale > 0.0);
    // The borders of the plate are not bars; the trusses are, also the one
    // along a side.
    const c::ExternalId line = 5;
    for (const c::SampledBar& bar : prepared->shape->bars) {
        CHECK((bar.count > 0) == (result->mesh->elementId(bar.element) >= line));
    }
    CHECK(prepared->shape->stations.size() == 4);

    // The query of an element: normalized, without stresses.
    fem::app::AnnotationInput in;
    in.result = result.get();
    in.mode = 1;
    in.modeShape = prepared->modeShape.get();
    in.fields = &prepared->fields;
    in.shape = prepared->shape.get();
    in.field = &prepared->field;
    in.planeCorners = &prepared->planeScene->corners();
    in.planeField = &prepared->planeField;
    fem::render::PlanePick pick;
    pick.element = in.planeCorners->elements.front();
    in.planeQuery = pick;
    const auto out = fem::app::annotationsFor(in);
    REQUIRE_FALSE(out.labels.empty());
    CHECK(out.labels.front().text.contains(QStringLiteral("v = 2\n")));
    CHECK(out.labels.front().text.endsWith(QStringLiteral("u = (0, 2, 0)")));

    // Elements that took no part in the analysis.
    s::AnalysisResult still = *result;
    std::ranges::fill(std::get<c::ModalResult>(still.data).roles, c::ElementRole::None);
    const auto flat = fem::app::prepareResult(
        std::make_shared<const s::AnalysisResult>(std::move(still)), 0, ResultQuantity::Uy);
    CHECK(flat->planeScene == nullptr);
}

namespace {

// The frame with a load at its top and a transient result of it, the
// analysis of its lateral case, in the controller.
s::AnalysisResult putTransient(const Analysed& a, fem::app::ModelController& controller,
                               const std::vector<double>& factors)
{
    s::AnalysisResult result = fem::setup::test::transientOf(
        controller.document(), a.frame.drawing, controller.mesh(), a.setup.loadCase, factors);
    s::CaseOutcome outcome;
    outcome.result = result;
    controller.caseFinished(outcome);
    return result;
}

} // namespace

// REQ-034-15: the scales and the range are of all the instants, found once
// for each quantity; what is drawn is of the instant.
TEST_CASE("REQ-034-15: the instants of a transient result in the view",
          "[app][result][view][transient]")
{
    fem::app::test::application();
    Analysed a;
    QUndoStack undo;
    fem::app::ModelController controller(&undo, a.frame.drawing);
    fill(a, controller);
    const s::AnalysisResult result = putTransient(a, controller, {0.0, 1.0, -2.0, 0.5});
    const int undone = undo.index();
    // The extremes of each instant alone.
    std::vector<std::shared_ptr<const fem::app::PreparedResult>> alone;
    for (int k = 0; k < 4; ++k) {
        s::AnalysisResult linear = result;
        linear.settings.type = s::AnalysisType::Linear;
        linear.data = *s::staticOf(result, k);
        alone.push_back(
            fem::app::prepareResult(std::make_shared<const s::AnalysisResult>(std::move(linear)), 0,
                                    ResultQuantity::Mz, ResultQuantity::Vy));
    }
    const double low = std::min(alone[1]->field.min.value, alone[2]->field.min.value);
    const double high = std::max(alone[1]->field.max.value, alone[2]->field.max.value);

    Sink sink;
    ResultView view(&controller, &sink);
    fem::app::ResultDisplaySettings settings = view.settings();
    settings.quantity = ResultQuantity::Mz;
    settings.diagram = ResultQuantity::Vy;
    settings.playing = true; // the swing of another result: not of an instant
    view.setSettings(settings);
    view.setSectionsShown(true);
    view.showResult(a.setup.loadCase, 0);
    view.setShown(true);
    CHECK_FALSE(view.isSettled());
    waitReady(view);
    CHECK(view.isSettled());
    for (const int instant : {0, 1, 2, 3, 1}) {
        INFO(instant);
        if (view.chosenMode() != instant) {
            view.showResult(a.setup.loadCase, instant);
            CHECK_FALSE(view.isSettled());
            waitReady(view);
        }
        const auto prepared = view.prepared();
        REQUIRE(prepared);
        CHECK(prepared->mode == instant);
        const auto& own = alone[static_cast<std::size_t>(instant)];
        CHECK(prepared->field.max.value == own->field.max.value);
        CHECK(prepared->shape->displacements == own->shape->displacements);
        CHECK(std::abs(displayOf(sink).min - low) <= 1e-9 * std::abs(low));
        CHECK(std::abs(displayOf(sink).max - high) <= 1e-9 * std::abs(high));
        CHECK(displayOf(sink).animation == fem::render::Animation::Static);
        CHECK_FALSE(displayOf(sink).playing);
        CHECK(std::abs(displayOf(sink).scale - alone[2]->autoScale) <= 1e-9 * alone[2]->autoScale);
        CHECK(std::abs(prepared->diagramAutoScale - alone[2]->diagramAutoScale) <=
              1e-9 * alone[2]->diagramAutoScale);
        REQUIRE(sink.annotations.headline.size() == 3);
        CHECK(sink.annotations.headline[2].startsWith(
            QStringLiteral("Instant %1 of 4").arg(instant + 1)));
        REQUIRE(sink.sections);
        CHECK_FALSE(sink.sections->triangles().empty());
        // The reactions of the instant, as arrows.
        CHECK(controller.symbolOptions().reactionForces.size() ==
              fem::app::reactionSymbols(result, instant).forces.size());
        CHECK(prepared->ranges->passes() == 1);
    }
    CHECK(controller.symbolOptions().reactionForces.size() ==
          fem::app::reactionSymbols(result, 1).forces.size());
    CHECK_FALSE(controller.symbolOptions().reactionForces.empty());

    // Another quantity: its range, once.
    settings.quantity = ResultQuantity::UMagnitude;
    view.setSettings(settings);
    waitReady(view);
    CHECK(view.prepared()->ranges->passes() == 2);
    CHECK(displayOf(sink).min == 0.0);
    view.showResult(a.setup.loadCase, 0);
    waitReady(view);
    CHECK(view.prepared()->ranges->passes() == 2);
    settings.quantity = ResultQuantity::Mz; // known already
    view.setSettings(settings);
    waitReady(view);
    CHECK(view.prepared()->ranges->passes() == 2);

    // Another case, and the result gone while hidden: nothing of it is kept.
    CHECK(undo.index() == undone);
    view.setShown(false);
    CHECK_FALSE(view.isSettled());
    controller.push(s::removeItem(controller.document(), a.setup.loadCase),
                    QStringLiteral("remove"));
    CHECK_FALSE(view.prepared());
}

// REQ-034-15: the point queried stays in another instant, the instants asked
// for meanwhile lead to the last one, and a quantity changed on the way does
// not lose the instant.
TEST_CASE("REQ-034-15: the last instant asked for is shown", "[app][result][view][transient]")
{
    fem::app::test::application();
    Analysed a;
    QUndoStack undo;
    fem::app::ModelController controller(&undo, a.frame.drawing);
    fill(a, controller);
    putTransient(a, controller, {0.0, 1.0, -2.0, 0.5, 0.25, 0.1});
    Sink sink;
    ResultView view(&controller, &sink);
    view.showResult(a.setup.loadCase, 1);
    view.setShown(true);
    waitReady(view);
    const c::ElementIndex bar = view.prepared()->shape->bars.front().element;
    view.setQuery(fem::render::ResultPick{
        .element = bar, .station = {.x = 0.5, .side = c::Side::After, .node = -1}, .node = -1});
    const auto query = [&]() -> QString {
        for (const fem::render::ResultLabel& label : sink.annotations.labels) {
            if (label.kind == fem::render::ResultLabel::Kind::Query) {
                return label.text;
            }
        }
        return {};
    };
    const QString first = query();
    CHECK_FALSE(first.isEmpty());

    int readies = 0;
    QObject::connect(&view, &ResultView::ready, [&readies] { ++readies; });
    for (int k = 2; k < 6; ++k) {
        view.showResult(a.setup.loadCase, k);
    }
    fem::app::ResultDisplaySettings settings = view.settings();
    settings.quantity = ResultQuantity::Vy;
    view.setSettings(settings);
    waitReady(view);
    CHECK(readies == 1);
    CHECK(view.prepared()->mode == 5);
    CHECK(view.prepared()->field.quantity == ResultQuantity::Vy);
    CHECK(view.isSettled());
    CHECK_FALSE(query().isEmpty());
    CHECK(query() != first);
}

// REQ-034-15: the ranges stop when nobody wants them, and nothing wrong is
// kept.
TEST_CASE("REQ-034-15: the ranges of the instants are cancelled", "[app][result][transient]")
{
    Analysed a;
    fem::setup::test::drawFrame(a.frame);
    fem::setup::test::prepare(a.setup, a.frame);
    const s::MeshContext mesh = fem::setup::test::meshOf(a.frame.drawing);
    const auto result = std::make_shared<const s::AnalysisResult>(fem::setup::test::transientOf(
        a.setup.document, a.frame.drawing, mesh, a.setup.loadCase, {0.0, 1.0, -2.0}));
    CHECK(fem::app::instantCount(*result) == 3);
    CHECK(fem::app::instantTime(*result, 2) == 0.2);
    CHECK(fem::app::instantTime(*result, 7) == 0.2);
    fem::app::TransientRanges ranges(result);
    const std::vector<fem::app::TransientRanges::Key> keys{
        {.quantity = ResultQuantity::Vy, .averaging = c::Averaging::Nodal},
        {.quantity = ResultQuantity::VonMises, .averaging = c::Averaging::Element}};
    const std::atomic<bool> cancel{true};
    CHECK_FALSE(ranges.find(keys, &cancel));
    CHECK(ranges.passes() == 0);
    CHECK(ranges.largestDisplacement() == 0.0);
    CHECK_FALSE(ranges.range(keys[0]).has_value());
    CHECK(fem::app::prepareResult(
              result, 1, ResultQuantity::Vy, {}, nullptr, s::UnitSystem::NewtonMetre,
              c::Averaging::Nodal,
              {.ranges = nullptr, .previous = nullptr, .sections = false, .cancel = &cancel}) ==
          nullptr);
    CHECK(ranges.find(keys));
    CHECK(ranges.passes() == 1);
    CHECK(ranges.largestDisplacement() > 0.0);
    CHECK(ranges.range(keys[0]).has_value());
    CHECK_FALSE(ranges.range(keys[1]).has_value()); // no 2D nor 3D elements
    CHECK(ranges.find(keys));
    CHECK(ranges.passes() == 1);
    // Another type of result has no instants, and one state.
    CHECK(fem::app::sampledInstants(*result, 2).size() == 2);
}
