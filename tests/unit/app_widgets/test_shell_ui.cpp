// Feature 035, T06 (REQ-035-03 to 06, 10, 12, 16): the shells in the window,
// on the offscreen platform: the menus, the assignment to what is selected,
// the loads and springs on faces and entities, the edges of surfaces picked as
// targets of every kind of item, their highlight, the axes of the assignment
// chosen in the tree, the undo, and the translations.

#include "analysis_job.hpp"
#include "command_line_widget.hpp"
#include "drafting_controller.hpp"
#include "fields.hpp"
#include "main_window.hpp"
#include "model_controller.hpp"
#include "model_tree.hpp"
#include "property_panel.hpp"
#include "widgets_application.hpp"

#include <fem/geom/drawing.hpp>
#include <fem/geom/mesh_options.hpp>
#include <fem/io/project.hpp>
#include <fem/io/vtu_export.hpp>
#include <fem/mesher/drawing_mesher.hpp>
#include <fem/render/viewport.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/document.hpp>
#include <fem/setup/editing.hpp>

#include <QAction>
#include <QApplication>
#include <QCoreApplication>
#include <QDialog>
#include <QElapsedTimer>
#include <QEvent>
#include <QFile>
#include <QKeyEvent>
#include <QLabel>
#include <QMenu>
#include <QStatusBar>
#include <QString>
#include <QTemporaryDir>
#include <QTimer>
#include <QTreeView>
#include <QUndoStack>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <initializer_list>
#include <memory>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

namespace {

namespace geom = fem::geom;
namespace s = fem::setup;
namespace c = fem::core;
using fem::app::DraftingController;
using fem::app::MainWindow;
using fem::app::ModelController;
using geom::EntityId;

struct Window
{
    std::unique_ptr<MainWindow> window;
    DraftingController* drafting = nullptr;
    ModelController* model = nullptr;
    fem::render::Viewport* viewport = nullptr;
    EntityId plate{}; // the surface [0, 4] x [0, 3] of the World
    EntityId box{};   // [10, 14] x [0, 2] x [0, 2]

    Window()
    {
        fem::app::test::ensureWidgetsApplication();
        qputenv("FEM_RHI_BACKEND", "null");
        window = std::make_unique<MainWindow>();
        window->setQuietMessages(true);
        drafting = window->findChild<DraftingController*>();
        model = window->findChild<ModelController*>();
        viewport = window->findChild<fem::render::Viewport*>();
        REQUIRE(drafting != nullptr);
        REQUIRE(model != nullptr);
        REQUIRE(viewport != nullptr);
        type({"PLANESURF", "0,0", "4,3"});
        plate = last();
        REQUIRE(geom::isSurface(*drafting->drawing().find(plate)));
        type({"BOX", "10,0,0", "14,2,0", "2"});
        box = last();
        REQUIRE(geom::isSolid(*drafting->drawing().find(box)));
        s::Document& d = model->documentForIds();
        model->push(s::addItem(d, s::MaterialItem{.id = {},
                                                  .data = {.name = "concrete",
                                                           .youngsModulus = 3.0e7,
                                                           .poissonsRatio = 0.2},
                                                  .standard = {},
                                                  .grade = {},
                                                  .properties = {}}),
                    QStringLiteral("material"));
    }

    void type(std::initializer_list<const char*> lines) const
    {
        for (const char* line : lines) {
            drafting->enterText(QString::fromLatin1(line));
        }
        REQUIRE_FALSE(drafting->isCommandActive());
    }

    [[nodiscard]] EntityId last() const
    {
        REQUIRE_FALSE(drafting->drawing().entities().empty());
        return drafting->drawing().entities().back().id;
    }

    // The mesh type Surface for the box.
    void meshBoxAsSurface() const
    {
        const std::array<EntityId, 1> ids{box};
        const geom::DrawingEdit edit =
            geom::changeSolidMesh(drafting->drawing(), ids, [](geom::SolidMeshOptions& o) {
                o.kind = geom::SolidMeshKind::Surface;
            });
        const_cast<geom::Drawing&>(drafting->drawing()).apply(edit); // NOLINT
    }

    void trigger(const char* menu, const char* action) const
    {
        for (const QMenu* m : window->findChildren<QMenu*>()) {
            if (m->title() != QString::fromUtf8(menu)) {
                continue;
            }
            for (QAction* a : m->actions()) {
                if (a->text() == QString::fromUtf8(action)) {
                    a->trigger();
                    return;
                }
            }
        }
        FAIL("no action " << menu << " > " << action);
    }

    void press(Qt::Key key) const
    {
        QKeyEvent event(QEvent::KeyPress, key, Qt::NoModifier);
        QCoreApplication::sendEvent(viewport, &event);
    }

    void clickEdge(EntityId surface, int edge, bool additive = false) const
    {
        emit viewport->surfaceEdgeClicked(static_cast<quint64>(surface), edge, additive);
    }

    // Picks the edges of the plate given, and confirms them.
    void pickEdges(std::initializer_list<int> edges) const
    {
        trigger("&Model", "Pick Region or Surface &Edges");
        REQUIRE(viewport->regionEdgePickMode());
        bool additive = false;
        for (const int e : edges) {
            clickEdge(plate, e, std::exchange(additive, true));
        }
        press(Qt::Key_Return);
        REQUIRE_FALSE(viewport->regionEdgePickMode());
    }

    [[nodiscard]] std::vector<s::SurfaceEdgeTarget> edgesOf(std::initializer_list<int> edges) const
    {
        std::vector<s::SurfaceEdgeTarget> out;
        for (const int e : edges) {
            out.push_back({.surface = plate, .edge = e});
        }
        return out;
    }

    // The item selected in the model tree, or none.
    void selectInTree(std::optional<s::ItemId> id) const
    {
        for (auto* view : window->findChildren<QTreeView*>()) {
            if (const auto* tree = qobject_cast<const fem::app::ModelTree*>(view->model())) {
                view->setCurrentIndex(id ? tree->indexOf(*id) : QModelIndex());
                return;
            }
        }
        FAIL("no model tree");
    }

    [[nodiscard]] QString message() const { return window->statusBar()->currentMessage(); }
};

// Accepts the next modal dialog; `text` takes its labels.
void acceptNextDialog(QStringList* text = nullptr)
{
    auto attempt = std::make_shared<std::function<void()>>();
    *attempt = [attempt, text] {
        if (auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget())) {
            if (text != nullptr) {
                for (const QLabel* label : dialog->findChildren<QLabel*>()) {
                    text->append(label->text());
                }
            }
            dialog->accept();
            return;
        }
        QTimer::singleShot(10, *attempt);
    };
    QTimer::singleShot(0, *attempt);
}

template <typename T>
std::vector<T> itemsOf(const ModelController& model)
{
    std::vector<T> found;
    for (const s::Item& item : model.document().items()) {
        if (const auto* t = std::get_if<T>(&item)) {
            found.push_back(*t);
        }
    }
    return found;
}

s::LoadItem lastLoad(const ModelController& model)
{
    const auto loads = itemsOf<s::LoadItem>(model);
    REQUIRE_FALSE(loads.empty());
    return loads.back();
}

} // namespace

TEST_CASE("REQ-035-03: shells assigned to the surfaces and solids selected",
          "[app][shell][shell_ui]")
{
    const Window w;
    w.meshBoxAsSurface();
    w.viewport->setDrawingSelection({w.plate, w.box});
    QStringList dialog;
    acceptNextDialog(&dialog);
    w.trigger("&Model", "Assign S&hells...");
    CHECK(dialog.contains(QStringLiteral("Thickness")));
    CHECK(dialog.contains(QStringLiteral("2 drawing object(s) selected")));
    auto shells = itemsOf<s::ShellAssignmentItem>(*w.model);
    REQUIRE(shells.size() == 1);
    CHECK(shells.front().targets.entities == std::vector{w.plate, w.box});
    CHECK(shells.front().data.material == "concrete");
    CHECK(shells.front().data.thickness == 0.1);

    // The panel of the surface shows them, and edits them.
    auto* panel = w.window->findChild<fem::app::PropertyPanel*>();
    REQUIRE(panel != nullptr);
    panel->showItem(std::nullopt);
    panel->showEntities({w.plate});
    QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    const auto labels = panel->findChildren<QLabel*>();
    CHECK(std::ranges::any_of(
        labels, [](const QLabel* l) { return l->text() == QStringLiteral("Shell elements"); }));
    CHECK(std::ranges::any_of(
        labels, [](const QLabel* l) { return l->text() == QStringLiteral("Flip the normal"); }));

    // REQ-035-16: one step of undo.
    w.model->undoStack()->undo();
    CHECK(itemsOf<s::ShellAssignmentItem>(*w.model).empty());
    w.model->undoStack()->redo();
    CHECK(itemsOf<s::ShellAssignmentItem>(*w.model).size() == 1);
    CHECK(w.model->hasAssignment(w.plate));
}

TEST_CASE("REQ-035-03, 13: a swept solid takes no shells, a surface no 2D elements",
          "[app][shell][shell_ui]")
{
    const Window w;
    w.viewport->setDrawingSelection({w.plate, w.box});
    acceptNextDialog();
    w.trigger("&Model", "Assign S&hells...");
    CHECK(w.message().contains(QStringLiteral("1 solid(s) ignored")));
    const auto shells = itemsOf<s::ShellAssignmentItem>(*w.model);
    REQUIRE(shells.size() == 1);
    CHECK(shells.front().targets.entities == std::vector{w.plate});

    // The box goes to the solids, the plate stays out.
    acceptNextDialog();
    w.trigger("&Model", "Assign Sol&ids...");
    CHECK(w.message().contains(QStringLiteral("1 surface(s) ignored")));
}

TEST_CASE("REQ-035-04, 05: loads and springs on the faces of shells", "[app][shell][shell_ui]")
{
    const Window w;
    // On what is selected, without a pick.
    w.viewport->setDrawingSelection({w.plate});
    acceptNextDialog();
    w.trigger("Add &load", "&Face Pressure...");
    CHECK_FALSE(w.viewport->facePickMode());
    CHECK(lastLoad(*w.model).targets.entities == std::vector{w.plate});
    CHECK(std::holds_alternative<s::FaceLoad>(lastLoad(*w.model).action));
    acceptNextDialog();
    w.trigger("Add &load", "&Temperature...");
    CHECK(lastLoad(*w.model).targets.entities == std::vector{w.plate});
    acceptNextDialog();
    w.trigger("Add &load", "Shell Thickness Te&mperature Gradient...");
    CHECK(lastLoad(*w.model).targets.entities == std::vector{w.plate});
    CHECK(std::holds_alternative<c::ShellGradient>(lastLoad(*w.model).action));

    // Nothing selected: the faces of surfaces are picked.
    w.viewport->setDrawingSelection({});
    w.trigger("Add &load", "Face Tr&action...");
    REQUIRE(w.viewport->facePickMode());
    emit w.viewport->solidFaceClicked(static_cast<quint64>(w.plate), 7, false); // no such face
    CHECK(w.viewport->faceHighlightTriangles() == 0);
    emit w.viewport->solidFaceClicked(static_cast<quint64>(w.plate), 0, false);
    CHECK(w.viewport->faceHighlightTriangles() > 0);
    acceptNextDialog();
    w.press(Qt::Key_Return);
    CHECK(lastLoad(*w.model).targets.solidFaces ==
          std::vector{s::SolidFaceTarget{.solid = w.plate, .face = 0}});

    w.trigger("&Model", "Pick Mesh &Faces");
    emit w.viewport->solidFaceClicked(static_cast<quint64>(w.plate), 0, false);
    w.press(Qt::Key_Return);
    QStringList dialog;
    acceptNextDialog(&dialog);
    w.trigger("S&prings", "&Face Spring...");
    CHECK(dialog.contains(QStringLiteral("kz")));
    const auto springs = itemsOf<s::SpringItem>(*w.model);
    REQUIRE(springs.size() == 1);
    CHECK(springs.front().targets.solidFaces.size() == 1);
    CHECK(fem::app::springOnFaces(springs.front()));
    // The whole surface selected: its faces, for a spring per area.
    w.viewport->setDrawingSelection({w.plate});
    acceptNextDialog();
    w.trigger("S&prings", "&Face Spring...");
    CHECK_FALSE(w.viewport->facePickMode());
    CHECK(itemsOf<s::SpringItem>(*w.model).back().targets.solidFaces ==
          std::vector{s::SolidFaceTarget{.solid = w.plate, .face = 0}});
    // A region: the group MESH makes of its elements.
    w.type({"RECTANG", "0,10", "4,13"});
    w.viewport->setDrawingSelection({w.last()});
    w.type({"REGION"});
    const EntityId region = w.last();
    REQUIRE(geom::isRegion(*w.drafting->drawing().find(region)));
    w.viewport->setDrawingSelection({region});
    acceptNextDialog();
    w.trigger("S&prings", "&Face Spring...");
    const s::SpringItem onRegion = itemsOf<s::SpringItem>(*w.model).back();
    CHECK(
        onRegion.targets.groups ==
        std::vector{s::GroupTarget{.name = fem::mesher::entityGroupName(region), .dimension = 2}});
    CHECK(fem::app::springOnFaces(onRegion));
}

TEST_CASE("REQ-035-04, 06: a shell edge load on edges picked", "[app][shell][shell_ui]")
{
    const Window w;
    w.trigger("Add &load", "S&hell Edge Load...");
    REQUIRE(w.viewport->regionEdgePickMode());
    w.clickEdge(w.plate, 0);
    // A plain click replaces; Shift adds and removes; no such edge: nothing.
    w.clickEdge(w.plate, 1);
    w.clickEdge(w.plate, 2, true);
    w.clickEdge(w.plate, 3, true);
    w.clickEdge(w.plate, 3, true);
    w.clickEdge(w.plate, 99, true);
    CHECK(w.message().contains(QStringLiteral("(2 surface edge(s))")));
    CHECK(w.viewport->regionEdgeHighlightCount() == 2);
    QStringList dialog;
    acceptNextDialog(&dialog);
    w.press(Qt::Key_Return);
    CHECK(dialog.contains(QStringLiteral("2 surface edge(s) chosen")));
    const s::LoadItem load = lastLoad(*w.model);
    CHECK(std::holds_alternative<s::ShellEdgeLoad>(load.action));
    CHECK(load.targets.surfaceEdges == w.edgesOf({1, 2}));
    // The edges went to the load.
    CHECK(w.viewport->regionEdgeHighlightCount() == 0);

    // The plane edge loads take region edges only.
    w.trigger("Add &load", "Edge &Pressure...");
    REQUIRE(w.viewport->regionEdgePickMode());
    w.clickEdge(w.plate, 0);
    CHECK(w.viewport->regionEdgeHighlightCount() == 0);
    w.press(Qt::Key_Escape);

    // Esc cancels.
    w.trigger("Add &load", "S&hell Edge Load...");
    w.clickEdge(w.plate, 0);
    w.press(Qt::Key_Escape);
    CHECK(w.viewport->regionEdgeHighlightCount() == 0);
    CHECK(itemsOf<s::LoadItem>(*w.model).size() == 1);
}

TEST_CASE("REQ-035-06: supports, settlements, forces, springs and masses on surface edges",
          "[app][shell][shell_ui]")
{
    const Window w;
    w.pickEdges({0, 2});
    CHECK(w.message().contains(QStringLiteral("2 surface edge(s) chosen")));
    acceptNextDialog();
    w.trigger("&Supports", "&Pinned...");
    const auto supports = itemsOf<s::SupportItem>(*w.model);
    REQUIRE(supports.size() == 1);
    CHECK(supports.front().targets.surfaceEdges == w.edgesOf({0, 2}));
    CHECK(w.viewport->regionEdgeHighlightCount() == 0);

    for (const char* action : {"&Nodal...", "S&ettlement..."}) {
        w.pickEdges({1});
        acceptNextDialog();
        w.trigger("Add &load", action);
        CHECK(lastLoad(*w.model).targets.surfaceEdges == w.edgesOf({1}));
        CHECK(w.viewport->regionEdgeHighlightCount() == 0);
    }
    w.pickEdges({3});
    acceptNextDialog();
    w.trigger("S&prings", "&Edge Spring...");
    const auto springs = itemsOf<s::SpringItem>(*w.model);
    REQUIRE(springs.size() == 1);
    CHECK(springs.front().targets.surfaceEdges == w.edgesOf({3}));
    CHECK(s::onEdges(springs.front()));
    const auto fields = fem::app::fieldsOf(springs.front(), w.model->document());
    REQUIRE(fields.size() == 4); // REQ-035-05: kx, ky, kz and the rotational ones
    CHECK(fields[2].quantity == s::quantity::kSpringPerLength);
    CHECK(fields[3].quantity == s::quantity::kForce);
    w.pickEdges({3});
    acceptNextDialog();
    w.trigger("&Model", "&Nodal Mass...");
    const auto masses = itemsOf<s::NodalMassItem>(*w.model);
    REQUIRE(masses.size() == 1);
    CHECK(masses.front().targets.surfaceEdges == w.edgesOf({3}));

    // The edges of the item selected in the tree are highlighted.
    w.selectInTree(supports.front().id);
    CHECK(w.viewport->regionEdgeHighlightCount() == 2);
}

TEST_CASE("REQ-035-06: the edges chosen go when their surface changes", "[app][shell][shell_ui]")
{
    const Window w;
    w.pickEdges({0, 1});
    CHECK(w.viewport->regionEdgeHighlightCount() == 2);
    // Another object leaves them; an edit of the surface drops them.
    w.type({"LINE", "20,0", "24,0", ""});
    CHECK(w.viewport->regionEdgeHighlightCount() == 2);
    w.viewport->setDrawingSelection({w.plate});
    w.type({"SCALE", "0,0", "2"});
    CHECK(w.viewport->regionEdgeHighlightCount() == 0);
}

TEST_CASE("REQ-035-12: the axes of the shell assignment selected in the tree",
          "[app][shell][shell_ui]")
{
    const Window w;
    w.viewport->setDrawingSelection({w.plate});
    acceptNextDialog();
    w.trigger("&Model", "Assign S&hells...");
    const auto shells = itemsOf<s::ShellAssignmentItem>(*w.model);
    REQUIRE(shells.size() == 1);
    w.selectInTree(shells.front().id);
    CHECK(w.model->symbolOptions().shellAxesOf == shells.front().id);
    w.selectInTree(std::nullopt);
    CHECK_FALSE(w.model->symbolOptions().shellAxesOf.has_value());
}

TEST_CASE("REQ-035-16: the texts of the shells are translated", "[app][shell][shell_ui][i18n]")
{
    QFile file(QStringLiteral(FEMAPP_SOURCE_DIR "/src/app/i18n/femapp_pt_BR.ts"));
    REQUIRE(file.open(QIODevice::ReadOnly));
    const QString ts = QString::fromUtf8(file.readAll());
    constexpr const char* kPrompt =
        "Click edges of regions or of surfaces (Shift or Ctrl adds to them); Enter to confirm, Esc "
        "to cancel.";
    constexpr const char* kSide =
        "Where in the thickness of the shells the stresses and strains are taken; the top is the "
        "side of the normal";
    const std::vector<std::pair<const char*, std::vector<const char*>>> expected{
        {"fem::app::MainWindow",
         {"Assign S&amp;hells...", "Assign shells", "assign shells",
          "Pick Region or Surface &amp;Edges", "S&amp;hell Edge Load...",
          "Shell Thickness Te&amp;mperature Gradient..."}},
        {"fem::app::FieldText",
         {"Local x axis", "Automatic (from the global X)", "From a direction", "Direction of x",
          "Flip the normal", "Force per length", "Moment per length, about the edge",
          "Gradient along the normal", "Rotational, per length"}},
        {"fem::app::ModelTree", {"t = %1", "normal flipped"}},
        {"fem::app::ResultDisplay",
         {"Nx (shell)", "Ny (shell)", "Nxy (shell)", "Mx (shell)", "My (shell)", "Mxy (shell)",
          "Vx (shell)", "Vy (shell)", "Centroid: Nx = %1, Ny = %2, Nxy = %3 %4"}},
        {"fem::app::ResultDisplayBar", {"Side of shells", kSide}},
        {"fem::app::ResultsPanel", {"Shell forces", "Shell stresses"}},
        {"fem::app::ShellText",
         {"Shell elements", "Shells", "Shell edge load",
          "Temperature gradient through the thickness", "Global (x, y, z)",
          "Local (outward, along the edge, normal)", "Top", "Middle", "Bottom", "%1, top",
          "%1, middle", "%1, bottom", "%n surface edge(s)", kPrompt}},
    };
    for (const auto& [context, sources] : expected) {
        INFO(context);
        const qsizetype start = ts.indexOf(QStringLiteral("<name>%1</name>").arg(context));
        REQUIRE(start >= 0);
        const QString body = ts.mid(start, ts.indexOf(QStringLiteral("</context>"), start) - start);
        CHECK_FALSE(body.contains(QStringLiteral("type=\"unfinished\"")));
        for (const char* source : sources) {
            INFO(source);
            CHECK(body.contains(QStringLiteral("<source>") + QString::fromUtf8(source) +
                                QStringLiteral("</source>")));
        }
    }
}

// AC-4, AC-5: the way of the user, from the drawing to the files.
TEST_CASE("REQ-035-04, 06, 12, 14, 15: a plate from the menus, solved, saved, opened, exported",
          "[app][shell][shell_ui]")
{
    const Window w;
    // A load case first: the loads of the menu go to the active one.
    s::Document& d = w.model->documentForIds();
    w.model->push(s::addItem(d, s::LoadCase{.id = {}, .name = "G", .standard = {}, .category = {}}),
                  QStringLiteral("case"));
    w.drafting->enterText(QStringLiteral("MESH"));
    w.drafting->enterText(QStringLiteral("0.5"));
    const auto until = [](const std::function<bool()>& done) {
        QElapsedTimer timer;
        timer.start();
        while (!done() && timer.elapsed() < 60000) {
            QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
        }
        return done();
    };
    REQUIRE(until([&] { return w.model->mesh().mesh != nullptr; }));

    // The box stays out: only the plate has shells.
    s::ShellAssignmentItem shell{.id = {}, .targets = {}, .data = {}};
    shell.targets.entities = {w.plate};
    shell.data.material = "concrete";
    shell.data.thickness = 0.2;
    w.model->push(s::assign(d, shell), QStringLiteral("shell"));
    w.pickEdges({0, 1, 2, 3});
    acceptNextDialog();
    w.trigger("&Supports", "&Fixed...");
    REQUIRE(itemsOf<s::SupportItem>(*w.model).size() == 1);
    CHECK(itemsOf<s::SupportItem>(*w.model).front().targets.surfaceEdges.size() == 4);
    s::LoadItem load{.id = {},
                     .loadCase = itemsOf<s::LoadCase>(*w.model).front().id,
                     .targets = {},
                     .action = s::FaceLoad{.value = Eigen::Vector3d(5.0, 0.0, 0.0)}};
    load.targets.entities = {w.plate};
    w.model->push(s::addItem(d, load), QStringLiteral("load"));

    auto* job = w.window->findChild<fem::app::AnalysisJob*>();
    REQUIRE(job != nullptr);
    w.trigger("&Analysis", "&Run analysis");
    REQUIRE(until(
        [&] { return w.model->results().find(load.loadCase) != nullptr && !job->isRunning(); }));
    const auto result = w.model->results().share(load.loadCase);
    REQUIRE(result != nullptr);
    const c::StaticResult* solved = s::staticOf(*result);
    REQUIRE(solved != nullptr);
    double reaction = 0.0;
    for (const Eigen::Vector3d& r : solved->reactions) {
        reaction += r.z();
    }
    CHECK(std::abs(std::abs(reaction) - 60.0) < 1e-6); // 5 x 4 x 3

    fem::io::Project project;
    project.document = w.model->document();
    project.meshes.push_back({.mesh = result->mesh, .map = w.model->mesh().map});
    project.mesh = 0;
    project.meshGeneration = w.model->mesh().generation;
    project.results.push_back({.result = result, .current = true});
    for (const auto format : {fem::io::ProjectFormat::Binary, fem::io::ProjectFormat::Text}) {
        const auto read = fem::io::readProject(fem::io::writeProject(project, "test", format));
        REQUIRE(read.has_value());
        REQUIRE(read->results.size() == 1);
        const c::StaticResult* opened = s::staticOf(*read->results[0].result);
        REQUIRE(opened != nullptr);
        CHECK(opened->shells.stress == solved->shells.stress);
        CHECK(opened->shellThickness == solved->shellThickness);
        CHECK(opened->rotations == solved->rotations);
        REQUIRE(read->meshes.size() == 1);
        CHECK(read->meshes[0].map->surfaceEdges == w.model->mesh().map->surfaceEdges);
    }

    const QTemporaryDir folder;
    REQUIRE(folder.isValid());
    const fem::io::VtuExport what{.mesh = nullptr,
                                  .results = {result.get()},
                                  .current = {true},
                                  .names = {"plate"},
                                  .units = w.model->document().units(),
                                  .surfaces = {}};
    REQUIRE(fem::io::exportVtu(what, folder.filePath(QStringLiteral("plate")).toStdU16String())
                .has_value());
}
