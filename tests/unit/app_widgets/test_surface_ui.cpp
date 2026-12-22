// Feature 027, T17 (design §5.10): the surfaces in the app, on the offscreen
// platform: the menus start their commands, the panel edits the mesh options
// of a surface and the mesh type of a solid (one undo step each), MESH
// reports the surfaces, and the assignments leave them out with a warning.

#include "command_line_widget.hpp"
#include "drafting_controller.hpp"
#include "line_mesh_text.hpp"
#include "main_window.hpp"
#include "model_controller.hpp"
#include "property_panel.hpp"
#include "widgets_application.hpp"

#include <fem/geom/commands.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
#include <fem/render/viewport.hpp>
#include <fem/setup/document.hpp>

#include <QAction>
#include <QApplication>
#include <QComboBox>
#include <QCoreApplication>
#include <QDialog>
#include <QElapsedTimer>
#include <QEvent>
#include <QEventLoop>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QPlainTextEdit>
#include <QStatusBar>
#include <QString>
#include <QStringList>
#include <QTimer>
#include <QUndoStack>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <memory>
#include <optional>
#include <variant>
#include <vector>

namespace {

namespace geom = fem::geom;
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

    Window()
    {
        fem::app::test::ensureWidgetsApplication();
        qputenv("FEM_RHI_BACKEND", "null");
        window = std::make_unique<MainWindow>();
        drafting = window->findChild<DraftingController*>();
        model = window->findChild<ModelController*>();
        viewport = window->findChild<fem::render::Viewport*>();
        REQUIRE(drafting != nullptr);
        REQUIRE(model != nullptr);
        REQUIRE(viewport != nullptr);
    }

    [[nodiscard]] QString history() const
    {
        const auto* line = window->findChild<fem::app::CommandLineWidget*>();
        REQUIRE(line != nullptr);
        const auto* text = line->findChild<QPlainTextEdit*>();
        REQUIRE(text != nullptr);
        return text->toPlainText();
    }

    [[nodiscard]] QString prompt() const
    {
        const auto* line = window->findChild<fem::app::CommandLineWidget*>();
        REQUIRE(line != nullptr);
        const auto* label = line->findChild<QLabel*>();
        REQUIRE(label != nullptr);
        return label->text();
    }

    void type(std::initializer_list<const char*> lines) const
    {
        for (const char* line : lines) {
            drafting->enterText(QString::fromLatin1(line));
        }
    }

    [[nodiscard]] EntityId last() const
    {
        const auto entities = drafting->drawing().entities();
        REQUIRE_FALSE(entities.empty());
        return entities.back().id;
    }

    // PLANESURF of the rectangle [0, 4] x [0, 3] of the World.
    [[nodiscard]] EntityId plate() const
    {
        type({"PLANESURF", "0,0", "4,3"});
        REQUIRE_FALSE(drafting->isCommandActive());
        const geom::Entity* made = drafting->drawing().find(last());
        REQUIRE(made != nullptr);
        REQUIRE(geom::isSurface(*made));
        return made->id;
    }

    // The box [10, 14] x [0, 2] x [0, 2] of the World.
    [[nodiscard]] EntityId box() const
    {
        type({"BOX", "10,0,0", "14,2,0", "2"});
        REQUIRE_FALSE(drafting->isCommandActive());
        const geom::Entity* made = drafting->drawing().find(last());
        REQUIRE(made != nullptr);
        REQUIRE(geom::isSolid(*made));
        return made->id;
    }
};

QMenu* menuOf(const MainWindow& window, const QString& title)
{
    QMenu* found = nullptr;
    for (QMenu* menu : window.findChildren<QMenu*>()) {
        if (menu->title() == title) {
            found = menu;
        }
    }
    INFO("the menu " << title.toStdString());
    REQUIRE(found != nullptr);
    return found;
}

QAction* actionIn(const QMenu& menu, const QString& text)
{
    QAction* found = nullptr;
    for (QAction* action : menu.actions()) {
        if (action->text() == text) {
            found = action;
            break;
        }
    }
    INFO("no action " << text.toStdString());
    REQUIRE(found != nullptr);
    return found;
}

QStringList textsOf(const QMenu& menu)
{
    QStringList texts;
    for (const QAction* action : menu.actions()) {
        if (!action->isSeparator()) {
            texts.append(action->text());
        }
    }
    return texts;
}

// Accepts the next modal dialog.
void acceptNextDialog()
{
    auto attempt = std::make_shared<std::function<void()>>();
    *attempt = [attempt] {
        if (auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget())) {
            dialog->accept();
            return;
        }
        QTimer::singleShot(10, *attempt);
    };
    QTimer::singleShot(0, *attempt);
}

// The editors of the rows of the properties panel, by label.
struct Panel
{
    fem::app::PropertyPanel* panel = nullptr;

    explicit Panel(const Window& w, const std::vector<EntityId>& ids)
        : panel(w.window->findChild<fem::app::PropertyPanel*>())
    {
        REQUIRE(panel != nullptr);
        panel->showItem(std::nullopt);
        panel->showEntities(ids);
    }

    // The editor of a row of the form shown; the old forms are deleted later.
    [[nodiscard]] QWidget* editor(const char* label) const
    {
        QCoreApplication::processEvents();
        QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        for (const auto* form : panel->findChildren<QFormLayout*>()) {
            for (int row = 0; row < form->rowCount(); ++row) {
                auto* name = form->itemAt(row, QFormLayout::LabelRole);
                const auto* shown =
                    name != nullptr ? qobject_cast<const QLabel*>(name->widget()) : nullptr;
                if (shown != nullptr && shown->text() == QString::fromLatin1(label)) {
                    return form->itemAt(row, QFormLayout::FieldRole)->widget();
                }
            }
        }
        return nullptr;
    }
    [[nodiscard]] QLineEdit* line(const char* label) const
    {
        auto* found = qobject_cast<QLineEdit*>(editor(label));
        REQUIRE(found != nullptr);
        return found;
    }
    [[nodiscard]] QComboBox* combo(const char* label) const
    {
        auto* found = qobject_cast<QComboBox*>(editor(label));
        REQUIRE(found != nullptr);
        return found;
    }
    void type(const char* label, const char* text) const
    {
        QLineEdit* field = line(label);
        field->setText(QString::fromLatin1(text));
        emit field->editingFinished();
    }
    void choose(const char* label, int index) const
    {
        QComboBox* box = combo(label);
        box->setCurrentIndex(index);
        emit box->activated(index);
    }
};

} // namespace

// REQ-027-32: Draw > Surfaces and Tools > Surface Mesh Options start their
// commands, each with a status tip.
TEST_CASE("REQ-027-32: the surface menus start their commands", "[app][surface][window]")
{
    const Window w;
    const QMenu* surfaces = menuOf(*w.window, QStringLiteral("Sur&faces"));
    CHECK(textsOf(*surfaces) == QStringList{QStringLiteral("&Planar Surface"),
                                            QStringLiteral("&Edge Surface"),
                                            QStringLiteral("E&xtract Faces")});
    const QMenu* tools = menuOf(*w.window, QStringLiteral("&Tools"));
    struct Case
    {
        const QMenu* menu;
        const char* action;
        geom::PromptId prompt;
    };
    const std::array cases{
        Case{.menu = surfaces,
             .action = "&Planar Surface",
             .prompt = geom::PromptId::PlaneSurfFirstCorner},
        Case{.menu = surfaces, .action = "&Edge Surface", .prompt = geom::PromptId::EdgeSurfCurve1},
        Case{.menu = surfaces, .action = "E&xtract Faces", .prompt = geom::PromptId::SelectFaces},
        Case{.menu = tools,
             .action = "Sur&face Mesh Options",
             .prompt = geom::PromptId::SelectSurfaces},
    };
    for (const auto& c : cases) {
        INFO(c.action);
        QAction* action = actionIn(*c.menu, QString::fromLatin1(c.action));
        CHECK_FALSE(action->statusTip().isEmpty());
        action->trigger();
        CHECK(w.drafting->isCommandActive());
        CHECK(w.prompt().startsWith(DraftingController::promptIdText(c.prompt)));
        w.drafting->cancelCommand();
    }
}

// REQ-027-06: EXTRACTFACES takes the clicks on solids, as FILLETEDGE.
TEST_CASE("REQ-027-06: EXTRACTFACES takes the faces clicked", "[app][surface]")
{
    const Window w;
    const EntityId box = w.box();
    w.type({"EXTRACTFACES"});
    REQUIRE(w.prompt().startsWith(DraftingController::promptIdText(geom::PromptId::SelectFaces)));
    REQUIRE(w.viewport->mouseMode() == fem::render::MouseMode::PickEntity);
    // A click from above on the top face, then Enter.
    emit w.viewport->entityPicked(
        static_cast<quint64>(box),
        geom::Ray{.origin = geom::Vec3(12, 1, 10), .direction = -geom::Vec3::UnitZ()});
    w.type({""});
    CHECK_FALSE(w.drafting->isCommandActive());
    const geom::Entity* made = w.drafting->drawing().find(w.last());
    REQUIRE(made != nullptr);
    REQUIRE(geom::isSurface(*made));
    const auto summary = geom::surfaceSummary(std::get<geom::SurfaceEntity>(made->shape));
    CHECK(summary.faces == 1);
    CHECK(std::abs(summary.area - 8.0) < 1e-6);
    CHECK(std::abs(summary.centroid.z() - 2.0) < 1e-6);
    CHECK(w.history().contains(
        DraftingController::messageText({.id = geom::MessageId::FacesExtracted, .count = 1})));
}

// REQ-027-11, 12: the panel edits the mesh options of a surface, each change
// one undo step.
TEST_CASE("REQ-027-12: the panel edits the mesh options of a surface", "[app][surface][properties]")
{
    const Window w;
    const EntityId plate = w.plate();
    const Panel p(w, {plate});
    const auto options = [&]() -> const geom::SurfaceMeshOptions& {
        return std::get<geom::SurfaceEntity>(w.drafting->drawing().find(plate)->shape).mesh;
    };
    CHECK(p.combo("Mesh element")->currentIndex() == 1); // Tri
    CHECK(p.combo("Mesh method")->currentIndex() == 0);  // Free
    CHECK(p.line("Mesh size")->text() == QStringLiteral("Auto"));

    auto* undo = w.drafting->undoStack();
    const int steps = undo->count();
    p.type("Mesh size", "0.5");
    CHECK(options().size == 0.5);
    CHECK(undo->count() == steps + 1);
    p.type("Mesh size", "-1"); // refused, restored
    CHECK(undo->count() == steps + 1);
    CHECK(p.line("Mesh size")->text() == QStringLiteral("0.5"));
    p.choose("Mesh element", 0);
    CHECK(options().element == geom::RegionElement::Quad);
    p.choose("Mesh method", 1);
    CHECK(options().method == geom::RegionMethod::Structured);
    CHECK(undo->count() == steps + 3);
    undo->undo();
    CHECK(options().method == geom::RegionMethod::Free);
    undo->undo();
    CHECK(options().element == geom::RegionElement::Tri);
    undo->undo();
    CHECK_FALSE(options().size.has_value());
    CHECK(p.line("Mesh size")->text() == QStringLiteral("Auto"));
}

// REQ-027-13: the mesh type of a solid in the panel; of type Surface, the
// sweep options are not shown.
TEST_CASE("REQ-027-13: the panel edits the mesh type of a solid", "[app][surface][properties]")
{
    const Window w;
    const EntityId box = w.box();
    const Panel p(w, {box});
    const auto kind = [&] {
        return std::get<geom::SolidEntity>(w.drafting->drawing().find(box)->shape).mesh.kind;
    };
    CHECK(p.combo("Mesh type")->currentIndex() == 0);
    CHECK(p.editor("Sweep mode") != nullptr);
    auto* undo = w.drafting->undoStack();
    const int steps = undo->count();
    p.choose("Mesh type", 1);
    CHECK(kind() == geom::SolidMeshKind::Surface);
    CHECK(undo->count() == steps + 1);
    CHECK(p.editor("Sweep mode") == nullptr);
    CHECK(p.editor("Layers") == nullptr);
    CHECK(p.editor("Mesh method") != nullptr);
    undo->undo();
    CHECK(kind() == geom::SolidMeshKind::Sweep);
    CHECK(p.editor("Sweep mode") != nullptr);
}

// REQ-027-26: MESH meshes a surface and reports it.
TEST_CASE("REQ-027-26: MESH reports the surfaces", "[app][surface][mesh]")
{
    const Window w;
    const EntityId plate = w.plate();
    int elements = -1;
    QObject::connect(w.drafting, &DraftingController::meshGenerated, w.drafting,
                     [&](int /*nodes*/, int e, int /*groups*/) { elements = e; });
    w.type({"MESH", "1"});
    QElapsedTimer timer;
    timer.start();
    while (elements < 0 && timer.elapsed() < 30000) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
    }
    CHECK(elements > 0);
    const QString history = w.history();
    CHECK(history.contains(QStringLiteral("Surfaces: 1 meshed, 0 not meshed.")));
    CHECK(history.contains(
        QStringLiteral("  Surface %1: free, ").arg(static_cast<std::uint64_t>(plate))));
    CHECK(history.contains(QStringLiteral(" Tri3")));
}

// REQ-027-28: an assignment leaves the surfaces out, with a warning.
TEST_CASE("REQ-027-28: the assignments leave the surfaces out", "[app][surface][model]")
{
    const Window w;
    const EntityId plate = w.plate();
    const EntityId box = w.box();
    const std::vector both{plate, box};
    CHECK(w.model->targetsFrom(both, {}).entities.empty());
    CHECK(w.model->targetsFrom(both, {}, true, {}, true).entities == std::vector{box});

    w.viewport->setDrawingSelection(both);
    acceptNextDialog();
    QAction* assign =
        actionIn(*menuOf(*w.window, QStringLiteral("&Model")), QStringLiteral("Assign Sol&ids..."));
    assign->trigger();
    CHECK(w.window->statusBar()->currentMessage().contains(fem::app::surfacesIgnored(1)));
    bool assigned = false;
    for (const fem::setup::Item& item : w.model->document().items()) {
        if (const auto* solids = std::get_if<fem::setup::SolidAssignmentItem>(&item)) {
            CHECK(solids->targets.entities == std::vector{box});
            assigned = true;
        }
    }
    CHECK(assigned);
}

// REQ-027-03 to 06, 12, 13: the prompts, options and messages of the new
// commands have their texts; EDGESURF tells where the curves do not meet.
TEST_CASE("REQ-027-32: the texts of the surface commands", "[app][surface]")
{
    using geom::PromptId;
    for (const PromptId id :
         {PromptId::CreationMode, PromptId::EdgeSurfCurve1, PromptId::EdgeSurfCurve2,
          PromptId::EdgeSurfCurve3, PromptId::EdgeSurfCurve4, PromptId::PlaneSurfFirstCorner,
          PromptId::PlaneSurfOtherCorner, PromptId::SelectFaces, PromptId::SelectSurfaces,
          PromptId::MeshSurfaceOption, PromptId::MeshSolidKind}) {
        INFO(static_cast<int>(id));
        CHECK_FALSE(DraftingController::promptIdText(id).isEmpty());
    }
    using geom::OptionId;
    for (const OptionId id : {OptionId::Mode, OptionId::ModeSolid, OptionId::ModeSurface,
                              OptionId::MeshKind, OptionId::KindSweep, OptionId::KindSurface}) {
        INFO(static_cast<int>(id));
        CHECK_FALSE(DraftingController::optionText(id).isEmpty());
    }
    using geom::MessageId;
    for (const MessageId id :
         {MessageId::SurfacesCreated, MessageId::SurfacesSkipped, MessageId::NotSurfacesSkipped,
          MessageId::SurfaceMeshOptionsSet, MessageId::EdgeSurfCount, MessageId::EdgeSurfGap,
          MessageId::EdgeSurfDegenerate, MessageId::EdgeSurfFailed, MessageId::FacesExtracted}) {
        INFO(static_cast<int>(id));
        CHECK_FALSE(DraftingController::messageText({.id = id, .count = 2}).isEmpty());
    }
    const QString gap = DraftingController::messageText(
        {.id = MessageId::EdgeSurfGap, .count = 0, .values = {1.5, -2.0, 7.25}},
        {.decimals = 2, .angleDecimals = 0, .unit = {}});
    CHECK(gap == QStringLiteral("The curves do not meet end to end: the end at 1.50, -2.00, 7.25 "
                                "meets no other."));

    // EDGESURF on three lines and an arc that leaves a gap: refused, with
    // the place.
    const Window w;
    w.type({"LINE", "0,0", "4,0", "4,3", "0,3", ""});
    const auto entities = w.drafting->drawing().entities();
    REQUIRE(entities.size() == 3);
    w.type({"LINE", "0,3", "0,1", ""});
    std::vector<EntityId> curves;
    for (const geom::Entity& entity : w.drafting->drawing().entities()) {
        curves.push_back(entity.id);
    }
    REQUIRE(curves.size() == 4);
    w.viewport->setDrawingSelection(curves);
    w.type({"EDGESURF"});
    CHECK_FALSE(w.drafting->isCommandActive());
    CHECK(w.history().contains(QStringLiteral("The curves do not meet end to end: the end at ")));
}
