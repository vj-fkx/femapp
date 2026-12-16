// Feature 019b, T28 to T31 (design §5.9): the solids in the app, on the
// offscreen platform: the texts of the new commands, the edges picked by
// FILLETEDGE shown, the solids left out of the model and of the mesh, the
// properties of a solid, the menus and the visual style.

#include "command_line_widget.hpp"
#include "drafting_controller.hpp"
#include "fields.hpp"
#include "line_mesh_text.hpp"
#include "main_window.hpp"
#include "model_controller.hpp"
#include "project_session.hpp"
#include "widgets_application.hpp"

#include <fem/geom/commands.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/solid.hpp>
#include <fem/render/viewport.hpp>

#include <QAction>
#include <QLabel>
#include <QMenu>
#include <QPlainTextEdit>
#include <QString>
#include <QStringList>
#include <QUndoStack>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <initializer_list>
#include <memory>
#include <variant>
#include <vector>

namespace {

namespace geom = fem::geom;
using fem::app::DraftingController;
using fem::app::MainWindow;
using fem::app::ModelController;
using geom::EntityId;
using geom::Vec3;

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

    // The box [0, 4] x [0, 2] x [0, 2] of the World.
    [[nodiscard]] EntityId box() const
    {
        type({"BOX", "0,0,0", "4,2,0", "2"});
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

QAction* actionIn(const QMenu& menu, const QString& text)
{
    for (QAction* action : menu.actions()) {
        if (action->text() == text) {
            return action;
        }
    }
    FAIL("no action " << text.toStdString());
    return nullptr;
}

const fem::app::EntityField* fieldOf(const std::vector<fem::app::EntityField>& fields,
                                     const QString& label)
{
    const auto found = std::ranges::find(fields, label, &fem::app::EntityField::label);
    return found == fields.end() ? nullptr : &*found;
}

} // namespace

// T28 (REQ-019b-03 to 15, 28): the prompts, options and messages of the new
// commands have their texts.
TEST_CASE("the texts of the solid commands", "[app][solid]")
{
    using geom::PromptId;
    for (const PromptId id :
         {PromptId::SideLength, PromptId::SideWidth, PromptId::SolidHeight, PromptId::AxisEndpoint,
          PromptId::TopRadius, PromptId::TubeRadius, PromptId::TubeDiameter, PromptId::AxisStart,
          PromptId::AxisObject, PromptId::RevolveAngle, PromptId::SliceStart, PromptId::ThirdPoint,
          PromptId::SlicePlanePoint, PromptId::SliceObject, PromptId::SliceSide,
          PromptId::SelectEdge, PromptId::SelectEdgeChain, PromptId::Isolines}) {
        INFO(static_cast<int>(id));
        CHECK_FALSE(DraftingController::promptIdText(id).isEmpty());
    }
    using geom::OptionId;
    for (const OptionId id : {OptionId::Cube, OptionId::SideLength, OptionId::AxisEndpoint,
                              OptionId::TopRadius, OptionId::PlaneXY, OptionId::PlaneYZ,
                              OptionId::PlaneZX, OptionId::BothSides, OptionId::Chain}) {
        INFO(static_cast<int>(id));
        CHECK_FALSE(DraftingController::optionText(id).isEmpty());
    }
    using geom::MessageId;
    for (const MessageId id :
         {MessageId::SolidsCreated, MessageId::TubeTooLarge, MessageId::MixedBoolean,
          MessageId::NotSolidsSkipped, MessageId::SolidBooleanEmpty, MessageId::SolidBooleanFailed,
          MessageId::SolidsSliced, MessageId::SolidsNotSliced, MessageId::EdgesFilleted,
          MessageId::EdgesChamfered, MessageId::SolidsSkipped, MessageId::BadIsolines,
          MessageId::IsolinesSet}) {
        INFO(static_cast<int>(id));
        CHECK_FALSE(DraftingController::messageText({.id = id, .count = 2}).isEmpty());
    }

    // A whole BOX on the command line: its options are told, and its count.
    const Window w;
    w.type({"BOX", "0,0,0"});
    CHECK(w.prompt().contains(DraftingController::optionText(OptionId::Cube)));
    CHECK(w.prompt().contains(DraftingController::optionText(OptionId::SideLength)));
    w.type({"4,2,0"});
    CHECK(w.prompt().startsWith(DraftingController::promptIdText(PromptId::SolidHeight)));
    w.type({"2"});
    CHECK(w.history().contains(
        DraftingController::messageText({.id = MessageId::SolidsCreated, .count = 1})));
    CHECK(std::abs(geom::solidSummary(
                       std::get<geom::SolidEntity>(w.drafting->drawing().find(w.last())->shape))
                       .volume -
                   16.0) < 1e-9);
}

// T28 (REQ-019b-14, 15): the edges FILLETEDGE has picked are drawn as the
// preview, until the command ends.
TEST_CASE("the edges picked by FILLETEDGE are shown", "[app][solid]")
{
    const Window w;
    const EntityId box = w.box();
    w.type({"FILLETEDGE"});
    REQUIRE(w.prompt().startsWith(DraftingController::promptIdText(geom::PromptId::SelectEdge)));
    REQUIRE(w.viewport->mouseMode() == fem::render::MouseMode::PickEntity);
    CHECK(w.viewport->drawingPreview().ghosts.empty());

    // A click from above near the middle of the top front edge.
    emit w.viewport->entityPicked(
        static_cast<quint64>(box),
        geom::Ray{.origin = Vec3(2, 0.1, 10), .direction = -Vec3::UnitZ()});
    const auto& ghosts = w.viewport->drawingPreview().ghosts;
    REQUIRE(ghosts.size() == 1);
    const auto* edge = std::get_if<geom::LineEntity>(&ghosts.front().shape);
    REQUIRE(edge != nullptr);
    CHECK(std::abs(edge->start.z() - 2.0) < 1e-12);
    CHECK(std::abs(edge->start.y()) < 1e-12);

    // Another edge: two shown; Escape drops them.
    emit w.viewport->entityPicked(
        static_cast<quint64>(box),
        geom::Ray{.origin = Vec3(3.9, 1, 10), .direction = -Vec3::UnitZ()});
    CHECK(w.viewport->drawingPreview().ghosts.size() == 2);
    w.drafting->cancelCommand();
    CHECK(w.viewport->drawingPreview().ghosts.empty());
}

// T29 (REQ-019b-10, 24): the solids are left out of the assignments and of
// MESH, with a warning; a new solid leaves the mesh out of date; EXTRUDE
// keeps a profile with an assignment.
TEST_CASE("the solids stay out of the model and of the mesh", "[app][solid][mesh]")
{
    const Window w;
    w.type({"LINE", "0,5", "4,5", ""});
    const EntityId line = w.last();
    // The project's mesh was in step with this drawing.
    const geom::Drawing drawing = w.drafting->drawing();
    w.drafting->restore(drawing, true);
    CHECK_FALSE(w.history().contains(fem::app::meshOutOfDate()));

    const EntityId box = w.box();
    CHECK(w.history().contains(fem::app::meshOutOfDate()));

    const std::vector both{line, box};
    CHECK(w.model->targetsFrom(both, {}).entities == std::vector{line});
    CHECK(w.model->targetsFrom(std::vector{box}, {}).entities.empty());

    w.type({"MESH", ""});
    CHECK(w.history().contains(fem::app::solidsIgnored(1)));
    CHECK(fem::app::solidsIgnored(2) != fem::app::regionsIgnored(2));
}

TEST_CASE("EXTRUDE keeps a profile with an assignment", "[app][solid]")
{
    const Window w;
    w.type({"RECTANG", "0,0", "4,2"});
    const EntityId kept = w.last();
    w.type({"RECTANG", "10,0", "14,2"});
    const EntityId erased = w.last();
    // An assignment on the first one only.
    const auto assigned = [kept](EntityId id) { return id == kept; };
    w.drafting->setKeepEntity(assigned);

    w.viewport->setDrawingSelection({kept, erased});
    w.type({"EXTRUDE"});
    if (w.drafting->isCommandActive() &&
        w.prompt().startsWith(DraftingController::promptIdText(geom::PromptId::SelectObjects))) {
        w.type({""});
    }
    w.type({"3"});
    REQUIRE_FALSE(w.drafting->isCommandActive());
    CHECK(w.drafting->drawing().find(kept) != nullptr);
    CHECK(w.drafting->drawing().find(erased) == nullptr);
    CHECK(std::ranges::count_if(w.drafting->drawing().entities(), geom::isSolid) == 2);
    CHECK(w.history().contains(
        DraftingController::messageText({.id = geom::MessageId::RegionSourcesKept, .count = 1})));
}

// T30 (REQ-019b-23): the fields of a solid, read only but the layer and the
// color; mixed with a line, the common fields only.
TEST_CASE("the properties of a solid", "[app][solid][properties]")
{
    const Window w;
    const EntityId box = w.box();
    // A UCS 1 up: the centroid is told in it.
    w.type({"UCS", "O", "0,1,0"});
    const geom::Drawing& drawing = w.drafting->drawing();
    const std::vector ids{box};
    const auto fields = fem::app::entityFieldsOf(drawing, ids);
    QStringList labels;
    for (const auto& field : fields) {
        labels.append(field.label);
    }
    CHECK(labels == QStringList{QStringLiteral("Type"), QStringLiteral("Layer"),
                                QStringLiteral("Color"), QStringLiteral("Volume"),
                                QStringLiteral("Surface area"), QStringLiteral("Faces"),
                                QStringLiteral("Centroid")});
    CHECK(fieldOf(fields, QStringLiteral("Type"))->text == QStringLiteral("Solid"));
    CHECK(fieldOf(fields, QStringLiteral("Faces"))->text == QStringLiteral("6"));
    CHECK(std::abs(fieldOf(fields, QStringLiteral("Volume"))->text.toDouble() - 16.0) < 1e-6);
    CHECK(std::abs(fieldOf(fields, QStringLiteral("Surface area"))->text.toDouble() - 40.0) < 1e-6);
    CHECK(fieldOf(fields, QStringLiteral("Centroid"))->text == QStringLiteral("(2, 0, 1)"));
    // Only the layer and the color are edited.
    for (const auto& field : fields) {
        INFO(field.label.toStdString());
        const bool editable = field.role != fem::app::EntityFieldRole::Data;
        CHECK(editable ==
              (field.label == QStringLiteral("Layer") || field.label == QStringLiteral("Color") ||
               field.label == QStringLiteral("Type")));
    }

    // Mixed with a line: Type, Layer and Color only.
    w.type({"LINE", "0,5", "4,5", ""});
    const std::vector both{w.last(), box};
    CHECK(fem::app::entityFieldsOf(drawing, both).size() == 3);
}

// T31 (REQ-019b-18, 28 to 30): the menus of the solids start their
// commands; the visual style changes the settings out of the undo and
// marks the project changed; Isolines... runs ISOLINES.
TEST_CASE("the solid menus start their commands", "[app][solid][window]")
{
    const Window w;
    const QMenu* solids = menuOf(*w.window, QStringLiteral("Sol&ids"));
    CHECK(textsOf(*solids) == QStringList{QStringLiteral("&Box"), QStringLiteral("&Cylinder"),
                                          QStringLiteral("C&one"), QStringLiteral("&Sphere"),
                                          QStringLiteral("&Wedge"), QStringLiteral("&Torus"),
                                          QStringLiteral("E&xtrude"), QStringLiteral("&Revolve")});
    const QMenu* edit = menuOf(*w.window, QStringLiteral("So&lid Editing"));
    CHECK(textsOf(*edit) == QStringList{QStringLiteral("&Slice"), QStringLiteral("&Fillet Edges"),
                                        QStringLiteral("&Chamfer Edges")});
    const QMenu* booleans = menuOf(*w.window, QStringLiteral("&Booleans"));
    const QMenu* style = menuOf(*w.window, QStringLiteral("&Visual Style"));
    CHECK(textsOf(*style) == QStringList{QStringLiteral("Shaded with &Edges"),
                                         QStringLiteral("&Wireframe"),
                                         QStringLiteral("&Isolines...")});

    struct Case
    {
        const QMenu* menu;
        const char* action;
        geom::PromptId prompt;
    };
    const std::array cases{
        Case{.menu = solids, .action = "&Box", .prompt = geom::PromptId::FirstCorner},
        Case{.menu = solids, .action = "&Cylinder", .prompt = geom::PromptId::CenterPoint},
        Case{.menu = solids, .action = "C&one", .prompt = geom::PromptId::CenterPoint},
        Case{.menu = solids, .action = "&Sphere", .prompt = geom::PromptId::CenterPoint},
        Case{.menu = solids, .action = "&Wedge", .prompt = geom::PromptId::FirstCorner},
        Case{.menu = solids, .action = "&Torus", .prompt = geom::PromptId::CenterPoint},
        Case{.menu = solids, .action = "E&xtrude", .prompt = geom::PromptId::SelectObjects},
        Case{.menu = solids, .action = "&Revolve", .prompt = geom::PromptId::SelectObjects},
        Case{.menu = edit, .action = "&Slice", .prompt = geom::PromptId::SelectObjects},
        Case{.menu = edit, .action = "&Fillet Edges", .prompt = geom::PromptId::SelectEdge},
        Case{.menu = edit, .action = "&Chamfer Edges", .prompt = geom::PromptId::SelectEdge},
        Case{.menu = booleans, .action = "&Union", .prompt = geom::PromptId::SelectObjects},
        Case{.menu = style, .action = "&Isolines...", .prompt = geom::PromptId::Isolines},
    };
    for (const auto& c : cases) {
        INFO(c.action);
        actionIn(*c.menu, QString::fromLatin1(c.action))->trigger();
        CHECK(w.drafting->isCommandActive());
        CHECK(w.prompt().startsWith(DraftingController::promptIdText(c.prompt)));
        w.drafting->cancelCommand();
    }

    // The visual style: exclusive, out of the undo, a change of the project.
    QAction* shaded = actionIn(*style, QStringLiteral("Shaded with &Edges"));
    QAction* wireframe = actionIn(*style, QStringLiteral("&Wireframe"));
    CHECK(shaded->isChecked());
    CHECK_FALSE(wireframe->isChecked());
    const fem::app::ProjectSession& session = w.window->projectSession();
    CHECK_FALSE(session.isModified());
    const int steps = w.drafting->undoStack()->count();
    wireframe->trigger();
    CHECK(w.drafting->drawing().solidSettings().style == geom::VisualStyle::Wireframe);
    CHECK(wireframe->isChecked());
    CHECK_FALSE(shaded->isChecked());
    CHECK(w.drafting->undoStack()->count() == steps);
    CHECK(session.isModified());
    shaded->trigger();
    CHECK(w.drafting->drawing().solidSettings().style == geom::VisualStyle::ShadedWithEdges);

    // Isolines... and a count: in the settings, out of the undo.
    actionIn(*style, QStringLiteral("&Isolines..."))->trigger();
    w.type({"9"});
    CHECK_FALSE(w.drafting->isCommandActive());
    CHECK(w.drafting->drawing().solidSettings().isolines == 9);
    CHECK(w.drafting->undoStack()->count() == steps);
}

// T31 (REQ-019b-18, 25, 30; REQ-019-29): a drawing put in the window (as a
// project opened) brings its settings of the solids and its UCS, and the
// menu of the visual style shows them.
TEST_CASE("a restored drawing keeps its solid settings and UCS", "[app][solid][window]")
{
    const Window w;
    geom::Drawing start;
    start.setSolidSettings({.style = geom::VisualStyle::Wireframe,
                            .filletRadius = 0.5,
                            .chamferFirst = 0.25,
                            .chamferSecond = 0.75,
                            .isolines = 7});
    start.setCurrentUcs(geom::Ucs{.origin = Vec3(5, 0, 0), .x = Vec3::UnitX(), .y = Vec3::UnitY()});
    w.drafting->restore(start, false);

    const geom::Drawing& drawing = w.drafting->drawing();
    CHECK(drawing.solidSettings() == start.solidSettings());
    CHECK((drawing.currentUcs().origin - Vec3(5, 0, 0)).norm() < 1e-12);
    const QMenu* style = menuOf(*w.window, QStringLiteral("&Visual Style"));
    CHECK(actionIn(*style, QStringLiteral("&Wireframe"))->isChecked());
    CHECK_FALSE(actionIn(*style, QStringLiteral("Shaded with &Edges"))->isChecked());
}
