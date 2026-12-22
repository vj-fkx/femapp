// Feature 019, T30 to T34 (design §5.10): the UCS and the regions in the
// app, on the offscreen platform: the cursor in the UCS, PLAN, the twist
// of the saved view, the assignments that REGION keeps, the regions left
// out of MESH and of the assignments, the properties of a region, the dock
// of the named UCS and the menus.

#include "command_line_widget.hpp"
#include "drafting_controller.hpp"
#include "drawing_undo_command.hpp"
#include "fields.hpp"
#include "frame_document.hpp"
#include "line_mesh_text.hpp"
#include "main_window.hpp"
#include "model_controller.hpp"
#include "ucs_model.hpp"
#include "view_state.hpp"
#include "widgets_application.hpp"

#include <fem/geom/commands.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/render/camera.hpp>
#include <fem/render/viewport.hpp>

#include <QAction>
#include <QApplication>
#include <QDockWidget>
#include <QFont>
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
#include <cstddef>
#include <initializer_list>
#include <memory>
#include <numbers>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

namespace {

namespace s = fem::setup;
namespace c = fem::core;
namespace geom = fem::geom;
using fem::app::DraftingController;
using fem::app::MainWindow;
using fem::app::ModelController;
using fem::app::UcsModel;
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

    // The last entity added.
    [[nodiscard]] EntityId last() const
    {
        const auto entities = drafting->drawing().entities();
        REQUIRE_FALSE(entities.empty());
        return entities.back().id;
    }

    // REGION of the entities of `ids`.
    void region(const std::vector<EntityId>& ids) const
    {
        viewport->setDrawingSelection(ids);
        type({"REGION"});
        if (drafting->isCommandActive()) {
            type({""});
        }
        REQUIRE_FALSE(drafting->isCommandActive());
    }

    [[nodiscard]] std::vector<EntityId> regions() const
    {
        std::vector<EntityId> ids;
        for (const geom::Entity& entity : drafting->drawing().entities()) {
            if (geom::isRegion(entity)) {
                ids.push_back(entity.id);
            }
        }
        return ids;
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

const fem::app::EntityField* fieldOf(const std::vector<fem::app::EntityField>& fields,
                                     const QString& label)
{
    const auto found = std::ranges::find(fields, label, &fem::app::EntityField::label);
    return found == fields.end() ? nullptr : &*found;
}

// The material and the section of the frame, and a bar assignment of
// `bars`.
void assignBars(ModelController& model, const std::vector<EntityId>& bars)
{
    using fem::setup::test::added;
    using fem::setup::test::entities;
    s::Document& d = model.documentForIds();
    added(d,
          s::addItem(d, s::MaterialItem{
                            .id = {},
                            .data = {.name = "steel", .youngsModulus = 2.0e8, .poissonsRatio = 0.3},
                            .standard = {},
                            .grade = {},
                            .properties = {}}));
    added(d, s::addItem(d, s::SectionItem{.id = {},
                                          .data = {.name = "bar",
                                                   .shape = c::Rectangle{.b = 0.3, .h = 0.5}}}));
    added(d, s::assign(d, s::BarAssignment{.id = {},
                                           .targets = entities(bars),
                                           .data = {.elements = {},
                                                    .kind = c::ElementKind::Beam2D,
                                                    .material = "steel",
                                                    .section = "bar"}}));
}

} // namespace

// T30 (REQ-019-09): the coordinates of the status bar are those of the
// current UCS.
TEST_CASE("the cursor is told in the current UCS", "[app][ucs]")
{
    const Window w;
    w.window->resize(900, 700);
    w.window->show();
    QApplication::processEvents();
    fem::render::Camera camera = w.viewport->camera();
    REQUIRE(camera.viewportWidth() > 0);
    camera.setProjection(fem::render::Projection::Orthographic);
    camera.setStandardView(fem::render::StandardView::Top);
    camera.fit({.min = Vec3(-10, -10, 0), .max = Vec3(10, 10, 0)});
    w.viewport->setCamera(camera);

    QString told;
    QObject::connect(w.drafting, &DraftingController::cursorPointChanged,
                     [&told](const QString& text) { told = text; });
    const auto coordinates = [&] {
        const fem::render::Vec2 pixel(0.6 * camera.viewportWidth(), 0.4 * camera.viewportHeight());
        emit w.viewport->cursorMoved(pixel);
        const QStringList parts = told.split(QStringLiteral(", "));
        REQUIRE(parts.size() == 3);
        return Vec3(parts[0].toDouble(), parts[1].toDouble(), parts[2].toDouble());
    };
    const Vec3 world = coordinates();
    CHECK(std::abs(world.z()) < 1e-9);

    // A UCS 10 to the right and turned a quarter about Z: the same point
    // is (y, 10 - x) there.
    w.type({"UCS", "O", "10,0,0"});
    w.type({"UCS", "Z", "90"});
    REQUIRE_FALSE(w.drafting->isCommandActive());
    const Vec3 local = coordinates();
    CHECK(std::abs(local.x() - world.y()) < 0.01);
    CHECK(std::abs(local.y() - (10.0 - world.x())) < 0.01);
    CHECK(std::abs(local.z()) < 0.01);
}

// T30 (REQ-019-10): PLAN puts the camera over the UCS; the twist is saved
// with the view, 0 when an older view has none.
TEST_CASE("PLAN and the twist of the saved view", "[app][ucs][view]")
{
    const Window w;
    w.type({"LINE", "0,0", "4,0", ""});
    fem::render::Camera front = w.viewport->camera();
    front.setStandardView(fem::render::StandardView::Front);
    w.viewport->setCamera(front);

    w.type({"PLAN", "W"});
    CHECK_FALSE(w.drafting->isCommandActive());
    CHECK(w.viewport->camera().standardView() == fem::render::StandardView::Top);

    // A UCS turned about Y: its x is not level, so its plan view is
    // twisted (one turned about Z only changes the yaw).
    w.type({"UCS", "Y", "30"});
    w.type({"PLAN", "C"});
    const fem::render::Camera& plan = w.viewport->camera();
    const geom::Ucs& ucs = w.drafting->drawing().currentUcs();
    CHECK((plan.forward() + ucs.z()).norm() < 1e-9);
    CHECK((plan.right() - ucs.x).norm() < 1e-9);
    CHECK(std::abs(plan.twist()) > 0.1);

    fem::app::ViewState state;
    fem::app::readViewport(*w.viewport, state);
    CHECK(state.twist == plan.twist());
    const fem::app::ViewState back = fem::app::viewStateFrom(fem::app::toJson(state));
    CHECK(back.twist == state.twist);
    fem::render::Camera other = w.viewport->camera();
    other.setStandardView(fem::render::StandardView::Front);
    w.viewport->setCamera(other);
    fem::app::applyToViewport(back, *w.viewport);
    CHECK((w.viewport->camera().right() - ucs.x).norm() < 1e-9);

    // An older view: no twist.
    auto json = fem::app::toJson(state);
    json["camera"].erase("twist");
    CHECK(fem::app::viewStateFrom(json).twist == 0.0);
}

// T30 (REQ-019-15): REGION keeps a source with an assignment, and says so;
// one without is erased.
TEST_CASE("REGION keeps the sources with an assignment", "[app][region]")
{
    const Window w;
    w.type({"RECTANG", "0,0", "4,2"});
    const EntityId kept = w.last();
    w.type({"RECTANG", "10,0", "14,2"});
    const EntityId erased = w.last();
    assignBars(*w.model, {kept});

    w.region({kept, erased});
    CHECK(w.regions().size() == 2);
    CHECK(w.drafting->drawing().find(kept) != nullptr);
    CHECK(w.drafting->drawing().find(erased) == nullptr);
    CHECK(w.history().contains(
        DraftingController::messageText({.id = geom::MessageId::RegionSourcesKept, .count = 1})));
}

// T31 (REQ-019-28): the regions are left out of the assignments, with a
// warning; a new region leaves the mesh out of date. REQ-021-19: MESH meshes
// them since 021, without the warning.
TEST_CASE("the regions stay out of the model, not of the mesh", "[app][region][mesh]")
{
    const Window w;
    w.type({"LINE", "0,5", "4,5", ""});
    const EntityId line = w.last();
    w.type({"RECTANG", "0,0", "4,2"});
    // The project's mesh was in step with this drawing.
    const geom::Drawing drawing = w.drafting->drawing();
    w.drafting->restore(drawing, true);
    CHECK_FALSE(w.history().contains(fem::app::meshOutOfDate()));

    w.region({w.last()});
    REQUIRE(w.regions().size() == 1);
    const EntityId region = w.regions().front();
    CHECK(w.history().contains(fem::app::meshOutOfDate()));

    const std::vector both{line, region};
    CHECK(w.model->targetsFrom(both, {}).entities == std::vector{line});
    CHECK(w.model->targetsFrom(std::vector{region}, {}).entities.empty());

    w.type({"MESH", ""});
    CHECK_FALSE(w.history().contains(fem::app::regionsIgnored(1)));
}

// T32 (REQ-019-27): the fields of a region; its layer changed as one undo
// step; mixed with a line, the common fields only.
TEST_CASE("the properties of a region", "[app][region][properties]")
{
    const Window w;
    // The rectangle [0, 4] x [0, 2] with a hole of radius 0.5 at (1, 1).
    geom::Drawing start;
    const EntityId id = start.nextId();
    const auto side = [](const Vec3& a, const Vec3& b) {
        return geom::RegionEdge{.shape = geom::LineEntity{.start = a, .end = b}, .reversed = false};
    };
    start.apply(
        {.removed = {},
         .added = {
             {.id = id,
              .shape = geom::RegionEntity{
                  .normal = Vec3::UnitZ(),
                  .loops = {{side(Vec3(0, 0, 0), Vec3(4, 0, 0)), side(Vec3(4, 0, 0), Vec3(4, 2, 0)),
                             side(Vec3(4, 2, 0), Vec3(0, 2, 0)),
                             side(Vec3(0, 2, 0), Vec3(0, 0, 0))},
                            {geom::RegionEdge{
                                .shape = geom::CircleEntity{.center = Vec3(1, 1, 0), .radius = 0.5},
                                .reversed = true}}}}}}});
    w.drafting->restore(start, false);
    const std::vector ids{id};

    // A UCS 1 up: the centroid is told in it.
    w.type({"UCS", "O", "0,1,0"});
    const geom::Drawing& drawing = w.drafting->drawing();
    const auto fields = fem::app::entityFieldsOf(drawing, ids);
    QStringList labels;
    for (const auto& field : fields) {
        labels.append(field.label);
    }
    CHECK(labels == QStringList{QStringLiteral("Type"), QStringLiteral("Layer"),
                                QStringLiteral("Color"), QStringLiteral("Area"),
                                QStringLiteral("Perimeter"), QStringLiteral("Holes"),
                                QStringLiteral("Centroid"),
                                // REQ-021-21, REQ-022-16: the mesh options.
                                QStringLiteral("Mesh method"), QStringLiteral("Mesh size"),
                                QStringLiteral("Mesh corners"), QStringLiteral("Mesh divisions"),
                                QStringLiteral("Mesh element"),
                                // REQ-026-18: the sweep.
                                QStringLiteral("Sweep")});
    CHECK(fieldOf(fields, QStringLiteral("Type"))->text == QStringLiteral("Region"));
    CHECK(fieldOf(fields, QStringLiteral("Holes"))->text == QStringLiteral("1"));
    const double hole = 0.25 * std::numbers::pi;
    const double area = fieldOf(fields, QStringLiteral("Area"))->text.toDouble();
    CHECK(std::abs(area - (8.0 - hole)) < 1e-6);
    const double perimeter = fieldOf(fields, QStringLiteral("Perimeter"))->text.toDouble();
    CHECK(std::abs(perimeter - (12.0 + std::numbers::pi)) < 1e-6);
    // The centroid of the whole less the hole; in the UCS, y is 1 less: 0.
    const double cx = (8.0 * 2.0 - hole * 1.0) / (8.0 - hole);
    const QString centroid = fieldOf(fields, QStringLiteral("Centroid"))->text;
    CHECK(centroid == QStringLiteral("(%1, 0, 0)").arg(fem::app::formatNumber(cx)));

    // The layer: one undo step.
    auto* undo = w.drafting->undoStack();
    const auto made = geom::addLayer(w.drafting->editableDrawing(), "walls",
                                     geom::Color{.r = 200, .g = 80, .b = 40});
    REQUIRE(made);
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): the stack takes it.
    undo->push(new fem::app::DrawingUndoCommand(w.drafting->editableDrawing(), *made,
                                                QStringLiteral("layer"), false));
    const int steps = undo->count();
    const auto again = fem::app::entityFieldsOf(drawing, ids);
    const fem::app::EntityField* layer = fieldOf(again, QStringLiteral("Layer"));
    REQUIRE(layer != nullptr);
    REQUIRE(layer->layers.size() == 2);
    auto edit = fem::app::entityChoiceEdit(drawing, ids, *layer, 1);
    REQUIRE(edit);
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): the stack takes it.
    undo->push(new fem::app::DrawingUndoCommand(w.drafting->editableDrawing(),
                                                std::move(edit).value_or(fem::geom::DrawingEdit{}),
                                                QStringLiteral("edit"), false));
    CHECK(undo->count() == steps + 1);
    CHECK(drawing.find(id)->layer == layer->layers[1]);
    undo->undo();
    CHECK(drawing.find(id)->layer == layer->layers[0]);

    // Mixed with a line: Type, Layer and Color only.
    w.type({"LINE", "0,5", "4,5", ""});
    const std::vector both{w.last(), id};
    CHECK(fem::app::entityFieldsOf(drawing, both).size() == 3);
}

// T33 (REQ-019-33, 34): the dock of the named UCS: the list after a save;
// rename, delete and make current; each refusal; the undo.
TEST_CASE("the dock of the named UCS", "[app][ucs][dock]")
{
    const Window w;
    auto* model = w.window->findChild<UcsModel*>();
    REQUIRE(model != nullptr);
    const auto name = [&](int row) {
        return model->data(model->index(row, UcsModel::Name), Qt::DisplayRole).toString();
    };
    const auto bold = [&](int row) {
        return model->data(model->index(row, UcsModel::Name), Qt::FontRole).value<QFont>().bold();
    };
    CHECK(model->rowCount() == 1);
    CHECK(name(0) == QStringLiteral("World"));
    CHECK(bold(0));

    // A UCS of its own: "Unnamed" until saved.
    w.type({"UCS", "O", "5,0,0"});
    REQUIRE(model->rowCount() == 2);
    CHECK(name(1) == QStringLiteral("Unnamed"));
    CHECK(bold(1));
    CHECK_FALSE(bold(0));
    w.type({"UCS", "NA", "S", "east"});
    REQUIRE_FALSE(w.drafting->isCommandActive());
    REQUIRE(model->rowCount() == 2);
    CHECK(name(1) == QStringLiteral("east"));
    CHECK(bold(1));
    CHECK(model->data(model->index(1, UcsModel::Origin), Qt::DisplayRole).toString() ==
          QStringLiteral("(5, 0, 0)"));
    CHECK_FALSE(model->flags(model->index(1, UcsModel::Origin)).testFlag(Qt::ItemIsEditable));
    CHECK(model->flags(model->index(1, UcsModel::Name)).testFlag(Qt::ItemIsEditable));
    CHECK_FALSE(model->flags(model->index(0, UcsModel::Name)).testFlag(Qt::ItemIsEditable));

    QStringList refusals;
    QObject::connect(model, &UcsModel::refused,
                     [&refusals](const QString& message) { refusals.append(message); });
    auto* undo = w.drafting->undoStack();

    // Rename: one step; the refusals change nothing.
    const int steps = undo->count();
    CHECK(model->setData(model->index(1, UcsModel::Name), QStringLiteral("side"), Qt::EditRole));
    CHECK(undo->count() == steps + 1);
    CHECK(name(1) == QStringLiteral("side"));
    CHECK_FALSE(
        model->setData(model->index(1, UcsModel::Name), QStringLiteral("World"), Qt::EditRole));
    CHECK_FALSE(
        model->setData(model->index(1, UcsModel::Name), QStringLiteral("a/b"), Qt::EditRole));
    CHECK_FALSE(
        model->setData(model->index(1, UcsModel::Name), QStringLiteral("  "), Qt::EditRole));
    CHECK_FALSE(model->deleteUcs(0)); // the World
    CHECK(refusals == QStringList{UcsModel::refusalText(geom::UcsRefusal::Reserved),
                                  UcsModel::refusalText(geom::UcsRefusal::BadName),
                                  UcsModel::refusalText(geom::UcsRefusal::EmptyName),
                                  UcsModel::refusalText(geom::UcsRefusal::Reserved)});
    CHECK(undo->count() == steps + 1);
    undo->undo();
    CHECK(name(1) == QStringLiteral("east"));
    undo->redo();

    // Make current: the World, then the named one again; out of the undo.
    const int before = undo->count();
    CHECK(model->setCurrent(0));
    CHECK(w.drafting->drawing().currentUcs().isWorld(0.0));
    CHECK(bold(0));
    CHECK(model->setCurrent(1));
    CHECK((w.drafting->drawing().currentUcs().origin - Vec3(5, 0, 0)).norm() < 1e-12);
    CHECK(bold(1));
    CHECK(undo->count() == before);
    // UCS Previous goes back to the World.
    w.type({"UCS", "P"});
    CHECK(w.drafting->drawing().currentUcs().isWorld(0.0));
    CHECK(bold(0));

    // Delete: one step, undone.
    CHECK(model->deleteUcs(1));
    CHECK(model->rowCount() == 1);
    CHECK(w.drafting->drawing().namedUcs().empty());
    undo->undo();
    CHECK(model->rowCount() == 2);
    CHECK(name(1) == QStringLiteral("side"));
}

// T34 (REQ-019-32): the menus of the UCS and the regions; each action
// starts its command.
TEST_CASE("the UCS and region menus start their commands", "[app][ucs][region][window]")
{
    const Window w;
    CHECK(textsOf(*menuOf(*w.window, QStringLiteral("&UCS"))) ==
          QStringList{QStringLiteral("&World"), QStringLiteral("&Origin"),
                      QStringLiteral("&3 Point"), QStringLiteral("O&bject"),
                      QStringLiteral("&View"), QStringLiteral("&Previous"),
                      QStringLiteral("&Named UCS...")});
    CHECK(textsOf(*menuOf(*w.window, QStringLiteral("&Plan View"))) ==
          QStringList{QStringLiteral("&Current UCS"), QStringLiteral("&World")});
    CHECK(textsOf(*menuOf(*w.window, QStringLiteral("&Booleans"))) ==
          QStringList{QStringLiteral("&Union"), QStringLiteral("&Subtract"),
                      QStringLiteral("&Intersect")});
    const QMenu* draw = menuOf(*w.window, QStringLiteral("&Draw"));
    const QMenu* inquiry = menuOf(*w.window, QStringLiteral("In&quiry"));
    CHECK(textsOf(*draw).contains(QStringLiteral("Re&gion")));
    CHECK(textsOf(*inquiry).contains(QStringLiteral("Region/&Mass Properties")));

    struct Case
    {
        const QMenu* menu;
        const char* action;
        geom::PromptId prompt;
    };
    const QMenu* ucs = menuOf(*w.window, QStringLiteral("&UCS"));
    const QMenu* booleans = menuOf(*w.window, QStringLiteral("&Booleans"));
    const std::array cases{
        Case{.menu = ucs, .action = "&Origin", .prompt = geom::PromptId::UcsNewOrigin},
        Case{.menu = ucs, .action = "&3 Point", .prompt = geom::PromptId::UcsNewOrigin},
        Case{.menu = ucs, .action = "O&bject", .prompt = geom::PromptId::UcsObject},
        Case{.menu = draw, .action = "Re&gion", .prompt = geom::PromptId::SelectObjects},
        Case{.menu = booleans, .action = "&Union", .prompt = geom::PromptId::SelectObjects},
        Case{.menu = booleans, .action = "&Subtract", .prompt = geom::PromptId::SelectObjects},
        Case{.menu = booleans, .action = "&Intersect", .prompt = geom::PromptId::SelectObjects},
        Case{.menu = inquiry,
             .action = "Region/&Mass Properties",
             .prompt = geom::PromptId::SelectObjects},
    };
    for (const auto& c : cases) {
        INFO(c.action);
        actionIn(*c.menu, QString::fromLatin1(c.action))->trigger();
        CHECK(w.drafting->isCommandActive());
        CHECK(w.prompt().startsWith(DraftingController::promptIdText(c.prompt)));
        w.drafting->cancelCommand();
    }

    // The options that end the command at once.
    actionIn(*ucs, QStringLiteral("&Origin"))->trigger();
    w.type({"3,0,0"});
    REQUIRE_FALSE(w.drafting->drawing().currentUcs().isWorld(0.0));
    actionIn(*ucs, QStringLiteral("&Previous"))->trigger();
    CHECK_FALSE(w.drafting->isCommandActive());
    CHECK(w.drafting->drawing().currentUcs().isWorld(0.0));
    actionIn(*ucs, QStringLiteral("&Origin"))->trigger();
    w.type({"3,0,0"});
    actionIn(*ucs, QStringLiteral("&World"))->trigger();
    CHECK_FALSE(w.drafting->isCommandActive());
    CHECK(w.drafting->drawing().currentUcs().isWorld(0.0));
    actionIn(*ucs, QStringLiteral("&View"))->trigger();
    CHECK_FALSE(w.drafting->isCommandActive());

    const QMenu* plan = menuOf(*w.window, QStringLiteral("&Plan View"));
    fem::render::Camera front = w.viewport->camera();
    front.setStandardView(fem::render::StandardView::Front);
    w.viewport->setCamera(front);
    actionIn(*plan, QStringLiteral("&World"))->trigger();
    CHECK_FALSE(w.drafting->isCommandActive());
    CHECK(w.viewport->camera().standardView() == fem::render::StandardView::Top);
    w.viewport->setCamera(front);
    actionIn(*ucs, QStringLiteral("&World"))->trigger(); // View made one of its own
    actionIn(*plan, QStringLiteral("&Current UCS"))->trigger();
    CHECK(w.viewport->camera().standardView() == fem::render::StandardView::Top);

    // Named UCS... shows the dock.
    actionIn(*ucs, QStringLiteral("&Named UCS..."))->trigger();
    const auto* dock = w.window->findChild<QDockWidget*>(QStringLiteral("ucs"));
    REQUIRE(dock != nullptr);
    CHECK_FALSE(dock->isHidden());
}
