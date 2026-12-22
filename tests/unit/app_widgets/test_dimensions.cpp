// Feature 018, T25 to T28 (design §4.5): the dimensions and the
// measurements in the app, on the offscreen platform: the texts of the
// session with their values and units, the dimensions that leave the mesh
// and the results current, the menus, the DIMSTYLE dock and the
// properties of a dimension.

#include "command_line_widget.hpp"
#include "dim_style_model.hpp"
#include "dim_style_panel.hpp"
#include "drafting_controller.hpp"
#include "drawing_undo_command.hpp"
#include "fields.hpp"
#include "line_mesh_text.hpp"
#include "main_window.hpp"
#include "model_controller.hpp"
#include "widgets_application.hpp"

#include <fem/geom/commands.hpp>
#include <fem/geom/dimension.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/render/viewport.hpp>
#include <fem/setup/units.hpp>

#include <QAction>
#include <QLabel>
#include <QMenu>
#include <QPlainTextEdit>
#include <QString>
#include <QStringList>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <initializer_list>
#include <memory>
#include <variant>
#include <vector>

namespace {

namespace geom = fem::geom;
using fem::app::DraftingController;
using fem::app::MainWindow;
using fem::app::ModelController;
using geom::Vec3;

struct Window
{
    std::unique_ptr<MainWindow> window;
    DraftingController* drafting = nullptr;
    ModelController* model = nullptr;

    Window()
    {
        fem::app::test::ensureWidgetsApplication();
        qputenv("FEM_RHI_BACKEND", "null");
        window = std::make_unique<MainWindow>();
        drafting = window->findChild<DraftingController*>();
        model = window->findChild<ModelController*>();
        REQUIRE(drafting != nullptr);
        REQUIRE(model != nullptr);
    }

    [[nodiscard]] QString history() const
    {
        const auto* line = window->findChild<fem::app::CommandLineWidget*>();
        REQUIRE(line != nullptr);
        const auto* text = line->findChild<QPlainTextEdit*>();
        REQUIRE(text != nullptr);
        return text->toPlainText();
    }

    void type(std::initializer_list<const char*> lines) const
    {
        for (const char* line : lines) {
            drafting->enterText(QString::fromLatin1(line));
        }
    }

    [[nodiscard]] std::size_t dimensions() const
    {
        const auto entities = drafting->drawing().entities();
        return static_cast<std::size_t>(std::ranges::count_if(entities, geom::isDimension));
    }

    [[nodiscard]] QString lengthUnit() const
    {
        return QString::fromStdString(
            fem::setup::unitLabel(model->document().units(), fem::setup::quantity::kLength));
    }
};

} // namespace

// REQ-018-05: the values of a message with the places and the unit.
TEST_CASE("the measurements are written with the places and the unit", "[app][dimension]")
{
    fem::app::test::ensureWidgetsApplication();
    const DraftingController::MeasureFormat format{
        .decimals = 3, .angleDecimals = 1, .unit = QStringLiteral("mm")};
    const QString distance =
        DraftingController::messageText({.id = geom::MessageId::DistanceMeasured,
                                         .count = 0,
                                         .values = {5.0, 3.0, 4.0, -0.0001, 53.13010235, 0.0}},
                                        format);
    CHECK(distance.contains(QStringLiteral("5.000 mm")));
    CHECK(distance.contains(QStringLiteral("3.000 mm")));
    CHECK(distance.contains(QStringLiteral("= 0.000 mm"))); // not "-0.000"
    CHECK(distance.contains(QStringLiteral("53.1") + QChar(0x00B0)));
    const QString area = DraftingController::messageText(
        {.id = geom::MessageId::AreaMeasured, .count = 0, .values = {12.0, 14.0}}, format);
    CHECK(area.contains(QStringLiteral("12.000 mm") + QChar(0x00B2)));
    CHECK(area.contains(QStringLiteral("14.000 mm")));
    const QString angular = DraftingController::messageText(
        {.id = geom::MessageId::DimensionCreated,
         .count = 0,
         .values = {45.0, static_cast<double>(geom::DimensionKind::Angular)}},
        format);
    CHECK(angular.contains(QStringLiteral("45.0") + QChar(0x00B0)));
    const QString linear = DraftingController::messageText(
        {.id = geom::MessageId::DimensionCreated,
         .count = 0,
         .values = {4.0, static_cast<double>(geom::DimensionKind::Linear)}},
        format);
    CHECK(linear.contains(QStringLiteral("4.000 mm")));
    // Without a unit, the number alone.
    CHECK(DraftingController::messageText(
              {.id = geom::MessageId::AngleMeasured, .count = 0, .values = {90.0}})
              .contains(QStringLiteral("90") + QChar(0x00B0)));
}

// REQ-018-01, 05: DIST in the console, in the unit of the model and with
// the places of the current style.
TEST_CASE("DIST writes the distance in the unit of the model", "[app][dimension]")
{
    const Window w;
    w.type({"DIST", "0,0", "3,4"});
    CHECK_FALSE(w.drafting->isCommandActive());
    CHECK(w.history().contains(QStringLiteral("Distance = 5.00 ") + w.lengthUnit()));
    CHECK(w.drafting->measureFormat().decimals == geom::DimStyle{}.decimals);
}

// REQ-018-07, 12: a dimension typed in the isometric view lies on the XY
// plane; REQ-018-33: it leaves the mesh and the results current.
TEST_CASE("a new dimension leaves the mesh and the results current", "[app][dimension]")
{
    const Window w;
    w.type({"LINE", "0,0", "4,0", ""});
    // The project's mesh was in step with this drawing.
    const geom::Drawing drawing = w.drafting->drawing();
    w.drafting->restore(drawing, true);
    const auto state = w.model->state();

    w.type({"DIMALIGNED", "0,0", "4,0", "2,1"});
    CHECK_FALSE(w.drafting->isCommandActive());
    REQUIRE(w.dimensions() == 1);
    CHECK(w.history().contains(QStringLiteral("Dimension text = 4.00")));
    CHECK_FALSE(w.history().contains(fem::app::meshOutOfDate()));
    CHECK(w.model->state().drawingRevision == state.drawingRevision);

    // A line does.
    w.type({"LINE", "0,5", "1,5", ""});
    CHECK(w.history().contains(fem::app::meshOutOfDate()));
    CHECK(w.model->state().drawingRevision != state.drawingRevision);
}

namespace {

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

} // namespace

// Feature 018, T26 (REQ-018-32): the Dimension menu and Tools > Inquiry;
// each action starts its command.
TEST_CASE("the Dimension and Inquiry menus start their commands", "[app][dimension][window]")
{
    const Window w;
    const QMenu* dimension = menuOf(*w.window, QStringLiteral("Dime&nsion"));
    CHECK(textsOf(*dimension) ==
          QStringList{QStringLiteral("&Linear"), QStringLiteral("&Aligned"),
                      QStringLiteral("An&gular"), QStringLiteral("&Radius"),
                      QStringLiteral("&Diameter"), QStringLiteral("Reass&ociate"),
                      QStringLiteral("Di&sassociate"), QStringLiteral("Dimension &Style...")});
    const QMenu* inquiry = menuOf(*w.window, QStringLiteral("In&quiry"));
    CHECK(textsOf(*inquiry) == QStringList{QStringLiteral("&Distance"), QStringLiteral("&Radius"),
                                           QStringLiteral("An&gle"), QStringLiteral("A&rea"),
                                           QStringLiteral("Region/&Mass Properties")});

    const auto prompt = [&] {
        const auto* line = w.window->findChild<fem::app::CommandLineWidget*>();
        REQUIRE(line != nullptr);
        const auto* label = line->findChild<QLabel*>();
        REQUIRE(label != nullptr);
        return label->text();
    };
    struct Case
    {
        const QMenu* menu;
        const char* action;
        geom::PromptId prompt;
    };
    const std::array cases{
        Case{.menu = dimension, .action = "&Linear", .prompt = geom::PromptId::FirstOrigin},
        Case{.menu = dimension, .action = "&Aligned", .prompt = geom::PromptId::FirstOrigin},
        Case{.menu = dimension,
             .action = "An&gular",
             .prompt = geom::PromptId::SelectArcLineOrVertex},
        Case{.menu = dimension, .action = "&Radius", .prompt = geom::PromptId::SelectArcOrCircle},
        Case{.menu = dimension, .action = "&Diameter", .prompt = geom::PromptId::SelectArcOrCircle},
        Case{.menu = dimension, .action = "Reass&ociate", .prompt = geom::PromptId::SelectObjects},
        Case{.menu = dimension, .action = "Di&sassociate", .prompt = geom::PromptId::SelectObjects},
        Case{.menu = inquiry, .action = "&Distance", .prompt = geom::PromptId::FirstPoint},
        Case{.menu = inquiry, .action = "&Radius", .prompt = geom::PromptId::SelectArcOrCircle},
        Case{.menu = inquiry, .action = "An&gle", .prompt = geom::PromptId::SelectArcLineOrVertex},
        Case{.menu = inquiry, .action = "A&rea", .prompt = geom::PromptId::AreaFirstCorner},
    };
    for (const auto& c : cases) {
        INFO(c.action);
        actionIn(*c.menu, QString::fromLatin1(c.action))->trigger();
        CHECK(w.drafting->isCommandActive());
        CHECK(prompt().startsWith(DraftingController::promptIdText(c.prompt)));
        w.drafting->cancelCommand();
        CHECK_FALSE(w.drafting->isCommandActive());
    }
}

// Feature 018, T27 (REQ-018-26, 27): the DIMSTYLE dock: create, rename,
// change a value (the dimensions drawn again), make current, delete; each
// refusal told; every change one step of the undo.
TEST_CASE("the dimension style dock", "[app][dimension][dimstyle]")
{
    const Window w;
    auto* model = w.window->findChild<fem::app::DimStyleModel*>();
    REQUIRE(model != nullptr);
    QStringList refusals;
    QObject::connect(model, &fem::app::DimStyleModel::refused,
                     [&refusals](const QString& message) { refusals.append(message); });
    auto* undo = w.drafting->undoStack();
    const geom::Drawing& drawing = w.drafting->drawing();

    // DIMSTYLE shows the dock.
    auto* dock = w.window->findChild<fem::app::DimStylePanel*>();
    REQUIRE(dock != nullptr);
    CHECK_FALSE(dock->isVisibleTo(w.window.get()));
    w.type({"DIMSTYLE"});
    CHECK(dock->isVisibleTo(w.window.get()));

    REQUIRE(model->rowCount() == 1);
    CHECK(model->data(model->index(0, fem::app::DimStyleModel::Name), Qt::DisplayRole) ==
          QStringLiteral("Standard"));
    // The "Standard" keeps its name, and cannot be deleted.
    CHECK_FALSE(model->flags(model->index(0, fem::app::DimStyleModel::Name)) & Qt::ItemIsEditable);
    CHECK_FALSE(model->deleteStyle(0));
    CHECK(refusals.size() == 1);

    // A dimension of the Standard.
    w.type({"DIMALIGNED", "0,0", "4,0", "2,1"});
    REQUIRE(w.dimensions() == 1);
    const auto lines = [&] {
        for (const geom::Entity& entity : drawing.entities()) {
            if (const auto* d = std::get_if<geom::DimensionEntity>(&entity.shape)) {
                return d->graphics.lines.size();
            }
        }
        return std::size_t{0};
    };
    const std::size_t before = lines();
    const int steps = undo->count();

    // A value: one step, the dimension drawn again with the new places.
    REQUIRE(model->setData(model->index(0, fem::app::DimStyleModel::Decimals), 4, Qt::EditRole));
    CHECK(undo->count() == steps + 1);
    CHECK(drawing.findDimStyle(geom::DimStyleId{})->decimals == 4);
    CHECK(lines() > before); // two more digits
    // Out of range: refused, nothing changes.
    CHECK_FALSE(
        model->setData(model->index(0, fem::app::DimStyleModel::TextHeight), -1.0, Qt::EditRole));
    CHECK(refusals.size() == 2);
    CHECK(undo->count() == steps + 1);
    undo->undo();
    CHECK(drawing.findDimStyle(geom::DimStyleId{})->decimals == geom::DimStyle{}.decimals);
    CHECK(lines() == before);
    undo->redo();

    // New, renamed, current.
    REQUIRE(model->addStyle());
    REQUIRE(model->rowCount() == 2);
    CHECK(model->data(model->index(1, fem::app::DimStyleModel::Name), Qt::DisplayRole) ==
          QStringLiteral("Style1"));
    CHECK(model->data(model->index(1, fem::app::DimStyleModel::Decimals), Qt::DisplayRole) == 4);
    REQUIRE(model->setData(model->index(1, fem::app::DimStyleModel::Name), QStringLiteral("Frames"),
                           Qt::EditRole));
    CHECK_FALSE(model->setData(model->index(1, fem::app::DimStyleModel::Name),
                               QStringLiteral("standard"), Qt::EditRole));
    CHECK(refusals.size() == 3);
    REQUIRE(model->setCurrent(1));
    CHECK(drawing.currentDimStyle() == model->styleAt(1));
    CHECK(model->data(model->index(1, fem::app::DimStyleModel::Current), Qt::CheckStateRole) ==
          Qt::Checked);
    // The current one cannot be deleted, nor the Standard.
    CHECK_FALSE(model->deleteStyle(1));
    CHECK_FALSE(model->deleteStyle(0));
    CHECK(refusals.size() == 5);
    // A dimension made now is of the current style, which then cannot be
    // deleted.
    w.type({"DIMALIGNED", "0,2", "4,2", "2,3"});
    REQUIRE(w.dimensions() == 2);
    REQUIRE(model->setCurrent(0));
    CHECK_FALSE(model->deleteStyle(1));
    REQUIRE(refusals.size() == 6);
    CHECK(refusals.back() == fem::app::DimStyleModel::refusalText(
                                 {.reason = geom::DimStyleRefusal::InUse, .dimensions = 1}));
    undo->undo(); // the current style
    undo->undo(); // the dimension
    REQUIRE(w.dimensions() == 1);
    REQUIRE(model->setCurrent(0));

    // Deleted, and back by the undo.
    REQUIRE(model->deleteStyle(1));
    CHECK(model->rowCount() == 1);
    undo->undo();
    CHECK(model->rowCount() == 2);
    CHECK(model->data(model->index(1, fem::app::DimStyleModel::Name), Qt::DisplayRole) ==
          QStringLiteral("Frames"));
}

namespace {

const fem::app::EntityField* fieldOf(const std::vector<fem::app::EntityField>& fields,
                                     const QString& label)
{
    const auto found = std::ranges::find(fields, label, &fem::app::EntityField::label);
    return found == fields.end() ? nullptr : &*found;
}

} // namespace

// Feature 018, T28 (REQ-018-17, 18, 28): the properties of a dimension; the
// style and the text changed as one undo step each; an assignment leaves
// the dimensions of the selection out.
TEST_CASE("the properties of a dimension", "[app][dimension][properties]")
{
    const Window w;
    auto* model = w.window->findChild<fem::app::DimStyleModel*>();
    REQUIRE(model != nullptr);
    REQUIRE(model->addStyle()); // "Style1"
    w.type({"LINE", "0,0", "4,0", ""});
    w.type({"DIMALIGNED", "0,0", "4,0", "2,1"});
    const geom::Drawing& drawing = w.drafting->drawing();
    std::vector<geom::EntityId> ids;
    geom::EntityId line{};
    for (const geom::Entity& entity : drawing.entities()) {
        if (geom::isDimension(entity)) {
            ids.push_back(entity.id);
        } else {
            line = entity.id;
        }
    }
    REQUIRE(ids.size() == 1);

    const auto fields = fem::app::entityFieldsOf(drawing, ids);
    QStringList labels;
    for (const auto& field : fields) {
        labels.append(field.label);
    }
    CHECK(labels == QStringList{QStringLiteral("Type"), QStringLiteral("Layer"),
                                QStringLiteral("Color"), QStringLiteral("Kind"),
                                QStringLiteral("Measure"), QStringLiteral("Style"),
                                QStringLiteral("Text"), QStringLiteral("Origin 1 associated"),
                                QStringLiteral("Origin 2 associated")});
    CHECK(fieldOf(fields, QStringLiteral("Type"))->text == QStringLiteral("Dimension"));
    CHECK(fieldOf(fields, QStringLiteral("Kind"))->text == QStringLiteral("Aligned"));
    CHECK(fieldOf(fields, QStringLiteral("Measure"))->text.startsWith(QStringLiteral("4")));
    // Typed points: not associated.
    CHECK(fieldOf(fields, QStringLiteral("Origin 1 associated"))->text ==
          fieldOf(fields, QStringLiteral("Origin 2 associated"))->text);
    const fem::app::EntityField* style = fieldOf(fields, QStringLiteral("Style"));
    REQUIRE(style != nullptr);
    CHECK(style->choices == QStringList{QStringLiteral("Standard"), QStringLiteral("Style1")});
    CHECK(style->current == 0);

    auto* undo = w.drafting->undoStack();
    const int steps = undo->count();
    const auto dimension = [&] {
        return std::get<geom::DimensionEntity>(drawing.find(ids.front())->shape);
    };
    // The style: one step.
    auto edit = fem::app::entityChoiceEdit(drawing, ids, *style, 1);
    REQUIRE(edit);
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): the stack takes it.
    undo->push(new fem::app::DrawingUndoCommand(w.drafting->editableDrawing(),
                                                std::move(edit).value_or(fem::geom::DrawingEdit{}),
                                                QStringLiteral("edit"), false));
    CHECK(undo->count() == steps + 1);
    CHECK(dimension().style == model->styleAt(1));
    // The text: one step, the measure kept in "<>".
    auto text = fem::app::dimTextEdit(drawing, ids, QStringLiteral("L = <>"));
    REQUIRE_FALSE(text.empty());
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): the stack takes it.
    undo->push(new fem::app::DrawingUndoCommand(w.drafting->editableDrawing(), std::move(text),
                                                QStringLiteral("edit"), false));
    CHECK(dimension().text == "L = <>");
    CHECK(fieldOf(fem::app::entityFieldsOf(drawing, ids), QStringLiteral("Text"))->text ==
          QStringLiteral("L = <>"));
    undo->undo();
    CHECK(dimension().text.empty());
    undo->undo();
    CHECK(dimension().style == geom::DimStyleId{});

    // Mixed with a line: the common fields only, no length.
    const std::vector<geom::EntityId> both{line, ids.front()};
    const auto mixed = fem::app::entityFieldsOf(drawing, both);
    CHECK(mixed.size() == 3);

    // REQ-018-18: the dimension is left out of the targets.
    CHECK(w.model->targetsFrom(both, {}).entities == std::vector{line});
    CHECK(w.model->targetsFrom(ids, {}).entities.empty());
}
