// Feature 016 (T33): the drafting commands in the application. Every prompt,
// message and option has its text (REQ-016-38); the Draw menu has the new
// commands; F10 turns the polar tracking on and off, against ortho
// (REQ-016-18, 19); the seven snap modes are in the menu and in the settings
// dialog, with the polar increment (REQ-016-17, 18). T34: keys typed on the
// viewport with the dynamic input on (F12) draw what the command line draws
// (REQ-016-20, 21). T35: LAYER shows the layer panel, whose refusals reach
// the console and whose changes the drafting undo takes back (REQ-016-24,
// 27). T36: the entities selected show their fields in the properties,
// where the color picked is one undo step (REQ-016-26, 27). On the
// offscreen platform.

#include "command_line_widget.hpp"
#include "drafting_controller.hpp"
#include "drafting_settings_dialog.hpp"
#include "layer_model.hpp"
#include "layer_panel.hpp"
#include "main_window.hpp"
#include "property_panel.hpp"
#include "selection_overlay.hpp"
#include "widgets_application.hpp"

#include <fem/geom/commands.hpp>
#include <fem/geom/point_resolver.hpp>
#include <fem/render/viewport.hpp>

#include <QAction>
#include <QComboBox>
#include <QCoreApplication>
#include <QDockWidget>
#include <QFont>
#include <QFontMetricsF>
#include <QKeyEvent>
#include <QLineEdit>
#include <QMenu>
#include <QPlainTextEdit>
#include <QSet>
#include <QTableView>
#include <QToolButton>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <memory>
#include <utility>
#include <variant>
#include <vector>

namespace {

using fem::app::DraftingController;
using fem::app::DraftingSettingsDialog;
using fem::app::MainWindow;
namespace geom = fem::geom;

void ensureApplication()
{
    fem::app::test::ensureWidgetsApplication();
}

std::unique_ptr<MainWindow> makeWindow()
{
    ensureApplication();
    qputenv("FEM_RHI_BACKEND", "null");
    return std::make_unique<MainWindow>();
}

// The one action of the window with this text.
QAction* actionOf(const MainWindow& window, const QString& text)
{
    QAction* found = nullptr;
    int count = 0;
    for (QAction* action : window.findChildren<QAction*>()) {
        if (action->text() == text) {
            found = action;
            ++count;
        }
    }
    INFO("the action " << text.toStdString());
    REQUIRE(count == 1);
    return found;
}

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

// A key pressed with the focus on the viewport; `text` for a printable one.
void press(QWidget& viewport, int key, const QString& text = {})
{
    QKeyEvent event(QEvent::KeyPress, key, Qt::NoModifier, text);
    QCoreApplication::sendEvent(&viewport, &event);
}

// Each character of `keys` typed; '\t' is Tab and '\n' is Enter.
void type(QWidget& viewport, const QString& keys)
{
    for (const QChar c : keys) {
        if (c == QLatin1Char('\t')) {
            press(viewport, Qt::Key_Tab);
        } else if (c == QLatin1Char('\n')) {
            press(viewport, Qt::Key_Return);
        } else {
            press(viewport, Qt::Key_unknown, QString(c));
        }
    }
}

struct Drafting
{
    std::unique_ptr<MainWindow> window = makeWindow();
    DraftingController* controller = window->findChild<DraftingController*>();
    fem::render::Viewport* viewport = window->findChild<fem::render::Viewport*>();

    [[nodiscard]] QString history() const
    {
        const auto* line = window->findChild<fem::app::CommandLineWidget*>();
        REQUIRE(line != nullptr);
        const auto* text = line->findChild<QPlainTextEdit*>();
        REQUIRE(text != nullptr);
        return text->toPlainText();
    }
};

void checkPoint(const geom::Vec3& point, double x, double y)
{
    CHECK(point.x() == Catch::Approx(x).margin(1e-12));
    CHECK(point.y() == Catch::Approx(y).margin(1e-12));
    CHECK(point.z() == Catch::Approx(0.0).margin(1e-12));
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

} // namespace

TEST_CASE("every prompt, message and option has a text", "[app][drafting][text]")
{
    ensureApplication();
    // The last enumerators; -Wswitch (in CI) catches a case left out of the
    // texts, this the empty ones.
    const auto lastPrompt = static_cast<int>(geom::PromptId::SelectRegionsToSubtract);
    for (int id = 0; id <= lastPrompt; ++id) {
        INFO("prompt " << id);
        CHECK_FALSE(DraftingController::promptIdText(static_cast<geom::PromptId>(id)).isEmpty());
    }
    const auto lastMessage = static_cast<int>(geom::MessageId::RegionsSkipped);
    for (int id = 0; id <= lastMessage; ++id) {
        INFO("message " << id);
        const geom::Message message{.id = static_cast<geom::MessageId>(id), .count = 2};
        CHECK_FALSE(DraftingController::messageText(message).isEmpty());
    }
    const auto lastOption = static_cast<int>(geom::OptionId::KeepSources);
    QSet<QString> options;
    for (int id = 0; id <= lastOption; ++id) {
        INFO("option " << id);
        const QString text = DraftingController::optionText(static_cast<geom::OptionId>(id));
        CHECK_FALSE(text.isEmpty());
        options.insert(text);
    }
    // Two options of one prompt never share a text.
    CHECK(options.size() == lastOption + 1);
}

TEST_CASE("the Draw menu has the new commands", "[app][drafting][window]")
{
    const std::unique_ptr<MainWindow> window = makeWindow();
    const QStringList texts = textsOf(*menuOf(*window, QStringLiteral("&Draw")));
    CHECK(texts == QStringList{QStringLiteral("&Point"), QStringLiteral("&Line"),
                               QStringLiteral("P&olyline"), QStringLiteral("&Circle"),
                               QStringLiteral("&Arc"), QStringLiteral("&Ellipse"),
                               QStringLiteral("&Rectangle"), QStringLiteral("Pol&ygon"),
                               QStringLiteral("&Spline"), QStringLiteral("Re&gion"),
                               QStringLiteral("Sol&ids"), QStringLiteral("Sur&faces"),
                               QStringLiteral("Layers...")});

    // A menu command starts its command.
    const auto* controller = window->findChild<DraftingController*>();
    REQUIRE(controller != nullptr);
    actionOf(*window, QStringLiteral("&Circle"))->trigger();
    CHECK(controller->isCommandActive());
}

TEST_CASE("F10 turns the polar tracking on, and ortho off", "[app][drafting][window][polar]")
{
    const std::unique_ptr<MainWindow> window = makeWindow();
    const auto* controller = window->findChild<DraftingController*>();
    REQUIRE(controller != nullptr);
    QAction* polar = actionOf(*window, QStringLiteral("&Polar Tracking"));
    QAction* ortho = actionOf(*window, QStringLiteral("O&rtho"));
    CHECK(polar->shortcut() == QKeySequence(Qt::Key_F10));
    CHECK_FALSE(controller->settings().polar);

    // The status bar button.
    QToolButton* button = nullptr;
    for (QToolButton* b : window->findChildren<QToolButton*>()) {
        if (b->text() == QStringLiteral("POLAR")) {
            button = b;
        }
    }
    REQUIRE(button != nullptr);

    ortho->trigger();
    CHECK(controller->settings().ortho);
    polar->trigger();
    CHECK(controller->settings().polar);
    CHECK_FALSE(controller->settings().ortho);
    CHECK_FALSE(ortho->isChecked());
    CHECK(button->isChecked());

    // And back: ortho turns the polar tracking off.
    ortho->trigger();
    CHECK(controller->settings().ortho);
    CHECK_FALSE(controller->settings().polar);
    CHECK_FALSE(polar->isChecked());
    CHECK_FALSE(button->isChecked());

    button->click();
    CHECK(controller->settings().polar);
    CHECK(polar->isChecked());
}

TEST_CASE("the seven snap modes are in the menu", "[app][drafting][window][snap]")
{
    const std::unique_ptr<MainWindow> window = makeWindow();
    const auto* controller = window->findChild<DraftingController*>();
    REQUIRE(controller != nullptr);
    const QMenu* modes = menuOf(*window, QStringLiteral("Object Snap &Modes"));
    const QList<QAction*> actions = modes->actions();
    REQUIRE(actions.size() == static_cast<qsizetype>(geom::kSnapModes));
    const geom::DraftingSettings defaults;
    for (std::size_t i = 0; i < geom::kSnapModes; ++i) {
        INFO("mode " << i);
        QAction* action = actions.at(static_cast<qsizetype>(i));
        CHECK(action->isCheckable());
        CHECK(action->isChecked() == defaults.modes.at(i));
        action->trigger();
        CHECK(controller->settings().modes.at(i) == !defaults.modes.at(i));
    }
}

TEST_CASE("the settings dialog has the modes and the polar increment", "[app][drafting][settings]")
{
    ensureApplication();
    geom::DraftingSettings settings;
    settings.modes = {false, true, false, true, true, false, true};
    settings.polarIncrementDeg = 22.5;
    settings.gridStep = 0.25;
    settings.aperturePx = 12.0;
    const DraftingSettingsDialog dialog(settings);
    CHECK(dialog.modes() == settings.modes);
    CHECK(dialog.polarIncrementDeg() == 22.5);
    CHECK(dialog.gridStep() == 0.25);
    CHECK(dialog.aperturePx() == 12.0);

    auto* increment = dialog.findChild<QComboBox*>();
    REQUIRE(increment != nullptr);
    CHECK(increment->isEditable());
    CHECK(increment->count() == 8); // 90, 45, 30, 22.5, 18, 15, 10, 5
    increment->setCurrentIndex(1);
    CHECK(dialog.polarIncrementDeg() == 45.0);
    // A typed value; a text that is no increment keeps the one given.
    increment->setCurrentText(QStringLiteral("7.5"));
    CHECK(dialog.polarIncrementDeg() == 7.5);
    increment->setCurrentText(QStringLiteral("abc"));
    CHECK(dialog.polarIncrementDeg() == 22.5);

    CHECK(DraftingSettingsDialog::parseIncrement(QStringLiteral(" 12 ")) == 12.0);
    CHECK_FALSE(DraftingSettingsDialog::parseIncrement(QStringLiteral("0")));
    CHECK_FALSE(DraftingSettingsDialog::parseIncrement(QStringLiteral("-5")));
    CHECK_FALSE(DraftingSettingsDialog::parseIncrement(QStringLiteral("400")));
}

TEST_CASE("keys in the dynamic input draw lines", "[app][drafting][window][dynamic]")
{
    const Drafting d;
    REQUIRE(d.controller != nullptr);
    REQUIRE(d.viewport != nullptr);
    QAction* dyn = actionOf(*d.window, QStringLiteral("D&ynamic Input"));
    CHECK(dyn->shortcut() == QKeySequence(Qt::Key_F12));
    dyn->trigger();
    REQUIRE(d.controller->dynamicInput());

    // The command by its name, x and y for the first point, then the
    // distance and the angle from it (relative by default), and "#" for an
    // absolute point.
    type(*d.viewport, QStringLiteral("line\n3\t4\n5\t90\n#1,1\n\n"));
    CHECK_FALSE(d.controller->isCommandActive());
    const auto entities = d.controller->drawing().entities();
    REQUIRE(entities.size() == 2);
    const auto* first = std::get_if<geom::LineEntity>(&entities[0].shape);
    const auto* second = std::get_if<geom::LineEntity>(&entities[1].shape);
    REQUIRE(first != nullptr);
    REQUIRE(second != nullptr);
    checkPoint(first->start, 3.0, 4.0);
    checkPoint(first->end, 3.0, 9.0);
    checkPoint(second->start, 3.0, 9.0);
    checkPoint(second->end, 1.0, 1.0);

    // REQ-016-21: the lines accepted are in the history.
    const QString history = d.history();
    CHECK(history.contains(QStringLiteral("line")));
    CHECK(history.contains(QStringLiteral("3,4")));
    CHECK(history.contains(QStringLiteral("@5<90")));
    CHECK(history.contains(QStringLiteral("1,1")));
}

TEST_CASE("the dynamic input draws a circle by its number box", "[app][drafting][window][dynamic]")
{
    const Drafting d;
    actionOf(*d.window, QStringLiteral("D&ynamic Input"))->trigger();
    type(*d.viewport, QStringLiteral("circle\n2\t-1\n2.5\n"));
    const auto entities = d.controller->drawing().entities();
    REQUIRE(entities.size() == 1);
    const auto* circle = std::get_if<geom::CircleEntity>(&entities[0].shape);
    REQUIRE(circle != nullptr);
    checkPoint(circle->center, 2.0, -1.0);
    CHECK(circle->radius == Catch::Approx(2.5).margin(1e-12));
}

TEST_CASE("Esc empties the boxes, then cancels", "[app][drafting][window][dynamic]")
{
    const Drafting d;
    actionOf(*d.window, QStringLiteral("D&ynamic Input"))->trigger();
    type(*d.viewport, QStringLiteral("line\n7"));
    REQUIRE(d.controller->isCommandActive());
    CHECK_FALSE(d.controller->dynamicBoxes().empty());
    CHECK(d.controller->dynamicBoxes().kind() == geom::InputKind::Point);

    // Backspace and Tab stay in the boxes.
    press(*d.viewport, Qt::Key_Backspace);
    CHECK(d.controller->dynamicBoxes().empty());
    type(*d.viewport, QStringLiteral("7\t"));
    CHECK(d.controller->dynamicBoxes().locked(0));
    CHECK(d.controller->dynamicBoxes().active() == 1);

    QAction* esc = actionOf(*d.window, QStringLiteral("&Clear Selection"));
    esc->trigger();
    CHECK(d.controller->dynamicBoxes().empty());
    CHECK(d.controller->isCommandActive());
    esc->trigger();
    CHECK_FALSE(d.controller->isCommandActive());
    CHECK(d.controller->drawing().entities().empty());
}

TEST_CASE("with the dynamic input off, the keys go to the command line",
          "[app][drafting][window][dynamic]")
{
    const Drafting d;
    CHECK_FALSE(d.controller->dynamicInput());
    type(*d.viewport, QStringLiteral("li"));
    CHECK(d.controller->dynamicBoxes().empty());
    const auto* line = d.window->findChild<fem::app::CommandLineWidget*>();
    REQUIRE(line != nullptr);
    const auto* input = line->findChild<QLineEdit*>();
    REQUIRE(input != nullptr);
    CHECK(input->text() == QStringLiteral("li"));
}

TEST_CASE("the boxes of the dynamic input sit in a row after the cursor",
          "[app][drafting][dynamic][overlay]")
{
    ensureApplication();
    const QFontMetricsF metrics{QFont()};
    const QPointF cursor(100.0, 50.0);
    std::vector<fem::render::DynamicBox> boxes(2);
    boxes[0].text = QStringLiteral("12.5000");
    boxes[1].text = QStringLiteral("a much longer text than the first box");
    const auto layout = fem::render::dynamicInputLayout(
        cursor, metrics, QStringLiteral("Specify the next point:"), boxes);
    REQUIRE(layout.boxes.size() == 2);
    CHECK(layout.prompt.left() > cursor.x());
    CHECK(layout.prompt.top() > cursor.y());
    CHECK(layout.boxes[0].left() >= layout.prompt.right());
    CHECK(layout.boxes[1].left() >= layout.boxes[0].right());
    for (std::size_t i = 0; i < boxes.size(); ++i) {
        CHECK(layout.boxes[i].width() > metrics.horizontalAdvance(boxes[i].text));
        CHECK(layout.boxes[i].top() == layout.prompt.top());
    }
    // No prompt: the boxes start where it would.
    const auto bare = fem::render::dynamicInputLayout(cursor, metrics, QString(), boxes);
    CHECK(bare.boxes[0].left() == layout.prompt.left());
}

// The undo stack empties itself when it goes, after the drawing: the window
// closed with an edit to undo once crashed there.
TEST_CASE("the window closes with drafting steps to undo", "[app][drafting][window]")
{
    const Drafting d;
    d.controller->enterText(QStringLiteral("line"));
    d.controller->enterText(QStringLiteral("0,0"));
    d.controller->enterText(QStringLiteral("1,1"));
    d.controller->enterText(QString());
    CHECK(d.controller->drawing().entities().size() == 1);
}

TEST_CASE("LAYER shows the layer panel, which shares the undo of the drawing",
          "[app][drafting][window][layers]")
{
    const Drafting d;
    auto* dock = d.window->findChild<QDockWidget*>(QStringLiteral("layers"));
    REQUIRE(dock != nullptr);
    CHECK(dock->isHidden());
    d.controller->enterText(QStringLiteral("la"));
    CHECK_FALSE(dock->isHidden());
    auto* model = d.window->findChild<fem::app::LayerModel*>();
    REQUIRE(model != nullptr);
    CHECK(d.window->findChild<fem::app::LayerPanel*>()->view()->model() == model);

    // A refusal, in the console.
    CHECK_FALSE(model->deleteLayer(0));
    CHECK(d.history().contains(QStringLiteral("The layer \"0\" cannot be renamed or deleted.")));

    // A new layer made current: the next line goes to it; UNDO takes back
    // the line, then the current layer, then the layer.
    REQUIRE(model->addLayer());
    REQUIRE(model->setCurrent(1));
    const geom::LayerId layer = model->layerAt(1);
    d.controller->enterText(QStringLiteral("line"));
    d.controller->enterText(QStringLiteral("0,0"));
    d.controller->enterText(QStringLiteral("1,1"));
    d.controller->enterText(QString());
    REQUIRE(d.controller->drawing().entities().size() == 1);
    CHECK(d.controller->drawing().entities().front().layer == layer);
    d.controller->undo();
    CHECK(d.controller->drawing().entities().empty());
    d.controller->undo();
    CHECK(d.controller->drawing().currentLayer() == geom::LayerId{});
    d.controller->undo();
    CHECK(model->rowCount() == 1);
}

TEST_CASE("the entities selected show their fields, and a color picked is undone",
          "[app][drafting][window][properties]")
{
    const Drafting d;
    d.controller->enterText(QStringLiteral("line"));
    d.controller->enterText(QStringLiteral("0,0"));
    d.controller->enterText(QStringLiteral("3,4"));
    d.controller->enterText(QString());
    REQUIRE(d.controller->drawing().entities().size() == 1);
    const geom::EntityId id = d.controller->drawing().entities().front().id;
    d.viewport->setDrawingSelection({id});

    auto* panel = d.window->findChild<fem::app::PropertyPanel*>();
    REQUIRE(panel != nullptr);
    const auto combos = [&] { return panel->findChildren<QComboBox*>(); };
    REQUIRE(combos().size() == 2); // the layer and the color
    QComboBox* color = combos().at(1);
    CHECK(color->currentText() == QStringLiteral("ByLayer"));
    const int red = color->findText(QStringLiteral("Red"));
    REQUIRE(red > 0);
    emit color->activated(red);
    CHECK(d.controller->drawing().find(id)->color == geom::Color{.r = 255, .g = 0, .b = 0});
    // The panel was built again (later) with the new color.
    QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    REQUIRE(combos().size() == 2);
    CHECK(combos().at(1)->currentText() == QStringLiteral("Red"));

    d.controller->undo();
    CHECK_FALSE(d.controller->drawing().find(id)->color.has_value());
    // The line itself is still there to undo.
    d.controller->undo();
    CHECK(d.controller->drawing().entities().empty());
}

// Feature 017, T27 (REQ-017-14, 33, 40): the Modify menu starts each new
// command; a click on an entity goes to a command that asks for one; a
// click on a grip of the selection starts its edit, which keeps the
// selection and is one undo step.
TEST_CASE("the Modify menu has the edit commands", "[app][drafting][window][modify]")
{
    const Drafting d;
    const QStringList texts = textsOf(*menuOf(*d.window, QStringLiteral("&Modify")));
    CHECK(texts == QStringList{QStringLiteral("&Move"), QStringLiteral("&Copy"),
                               QStringLiteral("&Erase"), QStringLiteral("&Rotate"),
                               QStringLiteral("M&irror"), QStringLiteral("&Scale"),
                               QStringLiteral("&Offset"), QStringLiteral("&Trim"),
                               QStringLiteral("E&xtend"), QStringLiteral("&Fillet"),
                               QStringLiteral("C&hamfer"), QStringLiteral("&Array"),
                               QStringLiteral("Ex&plode"), QStringLiteral("&Join"),
                               QStringLiteral("So&lid Editing"), QStringLiteral("&Booleans")});
    CHECK(textsOf(*menuOf(*d.window, QStringLiteral("&Array"))) ==
          QStringList{QStringLiteral("&Rectangular"), QStringLiteral("&Polar")});
    const std::vector<std::pair<QString, geom::CommandName>> actions{
        {QStringLiteral("&Rotate"), geom::CommandName::Rotate},
        {QStringLiteral("M&irror"), geom::CommandName::Mirror},
        {QStringLiteral("&Scale"), geom::CommandName::Scale},
        {QStringLiteral("&Offset"), geom::CommandName::Offset},
        {QStringLiteral("&Trim"), geom::CommandName::Trim},
        {QStringLiteral("E&xtend"), geom::CommandName::Extend},
        {QStringLiteral("&Fillet"), geom::CommandName::Fillet},
        {QStringLiteral("C&hamfer"), geom::CommandName::Chamfer},
        {QStringLiteral("&Rectangular"), geom::CommandName::ArrayRect},
        {QStringLiteral("&Polar"), geom::CommandName::ArrayPolar},
        {QStringLiteral("Ex&plode"), geom::CommandName::Explode},
        {QStringLiteral("&Join"), geom::CommandName::Join}};
    for (const auto& [text, name] : actions) {
        INFO(text.toStdString());
        actionOf(*d.window, text)->trigger();
        CHECK(d.controller->isCommandActive());
        d.controller->escape();
        CHECK_FALSE(d.controller->isCommandActive());
    }
}

TEST_CASE("a click on an entity goes to TRIM", "[app][drafting][window][modify]")
{
    const Drafting d;
    for (const char* line : {"line", "0,0", "10,0", "", "line", "4,-2", "4,2", ""}) {
        d.controller->enterText(QString::fromLatin1(line));
    }
    REQUIRE(d.controller->drawing().entities().size() == 2);
    const geom::EntityId h = d.controller->drawing().entities().front().id;
    d.controller->enterText(QStringLiteral("tr"));
    d.controller->enterText(QString());
    CHECK(d.viewport->mouseMode() == fem::render::MouseMode::PickEntity);
    emit d.viewport->entityPicked(
        static_cast<quint64>(h),
        geom::Ray{.origin = geom::Vec3(8, 0, 10), .direction = -geom::Vec3::UnitZ()});
    const auto* line = std::get_if<geom::LineEntity>(&d.controller->drawing().find(h)->shape);
    REQUIRE(line != nullptr);
    checkPoint(line->end, 4.0, 0.0);
    d.controller->enterText(QString());
    CHECK_FALSE(d.controller->isCommandActive());
    CHECK(d.viewport->mouseMode() == fem::render::MouseMode::Select);
    d.controller->undo();
    line = std::get_if<geom::LineEntity>(&d.controller->drawing().find(h)->shape);
    REQUIRE(line != nullptr);
    checkPoint(line->end, 10.0, 0.0);
}

TEST_CASE("a click on a grip starts its edit", "[app][drafting][window][grips]")
{
    const Drafting d;
    for (const char* line : {"line", "0,0", "10,0", ""}) {
        d.controller->enterText(QString::fromLatin1(line));
    }
    const geom::EntityId id = d.controller->drawing().entities().front().id;
    d.viewport->setDrawingSelection({id});
    emit d.viewport->gripClicked(geom::Vec3(10, 0, 0));
    CHECK(d.controller->isCommandActive());
    d.controller->enterText(QStringLiteral("12,3"));
    CHECK_FALSE(d.controller->isCommandActive());
    const auto* line = std::get_if<geom::LineEntity>(&d.controller->drawing().find(id)->shape);
    REQUIRE(line != nullptr);
    checkPoint(line->end, 12.0, 3.0);
    // The selection stays, with its grips.
    CHECK(d.viewport->drawingSelection() == std::vector<geom::EntityId>{id});
    d.controller->undo();
    line = std::get_if<geom::LineEntity>(&d.controller->drawing().find(id)->shape);
    REQUIRE(line != nullptr);
    checkPoint(line->end, 10.0, 0.0);
    // Off the grips, nothing starts.
    emit d.viewport->gripClicked(geom::Vec3(5, 5, 0));
    CHECK_FALSE(d.controller->isCommandActive());
}
