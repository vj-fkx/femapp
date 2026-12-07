// Feature 016 (T33): the drafting commands in the application. Every prompt,
// message and option has its text (REQ-016-38); the Draw menu has the new
// commands; F10 turns the polar tracking on and off, against ortho
// (REQ-016-18, 19); the seven snap modes are in the menu and in the settings
// dialog, with the polar increment (REQ-016-17, 18). On the offscreen
// platform.

#include "drafting_controller.hpp"
#include "drafting_settings_dialog.hpp"
#include "main_window.hpp"
#include "widgets_application.hpp"

#include <fem/geom/commands.hpp>
#include <fem/geom/point_resolver.hpp>

#include <QAction>
#include <QComboBox>
#include <QMenu>
#include <QSet>
#include <QToolButton>

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <memory>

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
    const auto lastPrompt = static_cast<int>(geom::PromptId::ArcSegmentThird);
    for (int id = 0; id <= lastPrompt; ++id) {
        INFO("prompt " << id);
        CHECK_FALSE(DraftingController::promptIdText(static_cast<geom::PromptId>(id)).isEmpty());
    }
    const auto lastMessage = static_cast<int>(geom::MessageId::LockedSkipped);
    for (int id = 0; id <= lastMessage; ++id) {
        INFO("message " << id);
        const geom::Message message{.id = static_cast<geom::MessageId>(id), .count = 2};
        CHECK_FALSE(DraftingController::messageText(message).isEmpty());
    }
    const auto lastOption = static_cast<int>(geom::OptionId::SecondPoint);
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
                               QStringLiteral("&Spline")});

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
