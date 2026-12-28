// Feature 012 (REQ-012-01, 06, 07, 09, 11, 12, 15, 16, 17): the options of
// the display of a result in the Results dock, on the offscreen platform.

#include "result_display_bar.hpp"
#include "widgets_application.hpp"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QSlider>
#include <QSpinBox>
#include <QToolButton>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

namespace {

using fem::app::ResultDisplayBar;
using fem::app::ResultDisplaySettings;
using fem::core::ResultQuantity;

void ensureApplication()
{
    fem::app::test::ensureWidgetsApplication();
}

template <typename T>
T* child(const ResultDisplayBar& bar, const char* name)
{
    auto* widget = bar.findChild<T*>(QString::fromLatin1(name));
    if (widget == nullptr) {
        throw std::logic_error(name);
    }
    return widget;
}

} // namespace

// The controls show the settings given, and their edits change them.
TEST_CASE("the options bar of the result display", "[app][widgets][result]")
{
    ensureApplication();
    ResultDisplayBar bar;
    std::optional<ResultDisplaySettings> emitted;
    QObject::connect(&bar, &ResultDisplayBar::settingsChanged,
                     [&emitted](const ResultDisplaySettings& s) { emitted = s; });

    ResultDisplaySettings settings;
    settings.quantity = ResultQuantity::Mz;
    settings.scaleMode = fem::app::ScaleMode::User;
    settings.userScale = 40.0;
    settings.bands = 7;
    settings.original = true;
    settings.reactions = false;
    bar.setSettings(settings);
    CHECK_FALSE(emitted.has_value()); // no signal for settings given
    CHECK(child<QComboBox>(bar, "quantity")->currentText() == QStringLiteral("Mz"));
    CHECK(child<QDoubleSpinBox>(bar, "userScale")->value() == 40.0);
    CHECK(child<QDoubleSpinBox>(bar, "userScale")->isEnabled());
    CHECK(child<QSpinBox>(bar, "bands")->value() == 7);
    CHECK(child<QCheckBox>(bar, "original")->isChecked());
    CHECK_FALSE(child<QCheckBox>(bar, "reactions")->isChecked());
    CHECK_FALSE(child<QDoubleSpinBox>(bar, "rangeMin")->isEnabled());

    // REQ-012-12: the bands.
    child<QSpinBox>(bar, "bands")->setValue(3);
    REQUIRE(emitted.has_value());
    CHECK(emitted.value_or(ResultDisplaySettings{}).bands == 3);
    CHECK(bar.settings().bands == 3);

    // REQ-012-09: "None" turns the colors off; a quantity turns them on.
    auto* quantity = child<QComboBox>(bar, "quantity");
    quantity->setCurrentIndex(0);
    CHECK_FALSE(bar.settings().colored);
    quantity->setCurrentIndex(quantity->findText(QStringLiteral("Vy")));
    CHECK(bar.settings().colored);
    CHECK(bar.settings().quantity == ResultQuantity::Vy);

    // REQ-012-11: a fixed range; min >= max is refused.
    child<QCheckBox>(bar, "fixedRange")->setChecked(true);
    CHECK(bar.settings().rangeFixed);
    auto* min = child<QDoubleSpinBox>(bar, "rangeMin");
    auto* max = child<QDoubleSpinBox>(bar, "rangeMax");
    min->setValue(-5.0);
    max->setValue(10.0);
    emit max->editingFinished();
    CHECK(bar.settings().rangeMin == -5.0);
    CHECK(bar.settings().rangeMax == 10.0);
    min->setValue(20.0);
    emit min->editingFinished();
    CHECK(bar.settings().rangeMin == -5.0);
    CHECK(min->value() == -5.0);

    // REQ-012-15: play and pause.
    auto* play = child<QToolButton>(bar, "play");
    play->setChecked(true);
    CHECK(bar.settings().playing);
    CHECK(play->text() == QStringLiteral("Pause"));

    // REQ-012-06: the automatic factor needs no value.
    auto* mode = child<QComboBox>(bar, "scaleMode");
    mode->setCurrentIndex(mode->findText(QStringLiteral("Auto")));
    CHECK(bar.settings().scaleMode == fem::app::ScaleMode::Automatic);
    CHECK_FALSE(child<QDoubleSpinBox>(bar, "userScale")->isEnabled());
}

// REQ-012-01, 09: shown or not, available or not, and the quantities of a
// buckling mode.
TEST_CASE("the options bar follows the result chosen", "[app][widgets][result]")
{
    ensureApplication();
    ResultDisplayBar bar;
    auto* shown = child<QCheckBox>(bar, "shown");
    CHECK_FALSE(shown->isEnabled());
    bar.setAvailable(true);
    CHECK(shown->isEnabled());
    std::optional<bool> requested;
    QObject::connect(&bar, &ResultDisplayBar::shownRequested,
                     [&requested](bool on) { requested = on; });
    shown->setChecked(true);
    CHECK(requested == std::optional<bool>(true));
    bar.setShownState(false);
    CHECK_FALSE(shown->isChecked());

    ResultDisplaySettings settings;
    settings.quantity = ResultQuantity::Mz;
    bar.setSettings(settings);
    // A buckling mode offers no forces: |u| shows, the choice is kept.
    bar.setQuantities({ResultQuantity::Ux, ResultQuantity::UMagnitude, ResultQuantity::Rz});
    auto* quantity = child<QComboBox>(bar, "quantity");
    CHECK(quantity->count() == 4); // with "None"
    CHECK(quantity->currentText() == QStringLiteral("|u|"));
    CHECK(bar.settings().quantity == ResultQuantity::Mz);
}

// REQ-013-01, 04, 05: the force diagram, its factor and its values; none in
// a buckling mode.
TEST_CASE("the diagram options of the result display", "[app][widgets][result][diagram]")
{
    ensureApplication();
    ResultDisplayBar bar;
    auto* diagram = child<QComboBox>(bar, "diagram");
    auto* mode = child<QComboBox>(bar, "diagramScaleMode");
    auto* user = child<QDoubleSpinBox>(bar, "diagramUserScale");
    auto* labels = child<QCheckBox>(bar, "diagramLabels");
    CHECK(diagram->count() == 7); // None, N, Vy, Vz, T, My, Mz
    CHECK(diagram->currentText() == QStringLiteral("None"));
    CHECK(diagram->isEnabled());
    CHECK_FALSE(mode->isEnabled());
    CHECK_FALSE(labels->isEnabled());
    CHECK(mode->count() == 2); // Auto, User

    std::optional<ResultDisplaySettings> emitted;
    QObject::connect(&bar, &ResultDisplayBar::settingsChanged,
                     [&emitted](const ResultDisplaySettings& s) { emitted = s; });
    diagram->setCurrentIndex(diagram->findText(QStringLiteral("My")));
    REQUIRE(emitted.has_value());
    CHECK(bar.settings().diagram == std::optional(ResultQuantity::My));
    CHECK(mode->isEnabled());
    CHECK(labels->isEnabled());
    CHECK_FALSE(user->isEnabled());

    mode->setCurrentIndex(mode->findText(QStringLiteral("User")));
    CHECK(bar.settings().diagramScaleMode == fem::app::ScaleMode::User);
    CHECK(user->isEnabled());
    user->setValue(0.25);
    emit user->editingFinished();
    CHECK(bar.settings().diagramUserScale == 0.25);
    labels->setChecked(false);
    CHECK_FALSE(bar.settings().diagramLabels);

    // Given settings show without a signal.
    emitted.reset();
    ResultDisplaySettings settings;
    settings.diagram = ResultQuantity::Vz;
    bar.setSettings(settings);
    CHECK_FALSE(emitted.has_value());
    CHECK(diagram->currentText() == QStringLiteral("Vz"));
    CHECK(labels->isChecked());

    // A buckling mode: no diagram to choose; the choice is kept.
    bar.setDiagramAvailable(false);
    CHECK_FALSE(diagram->isEnabled());
    CHECK_FALSE(mode->isEnabled());
    CHECK_FALSE(labels->isEnabled());
    CHECK(bar.settings().diagram == std::optional(ResultQuantity::Vz));
    bar.setDiagramAvailable(true);
    CHECK(diagram->isEnabled());

    // REQ-034-15: the instants have their own playback; the choice is kept.
    auto* play = child<QToolButton>(bar, "play");
    settings.playing = true;
    bar.setSettings(settings);
    bar.setSwingAvailable(false);
    CHECK_FALSE(play->isEnabled());
    CHECK(bar.settings().playing);
    bar.setSwingAvailable(true);
    CHECK(play->isEnabled());
}

// REQ-024-17, 18: the 2D quantities named by state, and the averaging,
// enabled for them only.
TEST_CASE("the averaging of the 2D quantities", "[app][widgets][result][plane]")
{
    ensureApplication();
    ResultDisplayBar bar;
    auto* quantity = child<QComboBox>(bar, "quantity");
    auto* averaging = child<QComboBox>(bar, "averaging");
    CHECK(averaging->count() == 2);
    bar.setQuantities({ResultQuantity::UMagnitude, ResultQuantity::Sxx, ResultQuantity::Szz}, true);
    CHECK(quantity->itemText(2) == QStringLiteral("σr"));
    CHECK(quantity->itemText(3) == QStringLiteral("σθ"));
    CHECK_FALSE(averaging->isEnabled()); // |u|

    std::optional<ResultDisplaySettings> emitted;
    QObject::connect(&bar, &ResultDisplayBar::settingsChanged,
                     [&emitted](const ResultDisplaySettings& s) { emitted = s; });
    quantity->setCurrentIndex(2);
    CHECK(averaging->isEnabled());
    averaging->setCurrentIndex(1);
    REQUIRE(emitted.has_value());
    // NOLINTBEGIN(bugprone-unchecked-optional-access): required just above.
    CHECK(emitted->quantity == ResultQuantity::Sxx);
    CHECK(emitted->averaging == fem::core::Averaging::Element);
    // NOLINTEND(bugprone-unchecked-optional-access)
}

// REQ-025-23: the cut plane, by axis, by dragging or by value, and flipped;
// enabled for results with 3D elements only.
TEST_CASE("the cut plane of the 3D results", "[app][widgets][result][solid]")
{
    ensureApplication();
    ResultDisplayBar bar;
    auto* axis = child<QComboBox>(bar, "cutAxis");
    auto* slider = child<QSlider>(bar, "cutSlider");
    auto* value = child<QDoubleSpinBox>(bar, "cutValue");
    auto* flip = child<QToolButton>(bar, "cutFlip");
    CHECK(axis->count() == 7);
    bar.setCutRange(false, 0.0, 1.0);
    CHECK_FALSE(axis->isEnabled());
    CHECK_FALSE(slider->isEnabled());

    ResultDisplaySettings settings;
    settings.cutAxis = fem::app::CutAxis::Z;
    settings.cutPosition = 0.25;
    bar.setSettings(settings);
    bar.setCutRange(true, -2.0, 6.0);
    CHECK(axis->isEnabled());
    CHECK(slider->isEnabled());
    CHECK(value->isEnabled());
    CHECK(flip->isEnabled());
    CHECK(slider->value() == 250);
    CHECK(value->value() == 0.0); // -2 + 0.25 * 8

    std::optional<ResultDisplaySettings> emitted;
    QObject::connect(&bar, &ResultDisplayBar::settingsChanged,
                     [&emitted](const ResultDisplaySettings& s) { emitted = s; });
    slider->setValue(500); // dragged
    REQUIRE(emitted.has_value());
    CHECK(emitted.value_or(ResultDisplaySettings{}).cutPosition == 0.5);
    CHECK(value->value() == 2.0);

    emitted.reset();
    value->setValue(4.0); // by value
    Q_EMIT value->editingFinished();
    REQUIRE(emitted.has_value());
    CHECK(emitted.value_or(ResultDisplaySettings{}).cutPosition == 0.75);

    flip->setChecked(true);
    CHECK(bar.settings().cutFlipped);
    CHECK(bar.settings().cutAxis == fem::app::CutAxis::Z);

    axis->setCurrentIndex(axis->findData(static_cast<int>(fem::app::CutAxis::Off)));
    CHECK(bar.settings().cutAxis == fem::app::CutAxis::Off);
    CHECK(axis->isEnabled());
    CHECK_FALSE(slider->isEnabled());
    CHECK_FALSE(flip->isEnabled());
}

TEST_CASE("REQ-035-10: the side of the shells", "[app][widgets][result][shell]")
{
    ensureApplication();
    ResultDisplayBar bar;
    auto* quantity = child<QComboBox>(bar, "quantity");
    auto* side = child<QComboBox>(bar, "shellSide");
    CHECK(side->count() == 3);
    CHECK(side->itemText(0) == QStringLiteral("Top"));
    CHECK(side->isHidden()); // no shells
    bar.setQuantities({ResultQuantity::UMagnitude, ResultQuantity::Sxx, ResultQuantity::Mxx});
    bar.setSidesAvailable(true);
    CHECK_FALSE(side->isHidden());
    CHECK_FALSE(side->isEnabled()); // |u|
    quantity->setCurrentIndex(quantity->findData(static_cast<int>(ResultQuantity::Mxx)));
    CHECK(quantity->currentText() == QStringLiteral("Mx (shell)"));
    CHECK_FALSE(side->isEnabled()); // the same at every side
    quantity->setCurrentIndex(quantity->findData(static_cast<int>(ResultQuantity::Sxx)));
    CHECK(side->isEnabled());

    std::optional<ResultDisplaySettings> emitted;
    QObject::connect(&bar, &ResultDisplayBar::settingsChanged,
                     [&emitted](const ResultDisplaySettings& s) { emitted = s; });
    side->setCurrentIndex(2);
    REQUIRE(emitted.has_value());
    CHECK(emitted.value_or(ResultDisplaySettings{}).side == fem::core::ShellSide::Bottom);
    // The settings of a project.
    ResultDisplaySettings settings;
    settings.side = fem::core::ShellSide::Middle;
    bar.setSettings(settings);
    CHECK(side->currentIndex() == 1);
    bar.setSidesAvailable(false);
    CHECK(side->isHidden());
    CHECK(bar.settings().side == fem::core::ShellSide::Middle); // kept
}
