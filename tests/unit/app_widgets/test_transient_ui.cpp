// Feature 034: the transient analysis in the window: its options, the
// functions of time and the runs (T03).

#include "analysis_job.hpp"
#include "analysis_settings_dialog.hpp"
#include "main_window.hpp"
#include "model_controller.hpp"
#include "property_panel.hpp"
#include "time_function_editor.hpp"
#include "widgets_application.hpp"

#include <fem/core/time_function.hpp>
#include <fem/core/transient_analysis.hpp>
#include <fem/setup/document.hpp>
#include <fem/setup/units.hpp>

#include <QAction>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QEventLoop>
#include <QFile>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QPixmap>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSpinBox>
#include <QTimer>
#include <QUndoStack>

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace {

namespace s = fem::setup;
namespace c = fem::core;
using fem::app::AnalysisJob;
using fem::app::AnalysisSettingsDialog;
using fem::app::MainWindow;
using fem::app::ModelController;
using fem::app::TimeFunctionEditor;
using Kind = c::TimeFunction::Kind;

// With FEMAPP_TEST_SHOTS set to a folder, the widget as a picture there.
void shoot(QWidget& widget, const char* name)
{
    const QString folder = qEnvironmentVariable("FEMAPP_TEST_SHOTS");
    if (!folder.isEmpty()) {
        CHECK(widget.grab().save(QDir(folder).filePath(QString::fromLatin1(name))));
    }
}

bool showsText(const QWidget& parent, const QString& text)
{
    for (const QLabel* label : parent.findChildren<QLabel*>()) {
        if (label->text() == text) {
            return true;
        }
    }
    return false;
}

// The editor (or the editors) of the row with this label.
QWidget* rowOf(const QWidget& parent, const char* label)
{
    for (const QFormLayout* form : parent.findChildren<QFormLayout*>()) {
        for (int row = 0; row < form->rowCount(); ++row) {
            const QLayoutItem* name = form->itemAt(row, QFormLayout::LabelRole);
            const auto* text = name != nullptr ? qobject_cast<QLabel*>(name->widget()) : nullptr;
            if (text != nullptr && text->text() == QString::fromUtf8(label)) {
                return form->itemAt(row, QFormLayout::FieldRole)->widget();
            }
        }
    }
    throw std::logic_error(std::string("no row ") + label);
}

template <typename T>
T* rowAs(const QWidget& parent, const char* label)
{
    if (auto* found = qobject_cast<T*>(rowOf(parent, label))) {
        return found;
    }
    throw std::logic_error(std::string("another widget in ") + label);
}

void type(const QWidget& dialog, const char* label, const char* text)
{
    rowAs<QLineEdit>(dialog, label)->setText(QString::fromLatin1(text));
}

bool canAccept(const QWidget& dialog)
{
    return dialog.findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok)->isEnabled();
}

s::AnalysisSettings transientSettings()
{
    s::AnalysisSettings settings;
    settings.type = s::AnalysisType::Transient;
    return settings;
}

// Answers the next dialog that is shown.
void answer(std::function<void(QDialog&)> how)
{
    QTimer::singleShot(0, qApp, [how = std::move(how)] {
        if (auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget())) {
            how(*dialog);
            return;
        }
        FAIL_CHECK("no dialog");
    });
}

struct Window
{
    std::unique_ptr<MainWindow> window;
    ModelController* model = nullptr;

    Window()
    {
        fem::app::test::ensureWidgetsApplication();
        qputenv("FEM_RHI_BACKEND", "null");
        window = std::make_unique<MainWindow>();
        window->setQuietMessages(true);
        model = window->findChild<ModelController*>();
        REQUIRE(model != nullptr);
    }
};

s::ItemId addCase(ModelController& model, const char* name)
{
    const std::optional<s::ItemId> id =
        model.add(s::LoadCase{.id = {}, .name = name, .standard = {}, .category = {}},
                  QStringLiteral("case"));
    if (!id) {
        throw std::logic_error("no case");
    }
    return *id;
}

const s::LoadCase& caseOf(const ModelController& model, s::ItemId id)
{
    const s::Item* item = model.document().find(id);
    if (item == nullptr) {
        throw std::logic_error("no such case");
    }
    return std::get<s::LoadCase>(*item);
}

int caseCount(const ModelController& model)
{
    int count = 0;
    for (const s::Item& item : model.document().items()) {
        count += std::holds_alternative<s::LoadCase>(item) ? 1 : 0;
    }
    return count;
}

// Triggers an action of the Analysis menu: how many cases ran, whatever came
// out of them.
int runFrom(const Window& w, const QString& text)
{
    auto* job = w.window->findChild<AnalysisJob*>();
    REQUIRE(job != nullptr);
    QAction* action = nullptr;
    for (const QMenu* menu : w.window->findChildren<QMenu*>()) {
        if (menu->title() == QStringLiteral("&Analysis")) {
            for (QAction* each : menu->actions()) {
                action = each->text() == text ? each : action;
            }
        }
    }
    REQUIRE(action != nullptr);
    int outcomes = 0;
    QEventLoop loop;
    QObject::connect(job, &AnalysisJob::caseFinished, &loop, [&] { ++outcomes; });
    QObject::connect(job, &AnalysisJob::finished, &loop, &QEventLoop::quit);
    QTimer::singleShot(60000, &loop, &QEventLoop::quit);
    action->trigger();
    if (job->isRunning()) {
        loop.exec();
    }
    return outcomes;
}

} // namespace

TEST_CASE("REQ-034-14: the options of the transient analysis", "[transient][transient_ui]")
{
    fem::app::test::ensureWidgetsApplication();
    s::AnalysisSettings start = transientSettings();
    start.mass = s::MassChoice::Lumped;
    start.transient = {.method = s::IntegrationChoice::Modal,
                       .duration = 2.5,
                       .step = 0.1 + 0.2,
                       .outputEvery = 5,
                       .initial = s::InitialChoice::Equilibrium,
                       .newmarkBeta = 0.3025,
                       .newmarkGamma = 0.6,
                       .modes = 12,
                       .damping = s::DampingChoice::ModalRatio,
                       .alpha = 0.1,
                       .beta = 1e-7,
                       .frequency1 = 1.5,
                       .ratio1 = 0.02,
                       .frequency2 = 7.5,
                       .ratio2 = 0.03,
                       .ratio = 0.07,
                       .groundMotion = true,
                       .groundAcceleration = Eigen::Vector3d(1.0 / 3.0, 0.0, -9.80665),
                       .groundFunction = {.kind = Kind::Table, .points = {{0.0, 0.0}, {1.0, 1.0}}}};
    // Every option comes back, in any units.
    for (const s::UnitSystem units : s::kUnitSystems) {
        const AnalysisSettingsDialog dialog(start, nullptr, units);
        CHECK(dialog.settings() == start);
        CHECK(dialog.problem().isEmpty());
        CHECK(canAccept(dialog));
    }
    // The acceleration in the units of the document.
    const AnalysisSettingsDialog dialog(start, nullptr, s::UnitSystem::NewtonMillimetre);
    const auto lines = rowOf(dialog, "Acceleration (x, y, z):")->findChildren<QLineEdit*>();
    REQUIRE(lines.size() == 3);
    CHECK(lines[2]->text() == QStringLiteral("-9806.65"));
    CHECK(showsText(dialog, QString::fromUtf8("mm/s²")));
    lines[1]->setText(QStringLiteral("500"));
    CHECK(std::abs(dialog.settings().transient.groundAcceleration.y() - 0.5) < 1e-12);
    CHECK(dialog.settings().transient.groundAcceleration.x() == 1.0 / 3.0);
}

TEST_CASE("REQ-034-14: only the options that count are shown", "[transient][transient_ui]")
{
    fem::app::test::ensureWidgetsApplication();
    AnalysisSettingsDialog dialog({});
    dialog.show();
    auto* analysis = rowAs<QComboBox>(dialog, "&Analysis:");
    const int linear = dialog.height();
    CHECK_FALSE(rowOf(dialog, "Met&hod:")->isVisible());
    CHECK_FALSE(rowOf(dialog, "&Tolerance (second order):")->isVisible());
    CHECK_FALSE(rowOf(dialog, "Mass (mo&dal):")->isVisible());
    shoot(dialog, "t34b_dialog_linear.png");

    analysis->setCurrentIndex(analysis->findText(QStringLiteral("Transient")));
    CHECK(dialog.settings().type == s::AnalysisType::Transient);
    CHECK(rowOf(dialog, "&Mass:")->isVisible());
    CHECK(rowOf(dialog, "Newmark β:")->isVisible());
    CHECK_FALSE(rowOf(dialog, "Modes used:")->isVisible());
    CHECK_FALSE(rowOf(dialog, "Damping ratio:")->isVisible());
    CHECK_FALSE(rowOf(dialog, "Acceleration (x, y, z):")->isVisible());
    const int transient = dialog.height();
    CHECK(transient > linear);
    CHECK(showsText(dialog, QStringLiteral("100 steps, 101 instants kept.")));
    rowAs<QSpinBox>(dialog, "&Keep an instant every (steps):")->setValue(30);
    CHECK(showsText(dialog, QStringLiteral("100 steps, 5 instants kept.")));
    shoot(dialog, "t34b_dialog_transient.png");

    // The most rows: still for a screen of 768 pixels, with its bars.
    rowAs<QComboBox>(dialog, "Dampin&g:")->setCurrentIndex(2);
    rowAs<QCheckBox>(dialog, "Ground motion:")->setChecked(true);
    CHECK(rowOf(dialog, "First frequency:")->isVisible());
    CHECK(dialog.height() > transient);
    CHECK(dialog.height() <= 700);
    CHECK(dialog.height() >= dialog.minimumSizeHint().height());
    shoot(dialog, "t34b_dialog_full.png");
    rowOf(dialog, "Acceleration (x, y, z):")->findChild<QLineEdit*>()->setText(QStringLiteral("2"));
    shoot(dialog, "t34b_dialog_valid.png");
    CHECK(canAccept(dialog));

    auto* method = rowAs<QComboBox>(dialog, "Met&hod:");
    method->setCurrentIndex(1);
    CHECK(rowOf(dialog, "Modes used:")->isVisible());
    CHECK_FALSE(rowOf(dialog, "Newmark β:")->isVisible());

    // The size follows back.
    analysis->setCurrentIndex(0);
    CHECK(dialog.height() == linear);
}

TEST_CASE("REQ-034-11: options that are not valid are refused with the reason",
          "[transient][transient_ui]")
{
    fem::app::test::ensureWidgetsApplication();
    const AnalysisSettingsDialog dialog(transientSettings());
    REQUIRE(canAccept(dialog));
    const auto refused = [&](const char* word) {
        INFO(dialog.problem().toStdString());
        CHECK_FALSE(canAccept(dialog));
        CHECK(dialog.problem().contains(QString::fromUtf8(word)));
        CHECK(showsText(dialog, dialog.problem()));
        // What cannot be accepted does not come out.
        const s::TransientSettings t = dialog.settings().transient;
        CHECK(t.step > 0.0);
        CHECK(t.duration >= t.step);
        CHECK(2.0 * t.newmarkBeta >= t.newmarkGamma);
    };
    for (const char* step : {"0", "-1", "", "0,01", "nan"}) {
        type(dialog, "Time ste&p (s):", step);
        refused("step");
    }
    type(dialog, "Time ste&p (s):", "2");
    refused("duration");
    type(dialog, "Time ste&p (s):", "1e-7");
    refused("1000000");
    // As many steps as the core takes, rounding apart.
    type(dialog, "Time ste&p (s):", "1e-6");
    CHECK(canAccept(dialog));
    CHECK(showsText(dialog, QStringLiteral("1000000 steps, 1000001 instants kept.")));
    type(dialog, "Time ste&p (s):", "1");
    CHECK(canAccept(dialog));
    type(dialog, "Time ste&p (s):", "0.01");

    type(dialog, "Newmark β:", "0.2");
    refused("Newmark");
    type(dialog, "Newmark β:", "0.25");
    type(dialog, "Newmark γ:", "0.4");
    refused("Newmark");
    // Hidden by the other method, they do not count.
    auto* method = rowAs<QComboBox>(dialog, "Met&hod:");
    method->setCurrentIndex(1);
    CHECK(canAccept(dialog));
    CHECK(dialog.settings().transient.newmarkGamma == 0.5);

    auto* damping = rowAs<QComboBox>(dialog, "Dampin&g:");
    damping->setCurrentIndex(static_cast<int>(s::DampingChoice::ModalRatio));
    CHECK(canAccept(dialog));
    type(dialog, "Damping ratio:", "5");
    refused("ratio");
    type(dialog, "Damping ratio:", "0.05");
    method->setCurrentIndex(0);
    type(dialog, "Newmark γ:", "0.5");
    refused("modal superposition");
    damping->setCurrentIndex(static_cast<int>(s::DampingChoice::Coefficients));
    CHECK(canAccept(dialog));
    type(dialog, "α, times the mass (1/s):", "-1");
    refused("α");
    damping->setCurrentIndex(static_cast<int>(s::DampingChoice::TwoRatios));
    CHECK(canAccept(dialog));
    // 0.05 at 1 and 10 Hz: z = alpha / (2 w) + beta w / 2.
    CHECK(showsText(dialog, QString::fromUtf8("100 steps, 101 instants kept. Damping: α = 0.5712 "
                                              "1/s, β = 0.001447 s.")));
    const auto first = rowOf(dialog, "First frequency:")->findChildren<QLineEdit*>();
    REQUIRE(first.size() == 2);
    first[0]->setText(QStringLiteral("10"));
    refused("frequencies");
    first[0]->setText(QStringLiteral("1"));
    first[1]->setText(QStringLiteral("0.9"));
    refused("negative");
    first[1]->setText(QStringLiteral("0.05"));
    CHECK(canAccept(dialog));

    rowAs<QCheckBox>(dialog, "Ground motion:")->setChecked(true);
    refused("zero");
    const auto lines = rowOf(dialog, "Acceleration (x, y, z):")->findChildren<QLineEdit*>();
    lines[0]->setText(QStringLiteral("x"));
    refused("numbers");
    lines[0]->setText(QStringLiteral("3"));
    CHECK(canAccept(dialog));
    CHECK(dialog.settings().transient.groundAcceleration == Eigen::Vector3d(3.0, 0.0, 0.0));

    // Another analysis: none of it counts.
    type(dialog, "Time ste&p (s):", "0");
    CHECK_FALSE(canAccept(dialog));
    rowAs<QComboBox>(dialog, "&Analysis:")->setCurrentIndex(0);
    CHECK(canAccept(dialog));
    CHECK(dialog.settings().transient.step == 0.01);
}

TEST_CASE("REQ-034-17: what a project refuses is never stored, even in hidden options",
          "[transient][transient_ui]")
{
    fem::app::test::ensureWidgetsApplication();
    // The limits of the project reader.
    const auto readable = [](const s::TransientSettings& t) {
        const auto ratio = [](double value) { return value >= 0.0 && value < 1.0; };
        CHECK((std::isfinite(t.step) && t.step > 0.0));
        CHECK((std::isfinite(t.duration) && t.duration > 0.0));
        CHECK(t.duration / t.step <= static_cast<double>(c::kMaxTimeSteps) * (1.0 + 1e-9));
        CHECK(t.outputEvery >= 1);
        CHECK((t.modes >= 1 && t.modes <= 200));
        CHECK((ratio(t.ratio1) && ratio(t.ratio2) && ratio(t.ratio)));
        for (const double value :
             {t.newmarkBeta, t.newmarkGamma, t.alpha, t.beta, t.frequency1, t.frequency2}) {
            CHECK(std::isfinite(value));
        }
        CHECK(t.groundAcceleration.allFinite());
        CHECK(c::checkTimeFunction(t.groundFunction).empty());
    };
    for (const char* bad : {"0", "-1", "1e-9", "1e300", "1e999", "inf", "nan", "", "x", "5"}) {
        const AnalysisSettingsDialog dialog(transientSettings());
        // Every number, those of the hidden rows too.
        for (const char* label :
             {"D&uration (s):", "Time ste&p (s):", "Newmark β:", "Newmark γ:",
              "α, times the mass (1/s):", "β, times the stiffness (s):", "Damping ratio:"}) {
            INFO(bad << " in " << label);
            const AnalysisSettingsDialog alone(transientSettings());
            type(alone, label, bad);
            // Hidden by another analysis, which can be accepted.
            rowAs<QComboBox>(alone, "&Analysis:")->setCurrentIndex(0);
            CHECK(canAccept(alone));
            readable(alone.settings().transient);
            type(dialog, label, bad);
        }
        for (const char* label :
             {"First frequency:", "Second frequency:", "Acceleration (x, y, z):"}) {
            for (QLineEdit* line : rowOf(dialog, label)->findChildren<QLineEdit*>()) {
                line->setText(QString::fromLatin1(bad));
            }
        }
        readable(dialog.settings().transient);
        rowAs<QComboBox>(dialog, "&Analysis:")->setCurrentIndex(0);
        CHECK(canAccept(dialog));
        readable(dialog.settings().transient);
    }
    // A function that is not valid, of a base that does not move.
    s::AnalysisSettings start = transientSettings();
    start.transient.groundFunction.kind = Kind::Table;
    readable(AnalysisSettingsDialog(start).settings().transient);
    // The dialog of a function gives none that is not valid, however closed.
    answer([](QDialog& shown) {
        rowAs<QComboBox>(shown, "&Function:")->setCurrentIndex(static_cast<int>(Kind::Ramp));
        type(shown, "&Duration (s):", "0");
        CHECK_FALSE(canAccept(shown));
        shown.accept();
    });
    CHECK_FALSE(
        fem::app::chooseTimeFunction(nullptr, QStringLiteral("t"), c::TimeFunction{}).has_value());
}

TEST_CASE("REQ-034-06: the function of the ground motion", "[transient][transient_ui]")
{
    fem::app::test::ensureWidgetsApplication();
    s::AnalysisSettings start = transientSettings();
    start.transient.groundMotion = true;
    start.transient.groundAcceleration = Eigen::Vector3d(1.0, 0.0, 0.0);
    const AnalysisSettingsDialog dialog(start);
    auto* button = rowAs<QPushButton>(dialog, "Times the function:");
    CHECK(button->text() == QStringLiteral("Constant"));
    answer([](QDialog& shown) {
        rowAs<QComboBox>(shown, "&Function:")->setCurrentIndex(static_cast<int>(Kind::Table));
        CHECK_FALSE(canAccept(shown)); // no points yet
        shown.findChild<QPlainTextEdit*>()->setPlainText(QStringLiteral("0;0\n0,5;1\n1;-0,25"));
        CHECK(canAccept(shown));
        shown.accept();
    });
    button->click();
    CHECK(button->text() == QStringLiteral("Table of 3 points"));
    CHECK(dialog.settings().transient.groundFunction ==
          c::TimeFunction{.kind = Kind::Table, .points = {{0.0, 0.0}, {0.5, 1.0}, {1.0, -0.25}}});
    // Cancelled: as it was.
    answer([](QDialog& shown) {
        rowAs<QComboBox>(shown, "&Function:")->setCurrentIndex(0);
        shown.reject();
    });
    button->click();
    CHECK(button->text() == QStringLiteral("Table of 3 points"));
}

TEST_CASE("REQ-034-05, 14: the editor of a function of time", "[transient][transient_ui]")
{
    fem::app::test::ensureWidgetsApplication();
    TimeFunctionEditor editor(c::TimeFunction{});
    editor.resize(420, 440);
    editor.show();
    auto* kind = rowAs<QComboBox>(editor, "&Function:");
    auto* table = editor.findChild<QPlainTextEdit*>();
    REQUIRE(kind->count() == 8);
    CHECK(editor.function() == c::TimeFunction{});
    CHECK_FALSE(table->isVisible());
    int changes = 0;
    QObject::connect(&editor, &TimeFunctionEditor::changed, [&] { ++changes; });

    kind->setCurrentIndex(static_cast<int>(Kind::Triangle));
    CHECK(changes == 1);
    CHECK(rowOf(editor, "&Duration (s):")->isVisible());
    CHECK_FALSE(rowOf(editor, "F&requency (Hz):")->isVisible());
    type(editor, "&Start (s):", "0.2");
    type(editor, "&Duration (s):", "0.4");
    CHECK(editor.function() ==
          c::TimeFunction{.kind = Kind::Triangle, .start = 0.2, .duration = 0.4});
    shoot(editor, "t34b_editor_triangle.png");
    type(editor, "&Duration (s):", "0");
    CHECK(editor.problem() == QStringLiteral("The duration must be above zero."));
    type(editor, "&Duration (s):", "0,4");
    CHECK(editor.problem().startsWith(QStringLiteral("Duration:")));
    CHECK(editor.findChild<fem::app::TimeFunctionPreview*>()->curve().empty());

    // Another kind does not keep the parameters it does not use.
    kind->setCurrentIndex(static_cast<int>(Kind::Harmonic));
    type(editor, "F&requency (Hz):", "2");
    type(editor, "&Phase (rad):", "0.5");
    CHECK(editor.function() ==
          c::TimeFunction{.kind = Kind::Harmonic, .start = 0.2, .frequency = 2.0, .phase = 0.5});
    CHECK(TimeFunctionEditor(editor.function()).function() == editor.function());
    shoot(editor, "t34b_editor_harmonic.png");

    kind->setCurrentIndex(static_cast<int>(Kind::Table));
    CHECK(table->isVisible());
    CHECK(editor.problem() == QStringLiteral("The table has no points."));
    table->setPlainText(QStringLiteral("Time\tValue\n0\t0\n0.1\t1\n0.1\t-0.5\n0.4\toops"));
    CHECK(editor.problem() == QStringLiteral("Line 5: \"oops\" is not a number."));
    shoot(editor, "t34b_editor_error.png");
    table->setPlainText(QStringLiteral("Time\tValue\n0\t0\n0.1\t1\n0.1\t-0.5\n0.4\t0.8\n1\t0.2"));
    CHECK(editor.problem().isEmpty());
    REQUIRE(editor.function().points.size() == 5);
    CHECK(editor.function().points[2] == c::TimeFunction::Point{0.1, -0.5});
    shoot(editor, "t34b_editor_table.png");
    // The points of a table come back exactly.
    CHECK(TimeFunctionEditor(editor.function()).function() == editor.function());
}

TEST_CASE("REQ-034-14: the function of time of a load case, with undo", "[transient][transient_ui]")
{
    const Window w;
    const s::ItemId id = addCase(*w.model, "gust");
    fem::app::PropertyPanel panel(w.model);
    panel.showItem(id);
    const auto openFunction = [&panel] {
        // The last one: the body before it goes away later.
        QPushButton* button = nullptr;
        for (QPushButton* each : panel.findChildren<QPushButton*>()) {
            button = each->text() == QStringLiteral("Function of Time...") ? each : button;
        }
        REQUIRE(button != nullptr);
        button->click();
    };
    CHECK(showsText(panel, QStringLiteral("Constant")));
    const int steps = w.model->undoStack()->index();
    // Accepted as it is: nothing to undo.
    answer([](QDialog& shown) {
        CHECK(shown.windowTitle() == QStringLiteral("Function of Time - gust"));
        shown.accept();
    });
    openFunction();
    CHECK(w.model->undoStack()->index() == steps);

    const c::TimeFunction step{.kind = Kind::Step, .start = 0.25};
    answer([](QDialog& shown) {
        rowAs<QComboBox>(shown, "&Function:")->setCurrentIndex(static_cast<int>(Kind::Step));
        type(shown, "&Start (s):", "0.25");
        shoot(shown, "t34b_function_dialog.png");
        shown.accept();
    });
    openFunction();
    CHECK(caseOf(*w.model, id).time == step);
    CHECK(w.model->undoStack()->index() == steps + 1);
    CHECK(showsText(panel, QStringLiteral("Step at 0.25 s")));
    w.model->undoStack()->undo();
    CHECK(caseOf(*w.model, id).time == c::TimeFunction{});
    w.model->undoStack()->redo();
    CHECK(caseOf(*w.model, id).time == step);

    // The other fields of the panel keep it.
    for (QLineEdit* line : panel.findChildren<QLineEdit*>()) {
        if (line->text() == QStringLiteral("gust")) {
            line->setText(QStringLiteral("wind"));
            emit line->editingFinished();
        }
    }
    CHECK(caseOf(*w.model, id).name == "wind");
    CHECK(caseOf(*w.model, id).time == step);
    panel.resize(300, 260);
    panel.show();
    QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    shoot(panel, "t34b_panel.png");
}

TEST_CASE("REQ-034-06, 13: the cases a transient analysis runs", "[transient][transient_ui]")
{
    const Window w;
    s::AnalysisSettings settings = transientSettings();
    w.model->setAnalysis(settings);
    SECTION("without a load case nor a motion of the base: nothing")
    {
        CHECK(runFrom(w, QStringLiteral("&Run analysis")) == 0);
        CHECK(runFrom(w, QStringLiteral("Run &all")) == 0);
        CHECK(caseCount(*w.model) == 0);
    }
    SECTION("a moving base: an empty case is made, once")
    {
        settings.transient.groundMotion = true;
        settings.transient.groundAcceleration = Eigen::Vector3d(1.0, 0.0, 0.0);
        w.model->setAnalysis(settings);
        CHECK(runFrom(w, QStringLiteral("Run &all")) == 1);
        CHECK(caseCount(*w.model) == 1);
        CHECK(runFrom(w, QStringLiteral("&Run analysis")) == 1);
        CHECK(caseCount(*w.model) == 1);
    }
    SECTION("every case, as the static ones")
    {
        addCase(*w.model, "first");
        addCase(*w.model, "second");
        CHECK(runFrom(w, QStringLiteral("Run &all")) == 2);
        CHECK(runFrom(w, QStringLiteral("&Run analysis")) == 1);
        settings.transient.groundMotion = true;
        w.model->setAnalysis(settings);
        CHECK(runFrom(w, QStringLiteral("Run &all")) == 2);
        CHECK(caseCount(*w.model) == 2);
    }
}

TEST_CASE("REQ-034-19: the texts of the transient analysis are translated",
          "[transient][transient_ui][i18n]")
{
    QFile file(QStringLiteral(FEMAPP_SOURCE_DIR "/src/app/i18n/femapp_pt_BR.ts"));
    REQUIRE(file.open(QIODevice::ReadOnly));
    const QString ts = QString::fromUtf8(file.readAll());
    const std::vector<std::pair<const char*, std::vector<const char*>>> expected{
        {"fem::app::AnalysisSettingsDialog",
         {"Transient", "Met&amp;hod:", "Modal superposition", "Ground Motion",
          "%1 steps, %2 instants kept.",
          "Newmark needs 2β ≥ γ ≥ 1/2 to be stable with any time step."}},
        {"fem::app::TimeFunctionEditor",
         {"&amp;Function:", "The loads, or the motion of the base, times this value."}},
        {"TimeFunctionText",
         {"Constant", "Half-sine pulse", "Table", "Line %1: &quot;%2&quot; is not a number."}},
        {"fem::app::MainWindow", {"Function of time..."}},
        {"fem::app::PropertyPanel", {"Function of Time..."}},
        {"fem::app::FieldText", {"Function of time"}},
        {"ModelDialogs", {"Function of Time - %1", "edit the function of time"}},
        {"AnalysisText",
         {"transient", "step %1 (%2%)", "Method: direct integration (Newmark)",
          "Largest displacement: %1 %2 at the node %3 in %4, at %5 s"}},
    };
    for (const auto& [context, sources] : expected) {
        INFO(context);
        const qsizetype start = ts.indexOf(QStringLiteral("<name>%1</name>").arg(context));
        REQUIRE(start >= 0);
        const QString body = ts.mid(start, ts.indexOf(QStringLiteral("</context>"), start) - start);
        for (const char* source : sources) {
            INFO(source);
            CHECK(body.contains(QStringLiteral("<source>") + QString::fromUtf8(source) +
                                QStringLiteral("</source>")));
        }
        CHECK_FALSE(body.contains(QStringLiteral("type=\"unfinished\"")));
    }
}
