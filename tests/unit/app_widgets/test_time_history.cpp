// Feature 034 (T05): the instants of a transient result in the window: the
// choice of the instant, the playback, and the Time History dock.

#include "frame_document.hpp"
#include "instant_bar.hpp"
#include "main_window.hpp"
#include "model_controller.hpp"
#include "project_session.hpp"
#include "result_display_settings.hpp"
#include "result_view.hpp"
#include "results_model.hpp"
#include "results_panel.hpp"
#include "time_history.hpp"
#include "time_history_panel.hpp"
#include "time_plot.hpp"
#include "transient_results.hpp"
#include "widgets_application.hpp"

#include <fem/render/mesh_scene.hpp>
#include <fem/setup/editing.hpp>

#include <QComboBox>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QFile>
#include <QLabel>
#include <QLineEdit>
#include <QMouseEvent>
#include <QSlider>
#include <QSpinBox>
#include <QTableView>
#include <QTemporaryDir>
#include <QTimer>
#include <QToolButton>
#include <QUndoStack>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

namespace {

namespace s = fem::setup;
namespace c = fem::core;
using fem::app::HistoryComponent;
using fem::app::HistoryQuantity;
using fem::app::InstantBar;
using fem::app::TimeHistoryPanel;
using fem::app::TimePlot;

// Runs the event loop until `done`, or a minute.
bool waitUntil(const std::function<bool()>& done)
{
    QElapsedTimer clock;
    clock.start();
    while (!done() && clock.elapsed() < 60000) {
        QEventLoop loop;
        QTimer::singleShot(2, &loop, &QEventLoop::quit);
        loop.exec();
    }
    return done();
}

void click(QWidget& widget, const QPointF& at)
{
    QMouseEvent press(QEvent::MouseButtonPress, at, widget.mapToGlobal(at), Qt::LeftButton,
                      Qt::LeftButton, Qt::NoModifier);
    QCoreApplication::sendEvent(&widget, &press);
    QMouseEvent release(QEvent::MouseButtonRelease, at, widget.mapToGlobal(at), Qt::LeftButton,
                        Qt::NoButton, Qt::NoModifier);
    QCoreApplication::sendEvent(&widget, &release);
}

template <typename T>
T* child(const QWidget& parent, const char* name)
{
    T* found = parent.findChild<T*>(QString::fromUtf8(name));
    REQUIRE(found != nullptr);
    return found;
}

// The frame of 010 in the main window, with its lateral case.
struct Window
{
    std::unique_ptr<fem::app::MainWindow> window;
    fem::app::ModelController* model = nullptr;
    fem::app::ResultsPanel* results = nullptr;
    fem::app::ResultView* view = nullptr;
    fem::setup::test::Frame frame;
    s::ItemId item{};

    Window()
    {
        fem::app::test::ensureWidgetsApplication();
        qputenv("FEM_RHI_BACKEND", "null");
        window = std::make_unique<fem::app::MainWindow>();
        window->setQuietMessages(true);
        model = window->findChild<fem::app::ModelController*>();
        results = window->findChild<fem::app::ResultsPanel*>();
        view = window->findChild<fem::app::ResultView*>();
        REQUIRE(model != nullptr);
        REQUIRE(results != nullptr);
        REQUIRE(view != nullptr);
        fem::setup::test::drawFrame(frame);
        fem::setup::test::Setup setup;
        fem::setup::test::prepare(setup, frame);
        s::DocumentEdit edit;
        for (const s::Item& each : setup.document.items()) {
            edit.added.push_back(each);
        }
        item = setup.loadCase;
        model->push(std::move(edit), QStringLiteral("frame"));
        auto meshed = fem::mesher::meshLines(frame.drawing);
        REQUIRE(meshed.has_value());
        model->meshGenerated(
            fem::render::buildMeshScene(std::make_shared<const c::Mesh>(std::move(meshed->mesh))),
            std::make_shared<const fem::mesher::LineMeshMap>(std::move(meshed->map)),
            frame.drawing.revision());
    }

    // The result of the load times each factor, 0.1 s apart, chosen.
    void give(const std::vector<double>& factors, bool transient = true, bool ground = false)
    {
        s::CaseOutcome outcome;
        outcome.result = fem::setup::test::transientOf(model->document(), frame.drawing,
                                                       model->mesh(), item, factors);
        outcome.result->state = model->state();
        auto& data = std::get<c::TransientResult>(outcome.result->data);
        data.groundMotion = ground;
        if (!transient) {
            const c::StaticResult state = data.frames.back().state;
            outcome.result->settings.type = s::AnalysisType::Linear;
            outcome.result->data = state;
        }
        model->caseFinished(outcome);
        results->showItem(item);
    }
    [[nodiscard]] const c::TransientResult& result() const
    {
        const s::AnalysisResult* found = model->results().find(item);
        REQUIRE(found != nullptr);
        return fem::setup::test::transientIn(*found);
    }
};

const std::vector<double> kFactors{0.0, 1.0, -2.0, 0.5, 1.5, -0.25};

} // namespace

TEST_CASE("REQ-034-16: round ticks", "[time_history]")
{
    using fem::app::roundTicks;
    CHECK(roundTicks(0.0, 1.0, 5).size() == 6);
    const std::vector<double> small = roundTicks(-0.0031, 0.0104, 5);
    CHECK(small.front() <= -0.0031);
    CHECK(small.back() >= 0.0104);
    CHECK(std::abs(small[1] - small[0] - 0.005) < 1e-15);
    CHECK(std::ranges::count(small, 0.0) == 1);
    // One value, none, or a tiny variation of a large one.
    CHECK(roundTicks(0.0, 0.0, 4).size() >= 3);
    CHECK(roundTicks(5.0, 5.0, 4).front() < 5.0);
    CHECK(roundTicks(std::numeric_limits<double>::infinity(), 0.0, 4).size() >= 2);
    CHECK(roundTicks(1e9, 1e9 + 1e-6, 4).size() < 50);
}

TEST_CASE("REQ-034-16: the values of a node in time and their CSV", "[time_history]")
{
    const Window w;
    s::AnalysisResult result = fem::setup::test::transientOf(
        w.model->document(), w.frame.drawing, w.model->mesh(), w.item, {0.0, 1.0, -2.0});
    const c::TransientResult& transient = fem::setup::test::transientIn(result);
    const c::NodeIndex node = transient.peak.node;
    const auto n = static_cast<std::size_t>(node);
    const Eigen::Vector3d u = transient.frames[2].state.displacements[n];
    const auto history = fem::app::historyOf(result, node, HistoryQuantity::Displacement);
    REQUIRE(history.has_value());
    // NOLINTBEGIN(bugprone-unchecked-optional-access): checked by a REQUIRE.
    CHECK(history->node == result.mesh->nodeId(node));
    CHECK(history->times == std::vector<double>{0.0, 0.1, 0.2});
    CHECK(history->component(HistoryComponent::X)[2] == u.x());
    CHECK(history->component(HistoryComponent::Magnitude)[2] == u.norm());
    CHECK(fem::app::largestAt(history->component(HistoryComponent::X)) == std::optional(2U));
    const auto velocity = fem::app::historyOf(result, node, HistoryQuantity::Velocity);
    REQUIRE(velocity.has_value());
    CHECK(velocity->values[2] == fem::setup::test::kVelocityFactor * u);
    const auto acceleration = fem::app::historyOf(result, node, HistoryQuantity::Acceleration);
    REQUIRE(acceleration.has_value());
    CHECK(acceleration->values[2] == fem::setup::test::kAccelerationFactor * u);
    const c::NodeIndex held = result.supported.front();
    const auto reaction = fem::app::historyOf(result, held, HistoryQuantity::Reaction);
    REQUIRE(reaction.has_value());
    CHECK(reaction->values[1] ==
          transient.frames[1].state.reactions[static_cast<std::size_t>(held)]);
    // NOLINTEND(bugprone-unchecked-optional-access)
    CHECK_FALSE(fem::app::historyOf(result, result.mesh->nodeCount(), HistoryQuantity::Reaction)
                    .has_value());

    const auto units = s::UnitSystem::KilonewtonMetre;
    CHECK(fem::app::historyUnit(HistoryQuantity::Displacement, units) == QStringLiteral("m"));
    CHECK(fem::app::historyUnit(HistoryQuantity::Velocity, units) == QStringLiteral("m/s"));
    CHECK(fem::app::historyUnit(HistoryQuantity::Acceleration, units) == QStringLiteral("m/s²"));
    CHECK(fem::app::historyUnit(HistoryQuantity::Reaction, units) == QStringLiteral("kN"));

    const fem::app::TimeHistory few{.node = 12,
                                    .quantity = HistoryQuantity::Acceleration,
                                    .times = {0.0, 0.1},
                                    .values = {{0.0, 0.0, 0.0}, {3.0, -4.0, 0.0}}};
    CHECK(fem::app::historyCsv(few, units) ==
          QStringLiteral("Time [s],Acceleration x of node 12 [m/s²],Acceleration y of node 12 "
                         "[m/s²],Acceleration z of node 12 [m/s²],Acceleration magnitude of node "
                         "12 [m/s²]\n0,0,0,0,0\n0.1,3,-4,0,5\n")
              .toUtf8());
    const QTemporaryDir folder;
    const QString path = folder.filePath(QStringLiteral("a.csv"));
    CHECK_FALSE(fem::app::writeFile(path, "1,2\n").has_value());
    QFile file(path);
    REQUIRE(file.open(QIODevice::ReadOnly));
    CHECK(file.readAll() == "1,2\n");
    CHECK(fem::app::writeFile(folder.filePath(QStringLiteral("none/a.csv")), "1").has_value());

    // Another type of analysis has none.
    result.data = transient.frames[1].state;
    CHECK_FALSE(fem::app::historyOf(result, node, HistoryQuantity::Displacement).has_value());
}

TEST_CASE("REQ-034-16: a click on the plot chooses the instant", "[time_history]")
{
    fem::app::test::ensureWidgetsApplication();
    TimePlot plot;
    plot.resize(500, 240);
    int chosen = -1;
    QObject::connect(&plot, &TimePlot::instantClicked, [&](int k) { chosen = k; });
    click(plot, QPointF(100.0, 100.0));
    CHECK(chosen == -1);
    CHECK_FALSE(plot.grab().isNull()); // empty
    plot.setCurve({0.0, 0.1, 0.2, 0.3, 0.4}, {0.0, 1.0, -3.0, 2.0, 0.5}, QStringLiteral("u [m]"),
                  QStringLiteral("m"));
    for (const int k : {3, 0, 4, 2}) {
        click(plot, plot.placeOf(k) + QPointF(2.0, 30.0));
        CHECK(chosen == k);
        CHECK(plot.cursorAt() == k);
    }
    CHECK(plot.placeOf(1).y() < plot.placeOf(0).y());
    CHECK_FALSE(plot.grab().isNull());
    // Thousands of instants, one of them without a value.
    std::vector<double> times;
    std::vector<double> values;
    for (int k = 0; k < 20000; ++k) {
        times.push_back(1e-3 * k);
        values.push_back(std::sin(0.05 * k));
    }
    values[777] = std::numeric_limits<double>::quiet_NaN();
    plot.setCurve(times, values, QStringLiteral("u [m]"), QStringLiteral("m"));
    CHECK(plot.instantAt(plot.placeOf(12345)) == 12345);
    CHECK_FALSE(plot.grab().isNull());
}

TEST_CASE("REQ-034-15, 16: the instants in the results panel and the dock",
          "[time_history][transient]")
{
    Window w;
    auto* dock = w.window->findChild<QDockWidget*>(QStringLiteral("timeHistory"));
    REQUIRE(dock != nullptr);
    auto* panel = w.window->findChild<TimeHistoryPanel*>();
    REQUIRE(panel != nullptr);
    CHECK(dock->isHidden());
    InstantBar* bar = w.results->instants();
    const auto* empty = child<QLabel>(*panel, "historyEmpty");
    CHECK_FALSE(empty->isHidden());
    CHECK(bar->isHidden());

    // A static result has neither.
    w.give(kFactors, false);
    CHECK(bar->isHidden());
    CHECK_FALSE(empty->isHidden());
    CHECK_FALSE(panel->history().has_value());

    w.give(kFactors);
    CHECK_FALSE(bar->isHidden());
    CHECK(empty->isHidden());
    auto* slider = child<QSlider>(*bar, "instantSlider");
    auto* number = child<QSpinBox>(*bar, "instantNumber");
    CHECK(slider->maximum() == 5);
    CHECK(number->maximum() == 6);
    auto* model = w.results->findChild<fem::app::ResultsModel*>();
    REQUIRE(model != nullptr);
    CHECK(model->isTransient());

    // The node that moves the most, in its direction.
    REQUIRE(panel->history().has_value());
    const c::TransientPeak peak = w.result().peak;
    CHECK(panel->node() == w.model->mesh().mesh->nodeId(peak.node));
    CHECK(child<QComboBox>(*panel, "historyComponent")->currentIndex() == peak.direction);

    // The instant from the slider, the number, the plot: everywhere.
    auto* plot = panel->findChild<TimePlot*>();
    REQUIRE(plot != nullptr);
    const auto everywhere = [&](int k) {
        CHECK(bar->index() == k);
        CHECK(slider->value() == k);
        CHECK(number->value() == k + 1);
        CHECK(model->mode() == k);
        CHECK(w.view->chosenMode() == k);
        CHECK(plot->cursorAt() == k);
    };
    slider->setValue(3);
    everywhere(3);
    number->setValue(2);
    everywhere(1);
    CHECK(child<QLabel>(*bar, "instantTime")->text().contains(fem::app::formatResult(0.1)));
    child<QToolButton>(*bar, "instantLast")->click();
    everywhere(5);
    child<QToolButton>(*bar, "instantPrevious")->click();
    everywhere(4);
    plot->resize(500, 240);
    click(*plot, plot->placeOf(2));
    everywhere(2);
    // An edit of the document keeps it, and the selection of the table.
    auto* table = w.results->findChild<QTableView*>();
    REQUIRE(table != nullptr);
    table->selectRow(4);
    CHECK(panel->node() == w.model->mesh().mesh->nodeId(4));
    w.results->showInstant(3);
    everywhere(3);
    CHECK(table->selectionModel()->selectedRows().size() == 1);
    w.model->add(s::LoadCase{.id = {}, .name = "other", .standard = {}, .category = {}},
                 QStringLiteral("case"));
    everywhere(3);
    w.results->showItem(w.item, 5);
    everywhere(5);

    // Another node by its number; one that is not there says so.
    auto* node = child<QLineEdit>(*panel, "historyNode");
    const c::ExternalId held =
        w.model->mesh().mesh->nodeId(w.model->results().find(w.item)->supported.front());
    const auto type = [&](const QString& text) {
        node->setText(text);
        emit node->editingFinished();
    };
    type(QString::number(held));
    REQUIRE(panel->history().has_value());
    // NOLINTBEGIN(bugprone-unchecked-optional-access): checked by a REQUIRE.
    CHECK(panel->history()->node == held);
    // NOLINTEND(bugprone-unchecked-optional-access)
    auto* quantity = child<QComboBox>(*panel, "historyQuantity");
    quantity->setCurrentIndex(static_cast<int>(HistoryQuantity::Reaction));
    const auto* note = child<QLabel>(*panel, "historyNote");
    CHECK(note->isHidden());
    type(QString::number(w.model->mesh().mesh->nodeId(peak.node)));
    CHECK_FALSE(note->isHidden()); // no support there
    type(QStringLiteral("987654"));
    CHECK_FALSE(panel->history().has_value());
    CHECK(note->text().contains(QStringLiteral("987654")));
    type(QStringLiteral("x"));
    CHECK(node->text() == QStringLiteral("987654"));

    // Relative to the base; fewer instants: the last one.
    quantity->setCurrentIndex(0);
    w.give({0.0, 1.0}, true, true);
    everywhere(1);
    CHECK(note->text().contains(QStringLiteral("base")));

    // Its item removed: nothing of it is left.
    w.model->push(s::removeItem(w.model->document(), w.item), QStringLiteral("remove"));
    CHECK(bar->isHidden());
    CHECK_FALSE(empty->isHidden());
}

TEST_CASE("REQ-034-15: the playback of the instants", "[time_history][transient]")
{
    Window w;
    w.give(kFactors);
    auto* session = w.window->findChild<fem::app::ProjectSession*>();
    REQUIRE(session != nullptr);
    session->saved(QStringLiteral("a.femapp"), fem::io::ProjectFormat::Binary);
    const int undone = w.model->undoStack()->index();
    InstantBar* bar = w.results->instants();
    child<QDoubleSpinBox>(*bar, "instantLength")->setValue(0.5);
    auto* loop = child<QToolButton>(*bar, "instantLoop");
    loop->setChecked(false);
    std::vector<int> asked;
    bool early = false;
    int waiting = -1; // the instant asked for and not shown yet
    QObject::connect(w.results, &fem::app::ResultsPanel::resultChosen,
                     [&](quint64 /*item*/, int instant) {
                         early = early || waiting >= 0;
                         waiting = instant;
                         asked.push_back(instant);
                     });
    QObject::connect(w.view, &fem::app::ResultView::ready, [&] {
        early = early || w.view->prepared()->mode != waiting;
        waiting = -1;
    });
    // Hidden before: shown to play. Each instant after the one before is on
    // the screen, up to the last.
    CHECK_FALSE(w.view->isShown());
    waiting = 0;
    QElapsedTimer clock;
    clock.start();
    bar->setPlaying(true);
    CHECK(w.view->isShown());
    CHECK(waitUntil([&] { return !bar->isPlaying(); }));
    CHECK(clock.elapsed() >= 490);
    CHECK_FALSE(early);
    REQUIRE_FALSE(asked.empty());
    CHECK(asked.back() == 5);
    CHECK(std::ranges::is_sorted(asked));
    CHECK(bar->index() == 5);
    // Neither an edit nor a change of the project.
    CHECK(w.model->undoStack()->index() == undone);
    CHECK_FALSE(session->isModified());

    // In a loop, from the first again; paused by the button.
    loop->setChecked(true);
    asked.clear();
    child<QToolButton>(*bar, "instantPlay")->click();
    CHECK(waitUntil([&] { return std::ranges::count(asked, 0) >= 2; }));
    CHECK(bar->isPlaying());
    child<QToolButton>(*bar, "instantPlay")->click();
    CHECK_FALSE(bar->isPlaying());

    // Hidden, or another result: it stops.
    bar->setPlaying(true);
    w.view->setShown(false);
    CHECK_FALSE(bar->isPlaying());
    bar->setPlaying(true);
    CHECK(w.view->isShown());
    w.give({0.0, 1.0, 2.0});
    CHECK_FALSE(bar->isPlaying());
    bar->setPlaying(true);
    w.model->push(s::removeItem(w.model->document(), w.item), QStringLiteral("remove"));
    CHECK_FALSE(bar->isPlaying());
}

TEST_CASE("REQ-034-19: the texts of the instants are translated", "[time_history][i18n]")
{
    QFile file(QStringLiteral(FEMAPP_SOURCE_DIR "/src/app/i18n/femapp_pt_BR.ts"));
    REQUIRE(file.open(QIODevice::ReadOnly));
    const QString ts = QString::fromUtf8(file.readAll());
    const std::vector<std::pair<const char*, std::vector<const char*>>> expected{
        {"fem::app::MainWindow", {"Show Time &amp;History", "Time History"}},
        {"fem::app::ResultDisplay",
         {"Instant %1 of %2: t = %3 s", "Displacements relative to the base"}},
        {"fem::app::InstantBar",
         {"Instant", "Play in", "First instant", "Previous instant", "Play", "Pause",
          "Next instant", "Last instant", "Loop", "Start again after the last instant", " of %1"}},
        {"fem::app::TimeHistory",
         {"Displacement", "Velocity", "Acceleration", "Reaction", "magnitude", "Time [s]",
          "%1 %2 of node %3 [%4]"}},
        {"fem::app::TimePlot", {"max %1 %2 at %3 s"}},
        {"fem::app::TimeHistoryPanel",
         {"The time history needs the result of a transient analysis.", "&amp;Node",
          "&amp;Export CSV...", "The mesh of this result has no node %1.", "%1 %2 of node %3 [%4]",
          "The node has no support: no reaction.", "Relative to the base.", "t = %1 s: %2 %3",
          "Export time history", "CSV files (*.csv)", "%1 could not be written: %2"}},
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
    }
}
