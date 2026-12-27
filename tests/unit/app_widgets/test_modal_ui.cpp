// Feature 033: the modal analysis in the window (T05).

#include "analysis_job.hpp"
#include "analysis_settings_dialog.hpp"
#include "frame_document.hpp"
#include "main_window.hpp"
#include "model_controller.hpp"
#include "result_display_settings.hpp"
#include "result_view.hpp"
#include "results_model.hpp"
#include "results_panel.hpp"
#include "widgets_application.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/modal_analysis.hpp>
#include <fem/core/transient_analysis.hpp>
#include <fem/io/project.hpp>
#include <fem/io/vtu_export.hpp>
#include <fem/render/mesh_scene.hpp>
#include <fem/setup/editing.hpp>

#include <QAction>
#include <QComboBox>
#include <QDir>
#include <QEventLoop>
#include <QFile>
#include <QItemSelectionModel>
#include <QLabel>
#include <QMenu>
#include <QSpinBox>
#include <QTableView>
#include <QTemporaryDir>
#include <QTimer>

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

namespace {

namespace s = fem::setup;
namespace c = fem::core;
using fem::app::AnalysisJob;
using fem::app::MainWindow;
using fem::app::ModelController;
using fem::app::ResultsModel;
using fem::app::ResultsPanel;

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

// The frame of 010 as an imported mesh, with a density and without a load
// case, and the modal analysis chosen.
void loadBeams(const Window& w)
{
    fem::setup::test::Frame frame;
    fem::setup::test::drawFrame(frame);
    const s::MeshContext mesh = fem::setup::test::meshOf(frame.drawing);
    w.model->meshImported(fem::render::buildMeshScene(mesh.mesh));
    s::Targets bars;
    bars.meshGeneration = w.model->mesh().generation;
    for (c::ElementIndex e = 0; e < mesh.mesh->elementCount(); ++e) {
        if (c::elementTypeInfo(mesh.mesh->elementType(e)).dimension == 1) {
            bars.elements.push_back(mesh.mesh->elementId(e));
        }
    }
    s::Targets bases;
    bases.meshGeneration = bars.meshGeneration;
    for (c::NodeIndex n = 0; n < mesh.mesh->nodeCount(); ++n) {
        if (mesh.mesh->nodeCoordinates(n).y() == 0.0) {
            bases.nodes.push_back(mesh.mesh->nodeId(n));
        }
    }
    s::Document& d = w.model->documentForIds();
    using fem::setup::test::added;
    added(d, s::addItem(d, s::MaterialItem{.id = {},
                                           .data = {.name = "steel",
                                                    .youngsModulus = 2.0e8,
                                                    .poissonsRatio = 0.3,
                                                    .density = 7.85},
                                           .standard = {},
                                           .grade = {},
                                           .properties = {}}));
    added(d, s::addItem(d, s::SectionItem{.id = {},
                                          .data = {.name = "bar",
                                                   .shape = c::Rectangle{.b = 0.3, .h = 0.5}}}));
    added(d, s::assign(d, s::BarAssignment{.id = {},
                                           .targets = bars,
                                           .data = {.elements = {},
                                                    .kind = c::ElementKind::Beam2D,
                                                    .material = "steel",
                                                    .section = "bar"}}));
    s::SupportItem fixed{.id = {}, .targets = bases, .held = {}};
    fixed.held[static_cast<std::size_t>(c::DofType::U)] = true;
    fixed.held[static_cast<std::size_t>(c::DofType::V)] = true;
    fixed.held[static_cast<std::size_t>(c::DofType::RZ)] = true;
    added(d, s::assign(d, fixed));
    w.model->setAnalysis({.type = s::AnalysisType::Modal, .frequencies = 3});
}

s::ItemId addCase(const Window& w, const char* name)
{
    const std::optional<s::ItemId> id =
        w.model->add(s::LoadCase{.id = {}, .name = name, .standard = {}, .category = {}},
                     QStringLiteral("case"));
    if (!id) {
        throw std::logic_error("no case");
    }
    return *id;
}

int caseCount(const Window& w)
{
    int count = 0;
    for (const s::Item& item : w.model->document().items()) {
        count += std::holds_alternative<s::LoadCase>(item) ? 1 : 0;
    }
    return count;
}

// Triggers an action of the Analysis menu; the outcomes until the end, none
// refused by the check.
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
    int refused = 0;
    QEventLoop loop;
    QObject::connect(job, &AnalysisJob::caseFinished, &loop, [&](const s::CaseOutcome& outcome) {
        ++outcomes;
        for (const s::BuildIssue& issue : outcome.issues) {
            UNSCOPED_INFO(static_cast<int>(issue.kind) << " " << issue.detail);
            refused += issue.severity == s::Severity::Error ? 1 : 0;
        }
    });
    QObject::connect(job, &AnalysisJob::finished, &loop, &QEventLoop::quit);
    QTimer::singleShot(60000, &loop, &QEventLoop::quit);
    action->trigger();
    if (job->isRunning()) {
        loop.exec();
    }
    CHECK(refused == 0);
    return outcomes;
}

// Three modes made by hand (the first rigid).
void giveModes(const Window& w, s::ItemId item)
{
    const auto mesh = w.model->mesh().mesh;
    REQUIRE(mesh != nullptr);
    c::ModalResult modal;
    for (int m = 0; m < 3; ++m) {
        c::VibrationMode mode;
        mode.frequency = 6.17 * m;
        mode.displacements.assign(static_cast<std::size_t>(mesh->nodeCount()),
                                  Eigen::Vector3d(0.1 * (m + 1), 0.0, 0.0));
        mode.rotations.assign(mode.displacements.size(), Eigen::Vector3d::Zero());
        mode.effectiveMass = Eigen::Vector3d(1.0, 0.5, 0.0);
        modal.modes.push_back(std::move(mode));
    }
    for (c::ElementIndex e = 0; e < mesh->elementCount(); ++e) {
        modal.roles.push_back(c::elementTypeInfo(mesh->elementType(e)).dimension == 1
                                  ? c::ElementRole::Truss
                                  : c::ElementRole::None);
    }
    modal.rigidModes = 1;
    modal.mass = 4.0;
    modal.centre = Eigen::Vector3d(4.0, 3.5, 0.0);
    s::AnalysisResult result;
    result.item = item;
    result.settings.type = s::AnalysisType::Modal;
    result.state = w.model->state();
    result.mesh = mesh;
    result.data = std::move(modal);
    s::CaseOutcome outcome;
    outcome.result = std::move(result);
    w.model->caseFinished(outcome);
}

// The combo box with an item of this text; the index of the item.
std::pair<QComboBox*, int> comboWith(const QWidget& parent, const QString& text)
{
    for (QComboBox* box : parent.findChildren<QComboBox*>()) {
        if (const int at = box->findText(text); at >= 0) {
            return {box, at};
        }
    }
    throw std::logic_error("no combo box with " + text.toStdString());
}

} // namespace

TEST_CASE("REQ-033-11: the modal analysis in the settings dialog", "[modal][modal_ui]")
{
    fem::app::test::ensureWidgetsApplication();
    const fem::app::AnalysisSettingsDialog dialog({});
    const auto [mass, lumped] = comboWith(dialog, QStringLiteral("Lumped"));
    const auto [type, modal] = comboWith(dialog, QStringLiteral("Modal"));
    QSpinBox* frequencies = nullptr;
    for (QSpinBox* box : dialog.findChildren<QSpinBox*>()) {
        if (box->maximum() == c::kMaxFrequencies) {
            frequencies = box;
        }
    }
    REQUIRE(frequencies != nullptr);
    CHECK(frequencies->minimum() == 1);
    CHECK(frequencies->value() == 10);
    CHECK_FALSE(frequencies->isEnabled());
    CHECK_FALSE(mass->isEnabled());
    type->setCurrentIndex(modal);
    CHECK(frequencies->isEnabled());
    CHECK(mass->isEnabled());
    CHECK(comboWith(dialog, QStringLiteral("Iterative")).first->isEnabled());
    frequencies->setValue(25);
    mass->setCurrentIndex(lumped);
    const s::AnalysisSettings chosen = dialog.settings();
    CHECK(chosen.type == s::AnalysisType::Modal);
    CHECK(chosen.frequencies == 25);
    CHECK(chosen.mass == s::MassChoice::Lumped);
    CHECK(chosen.modes == 1);
    // The same options again.
    CHECK(fem::app::AnalysisSettingsDialog(chosen).settings() == chosen);
}

TEST_CASE("REQ-033-07, 11: the modal analysis runs once, without loads", "[modal][modal_ui]")
{
    const Window w;
    loadBeams(w);
    REQUIRE(caseCount(w) == 0);
    SECTION("without a load case: an empty one is made")
    {
        CHECK(runFrom(w, QStringLiteral("&Run analysis")) == 1);
        CHECK(caseCount(w) == 1);
        CHECK(w.model->document().activeCase().has_value());
        // The next run uses it.
        CHECK(runFrom(w, QStringLiteral("Run &all")) == 1);
        CHECK(caseCount(w) == 1);
    }
    SECTION("all the cases: once")
    {
        addCase(w, "first");
        addCase(w, "second");
        CHECK(runFrom(w, QStringLiteral("Run &all")) == 1);
        CHECK(caseCount(w) == 2);
        // Another type: every case.
        w.model->setAnalysis({.type = s::AnalysisType::Linear});
        CHECK(runFrom(w, QStringLiteral("Run &all")) == 2);
    }
}

TEST_CASE("REQ-033-12: the modes in the results panel and the viewport", "[modal][modal_ui]")
{
    const Window w;
    loadBeams(w);
    const s::ItemId item = addCase(w, "empty");
    auto* panel = w.window->findChild<ResultsPanel*>();
    auto* display = w.window->findChild<fem::app::ResultView*>();
    REQUIRE(panel != nullptr);
    REQUIRE(display != nullptr);
    int shown = -1;
    int asked = 0;
    QObject::connect(panel, &ResultsPanel::resultChosen,
                     [&](quint64 /*item*/, int mode) { shown = mode; });
    QObject::connect(panel, &ResultsPanel::idsRequested, [&] { ++asked; });
    giveModes(w, item);
    panel->showItem(item);

    auto* model = panel->findChild<ResultsModel*>();
    auto* view = panel->findChild<QTableView*>();
    REQUIRE(model != nullptr);
    REQUIRE(view != nullptr);
    const auto selected = [&] {
        const QModelIndexList rows = view->selectionModel()->selectedRows();
        return rows.size() == 1 ? rows.front().row() : -1;
    };
    CHECK(model->table() == ResultsModel::Table::Modes);
    REQUIRE(model->rowCount() == 3);
    CHECK(shown == 0);
    CHECK(selected() == 0);
    bool totals = false;
    for (const QLabel* label : panel->findChildren<QLabel*>()) {
        totals = totals ||
                 (!label->isHidden() && label->text().contains(QStringLiteral("(4, 3.5, 0)")) &&
                  label->text().contains(QStringLiteral("Total mass: 4")) &&
                  label->text().contains(QStringLiteral("Rigid motions (0 Hz): 1")));
    }
    CHECK(totals);

    // A row chosen is the mode shown.
    view->selectRow(2);
    CHECK(shown == 2);
    CHECK(model->mode() == 2);
    CHECK(display->chosenMode() == 2);
    CHECK(asked == 0);
    CHECK(selected() == 2);
    // A change of the model keeps it.
    addCase(w, "other");
    CHECK(model->mode() == 2);
    CHECK(selected() == 2);

    // The displacements of the mode, with the list of the modes.
    const auto [tables, shape] = comboWith(*panel, QStringLiteral("Mode displacements"));
    tables->setCurrentIndex(shape);
    CHECK(model->rowCount() == w.model->mesh().mesh->nodeCount());
    const auto [modes, second] = comboWith(*panel, QStringLiteral("Mode 2: 6.17 Hz"));
    CHECK_FALSE(modes->isHidden());
    CHECK(modes->currentIndex() == 2);
    modes->setCurrentIndex(second);
    CHECK(shown == 1);
    // Back to the table: its row.
    tables->setCurrentIndex(tables->findText(QStringLiteral("Modes")));
    CHECK(modes->isHidden());
    CHECK(selected() == 1);

    // The display: the animation of a mode.
    QEventLoop loop;
    QObject::connect(display, &fem::app::ResultView::ready, &loop, &QEventLoop::quit);
    QTimer::singleShot(60000, &loop, &QEventLoop::quit);
    display->setShown(true);
    loop.exec();
    REQUIRE(display->prepared());
    CHECK(display->prepared()->mode == 1);
    CHECK(fem::app::isModeShape(*display->prepared()->result));
}

TEST_CASE("REQ-033-01, 13: modes computed from the menu, saved and opened", "[modal][modal_ui]")
{
    const Window w;
    loadBeams(w);
    REQUIRE(runFrom(w, QStringLiteral("&Run analysis")) == 1);
    const auto item = w.model->document().activeCase();
    REQUIRE(item.has_value());
    const auto result = w.model->results().share(item.value_or(s::ItemId{}));
    REQUIRE(result != nullptr);
    REQUIRE(std::holds_alternative<c::ModalResult>(result->data));
    const auto& modal = std::get<c::ModalResult>(result->data);
    REQUIRE(modal.modes.size() == 3);
    CHECK(modal.rigidModes == 0);
    CHECK(modal.mass > 0.0);
    double before = 0.0;
    for (const c::VibrationMode& mode : modal.modes) {
        CHECK(mode.frequency > before);
        before = mode.frequency;
    }

    fem::io::Project project;
    project.document = w.model->document();
    project.meshes.push_back({.mesh = result->mesh, .map = nullptr});
    project.mesh = 0;
    project.meshGeneration = w.model->mesh().generation;
    project.results.push_back({.result = result, .current = true});
    for (const auto format : {fem::io::ProjectFormat::Binary, fem::io::ProjectFormat::Text}) {
        const auto read = fem::io::readProject(fem::io::writeProject(project, "test", format));
        REQUIRE(read.has_value());
        CHECK(read->document.analysis() == w.model->document().analysis());
        REQUIRE(read->results.size() == 1);
        REQUIRE(std::holds_alternative<c::ModalResult>(read->results[0].result->data));
        const auto& opened = std::get<c::ModalResult>(read->results[0].result->data);
        REQUIRE(opened.modes.size() == 3);
        for (std::size_t m = 0; m < 3; ++m) {
            CHECK(opened.modes[m].frequency == modal.modes[m].frequency);
            CHECK(opened.modes[m].displacements == modal.modes[m].displacements);
        }
        CHECK(opened.roles == modal.roles);
    }
}

// Here for loadBeams(): the way of the case above, with a moving base.
TEST_CASE("REQ-034-06, 17, 18: a shaken frame from the menu, saved, opened and exported",
          "[transient][transient_ui]")
{
    const Window w;
    loadBeams(w);
    s::AnalysisSettings settings{.type = s::AnalysisType::Transient};
    settings.transient.duration = 0.2;
    settings.transient.step = 0.002;
    settings.transient.outputEvery = 25;
    settings.transient.groundMotion = true;
    settings.transient.groundAcceleration = Eigen::Vector3d(3.0, 0.0, 0.0);
    settings.transient.groundFunction.kind = c::TimeFunction::Kind::Harmonic;
    settings.transient.groundFunction.frequency = 5.0;
    w.model->setAnalysis(settings);
    REQUIRE(runFrom(w, QStringLiteral("&Run analysis")) == 1);
    const s::ItemId item = w.model->document().activeCase().value_or(s::ItemId{});
    const auto result = w.model->results().share(item);
    REQUIRE(result != nullptr);
    REQUIRE(std::holds_alternative<c::TransientResult>(result->data));
    const auto& transient = std::get<c::TransientResult>(result->data);
    REQUIRE(transient.frames.size() == 5);
    CHECK(transient.groundMotion);
    CHECK(std::abs(transient.peak.value) > 0.0);

    // The panel follows the instants.
    auto* panel = w.window->findChild<ResultsPanel*>();
    REQUIRE(panel != nullptr);
    panel->showItem(item, 3);
    auto* table = panel->findChild<ResultsModel*>();
    REQUIRE(table != nullptr);
    CHECK(table->mode() == 3);
    CHECK(table->modeCount() == 5);
    CHECK(table->rowCount() == result->mesh->nodeCount());

    fem::io::Project project;
    project.document = w.model->document();
    project.meshes.push_back({.mesh = result->mesh, .map = nullptr});
    project.mesh = 0;
    project.meshGeneration = w.model->mesh().generation;
    project.results.push_back({.result = result, .current = true});
    for (const auto format : {fem::io::ProjectFormat::Binary, fem::io::ProjectFormat::Text}) {
        const auto read = fem::io::readProject(fem::io::writeProject(project, "test", format));
        REQUIRE(read.has_value());
        CHECK(read->document.analysis() == settings);
        REQUIRE(read->results.size() == 1);
        REQUIRE(std::holds_alternative<c::TransientResult>(read->results[0].result->data));
        const auto& opened = std::get<c::TransientResult>(read->results[0].result->data);
        REQUIRE(opened.frames.size() == transient.frames.size());
        for (std::size_t i = 0; i < opened.frames.size(); ++i) {
            const c::TransientFrame& a = opened.frames[i];
            const c::TransientFrame& b = transient.frames[i];
            CHECK(a.time == b.time);
            CHECK(a.velocities == b.velocities);
            CHECK(a.accelerations == b.accelerations);
            CHECK(a.state.displacements == b.state.displacements);
            CHECK(a.state.reactions == b.state.reactions);
            REQUIRE(a.state.beams.size() == b.state.beams.size());
            for (std::size_t e = 0; e < a.state.beams.size(); ++e) {
                REQUIRE(a.state.beams[e].has_value() == b.state.beams[e].has_value());
                if (a.state.beams[e] && b.state.beams[e]) {
                    // NOLINTBEGIN(bugprone-unchecked-optional-access): checked by a REQUIRE.
                    CHECK(a.state.beams[e]->start().mz == b.state.beams[e]->start().mz);
                    CHECK(a.state.beams[e]->at(0.4).displacement ==
                          b.state.beams[e]->at(0.4).displacement);
                    // NOLINTEND(bugprone-unchecked-optional-access)
                }
            }
        }
    }

    // REQ-034-18: a file for each instant, at its time.
    const QTemporaryDir folder;
    REQUIRE(folder.isValid());
    const fem::io::VtuExport what{.mesh = nullptr,
                                  .results = {result.get()},
                                  .current = {true},
                                  .names = {"shaken"},
                                  .units = w.model->document().units(),
                                  .surfaces = {}};
    const auto exported =
        fem::io::exportVtu(what, folder.filePath(QStringLiteral("shaken")).toStdU16String());
    REQUIRE(exported.has_value());
    CHECK(QDir(folder.path()).entryList({QStringLiteral("*.vtu")}).size() == 5);
    QFile pvd(folder.filePath(QStringLiteral("shaken.pvd")));
    REQUIRE(pvd.open(QIODevice::ReadOnly));
    const QByteArray text = pvd.readAll();
    CHECK(text.count("<DataSet") == 5);
    CHECK(text.contains("timestep=\"0.2"));
}

TEST_CASE("REQ-033-15: the texts of the modal analysis are translated", "[modal][modal_ui][i18n]")
{
    QFile file(QStringLiteral(FEMAPP_SOURCE_DIR "/src/app/i18n/femapp_pt_BR.ts"));
    REQUIRE(file.open(QIODevice::ReadOnly));
    const QString ts = QString::fromUtf8(file.readAll());
    const std::vector<std::pair<const char*, std::vector<const char*>>> expected{
        {"fem::app::AnalysisSettingsDialog",
         {"Modal", "&amp;Frequencies (modal):", "Mass (mo&amp;dal):", "Consistent", "Lumped"}},
        {"AnalysisText",
         {"modal", "Modes: %1", "Mode %1: %2 Hz, period %3 s, effective mass %4",
          "Mode %1: 0 Hz (rigid motion), effective mass %2", "Sum of the effective masses: %1",
          "Rigid motions (0 Hz): %1", "Total mass: %1 %2", "Centre of mass: %1 %2"}},
        {"fem::app::ResultsModel", {"Mode", "Period [s]", "Mass %1 [%]", "Sum %1 [%]"}},
        {"fem::app::ResultsPanel", {"Modes", "Mode displacements", "Mode %1: %2 Hz"}},
        {"fem::app::ResultDisplay", {"Mode %1: %2 Hz"}},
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
