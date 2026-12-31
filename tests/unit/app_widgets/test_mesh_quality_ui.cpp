// Feature 023, T07 to T10 (design §5.3 to §5.5, §6; REQ-023-07 to 17): the
// quality of the mesh in the app, on the offscreen platform: the controller
// (the display and the legend on the viewport, the computation of an
// imported mesh, a stale result dropped, the limits in the settings), the
// Mesh Quality panel (statistics, histogram, Select Poor, Zoom to Worst, a
// click on a bar, no mesh) and the quality of one element in the properties.

#include "command_line_widget.hpp"
#include "drafting_controller.hpp"
#include "main_window.hpp"
#include "mesh_runner.hpp"
#include "model_controller.hpp"
#include "property_panel.hpp"
#include "quality_controller.hpp"
#include "quality_histogram.hpp"
#include "quality_panel.hpp"
#include "quality_text.hpp"
#include "widgets_application.hpp"

#include <fem/core/mesh_builder.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/mesher/mesh_quality.hpp>
#include <fem/render/mesh_scene.hpp>
#include <fem/render/quality_display.hpp>
#include <fem/render/viewport.hpp>

#include <QAction>
#include <QComboBox>
#include <QCoreApplication>
#include <QDockWidget>
#include <QElapsedTimer>
#include <QEvent>
#include <QFile>
#include <QLabel>
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSettings>
#include <QTemporaryDir>
#include <QUndoStack>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <functional>
#include <initializer_list>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {

// The value of an optional a test has just required: clang-tidy's
// bugprone-unchecked-optional-access does not see through Catch2's REQUIRE.
template <typename T>
const T& checked(const std::optional<T>& value)
{
    if (!value.has_value()) {
        throw std::logic_error("the optional is empty");
    }
    return *value;
}

namespace core = fem::core;
namespace mesher = fem::mesher;
namespace render = fem::render;
using fem::app::QualityController;
using fem::app::QualityPanel;
using mesher::QualityMetric;

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

void ensureApplication()
{
    fem::app::test::ensureWidgetsApplication();
    qputenv("FEM_RHI_BACKEND", "null");
}

// Runs the event loop until `done` or 10 s.
bool waitFor(const std::function<bool()>& done)
{
    QElapsedTimer timer;
    timer.start();
    while (!done() && timer.elapsed() < 10000) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
    }
    return done();
}

// Three Tri3 (ids 1, 2, 3) and a Line2 (id 4), shifted by `dx`.
std::shared_ptr<const render::MeshScene> sceneOf(double dx = 0.0)
{
    core::MeshBuilder builder;
    const std::array<Eigen::Vector3d, 5> points = {
        Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(1, 0, 0), Eigen::Vector3d(1, 1, 0),
        Eigen::Vector3d(0, 1, 0), Eigen::Vector3d(2, 0, 0)};
    for (std::size_t i = 0; i < points.size(); ++i) {
        REQUIRE(builder.addNode(static_cast<core::ExternalId>(i + 1),
                                points.at(i) + Eigen::Vector3d(dx, 0, 0)));
    }
    const std::array<core::ExternalId, 3> a = {1, 2, 3};
    const std::array<core::ExternalId, 3> b = {1, 3, 4};
    const std::array<core::ExternalId, 3> c = {2, 5, 3};
    const std::array<core::ExternalId, 2> bar = {2, 5};
    REQUIRE(builder.addElement(core::ElementType::Tri3, 1, a));
    REQUIRE(builder.addElement(core::ElementType::Tri3, 2, b));
    REQUIRE(builder.addElement(core::ElementType::Tri3, 3, c));
    REQUIRE(builder.addElement(core::ElementType::Line2, 4, bar));
    auto mesh = builder.build();
    REQUIRE(mesh);
    return render::buildMeshScene(std::make_shared<const core::Mesh>(std::move(*mesh)));
}

core::ElementIndex indexOf(const render::MeshScene& scene, core::ExternalId id)
{
    const auto element = scene.mesh().findElement(id);
    REQUIRE(element.has_value());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    return *element;
}

// By id: 1 good, 2 poor in the scaled Jacobian, 3 inverted, 4 (bar) none.
std::shared_ptr<const mesher::MeshQuality> handQuality(const render::MeshScene& scene)
{
    auto quality = std::make_shared<mesher::MeshQuality>();
    const core::Mesh& mesh = scene.mesh();
    quality->elements.resize(static_cast<std::size_t>(mesh.elementCount()));
    for (core::ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        mesher::ElementQuality& q = quality->elements.at(static_cast<std::size_t>(e));
        switch (mesh.elementId(e)) {
        case 1:
            q = {.scaledJacobian = 0.9F, .aspectRatio = 1.2F, .minAngle = 50.0F, .maxAngle = 70.0F};
            break;
        case 2:
            q = {
                .scaledJacobian = 0.2F, .aspectRatio = 2.0F, .minAngle = 30.0F, .maxAngle = 100.0F};
            break;
        case 3:
            q = {.scaledJacobian = -0.4F,
                 .aspectRatio = 3.0F,
                 .minAngle = 25.0F,
                 .maxAngle = 120.0F};
            break;
        default:
            q = {.scaledJacobian = kNaN, .aspectRatio = kNaN, .minAngle = kNaN, .maxAngle = kNaN};
        }
    }
    return quality;
}

// Settings in their own temporary file.
struct TempSettings
{
    QTemporaryDir dir;
    std::unique_ptr<QSettings> settings;

    TempSettings()
        : settings(std::make_unique<QSettings>(dir.filePath(QStringLiteral("quality.ini")),
                                               QSettings::IniFormat))
    {}
};

void flushDeletes()
{
    QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    QCoreApplication::processEvents();
}

} // namespace

TEST_CASE("the quality controller puts the display and the legend on the viewport",
          "[app][quality]")
{
    ensureApplication();
    render::Viewport viewport;
    viewport.resize(320, 240);
    TempSettings const temp;
    QualityController controller(&viewport, temp.settings.get());
    QStringList report;
    QObject::connect(&controller, &QualityController::reportReady,
                     [&report](const QStringList& lines) { report = lines; });

    const auto scene = sceneOf();
    viewport.setScene(scene);
    controller.setMesh(scene, handQuality(*scene), true);

    // REQ-023-17: the report at once, with the inverted warning.
    REQUIRE_FALSE(report.isEmpty());
    CHECK(report.at(0) == QStringLiteral("Mesh quality (3 area, 0 volume elements):"));
    CHECK(report.at(1).startsWith(QStringLiteral("Warning: 1 inverted elements")));

    // REQ-023-09, 10: values and marks by element.
    const auto& display = viewport.qualityDisplay();
    REQUIRE(display.has_value());
    REQUIRE(checked(display).values);
    REQUIRE(checked(display).marks);
    const auto good = static_cast<std::size_t>(indexOf(*scene, 1));
    const auto poor = static_cast<std::size_t>(indexOf(*scene, 2));
    const auto inverted = static_cast<std::size_t>(indexOf(*scene, 3));
    const auto bar = static_cast<std::size_t>(indexOf(*scene, 4));
    CHECK(checked(display).values->at(good) == 0.9F);
    CHECK(std::isnan(checked(display).values->at(bar)));
    CHECK(checked(display).marks->at(good) == render::QualityMark::None);
    CHECK(checked(display).marks->at(poor) == render::QualityMark::Poor);
    CHECK(checked(display).marks->at(inverted) == render::QualityMark::Inverted);
    CHECK(checked(display).marks->at(bar) == render::QualityMark::None);
    CHECK(checked(display).worst == static_cast<double>(-0.4F));
    CHECK(checked(display).best == static_cast<double>(0.9F));
    CHECK_FALSE(checked(display).highlight);

    // The highlight and another metric.
    controller.setHighlight(true);
    CHECK(checked(viewport.qualityDisplay()).highlight);
    controller.setMetric(QualityMetric::AspectRatio);
    CHECK(checked(viewport.qualityDisplay()).values->at(good) == 1.2F);
    // Lower is better for the aspect ratio: the worst is the highest.
    CHECK(checked(viewport.qualityDisplay()).worst == 3.0);
    CHECK(checked(viewport.qualityDisplay()).best == static_cast<double>(1.2F));

    // REQ-023-10: the color mode and back.
    viewport.setColorMode(render::ColorMode::ByGroup);
    controller.setColorByQuality(true);
    CHECK(viewport.displayOptions().color == render::ColorMode::ByQuality);
    controller.setColorByQuality(false);
    CHECK(viewport.displayOptions().color == render::ColorMode::ByGroup);
}

TEST_CASE("the quality controller computes the quality of a mesh without one", "[app][quality]")
{
    ensureApplication();
    render::Viewport viewport;
    QualityController controller(&viewport, nullptr);
    bool reported = false;
    QObject::connect(&controller, &QualityController::reportReady,
                     [&reported](const QStringList&) { reported = true; });

    const auto scene = sceneOf();
    viewport.setScene(scene);
    // REQ-023-12: an opened project: computed, not reported.
    controller.setMesh(scene, nullptr, false);
    CHECK(controller.isComputing());
    CHECK(controller.quality() == nullptr);
    REQUIRE(waitFor([&controller] { return controller.quality() != nullptr; }));
    CHECK_FALSE(controller.isComputing());
    CHECK(controller.quality()->elements.size() == 4);
    CHECK(viewport.qualityDisplay().has_value());
    CHECK_FALSE(reported);
}

TEST_CASE("a quality computed for an older mesh is dropped", "[app][quality]")
{
    ensureApplication();
    render::Viewport viewport;
    QualityController controller(&viewport, nullptr);

    const auto first = sceneOf();
    viewport.setScene(first);
    controller.setMesh(first, nullptr, true);
    const auto second = sceneOf(10.0);
    const auto quality = handQuality(*second);
    viewport.setScene(second);
    controller.setMesh(second, quality, false);
    CHECK(controller.quality() == quality.get());
    // Let the first computation finish (or stop) and come back.
    QElapsedTimer timer;
    timer.start();
    while (timer.elapsed() < 500) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
    }
    CHECK(controller.scene() == second);
    CHECK(controller.quality() == quality.get());

    // No mesh.
    controller.setMesh(nullptr, nullptr, false);
    CHECK(controller.quality() == nullptr);
    CHECK(controller.stats().measured == 0);
}

TEST_CASE("the quality limits, the metric and the highlight are kept in the settings",
          "[app][quality]")
{
    ensureApplication();
    TempSettings const temp;
    {
        QualityController controller(nullptr, temp.settings.get());
        // The defaults (REQ-023-07).
        CHECK(controller.limits().scaledJacobian == 0.3);
        CHECK(controller.limits().minAngle3d == 10.0);
        CHECK(controller.setLimit(QualityMetric::AspectRatio, 2, 7.0));
        CHECK(controller.setLimit(QualityMetric::MinAngle, 3, 12.5));
        // Out of range: refused (design §5.5).
        CHECK_FALSE(controller.setLimit(QualityMetric::AspectRatio, 2, 0.5));
        CHECK_FALSE(controller.setLimit(QualityMetric::ScaledJacobian, 2, 1.5));
        CHECK_FALSE(controller.setLimit(QualityMetric::MaxAngle, 2, 180.0));
        CHECK(controller.limits().aspectRatio == 7.0);
        controller.setMetric(QualityMetric::MinAngle);
        controller.setHighlight(true);
    }
    temp.settings->sync();
    {
        // REQ-023-08: read back by a new controller.
        QualityController const controller(nullptr, temp.settings.get());
        CHECK(controller.limits().aspectRatio == 7.0);
        CHECK(controller.limits().minAngle3d == 12.5);
        CHECK(controller.limits().minAngle2d == 20.0);
        CHECK(controller.metric() == QualityMetric::MinAngle);
        CHECK(controller.highlight());
    }
    // Invalid stored values fall back to the defaults.
    temp.settings->setValue(QStringLiteral("meshQuality/scaledJacobian"), QStringLiteral("abc"));
    temp.settings->setValue(QStringLiteral("meshQuality/maxAngle2d"), 200.0);
    temp.settings->setValue(QStringLiteral("meshQuality/metric"), 9);
    QualityController const controller(nullptr, temp.settings.get());
    CHECK(controller.limits().scaledJacobian == 0.3);
    CHECK(controller.limits().maxAngle2d == 150.0);
    CHECK(controller.metric() == QualityMetric::ScaledJacobian);
}

TEST_CASE("the Mesh Quality panel shows the statistics and selects elements", "[app][quality]")
{
    ensureApplication();
    render::Viewport viewport;
    viewport.resize(320, 240);
    TempSettings const temp;
    QualityController controller(&viewport, temp.settings.get());
    QualityPanel panel(&controller);

    // REQ-023-16: no mesh.
    CHECK_FALSE(panel.selectPoorButton()->isEnabled());
    CHECK_FALSE(panel.zoomToWorstButton()->isEnabled());
    CHECK(panel.statsLabel()->text() == fem::app::qualityNoElements());

    const auto scene = sceneOf();
    viewport.setScene(scene);
    controller.setMesh(scene, handQuality(*scene), false);

    // REQ-023-13: the statistics and the histogram of the scaled Jacobian.
    CHECK(panel.selectPoorButton()->isEnabled());
    CHECK(panel.metricBox()->currentData().toInt() ==
          static_cast<int>(QualityMetric::ScaledJacobian));
    CHECK(panel.limitEdit()->text() == QStringLiteral("0.3"));
    CHECK(panel.statsLabel()->text().contains(QStringLiteral("Poor: 2")));
    CHECK(panel.statsLabel()->text().contains(QStringLiteral("inverted: 1")));
    const std::vector<int>& counts = panel.histogram()->counts();
    REQUIRE(counts.size() == static_cast<std::size_t>(QualityPanel::kBins));
    int total = 0;
    for (const int c : counts) {
        total += c;
    }
    CHECK(total == 3);
    CHECK(counts.front() == 1); // the inverted one, the lowest
    CHECK(counts.back() == 1);  // the good one, the highest
    CHECK(panel.histogram()->isPoorBin(0));
    CHECK_FALSE(panel.histogram()->isPoorBin(QualityPanel::kBins - 1));

    // REQ-023-14: Select Poor, Zoom to Worst, a click on a bar.
    panel.selectPoorButton()->click();
    CHECK(viewport.selection().count(render::SelectionKind::Element) == 2);
    CHECK(viewport.selection().contains(render::SelectionKind::Element, indexOf(*scene, 2)));
    CHECK(viewport.selection().contains(render::SelectionKind::Element, indexOf(*scene, 3)));
    panel.zoomToWorstButton()->click();
    CHECK(viewport.selection().count(render::SelectionKind::Element) == 1);
    CHECK(viewport.selection().contains(render::SelectionKind::Element, indexOf(*scene, 3)));
    emit panel.histogram()->binClicked(QualityPanel::kBins - 1);
    CHECK(viewport.selection().count(render::SelectionKind::Element) == 1);
    CHECK(viewport.selection().contains(render::SelectionKind::Element, indexOf(*scene, 1)));
    CHECK(controller.elementsInBin(0, QualityPanel::kBins) ==
          std::vector<core::ElementIndex>{indexOf(*scene, 3)});

    // A limit typed: kept; an invalid one: the current comes back.
    panel.limitEdit()->setText(QStringLiteral("0.5"));
    emit panel.limitEdit()->editingFinished();
    CHECK(controller.limits().scaledJacobian == 0.5);
    panel.limitEdit()->setText(QStringLiteral("7"));
    emit panel.limitEdit()->editingFinished();
    CHECK(controller.limits().scaledJacobian == 0.5);
    CHECK(panel.limitEdit()->text() == QStringLiteral("0.5"));

    // Another metric from the combo.
    controller.setMetric(QualityMetric::MinAngle);
    CHECK(panel.metricBox()->currentData().toInt() == static_cast<int>(QualityMetric::MinAngle));
    CHECK(panel.limitEdit()->text() == QStringLiteral("20"));
    CHECK_FALSE(panel.volumeLimitEdit()->isVisibleTo(&panel));
}

TEST_CASE("the Mesh Quality panel without area or volume elements", "[app][quality]")
{
    ensureApplication();
    render::Viewport viewport;
    QualityController controller(&viewport, nullptr);
    QualityPanel const panel(&controller);

    core::MeshBuilder builder;
    REQUIRE(builder.addNode(1, Eigen::Vector3d(0, 0, 0)));
    REQUIRE(builder.addNode(2, Eigen::Vector3d(1, 0, 0)));
    const std::array<core::ExternalId, 2> bar = {1, 2};
    REQUIRE(builder.addElement(core::ElementType::Line2, 1, bar));
    auto mesh = builder.build();
    REQUIRE(mesh);
    const auto scene = render::buildMeshScene(std::make_shared<const core::Mesh>(std::move(*mesh)));
    auto quality = std::make_shared<mesher::MeshQuality>();
    quality->elements.push_back(
        {.scaledJacobian = kNaN, .aspectRatio = kNaN, .minAngle = kNaN, .maxAngle = kNaN});
    viewport.setScene(scene);
    controller.setMesh(scene, quality, false);
    CHECK_FALSE(panel.selectPoorButton()->isEnabled());
    CHECK_FALSE(panel.zoomToWorstButton()->isEnabled());
    CHECK(panel.statsLabel()->text() == fem::app::qualityNoElements());
    CHECK(panel.histogram()->counts().empty());
}

TEST_CASE("the properties show the quality of one element", "[app][quality]")
{
    ensureApplication();
    QUndoStack undo;
    const fem::geom::Drawing drawing;
    fem::app::ModelController model(&undo, drawing);
    fem::app::PropertyPanel panel(&model);

    TempSettings const temp;
    QualityController controller(nullptr, temp.settings.get());
    const auto scene = sceneOf();
    controller.setMesh(scene, handQuality(*scene), false);
    const core::ElementIndex element = indexOf(*scene, 2);
    const auto view = controller.elementView(element);
    REQUIRE(view.has_value());
    CHECK(checked(view).poor.at(0));       // scaled Jacobian 0.2 < 0.3
    CHECK_FALSE(checked(view).poor.at(1)); // aspect ratio 2
    CHECK_FALSE(controller.elementView(indexOf(*scene, 4)).has_value()); // the bar

    // REQ-023-15
    panel.showElementQuality(fem::app::PropertyPanel::ElementQualityView{
        .element = element,
        .id = 2,
        .type = QStringLiteral("Tri3"),
        .quality = checked(view).quality,
        .poor = checked(view).poor,
    });
    flushDeletes();
    const auto* jacobian = panel.findChild<QLabel*>(QStringLiteral("quality0"));
    const auto* aspect = panel.findChild<QLabel*>(QStringLiteral("quality1"));
    REQUIRE(jacobian != nullptr);
    REQUIRE(aspect != nullptr);
    CHECK(jacobian->text() == QStringLiteral("0.2") + fem::app::qualityPoorSuffix());
    CHECK(aspect->text() == QStringLiteral("2"));

    panel.showElementQuality(std::nullopt);
    flushDeletes();
    CHECK(panel.findChild<QLabel*>(QStringLiteral("quality0")) == nullptr);
}

// --- main window (T10) ---

namespace {

// The main window, as the region tests drive it.
struct MainWindowUnderTest
{
    std::unique_ptr<fem::app::MainWindow> window;
    fem::app::DraftingController* drafting = nullptr;
    render::Viewport* viewport = nullptr;
    QualityController* quality = nullptr;

    MainWindowUnderTest()
    {
        fem::app::test::ensureWidgetsApplication();
        qputenv("FEM_RHI_BACKEND", "null");
        window = std::make_unique<fem::app::MainWindow>();
        drafting = window->findChild<fem::app::DraftingController*>();
        viewport = window->findChild<render::Viewport*>();
        quality = window->findChild<QualityController*>();
        REQUIRE(drafting != nullptr);
        REQUIRE(viewport != nullptr);
        REQUIRE(quality != nullptr);
    }

    [[nodiscard]] QAction* action(const QString& text) const
    {
        QAction* found = nullptr;
        for (QAction* a : window->findChildren<QAction*>()) {
            if (a->text() == text) {
                found = a;
            }
        }
        INFO("the action " << text.toStdString());
        REQUIRE(found != nullptr);
        return found;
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

    static bool waitUntil(const std::function<bool()>& done, int ms = 60000)
    {
        QElapsedTimer timer;
        timer.start();
        while (!done() && timer.elapsed() < ms) {
            QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
        }
        return done();
    }
};

} // namespace

// T10 (REQ-023-09, 10, 13): View > Color > By Quality and View > Mesh Quality.
TEST_CASE("the window has the mesh quality menu and dock", "[app][quality][window]")
{
    const MainWindowUnderTest w;
    w.action(QStringLiteral("By &Quality"))->trigger();
    CHECK(w.viewport->displayOptions().color == render::ColorMode::ByQuality);
    w.action(QStringLiteral("By &Dimension"))->trigger();
    CHECK(w.viewport->displayOptions().color == render::ColorMode::ByDimension);

    w.action(fem::app::qualityMetricName(QualityMetric::MinAngle))->trigger();
    CHECK(w.quality->metric() == QualityMetric::MinAngle);
    w.action(fem::app::qualityMetricName(QualityMetric::ScaledJacobian))->trigger();
    CHECK(w.quality->metric() == QualityMetric::ScaledJacobian);

    QAction* highlight = w.action(QStringLiteral("&Highlight Poor Elements"));
    const bool before = w.quality->highlight();
    highlight->trigger();
    CHECK(w.quality->highlight() != before);
    highlight->trigger();
    CHECK(w.quality->highlight() == before);

    auto* dock = w.window->findChild<QDockWidget*>(QStringLiteral("meshQuality"));
    REQUIRE(dock != nullptr);
    CHECK(dock->findChild<QualityPanel*>() != nullptr);
}

// T10 (REQ-023-12, 17, 18, 19): MESH gives the quality with the mesh, its
// report after the mesh report, and hides the progress when done.
TEST_CASE("MESH reports the quality of the mesh", "[app][quality][window][mesh]")
{
    const MainWindowUnderTest w;
    w.type({"RECTANG", "0,0", "4,2"});
    w.viewport->setDrawingSelection(std::vector{w.drafting->drawing().entities().back().id});
    w.type({"REGION"});
    if (w.drafting->isCommandActive()) {
        w.type({""});
    }
    w.type({"MESH", "0.5"});
    REQUIRE(MainWindowUnderTest::waitUntil([&] { return w.quality->quality() != nullptr; }));
    CHECK(w.quality->scene() == w.viewport->scene());
    CHECK(w.viewport->qualityDisplay().has_value());
    const QString history = w.history();
    const qsizetype report = history.indexOf(QStringLiteral("Mesh quality ("));
    CHECK(report > 0);
    CHECK(history.indexOf(QStringLiteral("Elements: ")) < report);
    CHECK(w.quality->stats().inverted == 0);
    CHECK(w.quality->stats().measured > 0);
    CHECK_FALSE(w.drafting->meshRunner()->isRunning());

    // REQ-023-15: one element selected shows its quality in the properties.
    fem::render::SelectionItems items;
    items[render::SelectionKind::Element] = {0};
    w.viewport->setSelection(items);
    auto* properties = w.window->findChild<fem::app::PropertyPanel*>();
    REQUIRE(properties != nullptr);
    REQUIRE(properties->elementQuality().has_value());
    CHECK(checked(properties->elementQuality()).element == 0);
    w.viewport->clearSelection();
    CHECK_FALSE(properties->elementQuality().has_value());
}

// T11 (REQ-023-21): the new texts have their pt_BR translation.
TEST_CASE("the texts of the mesh quality are translated", "[app][quality][i18n]")
{
    QFile file(QStringLiteral(FEMAPP_SOURCE_DIR "/src/app/i18n/femapp_pt_BR.ts"));
    REQUIRE(file.open(QIODevice::ReadOnly));
    const QString ts = QString::fromUtf8(file.readAll());
    const auto body = [&](const QString& context) {
        const qsizetype start =
            ts.indexOf(QStringLiteral("<name>") + context + QStringLiteral("</name>"));
        REQUIRE(start >= 0);
        return ts.mid(start, ts.indexOf(QStringLiteral("</context>"), start) - start);
    };
    const std::array<std::pair<const char*, std::vector<const char*>>, 4> expected{{
        {"fem::app::QualityText",
         {"Scaled Jacobian", "Aspect Ratio", "Minimum Angle", "Maximum Angle",
          "Mesh quality (%1 area, %2 volume elements):",
          "Warning: %1 inverted elements; the first is element %2.",
          "  %1: worst %2, %3 poor (%4).", "Meshing regions %1 of %2…", "Computing quality…",
          "No area or volume elements", " (poor)"}},
        {"fem::app::QualityPanel", {"Metric:", "Select Poor", "Zoom to Worst"}},
        {"fem::app::PropertyPanel", {"Element:", "Type:"}},
        {"fem::app::MainWindow",
         {"By &amp;Quality", "Mesh &amp;Quality", "&amp;Highlight Poor Elements"}},
    }};
    for (const auto& [context, sources] : expected) {
        const QString text = body(QString::fromLatin1(context));
        INFO(context);
        CHECK_FALSE(text.contains(QStringLiteral("type=\"unfinished\"")));
        CHECK_FALSE(text.contains(QStringLiteral("<translation></translation>")));
        for (const char* source : sources) {
            INFO(source);
            CHECK(text.contains(QStringLiteral("<source>") + QString::fromUtf8(source) +
                                QStringLiteral("</source>")));
        }
    }
}
