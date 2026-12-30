// Feature 025, T11 (REQ-025-06, 09 to 14, 17, 18, 20, 27): the 3D items in
// the window, on the offscreen platform: the menus, the assignment of a
// volume group, face loads, springs and supports on faces picked in the
// viewport (with the extension by angle) or on surface groups, the fields,
// the analysis settings, the progress and the report of the solver.

#include "analysis_settings_dialog.hpp"
#include "analysis_text.hpp"
#include "check_issues.hpp"
#include "fields.hpp"
#include "frame_document.hpp"
#include "main_window.hpp"
#include "model_controller.hpp"
#include "solid_text.hpp"
#include "widgets_application.hpp"

#include <fem/core/mesh_builder.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/render/mesh_scene.hpp>
#include <fem/render/viewport.hpp>

#include <QAction>
#include <QApplication>
#include <QComboBox>
#include <QDialog>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMenu>
#include <QSpinBox>
#include <QString>
#include <QStringList>
#include <QTimer>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

namespace {

namespace s = fem::setup;
namespace c = fem::core;
using fem::app::MainWindow;
using fem::app::ModelController;

struct Window
{
    std::unique_ptr<MainWindow> window;
    ModelController* model = nullptr;
    fem::render::Viewport* viewport = nullptr;

    Window()
    {
        fem::app::test::ensureWidgetsApplication();
        qputenv("FEM_RHI_BACKEND", "null");
        window = std::make_unique<MainWindow>();
        window->setQuietMessages(true);
        model = window->findChild<ModelController*>();
        viewport = window->findChild<fem::render::Viewport*>();
        REQUIRE(model != nullptr);
        REQUIRE(viewport != nullptr);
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

void trigger(const Window& w, const QString& menu, const QString& action)
{
    actionIn(*menuOf(*w.window, menu), action)->trigger();
}

// Accepts the next modal dialog as it opens, checking the first group of
// its list when it has one.
void acceptNextDialog(bool checkFirstGroup = false,
                      const std::function<void(QDialog&)>& inspect = nullptr)
{
    auto attempt = std::make_shared<std::function<void()>>();
    *attempt = [attempt, checkFirstGroup, inspect] {
        if (auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget())) {
            if (inspect) {
                inspect(*dialog);
            }
            if (checkFirstGroup) {
                if (auto* list = dialog->findChild<QListWidget*>(); list && list->count() > 0) {
                    list->item(0)->setCheckState(Qt::Checked);
                }
            }
            dialog->accept();
            return;
        }
        QTimer::singleShot(10, *attempt);
    };
    QTimer::singleShot(0, *attempt);
}

void press(fem::render::Viewport& viewport, Qt::Key key)
{
    QKeyEvent event(QEvent::KeyPress, key, Qt::NoModifier);
    QCoreApplication::sendEvent(&viewport, &event);
}

// Two Hex8 side by side, [0, 2] x [0, 1] x [0, 1], in the volume group
// "block"; with `left`, a Quad4 on x = 0 in the surface group "left".
std::shared_ptr<const c::Mesh> blockMesh(bool left)
{
    c::MeshBuilder builder;
    for (int k = 0; k < 2; ++k) {
        for (int j = 0; j < 2; ++j) {
            for (int i = 0; i < 3; ++i) {
                REQUIRE(builder.addNode(1 + i + (3 * j) + (6 * k), Eigen::Vector3d(i, j, k))
                            .has_value());
            }
        }
    }
    const auto id = [](int i, int j, int k) { return c::ExternalId{1 + i + (3 * j) + (6 * k)}; };
    std::vector<c::ElementHandle> hexes;
    for (int i = 0; i < 2; ++i) {
        const std::array<c::ExternalId, 8> nodes{id(i, 0, 0),     id(i + 1, 0, 0), id(i + 1, 1, 0),
                                                 id(i, 1, 0),     id(i, 0, 1),     id(i + 1, 0, 1),
                                                 id(i + 1, 1, 1), id(i, 1, 1)};
        auto handle = builder.addElement(c::ElementType::Hex8, 1 + i, nodes);
        REQUIRE(handle.has_value());
        hexes.push_back(*handle);
    }
    REQUIRE(builder.addGroup("block", 3, hexes).has_value());
    if (left) {
        const std::array<c::ExternalId, 4> nodes{id(0, 0, 0), id(0, 1, 0), id(0, 1, 1),
                                                 id(0, 0, 1)};
        auto quad = builder.addElement(c::ElementType::Quad4, 10, nodes);
        REQUIRE(quad.has_value());
        REQUIRE(builder.addGroup("left", 2, {*quad}).has_value());
    }
    auto mesh = builder.build();
    REQUIRE(mesh.has_value());
    return std::make_shared<const c::Mesh>(std::move(*mesh));
}

// The block meshed and a material "steel".
void loadBlock(const Window& w, bool left = false)
{
    s::Document& d = w.model->documentForIds();
    fem::setup::test::added(d, s::addItem(d, s::MaterialItem{.id = {},
                                                             .data = {.name = "steel",
                                                                      .youngsModulus = 2.0e8,
                                                                      .poissonsRatio = 0.3},
                                                             .standard = {},
                                                             .grade = {},
                                                             .properties = {}}));
    w.model->meshImported(fem::render::buildMeshScene(blockMesh(left)));
    REQUIRE(w.model->meshHasSolids());
}

// The outer face of element `element` whose vertices all have coordinate
// `axis` equal to `value`.
c::FaceRef outerFace(const c::Mesh& mesh, c::ElementIndex element, int axis, double value)
{
    for (const c::SurfaceFace& f : c::extractSurface(mesh).faces3d) {
        if (f.element != element) {
            continue;
        }
        const c::FaceRef ref{.element = element, .face = f.face};
        const auto nodes = c::faceNodes(mesh, ref);
        if (std::ranges::all_of(
                nodes, [&](c::NodeIndex n) { return mesh.nodeCoordinates(n)(axis) == value; })) {
            return ref;
        }
    }
    FAIL("no such face");
    return {};
}

s::FaceTarget targetOf(const c::Mesh& mesh, const c::FaceRef& face)
{
    return {.element = mesh.elementId(face.element), .face = face.face};
}

template <typename T>
std::vector<T> itemsOf(const ModelController& model)
{
    std::vector<T> found;
    for (const s::Item& item : model.document().items()) {
        if (const auto* t = std::get_if<T>(&item)) {
            found.push_back(*t);
        }
    }
    return found;
}

std::vector<s::LoadItem> faceLoadsOf(const ModelController& model)
{
    std::vector<s::LoadItem> found;
    for (const s::LoadItem& load : itemsOf<s::LoadItem>(model)) {
        if (std::holds_alternative<s::FaceLoad>(load.action)) {
            found.push_back(load);
        }
    }
    return found;
}

QStringList labelsOf(const s::Item& item, const s::Document& document)
{
    QStringList labels;
    for (const fem::app::Field& f : fem::app::fieldsOf(item, document)) {
        labels.append(f.label);
    }
    return labels;
}

const QString kModel = QStringLiteral("&Model");
const QString kLoads = QStringLiteral("Add &load");
const QString kSprings = QStringLiteral("S&prings");

} // namespace

TEST_CASE("the menus of 3D elasticity", "[solid][solid_ui]")
{
    const Window w;
    const QMenu* model = menuOf(*w.window, kModel);
    actionIn(*model, QStringLiteral("Assign Sol&ids..."));
    actionIn(*model, QStringLiteral("Pick Mesh &Faces"));
    CHECK(actionIn(*model, QStringLiteral("E&xtend Face Pick by Angle"))->isCheckable());
    actionIn(*model, QStringLiteral("Face Pick An&gle..."));
    actionIn(*menuOf(*w.window, kSprings), QStringLiteral("&Face Spring..."));
    const QMenu* loads = menuOf(*w.window, kLoads);
    actionIn(*loads, QStringLiteral("&Face Pressure..."));
    actionIn(*loads, QStringLiteral("Face Tr&action..."));
    actionIn(*loads, QStringLiteral("S&olid Initial Strain..."));
}

TEST_CASE("a volume group assigned as 3D elements", "[solid][solid_ui]")
{
    const Window w;
    loadBlock(w);
    acceptNextDialog(true);
    trigger(w, kModel, QStringLiteral("Assign Sol&ids..."));
    const auto solids = itemsOf<s::SolidAssignmentItem>(*w.model);
    REQUIRE(solids.size() == 1);
    CHECK(solids.front().targets.groups ==
          std::vector{s::GroupTarget{.name = "block", .dimension = 3}});
    CHECK(solids.front().data.material == "steel");
    CHECK(solids.front().data.hex == c::HexFormulation::IncompatibleModes);
    // REQ-025-06: material and formulation of the Hex8.
    CHECK(labelsOf(solids.front(), w.model->document()) ==
          QStringList{QStringLiteral("Material"), QStringLiteral("Hex8 formulation"),
                      QStringLiteral("Integration")}); // REQ-028-10

    // A solid initial strain on the volume group: six components.
    acceptNextDialog(true);
    trigger(w, kLoads, QStringLiteral("S&olid Initial Strain..."));
    const auto loads = itemsOf<s::LoadItem>(*w.model);
    REQUIRE(loads.size() == 1);
    CHECK(std::holds_alternative<c::SolidInitialStrain>(loads.front().action));
    CHECK(loads.front().targets.groups ==
          std::vector{s::GroupTarget{.name = "block", .dimension = 3}});
    CHECK(labelsOf(loads.front(), w.model->document()) ==
          QStringList{QStringLiteral("εx"), QStringLiteral("εy"), QStringLiteral("εz"),
                      QStringLiteral("γxy"), QStringLiteral("γyz"), QStringLiteral("γzx")});
}

TEST_CASE("a face pressure on faces picked in the viewport", "[solid][solid_ui]")
{
    const Window w;
    loadBlock(w);
    const c::Mesh& mesh = *w.model->mesh().mesh;
    const c::FaceRef top = outerFace(mesh, 0, 2, 1.0);
    const c::FaceRef bottom = outerFace(mesh, 0, 2, 0.0);
    trigger(w, kLoads, QStringLiteral("&Face Pressure..."));
    // No face chosen and no surface group: the pick starts.
    REQUIRE(w.viewport->facePickMode());
    emit w.viewport->faceClicked(bottom, false);
    // A plain click replaces; Shift adds and removes.
    emit w.viewport->faceClicked(top, false);
    emit w.viewport->faceClicked(bottom, true);
    emit w.viewport->faceClicked(bottom, true);
    acceptNextDialog();
    press(*w.viewport, Qt::Key_Return);
    CHECK_FALSE(w.viewport->facePickMode());
    auto loads = faceLoadsOf(*w.model);
    REQUIRE(loads.size() == 1);
    CHECK(loads.front().targets.faces == std::vector{targetOf(mesh, top)});
    CHECK(loads.front().targets.meshGeneration == w.model->mesh().generation);
    const auto& load = std::get<s::FaceLoad>(loads.front().action);
    CHECK(load.kind == c::FaceLoad::Kind::Pressure);
    CHECK(labelsOf(loads.front(), w.model->document()) ==
          QStringList{QStringLiteral("Kind"), QStringLiteral("p")});

    // Esc cancels: nothing more.
    trigger(w, kLoads, QStringLiteral("Face Tr&action..."));
    REQUIRE(w.viewport->facePickMode());
    emit w.viewport->faceClicked(top, false);
    press(*w.viewport, Qt::Key_Escape);
    CHECK_FALSE(w.viewport->facePickMode());
    CHECK(faceLoadsOf(*w.model).size() == 1);
}

TEST_CASE("faces extended by angle, for a face spring and a support", "[solid][solid_ui]")
{
    const Window w;
    loadBlock(w);
    const c::Mesh& mesh = *w.model->mesh().mesh;
    const c::FaceRef top0 = outerFace(mesh, 0, 2, 1.0);
    const c::FaceRef top1 = outerFace(mesh, 1, 2, 1.0);
    actionIn(*menuOf(*w.window, kModel), QStringLiteral("E&xtend Face Pick by Angle"))
        ->setChecked(true);
    trigger(w, kModel, QStringLiteral("Pick Mesh &Faces"));
    REQUIRE(w.viewport->facePickMode());
    // REQ-025-09: the top of the block is flat: both elements; the sides
    // are at 90 degrees.
    emit w.viewport->faceClicked(top0, false);
    press(*w.viewport, Qt::Key_Enter);
    CHECK_FALSE(w.viewport->facePickMode());

    // The faces chosen go to the face spring.
    acceptNextDialog();
    trigger(w, kSprings, QStringLiteral("&Face Spring..."));
    auto springs = itemsOf<s::SpringItem>(*w.model);
    REQUIRE(springs.size() == 1);
    auto faces = springs.front().targets.faces;
    std::ranges::sort(faces, {}, &s::FaceTarget::element);
    CHECK(faces == std::vector{targetOf(mesh, top0), targetOf(mesh, top1)});
    CHECK(fem::app::springOnFaces(springs.front()));
    CHECK(labelsOf(springs.front(), w.model->document()) ==
          QStringList{QStringLiteral("Axes"), QStringLiteral("kx"), QStringLiteral("ky"),
                      QStringLiteral("kz")});
    s::Item normal = springs.front();
    std::get<s::SpringItem>(normal).axes = c::EdgeAxes::NormalTangent;
    CHECK(labelsOf(normal, w.model->document()) ==
          QStringList{QStringLiteral("Axes"), QStringLiteral("kn"), QStringLiteral("kt")});

    // REQ-025-12: a support on the faces chosen (a plain click: one face).
    actionIn(*menuOf(*w.window, kModel), QStringLiteral("E&xtend Face Pick by Angle"))
        ->setChecked(false);
    trigger(w, kModel, QStringLiteral("Pick Mesh &Faces"));
    emit w.viewport->faceClicked(top1, false);
    press(*w.viewport, Qt::Key_Return);
    acceptNextDialog();
    trigger(w, QStringLiteral("&Supports"), QStringLiteral("&Fixed..."));
    const auto supports = itemsOf<s::SupportItem>(*w.model);
    REQUIRE(supports.size() == 1);
    CHECK(supports.front().targets.faces == std::vector{targetOf(mesh, top1)});
}

TEST_CASE("a face traction on a surface group", "[solid][solid_ui]")
{
    const Window w;
    loadBlock(w, true);
    // With surface groups, the dialog offers them: no pick.
    acceptNextDialog(true);
    trigger(w, kLoads, QStringLiteral("Face Tr&action..."));
    CHECK_FALSE(w.viewport->facePickMode());
    const auto loads = faceLoadsOf(*w.model);
    REQUIRE(loads.size() == 1);
    CHECK(loads.front().targets.groups ==
          std::vector{s::GroupTarget{.name = "left", .dimension = 2}});
    CHECK(std::get<s::FaceLoad>(loads.front().action).kind == c::FaceLoad::Kind::Traction);
    CHECK(labelsOf(loads.front(), w.model->document()) ==
          QStringList{QStringLiteral("Kind"), QStringLiteral("Traction")});
}

TEST_CASE("a face spring on a surface group", "[solid][solid_ui]")
{
    const Window w;
    loadBlock(w, true);
    // REQ-025-13: no face picked, the surface groups to check: the dialog
    // shows the fields of a face spring all the same.
    QStringList shown;
    acceptNextDialog(true, [&shown](QDialog& dialog) {
        for (const QLabel* label : dialog.findChildren<QLabel*>()) {
            shown.append(label->text());
        }
    });
    trigger(w, kSprings, QStringLiteral("&Face Spring..."));
    CHECK_FALSE(w.viewport->facePickMode());
    CHECK(shown.contains(QStringLiteral("Axes")));
    CHECK(shown.contains(QStringLiteral("kz")));
    CHECK_FALSE(shown.contains(QStringLiteral("Rotational")));
    const QString perArea = QString::fromStdString(
        s::unitLabel(w.model->document().units(), s::Quantity{.force = 1, .length = -3}));
    CHECK(shown.contains(perArea));
    const auto springs = itemsOf<s::SpringItem>(*w.model);
    REQUIRE(springs.size() == 1);
    CHECK(springs.front().targets.groups ==
          std::vector{s::GroupTarget{.name = "left", .dimension = 2}});
    CHECK(fem::app::springOnFaces(springs.front()));
    CHECK(labelsOf(springs.front(), w.model->document()) ==
          QStringList{QStringLiteral("Axes"), QStringLiteral("kx"), QStringLiteral("ky"),
                      QStringLiteral("kz")});
}

TEST_CASE("the solver in the analysis settings", "[solid][solid_ui]")
{
    fem::app::test::ensureWidgetsApplication();
    s::AnalysisSettings start;
    start.solver = s::SolverChoice::Iterative;
    start.solverTolerance = 1e-6;
    start.solverIterations = 500;
    start.gpu = fem::setup::GpuChoice::Off;
    const fem::app::AnalysisSettingsDialog dialog(start);
    CHECK(dialog.settings() == start);
    auto* solver = dialog.findChild<QComboBox*>(QStringLiteral("solver"));
    CHECK(solver->count() == 3);
    CHECK(solver->itemText(0) == QStringLiteral("Automatic"));
    solver->setCurrentIndex(static_cast<int>(s::SolverChoice::Direct));
    CHECK(dialog.settings().solver == s::SolverChoice::Direct);
    // REQ-038-10: the graphics card, of no use to the direct solver.
    auto* gpu = dialog.findChild<QComboBox*>(QStringLiteral("gpu"));
    CHECK(gpu->isHidden());
    gpu->setCurrentIndex(0);
    CHECK(dialog.settings().gpu == s::GpuChoice::Auto);
    // REQ-025-17: automatic by default, 0 iterations meaning automatic.
    CHECK(fem::app::AnalysisSettingsDialog(s::AnalysisSettings{}).settings() ==
          s::AnalysisSettings{});
}

TEST_CASE("the progress and the report of the solver", "[solid][solid_ui]")
{
    // REQ-025-18: the iteration and the residual of the iterative solver.
    c::RunProgress progress;
    progress.stage = c::RunStage::Solution;
    progress.iteration = 120;
    progress.residual = 3.5e-5;
    CHECK(fem::app::progressText(QStringLiteral("G"), 0, 1, progress, false) ==
          QStringLiteral("Analysing G: solution: iteration 120, residual 3.50e-05"));
    progress.residual = -1.0;
    progress.iteration = 0;
    CHECK(fem::app::progressText(QStringLiteral("G"), 0, 1, progress, false) ==
          QStringLiteral("Analysing G: solution"));

    // REQ-025-20: the solver, the iterations, the residual, dofs, times.
    c::StaticResult::SolverReport report;
    CHECK(fem::app::solverReportLines(report).isEmpty());
    report.iterative = true;
    report.dofs = 3000;
    report.iterations = 87;
    report.residual = 6.2e-9;
    report.assembly = 0.5;
    report.factorization = 0.01;
    report.solution = 1.25;
    report.recovery = 0.2;
    CHECK(fem::app::solverReportLines(report) ==
          QStringList{QStringLiteral("Solver: iterative, 87 iterations, residual 6.20e-09"),
                      QStringLiteral("Degrees of freedom: 3000"),
                      QStringLiteral("Times: assembly 0.5 s, factorization 0.01 s, solution "
                                     "1.25 s, recovery 0.2 s")});
    report.iterative = false;
    CHECK(fem::app::solverReportLines(report).front() == QStringLiteral("Solver: direct"));
    // REQ-038-11: the device, why not the card, and the memory.
    report.threads = 12;
    report.factorBytes = std::int64_t{300} << 20U;
    report.fallback = "No GPU was found.";
    const QStringList lines = fem::app::solverReportLines(report);
    CHECK(lines.contains(QStringLiteral("Device: processor, 12 threads")));
    CHECK(lines.contains(QStringLiteral("The graphics card was not used: No GPU was found.")));
    CHECK(lines.contains(QStringLiteral("Memory of the factor: 300 MB")));
    report.device = "Card X";
    CHECK(fem::app::solverReportLines(report).contains(QStringLiteral("Device: Card X")));
}

TEST_CASE("the texts of the issues of faces", "[solid][solid_ui]")
{
    const s::BuildIssue unmatched{.severity = s::Severity::Warning,
                                  .kind = s::IssueKind::UnmatchedFaces,
                                  .item = std::nullopt,
                                  .detail = "3:left"};
    CHECK(fem::app::issueText(unmatched) ==
          QStringLiteral("Faces of the surface group \"left\" (3 mesh face(s)) are not faces of "
                         "any 3D element: they are left out."));
    const s::BuildIssue stale{.severity = s::Severity::Error,
                              .kind = s::IssueKind::StaleFaces,
                              .item = std::nullopt,
                              .detail = {}};
    CHECK(fem::app::issueText(stale) == fem::app::staleFacesText());
    CHECK(fem::app::solidQuantityName(c::ResultQuantity::Gzx) == QStringLiteral("γzx"));
    CHECK(fem::app::solidQuantityName(c::ResultQuantity::Ux).isEmpty());
}
