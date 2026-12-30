#include "main_window.hpp"

#include "analysis_job.hpp"
#include "analysis_settings_dialog.hpp"
#include "analysis_text.hpp"
#include "cad_job.hpp"
#include "cad_report_dialog.hpp"
#include "cad_text.hpp"
#include "check_panel.hpp"
#include "command_line_widget.hpp"
#include "dim_style_model.hpp"
#include "dim_style_panel.hpp"
#include "drafting_controller.hpp"
#include "drafting_settings_dialog.hpp"
#include "drawing_undo_command.hpp"
#include "engine_text.hpp"
#include "instant_bar.hpp"
#include "language.hpp"
#include "layer_model.hpp"
#include "layer_panel.hpp"
#include "line_mesh_text.hpp"
#include "mesh_import.hpp"
#include "mesh_runner.hpp"
#include "model_controller.hpp"
#include "model_dialogs.hpp"
#include "model_section_view.hpp"
#include "model_tree.hpp"
#include "plane_text.hpp"
#include "project_job.hpp"
#include "project_session.hpp"
#include "property_panel.hpp"
#include "quality_controller.hpp"
#include "quality_panel.hpp"
#include "quality_text.hpp"
#include "recent_files.hpp"
#include "result_display_bar.hpp"
#include "result_view.hpp"
#include "results_panel.hpp"
#include "section_geometry.hpp"
#include "shell_text.hpp"
#include "solid_text.hpp"
#include "time_history_panel.hpp"
#include "transient_ranges.hpp"
#include "ucs_model.hpp"
#include "ucs_panel.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/version.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/sweep.hpp>
#include <fem/io/vtu_export.hpp>
#include <fem/mesher/line_mesher.hpp>
#include <fem/render/camera.hpp>
#include <fem/render/display_options.hpp>
#include <fem/render/face_pick.hpp>
#include <fem/render/gpu_solver.hpp>
#include <fem/render/mesh_scene.hpp>
#include <fem/render/selection.hpp>
#include <fem/render/solid_face_pick.hpp>
#include <fem/render/viewport.hpp>
#include <fem/setup/editing.hpp>
#include <fem/setup/surface_groups.hpp>
#include <fem/setup/units.hpp>

#include <QAction>
#include <QActionGroup>
#include <QCloseEvent>
#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QDockWidget>
#include <QDragEnterEvent>
#include <QDropEvent>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QInputDialog>
#include <QKeyEvent>
#include <QKeySequence>
#include <QLabel>
#include <QLineEdit>
#include <QLocale>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QMimeData>
#include <QMouseEvent>
#include <QPointer>
#include <QProgressBar>
#include <QProgressDialog>
#include <QPushButton>
#include <QSettings>
#include <QSignalBlocker>
#include <QStatusBar>
#include <QString>
#include <QStringList>
#include <QStyle>
#include <QTableView>
#include <QTimer>
#include <QToolButton>
#include <QTreeView>
#include <QUndoStack>
#include <QUrl>
#include <QVBoxLayout>
#include <QWidget>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iostream>
#include <iterator>
#include <numbers>
#include <span>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace fem::app {

namespace {
constexpr int kDefaultWidth = 1280;
constexpr int kDefaultHeight = 800;
// The groups of points, and of surfaces with 3D elements (MainWindow::nodeGroups).
constexpr int kNodeGroups = -1;
constexpr int kFailureMessageMargin = 24;
constexpr int kProgressWidth = 120;
constexpr int kAnalysisProgressMs = 100; // REQ-011-07 (design §5.4)
constexpr int kPercent = 100;

const QString kBinarySuffix = QStringLiteral(".femapp");
const QString kTextSuffix = QStringLiteral(".femapp.json");

// The shape of the solid or of the surface `id`; null when it is neither.
std::shared_ptr<const geom::SolidShape> shapeOf(const geom::Drawing& drawing, geom::EntityId id)
{
    const geom::Entity* entity = drawing.find(id);
    if (entity == nullptr) {
        return nullptr;
    }
    if (const auto* surface = std::get_if<geom::SurfaceEntity>(&entity->shape)) {
        return surface->shape;
    }
    const auto* solid = std::get_if<geom::SolidEntity>(&entity->shape);
    return solid != nullptr ? solid->shape : nullptr;
}

// The questions asked with the dialogs of Qt.
class DialogPrompts : public ProjectPrompts
{
    Q_DECLARE_TR_FUNCTIONS(fem::app::MainWindow)

public:
    Answer askToSave(QWidget* parent, const QString& name) override
    {
        const auto answer = QMessageBox::warning(
            parent, tr("Unsaved changes"), tr("Save the changes to %1?").arg(name),
            QMessageBox::Save | QMessageBox::Discard | QMessageBox::Cancel, QMessageBox::Save);
        if (answer == QMessageBox::Save) {
            return Answer::Save;
        }
        return answer == QMessageBox::Discard ? Answer::Discard : Answer::Cancel;
    }

    RecoveryAnswer askToRecover(QWidget* parent, const QString& original,
                                const QDateTime& saved) override
    {
        const QString name =
            original.isEmpty() ? tr("an untitled project") : QDir::toNativeSeparators(original);
        QMessageBox box(
            QMessageBox::Warning, tr("Recover Project"),
            tr("femapp did not close normally. A recovery copy of %1 was saved on "
               "%2.\n\nRecover it?")
                .arg(name, QLocale().toString(saved.toLocalTime(), QLocale::ShortFormat)),
            QMessageBox::NoButton, parent);
        QPushButton* recover = box.addButton(tr("&Recover"), QMessageBox::AcceptRole);
        box.addButton(QMessageBox::Discard);
        box.setDefaultButton(recover);
        box.exec();
        return box.clickedButton() == recover ? RecoveryAnswer::Recover : RecoveryAnswer::Discard;
    }

    QString exportPath(QWidget* parent, const QString& suggested) override
    {
        return QFileDialog::getSaveFileName(parent, tr("Export VTU"), suggested,
                                            tr("VTK unstructured grid (*.vtu)"));
    }

    QString openPath(QWidget* parent) override
    {
        return QFileDialog::getOpenFileName(
            parent, tr("Open Project"), QString(),
            tr("femapp projects (*.femapp *.femapp.json);;All files (*)"));
    }

    std::optional<Target> savePath(QWidget* parent, const QString& suggested,
                                   io::ProjectFormat format) override
    {
        const QString binary = tr("femapp project (*.femapp)");
        const QString text = tr("femapp text project (*.femapp.json)");
        QString filter = format == io::ProjectFormat::Text ? text : binary;
        const QString path =
            QFileDialog::getSaveFileName(parent, tr("Save Project As"), suggested,
                                         binary + QStringLiteral(";;") + text, &filter);
        if (path.isEmpty()) {
            return std::nullopt;
        }
        const io::ProjectFormat chosen =
            filter == text ? io::ProjectFormat::Text : io::ProjectFormat::Binary;
        return Target{.path = projectPathFor(path, chosen), .format = chosen};
    }

    QString cadImportPath(QWidget* parent) override
    {
        return QFileDialog::getOpenFileName(parent, tr("Import CAD"), QString(), cadImportFilter());
    }

    QString cadExportPath(QWidget* parent, const QString& suggested) override
    {
        // exportCad completes the extension.
        return QFileDialog::getSaveFileName(parent, tr("Export CAD"), suggested, cadExportFilter());
    }

    std::optional<bool> askExportSelection(QWidget* parent, int count) override
    {
        QMessageBox box(
            QMessageBox::Question, tr("Export CAD"),
            tr("Export only the %n object(s) selected, or all of the drawing?", nullptr, count),
            QMessageBox::Cancel, parent);
        QPushButton* selection = box.addButton(tr("&Selection"), QMessageBox::AcceptRole);
        QPushButton* all = box.addButton(tr("&All"), QMessageBox::AcceptRole);
        box.setDefaultButton(selection);
        box.exec();
        if (box.clickedButton() == selection) {
            return true;
        }
        if (box.clickedButton() == all) {
            return false;
        }
        return std::nullopt;
    }
};

// REQ-014-11: the extension only chooses between opening a project and
// importing a mesh; the content gives the format of a project.
bool isProjectFile(const QString& path)
{
    return path.endsWith(kBinarySuffix, Qt::CaseInsensitive) ||
           path.endsWith(kTextSuffix, Qt::CaseInsensitive);
}

// REQ-004-02, REQ-014-11: the first local file ending in .msh, .femapp or
// .femapp.json, in any case.
QString droppedFile(const QMimeData* data)
{
    if (data == nullptr || !data->hasUrls()) {
        return {};
    }
    for (const QUrl& url : data->urls()) {
        const QString path = url.toLocalFile();
        if (!path.isEmpty() &&
            (path.endsWith(QStringLiteral(".msh"), Qt::CaseInsensitive) || isProjectFile(path))) {
            return path;
        }
    }
    return {};
}
// REQ-014-14, 20: the format of `path` by its content; by its extension
// when it cannot be read.
io::ProjectFormat projectFormatOfFile(const QString& path)
{
    QFile file(path);
    if (file.open(QIODevice::ReadOnly)) {
        constexpr qint64 kHead = 4096;
        const QByteArray head = file.read(kHead);
        if (const auto format = io::projectFormatOf(
                std::string_view(head.constData(), static_cast<std::size_t>(head.size())))) {
            return *format;
        }
    }
    return path.endsWith(kTextSuffix, Qt::CaseInsensitive) ? io::ProjectFormat::Text
                                                           : io::ProjectFormat::Binary;
}

} // namespace

QString projectPathFor(const QString& path, io::ProjectFormat format)
{
    QString stem = path;
    if (stem.endsWith(kTextSuffix, Qt::CaseInsensitive)) {
        stem.chop(kTextSuffix.size());
    } else if (stem.endsWith(kBinarySuffix, Qt::CaseInsensitive)) {
        stem.chop(kBinarySuffix.size());
    } else {
        return path + (format == io::ProjectFormat::Text ? kTextSuffix : kBinarySuffix);
    }
    // The extension typed, in its case, when it is the format's.
    const QString typed = path.mid(stem.size());
    const QString wanted = format == io::ProjectFormat::Text ? kTextSuffix : kBinarySuffix;
    return stem + (typed.compare(wanted, Qt::CaseInsensitive) == 0 ? typed : wanted);
}

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent)
{
    setWindowTitle(QStringLiteral("femapp"));
    resize(kDefaultWidth, kDefaultHeight);

    // REQ-002-01: the 3D viewport is the central area of the window.
    //
    // It is created first and without a parent on purpose. Qt switches a
    // top-level window to GPU composition when a QRhiWidget is reparented into
    // it; a viewport constructed directly as a child of a window whose native
    // handle already exists (which the menu bar can cause on macOS) would be
    // left without a QRhi.
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): setCentralWidget takes ownership.
    auto* viewport = new render::Viewport;
    m_viewport = viewport;
    setCentralWidget(viewport);

    QMenu* fileMenu = menuBar()->addMenu(tr("&File"));
    fileMenu->setObjectName(QStringLiteral("fileMenu"));

    createDraftingUi();
    createModelUi();
    createEditMenu();
    createViewMenu();
    createDraftingMenus();
    createModelMenu();
    createAnalysisMenu();
    createFileMenu();
    createQualityUi();

    QMenu* helpMenu = menuBar()->addMenu(tr("&Help"));
    QAction* aboutAction = helpMenu->addAction(tr("&About femapp"), this, &MainWindow::showAbout);
    aboutAction->setMenuRole(QAction::AboutRole);

    statusBar()->showMessage(tr("Ready"));
    // REQ-004-04, 08, 27
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by their Qt parents.
    m_progress = new QProgressBar(this);
    m_progress->setRange(0, 0);
    m_progress->setMaximumWidth(kProgressWidth);
    m_progress->hide();
    m_meshInfo = new QLabel(this);
    m_selectionInfo = new QLabel(this);
    m_import = new MeshImport(this);
    // Feature 020: the CAD import and export.
    m_cad = new CadJob(this);
    connect(m_cad, &CadJob::progress, this, [this](double fraction) {
        if (m_cadProgress) {
            m_cadProgress->setValue(static_cast<int>(std::lround(fraction * 1000.0)));
        }
    });
    connect(m_cad, &CadJob::imported, this, &MainWindow::cadImportDone);
    connect(m_cad, &CadJob::exported, this, &MainWindow::cadExportDone);
    connect(m_cad, &CadJob::failed, this, &MainWindow::cadJobFailed);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    statusBar()->addPermanentWidget(m_selectionInfo);
    statusBar()->addPermanentWidget(m_meshInfo);
    statusBar()->addPermanentWidget(m_progress);
    setAcceptDrops(true);

    connect(m_import, &MeshImport::finished, this, &MainWindow::meshImported);
    connect(m_import, &MeshImport::failed, this, &MainWindow::meshFailed);
    connect(m_viewport, &render::Viewport::sceneShown, this, &MainWindow::meshShown);
    connect(m_viewport, &render::Viewport::selectionChanged, this, &MainWindow::showSelection);

    connect(m_viewport, &render::Viewport::frameRendered, this, &MainWindow::viewportFrameRendered);
    // Queued: the handler replaces the viewport, which must not happen while
    // the viewport is still emitting the signal.
    connect(m_viewport, &render::Viewport::backendUnavailable, this,
            &MainWindow::showViewportFailure, Qt::QueuedConnection);
    if (!m_viewport->isAvailable()) {
        showViewportFailure(m_viewport->unavailableReason());
    }
}

bool MainWindow::isViewportAvailable() const
{
    return !m_viewport.isNull();
}

void MainWindow::createViewMenu()
{
    using render::StandardView;

    QMenu* viewMenu = menuBar()->addMenu(tr("&View"));
    m_viewMenu = viewMenu;

    struct ViewEntry
    {
        QString text;
        StandardView view;
        Qt::Key key;
    };
    // REQ-002-17. Shortcuts use a modifier so that plain keys stay free for
    // the drafting command line.
    const std::array<ViewEntry, 7> views = {{
        {.text = tr("&Front"), .view = StandardView::Front, .key = Qt::Key_1},
        {.text = tr("&Back"), .view = StandardView::Back, .key = Qt::Key_2},
        {.text = tr("&Left"), .view = StandardView::Left, .key = Qt::Key_3},
        {.text = tr("&Right"), .view = StandardView::Right, .key = Qt::Key_4},
        {.text = tr("&Top"), .view = StandardView::Top, .key = Qt::Key_5},
        {.text = tr("B&ottom"), .view = StandardView::Bottom, .key = Qt::Key_6},
        {.text = tr("&Isometric"), .view = StandardView::Isometric, .key = Qt::Key_7},
    }};
    for (const ViewEntry& entry : views) {
        const StandardView view = entry.view;
        QAction* action = viewMenu->addAction(entry.text, m_viewport,
                                              [this, view] { m_viewport->setStandardView(view); });
        action->setShortcut(QKeySequence(Qt::CTRL | entry.key));
        m_viewActions.append(action);
    }

    viewMenu->addSeparator();

    // REQ-002-16
    QAction* orthographic = viewMenu->addAction(tr("Orthographic &Projection"));
    orthographic->setCheckable(true);
    orthographic->setChecked(m_viewport->projection() == render::Projection::Orthographic);
    orthographic->setShortcut(QKeySequence(Qt::CTRL | Qt::SHIFT | Qt::Key_O));
    connect(orthographic, &QAction::toggled, m_viewport, [this](bool checked) {
        m_viewport->setProjection(checked ? render::Projection::Orthographic
                                          : render::Projection::Perspective);
    });
    m_viewActions.append(orthographic);
    m_orthographicAction = orthographic;

    // REQ-002-18
    QAction* fitAll = viewMenu->addAction(tr("Fit &All"), m_viewport, &render::Viewport::fitAll);
    fitAll->setShortcut(QKeySequence(Qt::Key_Home));
    m_viewActions.append(fitAll);

    viewMenu->addSeparator();

    // REQ-004-11: display modes.
    QMenu* displayMenu = viewMenu->addMenu(tr("&Display"));
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by its Qt parent.
    auto* displayGroup = new QActionGroup(displayMenu);
    struct DisplayEntry
    {
        QString text;
        render::DisplayMode mode;
    };
    const std::array<DisplayEntry, 3> displayModes = {{
        {.text = tr("Shaded with &Edges"), .mode = render::DisplayMode::ShadedWithEdges},
        {.text = tr("&Shaded"), .mode = render::DisplayMode::Shaded},
        {.text = tr("&Wireframe"), .mode = render::DisplayMode::Wireframe},
    }};
    for (std::size_t k = 0; k < displayModes.size(); ++k) {
        const DisplayEntry& entry = displayModes.at(k);
        const render::DisplayMode mode = entry.mode;
        QAction* action = displayMenu->addAction(
            entry.text, m_viewport, [this, mode] { m_viewport->setDisplayMode(mode); });
        action->setCheckable(true);
        action->setChecked(mode == m_viewport->displayOptions().mode);
        displayGroup->addAction(action);
        m_viewActions.append(action);
        m_displayActions.at(k) = action;
    }

    // REQ-004-14: colors.
    QMenu* colorMenu = viewMenu->addMenu(tr("&Color"));
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by its Qt parent.
    auto* colorGroup = new QActionGroup(colorMenu);
    struct ColorEntry
    {
        QString text;
        render::ColorMode mode;
    };
    const std::array<ColorEntry, 3> colorModes = {{
        {.text = tr("By &Dimension"), .mode = render::ColorMode::ByDimension},
        {.text = tr("By &Group"), .mode = render::ColorMode::ByGroup},
        // REQ-023-10
        {.text = tr("By &Quality"), .mode = render::ColorMode::ByQuality},
    }};
    for (std::size_t k = 0; k < colorModes.size(); ++k) {
        const ColorEntry& entry = colorModes.at(k);
        const render::ColorMode mode = entry.mode;
        QAction* action = colorMenu->addAction(entry.text, m_viewport,
                                               [this, mode] { m_viewport->setColorMode(mode); });
        action->setCheckable(true);
        action->setChecked(mode == m_viewport->displayOptions().color);
        colorGroup->addAction(action);
        m_viewActions.append(action);
        m_colorActions.at(k) = action;
    }

    // REQ-004-16: visibility per dimension.
    QMenu* showMenu = viewMenu->addMenu(tr("S&how Elements"));
    const std::array<QString, 4> dimensionNames = {tr("&0D (Points)"), tr("&1D (Lines)"),
                                                   tr("&2D (Surfaces)"), tr("&3D (Solids)")};
    for (int dimension = 0; dimension < 4; ++dimension) {
        QAction* action =
            showMenu->addAction(dimensionNames.at(static_cast<std::size_t>(dimension)));
        action->setCheckable(true);
        action->setChecked(m_viewport->displayOptions().isVisible(dimension));
        connect(action, &QAction::toggled, m_viewport, [this, dimension](bool visible) {
            m_viewport->setDimensionVisible(dimension, visible);
        });
        m_viewActions.append(action);
        m_dimensionActions.at(static_cast<std::size_t>(dimension)) = action;
    }

    // REQ-004-34
    QAction* nodes = viewMenu->addAction(tr("Show &Nodes"));
    nodes->setCheckable(true);
    nodes->setChecked(m_viewport->displayOptions().showNodes);
    connect(nodes, &QAction::toggled, m_viewport, &render::Viewport::setNodesShown);
    m_viewActions.append(nodes);
    m_nodesAction = nodes;

    // REQ-004-37, 39: the viewport may refuse (empty selection) or turn it off
    // by itself (selection emptied), so the action follows it.
    QAction* isolate = viewMenu->addAction(tr("Show &Selection Only"));
    isolate->setCheckable(true);
    isolate->setShortcut(QKeySequence(Qt::CTRL | Qt::SHIFT | Qt::Key_I));
    connect(isolate, &QAction::toggled, m_viewport, &render::Viewport::setIsolated);
    connect(m_viewport, &render::Viewport::isolationChanged, isolate, [isolate](bool on) {
        const QSignalBlocker blocker(isolate);
        isolate->setChecked(on);
    });
    m_viewActions.append(isolate);

    viewMenu->addSeparator();

    // REQ-002-26
    QAction* grid = viewMenu->addAction(tr("&Grid"));
    grid->setCheckable(true);
    grid->setChecked(m_viewport->isGridVisible());
    grid->setShortcut(QKeySequence(Qt::Key_F7));
    connect(grid, &QAction::toggled, m_viewport, &render::Viewport::setGridVisible);
    m_viewActions.append(grid);
    m_gridAction = grid;

    QAction* axes = viewMenu->addAction(tr("A&xes"));
    axes->setCheckable(true);
    axes->setChecked(m_viewport->isAxesVisible());
    connect(axes, &QAction::toggled, m_viewport, &render::Viewport::setAxesVisible);
    m_viewActions.append(axes);
    m_axesAction = axes;

    // REQ-012-01: the result in place of the mesh.
    viewMenu->addSeparator();
    m_showResultsAction = viewMenu->addAction(tr("Show &Results in Viewport"));
    m_showResultsAction->setCheckable(true);
    m_showResultsAction->setEnabled(m_resultView != nullptr && m_resultView->isAvailable());
    connect(m_showResultsAction, &QAction::toggled, this, [this](bool on) {
        if (m_resultView != nullptr) {
            m_resultView->setShown(on);
        }
    });
    m_viewActions.append(m_showResultsAction);

    // REQ-013-07: the bars with their sections, on the model or the result.
    m_showSectionsAction = viewMenu->addAction(tr("Show &Sections"));
    m_showSectionsAction->setCheckable(true);
    connect(m_showSectionsAction, &QAction::toggled, this, [this](bool on) {
        if (m_viewport) {
            m_viewport->setSectionsShown(on);
        }
        if (m_modelSections != nullptr) {
            m_modelSections->setShown(on);
        }
        if (m_resultView != nullptr) {
            m_resultView->setSectionsShown(on);
        }
    });
    m_viewActions.append(m_showSectionsAction);
}

void MainWindow::createEditMenu()
{
    QMenu* editMenu = menuBar()->addMenu(tr("&Edit"));

    // REQ-005-31
    QAction* undo = editMenu->addAction(tr("&Undo"), m_drafting, &DraftingController::undo);
    undo->setShortcut(QKeySequence::Undo);
    QAction* redo = editMenu->addAction(tr("&Redo"), m_drafting, &DraftingController::redo);
    redo->setShortcuts({QKeySequence(Qt::CTRL | Qt::Key_Y), QKeySequence::Redo});
    const auto refreshUndo = [this, undo, redo] {
        undo->setEnabled(m_drafting->undoStack()->canUndo());
        redo->setEnabled(m_drafting->undoStack()->canRedo());
    };
    connect(m_drafting->undoStack(), &QUndoStack::indexChanged, this, refreshUndo);
    refreshUndo();
    editMenu->addSeparator();

    // REQ-005-26: what the selection picks when no command asks for objects.
    QMenu* targetMenu = editMenu->addMenu(tr("Selection &Target"));
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by its Qt parent.
    auto* targetGroup = new QActionGroup(targetMenu);
    const std::array<std::pair<render::SelectionTarget, QString>, 2> targets = {{
        {render::SelectionTarget::Drawing, tr("&Drawing")},
        {render::SelectionTarget::Mesh, tr("&Mesh")},
    }};
    for (const auto& [target, text] : targets) {
        QAction* action = targetMenu->addAction(text);
        action->setCheckable(true);
        action->setChecked(m_viewport->selectionTarget() == target);
        targetGroup->addAction(action);
        connect(action, &QAction::triggered, m_viewport,
                [this, target = target] { m_viewport->setSelectionTarget(target); });
        m_viewActions.append(action);
    }

    // REQ-004-19: kinds that can be combined; the last one on cannot be
    // turned off (the action is checked again).
    QMenu* selectMenu = editMenu->addMenu(tr("&Select"));
    const std::array<std::pair<render::SelectionKind, QString>, render::kSelectionKindCount> kinds =
        {{{render::SelectionKind::Element, tr("&Elements")},
          {render::SelectionKind::Face, tr("Solid &Faces")},
          {render::SelectionKind::Edge, tr("E&dges")},
          {render::SelectionKind::Node, tr("&Nodes")}}};
    for (const auto& [kind, name] : kinds) {
        QAction* action = selectMenu->addAction(name);
        action->setCheckable(true);
        action->setChecked(m_viewport->selectionFilter().isEnabled(kind));
        connect(action, &QAction::toggled, m_viewport, [this, action, kind = kind](bool on) {
            if (!m_viewport->setSelectionKindEnabled(kind, on)) {
                const QSignalBlocker blocker(action);
                action->setChecked(true);
            }
        });
        m_viewActions.append(action);
    }

    editMenu->addSeparator();

    // REQ-004-25
    QAction* clear =
        editMenu->addAction(tr("&Clear Selection"), m_drafting, &DraftingController::escape);
    clear->setShortcut(QKeySequence(Qt::Key_Escape));
    m_viewActions.append(clear);
}

void MainWindow::createModelUi()
{
    // REQ-010-19: the model tree, docked on the left.
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by their Qt parents.
    m_tree = new ModelTree(m_model, this);
    m_treeView = new QTreeView(this);
    auto* dock = new QDockWidget(tr("Model"), this);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    m_tree->setWarningIcon(style()->standardIcon(QStyle::SP_MessageBoxWarning));
    m_treeView->setModel(m_tree);
    m_treeView->setHeaderHidden(true);
    m_treeView->setContextMenuPolicy(Qt::CustomContextMenu);
    m_treeView->expandAll();
    // The tree is rebuilt on every change: open again, as it was before.
    connect(m_tree, &QAbstractItemModel::modelReset, m_treeView, &QTreeView::expandAll);
    connect(m_treeView, &QTreeView::customContextMenuRequested, this, &MainWindow::showModelMenu);
    connect(m_treeView, &QTreeView::doubleClicked, this, &MainWindow::activateItem);
    connect(m_treeView->selectionModel(), &QItemSelectionModel::currentChanged, this,
            [this](const QModelIndex& current) {
                highlightTargets(current);
                m_properties->showItem(m_tree->itemAt(current));
            });
    connect(m_model, &ModelController::refused, this, [this](const setup::EditRefusal& refusal) {
        QString text;
        switch (refusal.kind) {
        case setup::EditRefusal::Kind::InUse:
            text = tr("It is in use by:");
            break;
        case setup::EditRefusal::Kind::DuplicateName:
            text = tr("The name is already taken by:");
            break;
        case setup::EditRefusal::Kind::NotFound:
            text = tr("The item is not in the model.");
            break;
        case setup::EditRefusal::Kind::NoTargets:
            text = tr("Select the objects to assign it to first.");
            break;
        case setup::EditRefusal::Kind::Unsupported:
            text = tr("This cannot be done with this kind of item.");
            break;
        }
        for (const setup::ItemId id : refusal.items) {
            if (const setup::Item* item = m_model->document().find(id)) {
                text += QLatin1Char('\n') + QStringLiteral("  ") + m_tree->label(*item);
            }
        }
        showMessage(tr("The change was refused"), text, true);
    });
    dock->setObjectName(QStringLiteral("modelTree"));
    dock->setWidget(m_treeView);
    addDockWidget(Qt::LeftDockWidgetArea, dock);

    // REQ-010-19: the properties of the item selected, on the right.
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by their Qt parents.
    m_properties = new PropertyPanel(m_model, this);
    auto* properties = new QDockWidget(tr("Properties"), this);
    m_units = new QLabel(this);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    properties->setObjectName(QStringLiteral("properties"));
    properties->setWidget(m_properties);
    // REQ-016-26: the entities selected in the drawing, when no item is.
    m_properties->setDrawing(&m_drafting->editableDrawing());
    connect(m_viewport, &render::Viewport::drawingSelectionChanged, m_properties, [this] {
        if (m_viewport) {
            m_properties->showEntities(m_viewport->drawingSelection());
        }
    });
    // REQ-010-05: a solid polygon from the polylines selected in the drawing.
    connect(m_properties, &PropertyPanel::solidFromSelectionRequested, this, [this](quint64 id) {
        const std::vector<geom::EntityId> selected =
            m_viewport ? m_viewport->drawingSelection() : std::vector<geom::EntityId>{};
        if (const auto problem =
                m_model->setSolidFromPolylines(static_cast<setup::ItemId>(id), selected)) {
            showMessage(tr("Section from polylines"), *problem, true);
        }
    });
    addDockWidget(Qt::RightDockWidgetArea, properties);
    // REQ-010-21: the check of the model, at the bottom, shown on demand.
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by their Qt parents.
    m_check = new CheckPanel(m_model, m_tree, this);
    m_checkDock = new QDockWidget(tr("Check"), this);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    m_checkDock->setObjectName(QStringLiteral("check"));
    m_checkDock->setWidget(m_check);
    addDockWidget(Qt::BottomDockWidgetArea, m_checkDock);
    m_checkDock->hide();
    connect(m_check, &CheckPanel::itemRequested, this,
            [this](quint64 id) { selectItem(static_cast<setup::ItemId>(id)); });
    connect(m_check, &CheckPanel::idsRequested, this, &MainWindow::highlightIds);
    // REQ-011-14, 15: the results, on the right with the properties.
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by their Qt parents.
    m_results = new ResultsPanel(m_model, this);
    m_resultsDock = new QDockWidget(tr("Results"), this);
    // Feature 012: the options of the display at the top of the dock.
    auto* resultsPage = new QWidget(this);
    auto* resultsLayout = new QVBoxLayout(resultsPage);
    m_resultBar = new ResultDisplayBar(resultsPage);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    resultsLayout->setContentsMargins(0, 0, 0, 0);
    resultsLayout->addWidget(m_resultBar);
    resultsLayout->addWidget(m_results, 1);
    m_resultsDock->setObjectName(QStringLiteral("results"));
    m_resultsDock->setWidget(resultsPage);
    addDockWidget(Qt::RightDockWidgetArea, m_resultsDock);
    tabifyDockWidget(properties, m_resultsDock);
    properties->raise();
    connect(m_results, &ResultsPanel::idsRequested, this, &MainWindow::highlightIds);
    createResultDisplay();
    createTimeHistory();
    // REQ-010-02: the unit system always in sight.
    statusBar()->addPermanentWidget(m_units);
    connect(m_model, &ModelController::documentChanged, this, &MainWindow::showUnits);
    showUnits();
}

void MainWindow::createModelMenu()
{
    QMenu* menu = menuBar()->addMenu(tr("&Model"));
    menu->addAction(tr("&Units..."), this, &MainWindow::chooseUnits);
    menu->addSeparator();
    menu->addAction(tr("New &material..."), this, &MainWindow::newMaterial);
    menu->addAction(tr("New &section..."), this, &MainWindow::newSection);
    menu->addSeparator();
    menu->addAction(tr("Assign &bars..."), this, &MainWindow::assignBars);
    // REQ-024-06: the 2D elements of the regions selected.
    menu->addAction(tr("Assign &Plane Regions..."), this, &MainWindow::assignPlaneRegions);
    // REQ-035-03: the shells.
    menu->addAction(tr("Assign S&hells..."), this, &MainWindow::assignShells);
    // REQ-024-10, REQ-035-06: the edges of regions and of surfaces, the
    // targets of edge loads, springs, supports, forces and masses.
    menu->addAction(tr("Pick Region or Surface &Edges"), this, [this] { startRegionEdgePick(); });
    // REQ-025-06, 09: the 3D elements of volume groups, and the faces of 3D
    // elements, the targets of face loads, springs and supports.
    menu->addAction(tr("Assign Sol&ids..."), this, &MainWindow::assignSolids);
    // REQ-036-02: the bars and shells that touch them.
    menu->addAction(tr("Connec&t to Solids..."), this, &MainWindow::connectToSolids);
    menu->addAction(tr("Pick Mesh &Faces"), this, [this] { startFacePick(); });
    m_extendFaces = menu->addAction(tr("E&xtend Face Pick by Angle"));
    m_extendFaces->setCheckable(true);
    menu->addAction(tr("Face Pick An&gle..."), this, &MainWindow::chooseFacePickAngle);
    // REQ-010-08: the beam details, on bars.
    QMenu* details = menu->addMenu(tr("Beam &details"));
    details->addAction(tr("End &connections..."), this, [this] {
        assignDetail(tr("End connections"),
                     setup::ConnectionItem{.id = {}, .targets = {}, .data = {}}, 1,
                     tr("assign end connections"));
    });
    details->addAction(tr("&Offsets..."), this, [this] {
        assignDetail(tr("Rigid offsets"), setup::OffsetItem{.id = {}, .targets = {}, .data = {}}, 1,
                     tr("assign offsets"));
    });
    details->addAction(tr("&Foundation..."), this, [this] {
        assignDetail(tr("Elastic foundation"),
                     setup::FoundationItem{.id = {}, .targets = {}, .data = {}}, 1,
                     tr("assign foundation"));
    });
    details->addAction(tr("&Warping ends..."), this, [this] {
        assignDetail(tr("Warping ends"), setup::WarpingEndItem{.id = {}, .targets = {}, .data = {}},
                     1, tr("assign warping ends"));
    });
    // REQ-010-15: supports, on nodes; the shortcuts start the dialog checked.
    QMenu* supports = menu->addMenu(tr("&Supports"));
    const auto support = [this, supports](const QString& name, SupportPreset preset) {
        supports->addAction(name, this, [this, name, preset] {
            assignDetail(tr("Support: %1").arg(name).remove(QLatin1Char('&')), supportOf(preset), 0,
                         tr("assign supports"));
        });
    };
    support(tr("&Fixed..."), SupportPreset::Fixed);
    support(tr("&Pinned..."), SupportPreset::Pinned);
    support(tr("&Roller..."), SupportPreset::Roller);
    support(tr("&Custom..."), SupportPreset::Custom);
    // REQ-024-14: springs to the ground at nodes and along region edges.
    QMenu* springs = menu->addMenu(tr("S&prings"));
    springs->addAction(tr("&Nodal Spring..."), this, [this] { assignSprings(false); });
    // REQ-035-05: also along the edges of surfaces.
    springs->addAction(tr("&Edge Spring..."), this,
                       [this] { onRegionEdges([this] { assignSprings(true); }, true); });
    // REQ-025-13: on faces of 3D elements.
    springs->addAction(tr("&Face Spring..."), this,
                       [this] { onFaces([this] { assignFaceSprings(); }, true); });
    // REQ-033-09: masses at points and nodes, in every load case.
    menu->addAction(tr("&Nodal Mass..."), this, [this] {
        assignDetail(tr("Nodal mass"), setup::NodalMassItem{.id = {}, .targets = {}, .data = {}}, 0,
                     tr("assign nodal masses"));
    });

    // REQ-010-16, 17, 26: load cases, loads and combinations.
    menu->addSeparator();
    menu->addAction(tr("Load &cases..."), this, [this] { editLoadCases(this, m_model); });
    QMenu* loads = menu->addMenu(tr("Add &load"));
    const std::array<std::pair<QString, LoadKind>, 8> kinds{{
        {tr("&Nodal..."), LoadKind::Nodal},
        {tr("&Distributed..."), LoadKind::Distributed},
        {tr("&Concentrated..."), LoadKind::Concentrated},
        {tr("&Self-weight..."), LoadKind::SelfWeight},
        {tr("&Temperature..."), LoadKind::Temperature},
        {tr("&Gradient..."), LoadKind::Gradient},
        {tr("&Initial strain..."), LoadKind::InitialStrain},
        {tr("S&ettlement..."), LoadKind::Settlement},
    }};
    for (const auto& [name, kind] : kinds) {
        loads->addAction(name, this, [this, name, kind] {
            addLoad(kind, QString(name).remove(QLatin1Char('&')).remove(QStringLiteral("...")));
        });
    }
    // REQ-024-11, 12: on region edges, and on 2D elements.
    loads->addSeparator();
    for (const auto& [name, edgeKind] : std::array<std::pair<QString, setup::EdgeLoad::Kind>, 2>{
             {{tr("Edge &Pressure..."), setup::EdgeLoad::Kind::Pressure},
              {tr("Edge T&raction..."), setup::EdgeLoad::Kind::Traction}}}) {
        loads->addAction(name, this, [this, name, edgeKind] {
            onRegionEdges([this, name, edgeKind] {
                addLoad(LoadKind::EdgeLoad,
                        QString(name).remove(QLatin1Char('&')).remove(QStringLiteral("...")),
                        newEdgeLoad(edgeKind));
            });
        });
    }
    loads->addAction(tr("Plane Initial St&rain..."), this,
                     [this] { addLoad(LoadKind::PlaneInitialStrain, planeInitialStrainText()); });
    // REQ-025-04, 11: on faces of 3D elements, and on 3D elements.
    loads->addSeparator();
    for (const auto& [name, faceKind] : std::array<std::pair<QString, core::FaceLoad::Kind>, 2>{
             {{tr("&Face Pressure..."), core::FaceLoad::Kind::Pressure},
              {tr("Face Tr&action..."), core::FaceLoad::Kind::Traction}}}) {
        loads->addAction(name, this, [this, name, faceKind] {
            onFaces([this, name, faceKind] {
                addLoad(LoadKind::FaceLoad,
                        QString(name).remove(QLatin1Char('&')).remove(QStringLiteral("...")),
                        newFaceLoad(faceKind));
            });
        });
    }
    loads->addAction(tr("S&olid Initial Strain..."), this,
                     [this] { addLoad(LoadKind::SolidInitialStrain, solidInitialStrainText()); });
    // REQ-035-04: on edges of regions and of surfaces, and on shells.
    loads->addSeparator();
    loads->addAction(tr("S&hell Edge Load..."), this, [this] {
        onRegionEdges([this] { addLoad(LoadKind::ShellEdgeLoad, shellEdgeLoadText()); }, true);
    });
    loads->addAction(tr("Shell Thickness Te&mperature Gradient..."), this,
                     [this] { addLoad(LoadKind::ShellGradient, shellGradientText()); });
    menu->addAction(tr("New c&ombination..."), this, [this] { editCombination(std::nullopt); });

    // REQ-010-21
    menu->addSeparator();
    menu->addAction(tr("&Check model"), this, &MainWindow::checkModel);

    // REQ-010-09, 22: the symbols of the model in the viewport.
    menu->addSeparator();
    QAction* symbols = menu->addAction(tr("Show s&ymbols"));
    symbols->setCheckable(true);
    symbols->setChecked(true);
    connect(symbols, &QAction::toggled, this, [this](bool on) {
        if (!m_viewport.isNull()) {
            m_viewport->setSymbolsVisible(on);
        }
    });
    QMenu* axes = menu->addMenu(tr("Show local &axes"));
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by the menu.
    auto* axesGroup = new QActionGroup(axes);
    for (const auto& [name, shown] : std::array<std::pair<QString, AxesShown>, 3>{
             {{tr("&None"), AxesShown::None},
              {tr("Of the &selection"), AxesShown::Selected},
              {tr("Of &all bars"), AxesShown::All}}}) {
        QAction* action = axes->addAction(name);
        action->setCheckable(true);
        action->setChecked(shown == AxesShown::None);
        axesGroup->addAction(action);
        connect(action, &QAction::triggered, this, [this, shown] { showLocalAxes(shown); });
    }
    connect(m_model, &ModelController::symbolsChanged, this, [this] {
        if (!m_viewport.isNull()) {
            m_viewport->setSymbols(m_model->symbols());
        }
    });
    // The axes of the selection follow it.
    const auto selectionMoved = [this] {
        if (m_model->symbolOptions().axes == AxesShown::Selected) {
            showLocalAxes(AxesShown::Selected);
        }
    };
    connect(m_viewport, &render::Viewport::selectionChanged, this, selectionMoved);
    connect(m_viewport, &render::Viewport::drawingSelectionChanged, this, selectionMoved);
    // REQ-024-10: the region edges clicked while they are picked.
    connect(m_viewport, &render::Viewport::regionEdgeClicked, this, &MainWindow::regionEdgeClicked);
    connect(m_viewport, &render::Viewport::surfaceEdgeClicked, this,
            &MainWindow::surfaceEdgeClicked);
    // REQ-025-09: the faces clicked while they are picked; a new mesh drops
    // the faces chosen on the one before.
    connect(m_viewport, &render::Viewport::faceClicked, this, &MainWindow::faceClicked);
    connect(m_viewport, &render::Viewport::solidFaceClicked, this, &MainWindow::solidFaceClicked);
    connect(m_model, &ModelController::meshChanged, this, [this] {
        if (!m_chosenFaces.empty()) {
            m_chosenFaces.clear();
            showChosenFaces();
        } else {
            showFaceHighlight();
        }
    });
    connect(m_drafting->undoStack(), &QUndoStack::indexChanged, this, &MainWindow::drawingMoved);
    // Another project: its solids may have the same ids.
    connect(m_drafting, &DraftingController::drawingRestored, this, [this] {
        m_itemFaces.clear();
        m_itemEdges.clear();
        m_itemSurfaceEdges.clear();
        clearChosenFaces();
        clearChosenEdges();
        showFaceHighlight();
        showEdgeHighlight();
    });
    m_model->rebuildSymbols();
}

void MainWindow::createAnalysisMenu()
{
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by their Qt parents.
    m_analysis = new AnalysisJob(this);
    m_analysis->setAccelerator(std::make_shared<render::GpuSolver>()); // REQ-038-04
    m_analysisTimer = new QTimer(this);
    m_analysisProgress = new QProgressBar(this);
    m_analysisCancel = new QToolButton(this);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    m_analysisProgress->setMaximumWidth(kProgressWidth);
    m_analysisProgress->hide();
    m_analysisCancel->setText(tr("Cancel"));
    m_analysisCancel->setAutoRaise(true);
    m_analysisCancel->hide();
    statusBar()->addPermanentWidget(m_analysisProgress);
    statusBar()->addPermanentWidget(m_analysisCancel);
    m_analysisTimer->setInterval(kAnalysisProgressMs);

    QMenu* menu = menuBar()->addMenu(tr("&Analysis"));
    menu->addAction(tr("&Settings..."), this, &MainWindow::chooseAnalysis);
    menu->addSeparator();
    QAction* run = menu->addAction(tr("&Run analysis"), this, [this] {
        // REQ-033-07, REQ-034-06: an analysis that needs no load case.
        const auto active =
            runsWithoutLoads() ? caseWithoutLoads() : m_model->document().activeCase();
        if (!active) {
            statusBar()->showMessage(tr("No load case or combination to analyse."), 5000);
            return;
        }
        runAnalysis({*active});
    });
    run->setShortcut(QKeySequence(Qt::Key_F5));
    menu->addAction(tr("Run &all"), this, [this] {
        // REQ-033-11: the loads do not change the modes: once.
        if (m_model->document().analysis().type == setup::AnalysisType::Modal) {
            if (const auto item = caseWithoutLoads()) {
                runAnalysis({*item});
            }
            return;
        }
        // Every load case and combination, in the order of their ids.
        std::vector<setup::ItemId> items;
        for (const setup::Item& item : m_model->document().items()) {
            if (std::holds_alternative<setup::LoadCase>(item) ||
                std::holds_alternative<setup::Combination>(item)) {
                items.push_back(setup::idOf(item));
            }
        }
        if (items.empty() && runsWithoutLoads()) {
            if (const auto item = caseWithoutLoads()) {
                items.push_back(*item);
            }
        }
        if (items.empty()) {
            statusBar()->showMessage(tr("No load case or combination to analyse."), 5000);
            return;
        }
        runAnalysis(std::move(items));
    });
    // Esc cancels too, before the drawing sees it (the drafting controller
    // asks first); the text of the action shows it.
    m_cancelAnalysisAction = menu->addAction(tr("&Cancel analysis") + QStringLiteral("\tEsc"), this,
                                             &MainWindow::cancelAnalysis);
    m_cancelAnalysisAction->setEnabled(false);
    menu->addSeparator();
    menu->addAction(tr("Show &Results"), this, [this] {
        m_resultsDock->show();
        m_resultsDock->raise();
    });
    // REQ-034-16: for a transient result only.
    m_timeHistoryAction = menu->addAction(tr("Show Time &History"), this, [this] {
        m_timeHistoryDock->show();
        m_timeHistoryDock->raise();
    });
    m_timeHistoryAction->setEnabled(false);
    m_drafting->setEscapeHandler([this] {
        // The faces of the item selected go with the selection.
        if (!m_itemFaces.empty()) {
            m_itemFaces.clear();
            showFaceHighlight();
        }
        if (!m_itemEdges.empty() || !m_itemSurfaceEdges.empty()) {
            m_itemEdges.clear();
            m_itemSurfaceEdges.clear();
            showEdgeHighlight();
        }
        if (!m_analysis->isRunning()) {
            return false;
        }
        cancelAnalysis();
        return true;
    });

    connect(m_analysisCancel, &QToolButton::clicked, this, &MainWindow::cancelAnalysis);
    connect(m_analysisTimer, &QTimer::timeout, this, &MainWindow::showAnalysisProgress);
    connect(m_analysis, &AnalysisJob::caseFinished, this, &MainWindow::analysisCaseFinished);
    connect(m_analysis, &AnalysisJob::finished, this, &MainWindow::analysisFinished);
}

void MainWindow::chooseAnalysis()
{
    const setup::Document& document = m_model->document();
    AnalysisSettingsDialog dialog(document.analysis(), this, document.units());
    if (dialog.exec() == QDialog::Accepted) {
        m_model->setAnalysis(dialog.settings());
    }
}

bool MainWindow::runsWithoutLoads() const
{
    const setup::AnalysisSettings& analysis = m_model->document().analysis();
    return analysis.type == setup::AnalysisType::Modal ||
           (analysis.type == setup::AnalysisType::Transient && analysis.transient.groundMotion);
}

std::optional<setup::ItemId> MainWindow::caseWithoutLoads()
{
    const setup::Document& document = m_model->document();
    if (const auto active = document.activeCase()) {
        return active;
    }
    for (const setup::Item& item : document.items()) {
        if (std::holds_alternative<setup::LoadCase>(item) ||
            std::holds_alternative<setup::Combination>(item)) {
            return setup::idOf(item);
        }
    }
    return addFirstCase();
}

std::optional<setup::ItemId> MainWindow::addFirstCase()
{
    setup::LoadCase first{.id = {}, .name = {}, .standard = {}, .category = {}};
    first.name = setup::freeName(m_model->document(), first, engineText("Load case").toStdString());
    return m_model->add(std::move(first), tr("new load case"));
}

void MainWindow::runAnalysis(std::vector<setup::ItemId> items)
{
    // REQ-011-07: one run at a time.
    if (m_analysis->isRunning()) {
        statusBar()->showMessage(analysisAlreadyRunning(), 5000);
        return;
    }
    m_runItems = items;
    m_runType = m_model->document().analysis().type;
    m_runIndex = 0;
    m_runAnalysed = 0;
    m_runNotAnalysed.clear();
    if (!m_analysis->start(m_model->document(), m_model->drawing(), m_model->mesh(),
                           std::move(items))) {
        statusBar()->showMessage(analysisAlreadyRunning(), 5000);
        return;
    }
    m_cancelAnalysisAction->setEnabled(true);
    m_analysisCancel->show();
    m_analysisProgress->setRange(0, 0);
    m_analysisProgress->show();
    m_analysisTimer->start();
    showAnalysisProgress();
}

void MainWindow::cancelAnalysis()
{
    if (m_analysis->isRunning()) {
        m_analysis->cancel();
        statusBar()->showMessage(tr("Cancelling the analysis..."));
    }
}

void MainWindow::showAnalysisProgress()
{
    if (!m_analysis->isRunning()) {
        return;
    }
    const AnalysisJob::Progress p = m_analysis->progress();
    statusBar()->showMessage(progressText(caseName(m_model->document(), p.item), p.index, p.count,
                                          p.core, p.building, m_runType));
    // Determinate when the fraction of the stage is known.
    if (!p.building && p.core.fraction >= 0.0) {
        m_analysisProgress->setRange(0, kPercent);
        m_analysisProgress->setValue(static_cast<int>(kPercent * p.core.fraction));
    } else {
        m_analysisProgress->setRange(0, 0);
    }
}

void MainWindow::analysisCaseFinished(const setup::CaseOutcome& outcome)
{
    const setup::ItemId item =
        m_runIndex < m_runItems.size() ? m_runItems[m_runIndex] : setup::ItemId{};
    ++m_runIndex;
    const QString name = caseName(m_model->document(), item);
    m_model->caseFinished(outcome);
    // REQ-014-06: a new result is a change of the project.
    if (outcome.result) {
        m_session->markChanged();
    }
    const auto console = [this](const QString& line) {
        if (m_commandLine) {
            m_commandLine->appendHistory(line);
        }
    };
    if (outcome.result) {
        // REQ-011-13: the summary; the warnings of the check after it.
        ++m_runAnalysed;
        m_results->showItem(item);
        for (const QString& line :
             summaryLines(name, *outcome.result, m_model->document().units())) {
            console(line);
        }
        for (const setup::BuildIssue& warning : outcome.result->warnings) {
            console(tr("Warning: %1").arg(issueText(warning)));
        }
        return;
    }
    m_runNotAnalysed << name;
    if (outcome.error) {
        console(failureText(name, *outcome.error));
        if (outcome.error->cancelled) {
            return;
        }
        // REQ-011-10: in the check as a problem of the core, and what it
        // names shown in the mesh.
        m_check->showIssues(name, {setup::BuildIssue{.severity = setup::Severity::Error,
                                                     .kind = setup::IssueKind::Core,
                                                     .item = std::nullopt,
                                                     .detail = outcome.error->message}});
        m_checkDock->show();
        m_checkDock->raise();
        const NamedIds ids = idsInMessage(outcome.error->message);
        if (!ids.elements.empty() || !ids.nodes.empty()) {
            highlightIds(ids);
        }
        return;
    }
    // REQ-011-05: refused by the check, which opens with its problems.
    const auto errors = std::ranges::count_if(outcome.issues, [](const setup::BuildIssue& i) {
        return i.severity == setup::Severity::Error;
    });
    console(refusedText(name, static_cast<int>(errors)));
    m_check->showIssues(name, outcome.issues);
    m_checkDock->show();
    m_checkDock->raise();
}

void MainWindow::analysisFinished(bool cancelled)
{
    m_analysisTimer->stop();
    m_analysisProgress->hide();
    m_analysisCancel->hide();
    m_cancelAnalysisAction->setEnabled(false);
    if (m_runItems.size() > 1 && m_commandLine) {
        m_commandLine->appendHistory(runAllText(m_runAnalysed, m_runNotAnalysed, cancelled));
    }
    if (m_runAnalysed > 0) {
        m_resultsDock->show();
        m_resultsDock->raise();
    }
    statusBar()->showMessage(cancelled ? tr("Analysis cancelled.") : tr("Analysis done."), 5000);
}

void MainWindow::checkModel()
{
    m_checkDock->show();
    m_checkDock->raise();
    m_check->check();
}

void MainWindow::highlightIds(const NamedIds& ids)
{
    // On the mesh shown, if it is the model's (the ids are its own).
    const setup::MeshContext& mesh = m_model->mesh();
    if (m_viewport.isNull() || !mesh.mesh || !m_viewport->scene() ||
        m_viewport->scene()->sharedMesh() != mesh.mesh) {
        statusBar()->showMessage(tr("The mesh of the model is not shown."), 5000);
        return;
    }
    render::SelectionItems items;
    for (const core::ExternalId id : ids.elements) {
        if (const auto e = mesh.mesh->findElement(id)) {
            items[render::SelectionKind::Element].push_back(*e);
        }
    }
    for (const core::ExternalId id : ids.nodes) {
        if (const auto n = mesh.mesh->findNode(id)) {
            items[render::SelectionKind::Node].push_back(*n);
        }
    }
    if (!items.empty()) {
        m_viewport->setSelection(items);
    }
}

// Defined here, where ResultSink is complete.
MainWindow::~MainWindow() = default;

void MainWindow::createResultDisplay()
{
    // The viewport may go (no graphics backend): the sink then does nothing.
    class ViewportSink : public ResultSink, public SectionSink
    {
    public:
        explicit ViewportSink(render::Viewport* viewport)
            : m_viewport(viewport)
        {}
        void setResultScene(std::shared_ptr<const render::ResultScene> scene,
                            std::shared_ptr<const std::vector<float>> values) override
        {
            if (m_viewport) {
                m_viewport->setResultScene(std::move(scene), std::move(values));
            }
        }
        void setResultValues(std::shared_ptr<const std::vector<float>> values) override
        {
            if (m_viewport) {
                m_viewport->setResultValues(std::move(values));
            }
        }
        void setResultDisplay(const render::ResultDisplay& display) override
        {
            if (m_viewport) {
                m_viewport->setResultDisplay(display);
            }
        }
        void setResultAnnotations(render::ResultAnnotations annotations) override
        {
            if (m_viewport) {
                m_viewport->setResultAnnotations(std::move(annotations));
            }
        }
        void setResultsShown(bool shown) override
        {
            if (m_viewport) {
                m_viewport->setResultsShown(shown);
            }
        }
        void setDiagramScene(std::shared_ptr<const render::DiagramScene> scene) override
        {
            if (m_viewport) {
                m_viewport->setDiagramScene(std::move(scene));
            }
        }
        void setDiagramDisplay(const render::DiagramDisplay& display) override
        {
            if (m_viewport) {
                m_viewport->setDiagramDisplay(display);
            }
        }
        // Both the ResultView's and the ModelSectionView's.
        void setSectionScene(std::shared_ptr<const render::SectionScene> scene,
                             std::shared_ptr<const std::vector<float>> values) override
        {
            if (m_viewport) {
                m_viewport->setSectionScene(std::move(scene), std::move(values));
            }
        }
        void setSectionValues(std::shared_ptr<const std::vector<float>> values) override
        {
            if (m_viewport) {
                m_viewport->setSectionValues(std::move(values));
            }
        }
        // REQ-024-17, 18: the 2D elements of the result.
        void setPlaneScene(std::shared_ptr<const render::PlaneScene> scene,
                           std::shared_ptr<const std::vector<float>> values) override
        {
            if (m_viewport) {
                m_viewport->setPlaneScene(std::move(scene), std::move(values));
            }
        }
        void setPlaneValues(std::shared_ptr<const std::vector<float>> values) override
        {
            if (m_viewport) {
                m_viewport->setPlaneValues(std::move(values));
            }
        }
        // 025 T12 (REQ-025-22, 23): the 3D elements, the cut section and the
        // clip plane of the result.
        void setSolidScene(std::shared_ptr<const render::SolidScene> scene,
                           std::shared_ptr<const std::vector<float>> values) override
        {
            if (m_viewport) {
                m_viewport->setSolidScene(std::move(scene), std::move(values));
            }
        }
        void setSolidValues(std::shared_ptr<const std::vector<float>> values) override
        {
            if (m_viewport) {
                m_viewport->setSolidValues(std::move(values));
            }
        }
        void setCutScene(std::shared_ptr<const render::CutScene> scene,
                         std::shared_ptr<const std::vector<float>> values) override
        {
            if (m_viewport) {
                m_viewport->setCutScene(std::move(scene), std::move(values));
            }
        }
        void setCutValues(std::shared_ptr<const std::vector<float>> values) override
        {
            if (m_viewport) {
                m_viewport->setCutValues(std::move(values));
            }
        }
        void setClipPlane(std::optional<render::CutPlane> plane) override
        {
            if (m_viewport) {
                m_viewport->setClipPlane(plane);
            }
        }

    private:
        QPointer<render::Viewport> m_viewport;
    };

    auto sink = std::make_unique<ViewportSink>(m_viewport);
    m_sectionSink = sink.get();
    m_resultSink = std::move(sink);
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by this window.
    m_resultView = new ResultView(m_model, m_resultSink.get(), this);
    m_modelSections = new ModelSectionView(m_model, m_sectionSink, this);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    // REQ-013-07: the result's sections while it is shown, the model's
    // otherwise.
    connect(m_resultView, &ResultView::shownChanged, m_modelSections,
            &ModelSectionView::setResultShown);
    // REQ-013-10: past the budget, the bars as lines, with a warning.
    const auto warnLines = [this](const render::SectionScene* scene) {
        if (scene != nullptr && scene->detail() == render::SectionDetail::Lines) {
            statusBar()->showMessage(
                tr("Too many bars to draw with their sections: drawn as lines."));
        }
    };
    connect(m_modelSections, &ModelSectionView::ready, this,
            [this, warnLines] { warnLines(m_modelSections->scene().get()); });
    connect(m_resultView, &ResultView::ready, this, [this, warnLines] {
        if (m_resultView->sectionsShown() && m_resultView->prepared()) {
            warnLines(m_resultView->prepared()->sections.get());
        }
    });
    m_resultBar->setSettings(m_resultView->settings());
    connect(m_resultBar, &ResultDisplayBar::settingsChanged, m_resultView,
            &ResultView::setSettings);
    // REQ-035-10: the table of the stresses at the side chosen.
    connect(
        m_resultBar, &ResultDisplayBar::settingsChanged, m_results,
        [this](const ResultDisplaySettings& settings) { m_results->setShellSide(settings.side); });
    connect(m_resultBar, &ResultDisplayBar::shownRequested, m_resultView, &ResultView::setShown);
    // 025 T12 (REQ-025-23): the cut controls follow the 3D elements shown.
    connect(m_resultView, &ResultView::cutRangeChanged, m_resultBar,
            &ResultDisplayBar::setCutRange);
    connect(m_resultView, &ResultView::shownChanged, this, [this](bool shown) {
        m_resultBar->setShownState(shown);
        if (m_showResultsAction != nullptr) {
            const QSignalBlocker block(m_showResultsAction);
            m_showResultsAction->setChecked(shown);
        }
    });
    connect(m_resultView, &ResultView::availabilityChanged, this, [this](bool available) {
        m_resultBar->setAvailable(available);
        if (m_showResultsAction != nullptr) {
            m_showResultsAction->setEnabled(available && m_viewport != nullptr);
        }
    });
    // REQ-012-04: the result chosen in the dock, and the quantities it offers.
    // Another instant of the same one offers the same (REQ-034-15).
    connect(
        m_results, &ResultsPanel::resultChosen, this,
        [this, last = std::weak_ptr<const setup::AnalysisResult>()](quint64 id, int mode) mutable {
            const auto item = static_cast<setup::ItemId>(id);
            const std::shared_ptr<const setup::AnalysisResult> result =
                m_model->results().share(item);
            if (result && last.lock() != result) {
                last = result;
                m_resultBar->setQuantities(quantitiesOf(*result), isAxisymmetric(*result));
                m_resultBar->setSidesAvailable(!isModeShape(*result) && hasShells(*result));
                m_resultBar->setDiagramAvailable(!isModeShape(*result)); // REQ-013-01
                m_resultBar->setSwingAvailable(instantCount(*result) == 0);
            }
            m_resultView->showResult(item, mode);
        });
    // REQ-012-18: the point clicked on the result.
    connect(m_viewport, &render::Viewport::resultPicked, this,
            [this](const render::ResultPick& pick) { m_resultView->setQuery(pick); });
    // REQ-024-19: a click off the bars may be on a 2D element: the point of
    // the last release of the left button, kept by a filter of the viewport.
    class ReleaseTracker : public QObject
    {
    public:
        using QObject::QObject;
        render::Vec2 last = render::Vec2::Zero();

    protected:
        bool eventFilter(QObject* watched, QEvent* event) override
        {
            if (event->type() == QEvent::MouseButtonRelease) {
                const QPointF at = static_cast<QMouseEvent*>(event)->position();
                last = render::Vec2(at.x(), at.y());
            }
            return QObject::eventFilter(watched, event);
        }
    };
    ReleaseTracker* tracker = nullptr;
    if (m_viewport != nullptr) {
        tracker = new ReleaseTracker(m_viewport); // NOLINT(cppcoreguidelines-owning-memory)
        m_viewport->installEventFilter(tracker);
    }
    connect(m_viewport, &render::Viewport::resultPickMissed, this, [this, tracker] {
        std::optional<render::PlanePick> plane;
        std::optional<render::SolidPick> solid; // 025 T12 (REQ-025-24)
        if (m_viewport != nullptr && tracker != nullptr) {
            plane = m_viewport->pickPlaneAt(tracker->last);
            if (!plane) {
                solid = m_viewport->pickSolidAt(tracker->last);
            }
        }
        // REQ-034-16: the node clicked, for the plot in time.
        const core::NodeIndex node = plane ? plane->node : (solid ? solid->node : -1);
        if (m_timeHistory != nullptr && m_model->mesh().mesh && node >= 0 &&
            node < m_model->mesh().mesh->nodeCount()) {
            m_timeHistory->setNode(m_model->mesh().mesh->nodeId(node));
        }
        if (plane) {
            m_resultView->setPlaneQuery(plane);
        } else if (solid) {
            m_resultView->setSolidQuery(solid);
        } else {
            m_resultView->setQuery(std::nullopt);
        }
    });
}

void MainWindow::createTimeHistory()
{
    // REQ-034-15: the next instant is asked for once the one before is on
    // the screen, the section of the cut plane too; the playback shows the
    // result, and stops when it is hidden.
    InstantBar* instants = m_results->instants();
    const auto shown = [this, instants] {
        if (m_resultView->isSettled()) {
            instants->shown();
        }
    };
    connect(m_resultView, &ResultView::ready, this, shown);
    connect(m_resultView, &ResultView::cutReady, this, shown);
    connect(m_resultView, &ResultView::shownChanged, instants, [instants](bool visible) {
        if (!visible) {
            instants->setPlaying(false);
        }
    });
    connect(instants, &InstantBar::playingChanged, this, [this, instants, shown](bool playing) {
        if (!playing) {
            return;
        }
        m_resultView->setShown(true);
        if (m_resultView->isShown()) {
            shown(); // or once it is ready
        } else {
            instants->setPlaying(false);
        }
    });

    // REQ-034-16.
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by their Qt parents.
    m_timeHistory = new TimeHistoryPanel(m_model, this);
    m_timeHistoryDock = new QDockWidget(tr("Time History"), this);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    m_timeHistoryDock->setObjectName(QStringLiteral("timeHistory"));
    m_timeHistoryDock->setWidget(m_timeHistory);
    addDockWidget(Qt::BottomDockWidgetArea, m_timeHistoryDock);
    tabifyDockWidget(m_checkDock, m_timeHistoryDock);
    m_timeHistoryDock->hide();
    const auto offer = [this] {
        const std::optional<setup::ItemId> item = m_resultView->chosenItem();
        const setup::AnalysisResult* result = item ? m_model->results().find(*item) : nullptr;
        if (m_timeHistoryAction != nullptr) {
            m_timeHistoryAction->setEnabled(result != nullptr && instantCount(*result) > 0);
        }
    };
    connect(m_results, &ResultsPanel::resultChosen, this, [this, offer](quint64 id, int instant) {
        m_timeHistory->showResult(static_cast<setup::ItemId>(id), instant);
        offer();
    });
    connect(m_model, &ModelController::resultsChanged, this, offer);
    connect(m_timeHistory, &TimeHistoryPanel::instantChosen, m_results, &ResultsPanel::showInstant);
    // The node: a row of the tables, a node selected or a result clicked.
    const auto takeNode = [this](core::NodeIndex node) {
        const std::shared_ptr<const core::Mesh>& mesh = m_model->mesh().mesh;
        if (mesh && node >= 0 && node < mesh->nodeCount()) {
            m_timeHistory->setNode(mesh->nodeId(node));
        }
    };
    connect(m_results, &ResultsPanel::idsRequested, this, [this](const NamedIds& ids) {
        if (ids.nodes.size() == 1) {
            m_timeHistory->setNode(ids.nodes.front());
        }
    });
    connect(m_viewport, &render::Viewport::resultPicked, this,
            [takeNode](const render::ResultPick& pick) { takeNode(pick.node); });
    connect(m_viewport, &render::Viewport::selectionChanged, this, [this, takeNode] {
        // On the mesh of the model, which the numbers are of.
        if (m_viewport->scene() && m_viewport->scene()->sharedMesh() == m_model->mesh().mesh &&
            m_viewport->selection().count(render::SelectionKind::Node) == 1) {
            takeNode(m_viewport->selection().items(render::SelectionKind::Node).front());
        }
    });
}

ViewState MainWindow::viewState() const
{
    ViewState state;
    if (m_viewport) {
        readViewport(*m_viewport, state);
    }
    if (m_resultView != nullptr) {
        state.resultsShown = m_resultView->isShown();
        state.result = m_resultView->chosenItem();
        state.mode = m_resultView->chosenMode();
        state.settings = m_resultView->settings();
    }
    state.sectionsShown = m_showSectionsAction != nullptr && m_showSectionsAction->isChecked();
    return state;
}

void MainWindow::applyViewState(const ViewState& state)
{
    if (m_viewport) {
        applyToViewport(state, *m_viewport);
        syncViewActions();
    }
    if (m_resultView == nullptr) {
        return;
    }
    m_resultBar->setSettings(state.settings);
    m_results->setShellSide(state.settings.side);
    m_resultView->setSettings(state.settings);
    if (state.result && m_model->results().find(*state.result) != nullptr) {
        m_results->showItem(*state.result, state.mode);
    }
    if (m_showSectionsAction != nullptr) {
        m_showSectionsAction->setChecked(state.sectionsShown);
    }
    // Refused when the result chosen is gone.
    m_resultView->setShown(state.resultsShown);
}

void MainWindow::syncViewActions()
{
    const auto check = [](QAction* action, bool on) {
        if (action != nullptr) {
            const QSignalBlocker block(action);
            action->setChecked(on);
        }
    };
    const render::DisplayOptions& options = m_viewport->displayOptions();
    check(m_orthographicAction, m_viewport->projection() == render::Projection::Orthographic);
    const std::array displayModes{render::DisplayMode::ShadedWithEdges, render::DisplayMode::Shaded,
                                  render::DisplayMode::Wireframe};
    for (std::size_t k = 0; k < displayModes.size(); ++k) {
        check(m_displayActions.at(k), options.mode == displayModes.at(k));
    }
    const std::array colorModes{render::ColorMode::ByDimension, render::ColorMode::ByGroup,
                                render::ColorMode::ByQuality};
    for (std::size_t k = 0; k < colorModes.size(); ++k) {
        check(m_colorActions.at(k), options.color == colorModes.at(k));
    }
    for (std::size_t k = 0; k < m_dimensionActions.size(); ++k) {
        check(m_dimensionActions.at(k), options.dimensionVisible.at(k));
    }
    check(m_nodesAction, options.showNodes);
    check(m_gridAction, m_viewport->isGridVisible());
    check(m_axesAction, m_viewport->isAxesVisible());
}

void MainWindow::showLocalAxes(AxesShown shown)
{
    // The rest of the options (the display of a result) stays.
    SymbolOptions options = m_model->symbolOptions();
    options.axes = shown;
    options.axesOf = {};
    if (shown == AxesShown::Selected) {
        options.axesOf = selectedTargets();
    }
    m_model->setSymbolOptions(std::move(options));
}

void MainWindow::addLoad(LoadKind kind, const QString& title, std::optional<setup::Action> start)
{
    // The active load case; the first one is made when there is none.
    const setup::Document& document = m_model->document();
    const std::optional<setup::ItemId> activeCase = document.activeCase();
    const setup::Item* active = activeCase ? document.find(*activeCase) : nullptr;
    if (active != nullptr && !std::holds_alternative<setup::LoadCase>(*active)) {
        showMessage(tr("Add load"),
                    tr("A combination is active: activate the load case to add the load to."),
                    true);
        return;
    }
    std::optional<setup::ItemId> made;
    if (active == nullptr) {
        made = addFirstCase();
    }
    const std::optional<setup::ItemId> chosen = active != nullptr ? activeCase : made;
    if (!chosen) {
        return;
    }
    const setup::ItemId loadCase = *chosen;
    const bool needsTargets = kind != LoadKind::SelfWeight;
    // REQ-024-11, 12: the region edges chosen; the regions for a temperature
    // or a plane initial strain.
    const bool withRegions = kind == LoadKind::Temperature ||
                             kind == LoadKind::PlaneInitialStrain ||
                             kind == LoadKind::ShellGradient;
    // REQ-026-20: the solids and the swept regions, likewise.
    const bool withSolids = kind == LoadKind::Temperature || kind == LoadKind::SolidInitialStrain;
    // REQ-035-04: the surfaces and the solids meshed as surfaces.
    const bool withSurfaces = kind == LoadKind::Temperature || kind == LoadKind::ShellGradient;
    // REQ-035-06: the edges chosen, for a nodal force or a settlement too.
    const bool withEdges =
        loadOnEdges(kind) || (loadOnNodes(kind) && hasChosenEdges() && !m_pickingEdges);
    // REQ-025-11, 12: the faces chosen, for a face load, a nodal force or a
    // settlement.
    const bool withFaces =
        !withEdges &&
        (loadOnFaces(kind) || (loadOnNodes(kind) && hasChosenFaces() && !m_pickingFaces));
    setup::Targets targets;
    if (withEdges) {
        // REQ-024-11: a pressure or a traction on edges is of 2D elements.
        targets = edgeTargets(true, kind != LoadKind::EdgeLoad);
    } else if (withFaces) {
        // REQ-035-04: or what is selected that takes shells.
        targets = hasChosenFaces() ? faceTargets() : shellTargets();
    } else if (needsTargets) {
        targets = selectedTargets(withRegions, withSolids, withSurfaces);
    }
    std::vector<setup::GroupTarget> groups;
    if (loadOnNodes(kind)) {
        groups = nodeGroups();
    } else if (!loadOnEdges(kind)) {
        groups = m_model->meshGroups(loadGroupDimension(kind));
        if (kind == LoadKind::Temperature) {
            // REQ-035-04: and of the 2D elements and shells of a mesh.
            std::ranges::move(m_model->meshGroups(2), std::back_inserter(groups));
        }
    }
    const setup::Item item =
        setup::LoadItem{.id = {},
                        .loadCase = loadCase,
                        .targets = {},
                        .action = start ? std::move(*start) : newAction(kind, document.units())};
    const QString caseName =
        QString::fromStdString(setup::nameOf(*m_model->document().find(loadCase)));
    auto choice = chooseDetail(this, tr("%1 in %2").arg(title, caseName), item, m_model->document(),
                               targets, groups, needsTargets);
    if (!choice) {
        return;
    }
    auto& load = std::get<setup::LoadItem>(choice->item);
    load.targets = targets;
    if (load.targets.empty()) {
        load.targets.groups = std::move(choice->groups);
    }
    if (m_model->add(std::move(choice->item), tr("add load")) && withEdges) {
        // The edges went to the load: a new pick for the next one.
        clearChosenEdges();
    }
    if (withFaces) {
        clearChosenFaces();
    }
}

void MainWindow::editCombination(std::optional<setup::ItemId> id)
{
    const setup::Document& document = m_model->document();
    setup::Combination start{.id = {}, .name = {}, .terms = {}};
    if (id) {
        const setup::Item* item = document.find(*id);
        const auto* existing = item != nullptr ? std::get_if<setup::Combination>(item) : nullptr;
        if (existing == nullptr) {
            return;
        }
        start = *existing;
    } else {
        start.name = setup::freeName(document, start, engineText("Combination").toStdString());
    }
    auto chosen = chooseCombination(this, document, std::move(start));
    if (!chosen) {
        return;
    }
    if (id) {
        m_model->push(setup::changeItem(m_model->document(), *chosen), tr("edit combination"));
    } else {
        m_model->add(std::move(*chosen), tr("new combination"));
    }
}

void MainWindow::assignDetail(const QString& title, setup::Item item, int dimension,
                              const QString& undo)
{
    setup::Targets* targets = setup::targetsOf(item);
    if (targets == nullptr) {
        return;
    }
    // REQ-024-13: a support on the region edges chosen, if any.
    // REQ-035-06: or a nodal mass, on edges of regions or of surfaces.
    const bool support = std::holds_alternative<setup::SupportItem>(item);
    const bool mass = std::holds_alternative<setup::NodalMassItem>(item);
    const bool onEdges = (support || mass) && hasChosenEdges();
    // REQ-025-12: a support on the faces chosen, if any; the surface groups
    // offered with the groups of points.
    const bool onFaces = support && !onEdges && hasChosenFaces();
    if (onEdges) {
        *targets = edgeTargets();
    } else if (onFaces) {
        *targets = faceTargets();
    } else {
        *targets = selectedTargets();
    }
    assignItem(title, std::move(item), support && dimension == 0 ? kNodeGroups : dimension, undo);
    if (onEdges) {
        clearChosenEdges();
    }
    if (onFaces) {
        clearChosenFaces();
    }
}

void MainWindow::assignItem(const QString& title, setup::Item item, int dimension,
                            const QString& undo, bool faceSpring)
{
    const setup::Targets* given = setup::targetsOf(item);
    if (given == nullptr) {
        return;
    }
    const setup::Targets targets = *given;
    const std::vector<setup::GroupTarget> groups =
        dimension == kNodeGroups ? nodeGroups() : m_model->meshGroups(dimension);
    auto choice = chooseDetail(this, title, std::move(item), m_model->document(), targets, groups,
                               true, faceSpring);
    if (!choice) {
        return;
    }
    setup::Targets* chosen = setup::targetsOf(choice->item);
    if (chosen == nullptr) {
        return;
    }
    *chosen = targets;
    if (chosen->empty()) {
        chosen->groups = std::move(choice->groups);
    }
    const setup::EditResult edit = setup::assign(m_model->documentForIds(), choice->item);
    if (!edit && edit.error().kind == setup::EditRefusal::Kind::Unsupported) {
        // A kind assign() does not take over from others: added as it is.
        m_model->add(std::move(choice->item), undo);
        return;
    }
    m_model->push(edit, undo);
}

void MainWindow::assignPlaneRegions()
{
    // REQ-024-06: the regions selected (or the 2D elements picked), else
    // the 2D groups checked.
    setup::PlaneAssignmentItem item = newPlaneAssignment(m_model->document());
    item.targets = selectedTargets(true);
    assignItem(tr("Assign plane regions"), std::move(item), 2, tr("assign plane regions"));
}

void MainWindow::assignSprings(bool onEdges)
{
    // REQ-024-14: on points and nodes, or on the region edges chosen.
    setup::SpringItem item{.id = {}, .targets = onEdges ? edgeTargets() : selectedTargets()};
    assignItem(onEdges ? edgeSpringText() : nodalSpringText(), std::move(item), 0,
               tr("assign springs"));
    if (onEdges) {
        clearChosenEdges();
    }
}

void MainWindow::assignShells()
{
    // REQ-035-03: what is selected that takes shells, else the 2D groups
    // checked.
    setup::ShellAssignmentItem item = newShellAssignment(m_model->document());
    item.targets = selectedTargets(true, false, true);
    assignItem(tr("Assign shells"), std::move(item), 2, tr("assign shells"));
}

void MainWindow::connectToSolids()
{
    // REQ-036-02: the edges chosen or what is selected; everything without.
    setup::SolidConnectionItem item{.id = {}, .targets = {}, .data = {}};
    const bool onEdges = hasChosenEdges() && !m_pickingEdges;
    item.targets = onEdges ? edgeTargets() : selectedTargets(true, false, true);
    if (!item.targets.empty()) {
        assignItem(tr("Connect to solids"), std::move(item), kNodeGroups, tr("connect to solids"));
        if (onEdges) {
            clearChosenEdges();
        }
        return;
    }
    item.data.all = true;
    auto choice = chooseDetail(this, tr("Connect all bars and shells to solids"), item,
                               m_model->document(), {}, {}, false);
    if (choice) {
        m_model->add(std::move(choice->item), tr("connect to solids"));
    }
}

void MainWindow::onRegionEdges(const std::function<void()>& command, bool surfaces)
{
    if (hasChosenEdges(surfaces) && !m_pickingEdges) {
        command();
        return;
    }
    startRegionEdgePick(command, surfaces);
}

bool MainWindow::hasChosenEdges(bool surfaces) const noexcept
{
    return !m_chosenEdges.empty() || (surfaces && !m_chosenSurfaceEdges.empty());
}

void MainWindow::clearChosenEdges()
{
    if (hasChosenEdges()) {
        m_chosenEdges.clear();
        m_chosenSurfaceEdges.clear();
        showChosenEdges();
    }
}

void MainWindow::startRegionEdgePick(std::function<void()> then, bool surfaces)
{
    if (m_viewport.isNull()) {
        return;
    }
    m_afterEdgePick = std::move(then);
    m_pickingEdges = true;
    m_pickingSurfaceEdges = surfaces;
    if (!surfaces) {
        m_chosenSurfaceEdges.clear(); // what comes next does not take them
    }
    m_viewport->setRegionEdgePickMode(true, surfaces);
    m_viewport->setFocus();
    showChosenEdges();
}

void MainWindow::finishRegionEdgePick(bool confirmed)
{
    if (!m_pickingEdges) {
        return;
    }
    m_pickingEdges = false;
    if (!m_viewport.isNull()) {
        m_viewport->setRegionEdgePickMode(false);
    }
    std::function<void()> const then = std::move(m_afterEdgePick);
    m_afterEdgePick = {};
    if (!confirmed) {
        m_chosenEdges.clear();
        m_chosenSurfaceEdges.clear();
    }
    showChosenEdges();
    if (confirmed && then && hasChosenEdges()) {
        then();
    }
}

void MainWindow::regionEdgeClicked(const render::RegionEdgePick& edge, bool additive)
{
    if (!m_pickingEdges) {
        return;
    }
    const setup::RegionEdgeTarget target{
        .region = edge.region, .loop = edge.loop, .edge = edge.edge};
    const auto found = std::ranges::find(m_chosenEdges, target);
    if (!additive) {
        m_chosenEdges = {target};
        m_chosenSurfaceEdges.clear();
    } else if (found != m_chosenEdges.end()) {
        m_chosenEdges.erase(found);
    } else {
        m_chosenEdges.push_back(target);
    }
    showChosenEdges();
}

void MainWindow::surfaceEdgeClicked(quint64 surface, int edge, bool additive)
{
    const setup::SurfaceEdgeTarget target{.surface = static_cast<geom::EntityId>(surface),
                                          .edge = edge};
    if (!m_pickingEdges || !m_pickingSurfaceEdges ||
        render::surfaceEdgePoints(m_model->drawing(), {.surface = target.surface, .edge = edge})
            .empty()) {
        return;
    }
    const auto found = std::ranges::find(m_chosenSurfaceEdges, target, &ChosenSurfaceEdge::target);
    if (additive && found != m_chosenSurfaceEdges.end()) {
        m_chosenSurfaceEdges.erase(found);
    } else {
        if (!additive) {
            m_chosenEdges.clear();
            m_chosenSurfaceEdges.clear();
        }
        m_chosenSurfaceEdges.push_back(
            {.target = target, .shape = shapeOf(m_model->drawing(), target.surface)});
    }
    showChosenEdges();
}

void MainWindow::showEdgeHighlight()
{
    if (m_viewport.isNull()) {
        return;
    }
    const geom::Drawing& drawing = m_model->drawing();
    std::vector<std::vector<Eigen::Vector3d>> polylines;
    const auto add = [&](std::vector<Eigen::Vector3d> points) {
        if (!points.empty()) {
            polylines.push_back(std::move(points));
        }
    };
    const auto addRegionEdge = [&](const setup::RegionEdgeTarget& e) {
        add(render::regionEdgePoints(drawing,
                                     {.region = e.region, .loop = e.loop, .edge = e.edge}));
    };
    const auto addSurfaceEdge = [&](const setup::SurfaceEdgeTarget& e) {
        add(render::surfaceEdgePoints(drawing, {.surface = e.surface, .edge = e.edge}));
    };
    if (hasChosenEdges() || m_pickingEdges) {
        std::ranges::for_each(m_chosenEdges, addRegionEdge);
        for (const ChosenSurfaceEdge& e : m_chosenSurfaceEdges) {
            addSurfaceEdge(e.target);
        }
    } else {
        std::ranges::for_each(m_itemEdges, addRegionEdge);
        std::ranges::for_each(m_itemSurfaceEdges, addSurfaceEdge);
    }
    m_viewport->setRegionEdgeHighlight(std::move(polylines));
}

void MainWindow::showChosenEdges()
{
    if (m_viewport.isNull()) {
        return;
    }
    showEdgeHighlight();
    const QString chosen = edgesText(static_cast<int>(m_chosenEdges.size()),
                                     static_cast<int>(m_chosenSurfaceEdges.size()));
    if (m_pickingEdges) {
        statusBar()->showMessage(
            (m_pickingSurfaceEdges ? pickEdgesPrompt() : pickRegionEdgesPrompt()) +
            QStringLiteral(" (") + chosen + QLatin1Char(')'));
    } else if (hasChosenEdges()) {
        statusBar()->showMessage(tr("%1 chosen").arg(chosen), 5000);
    } else {
        statusBar()->clearMessage();
    }
}

setup::Targets MainWindow::edgeTargets(bool ofRegions, bool ofSurfaces) const
{
    setup::Targets targets;
    if (ofRegions) {
        targets.regionEdges = m_chosenEdges;
    }
    if (ofSurfaces) {
        for (const ChosenSurfaceEdge& e : m_chosenSurfaceEdges) {
            targets.surfaceEdges.push_back(e.target);
        }
    }
    return targets;
}

setup::Targets MainWindow::shellTargets() const
{
    if (m_viewport.isNull()) {
        return {};
    }
    setup::Targets targets;
    const geom::Drawing& drawing = m_model->drawing();
    if (m_viewport->selectionTarget() == render::SelectionTarget::Drawing) {
        for (const geom::EntityId id : m_viewport->drawingSelection()) {
            const geom::Entity* entity = drawing.find(id);
            if (entity != nullptr && takesShells(*entity)) {
                targets.entities.push_back(id);
            }
        }
        return targets;
    }
    const auto& scene = m_viewport->scene();
    const auto& mesh = m_model->mesh().mesh;
    if (!scene || !mesh || scene->sharedMesh() != mesh) {
        return {};
    }
    for (const int e : m_viewport->selection().items(render::SelectionKind::Element)) {
        if (e >= 0 && e < mesh->elementCount() &&
            core::elementTypeInfo(mesh->elementType(e)).dimension == 2) {
            targets.elements.push_back(mesh->elementId(e));
        }
    }
    if (!targets.elements.empty()) {
        targets.meshGeneration = m_model->mesh().generation;
    }
    return targets;
}

void MainWindow::assignSolids()
{
    // REQ-025-06, REQ-026-20: the solids and swept regions selected, or the 3D
    // elements picked, else the volume groups checked.
    setup::SolidAssignmentItem item = newSolidAssignment(m_model->document());
    item.targets = selectedTargets(false, true);
    assignItem(tr("Assign solids"), std::move(item), 3, tr("assign solids"));
}

void MainWindow::assignFaceSprings()
{
    // REQ-025-13: on the faces chosen, REQ-035-05: or on what is selected that
    // takes shells, else on the surface groups checked.
    setup::SpringItem item{.id = {}, .targets = faceSpringTargets()};
    assignItem(faceSpringText(), std::move(item), 2, tr("assign springs"), true);
    clearChosenFaces();
}

void MainWindow::onFaces(const std::function<void()>& command, bool spring)
{
    if (m_pickingFaces) {
        return;
    }
    // The 2D groups of a mesh of the drawing are of its regions, not of faces
    // of 3D elements.
    const setup::Targets selected = spring ? faceSpringTargets() : shellTargets();
    if (hasChosenFaces() || !selected.empty() ||
        (!m_model->mesh().map && !m_model->meshGroups(2).empty())) {
        command();
        return;
    }
    startFacePick(command);
}

void MainWindow::startFacePick(std::function<void()> then)
{
    if (m_viewport.isNull()) {
        return;
    }
    // REQ-026-21, 22: the solids of the drawing do not wait for a mesh;
    // REQ-035-04: nor the surfaces.
    if (!m_model->meshHasSolids() &&
        std::ranges::none_of(m_model->drawing().entities(), [](const geom::Entity& entity) {
            return geom::isSolid(entity) || geom::isSurface(entity);
        })) {
        statusBar()->showMessage(
            tr("There are no solids, surfaces nor 3D elements to pick faces of."), 5000);
        return;
    }
    m_afterFacePick = std::move(then);
    m_pickingFaces = true;
    m_viewport->setFacePickMode(true);
    m_viewport->setFocus();
    showChosenFaces();
}

void MainWindow::finishFacePick(bool confirmed)
{
    if (!m_pickingFaces) {
        return;
    }
    m_pickingFaces = false;
    if (!m_viewport.isNull()) {
        m_viewport->setFacePickMode(false);
    }
    std::function<void()> const then = std::move(m_afterFacePick);
    m_afterFacePick = {};
    if (!confirmed) {
        m_chosenFaces.clear();
        m_chosenSolidFaces.clear();
    }
    showChosenFaces();
    if (confirmed && then && hasChosenFaces()) {
        then();
    }
}

void MainWindow::faceClicked(const core::FaceRef& face, bool additive)
{
    if (!m_pickingFaces || !m_model->mesh().mesh) {
        return;
    }
    const core::Mesh& mesh = *m_model->mesh().mesh;
    if (face.element < 0 || face.element >= mesh.elementCount()) {
        return;
    }
    if (const auto solidFace = solidFaceOf(face)) {
        if (solidFace->face == setup::kLostFace) {
            statusBar()->showMessage(meshOutOfDate(), 5000);
            return;
        }
        chooseSolidFace(*solidFace, additive);
        return;
    }
    std::vector<core::FaceRef> clicked{face};
    if (m_extendFaces != nullptr && m_extendFaces->isChecked()) {
        // REQ-025-09: the outer faces around within the angle; the surface
        // of the scene shown when it is of this mesh.
        const auto& scene = m_viewport.isNull() ? nullptr : m_viewport->scene();
        const double angle = m_faceAngle * std::numbers::pi / 180.0;
        if (scene && scene->sharedMesh() == m_model->mesh().mesh) {
            clicked = core::growFaces(mesh, scene->surface(), clicked, angle);
        } else {
            clicked = core::growFaces(mesh, core::extractSurface(mesh), clicked, angle);
        }
    }
    const bool chosen = std::ranges::find(m_chosenFaces, face) != m_chosenFaces.end();
    if (!additive) {
        m_chosenFaces = clicked;
        m_chosenSolidFaces.clear();
    } else if (chosen) {
        std::erase_if(m_chosenFaces, [&clicked](const core::FaceRef& f) {
            return std::ranges::find(clicked, f) != clicked.end();
        });
    } else {
        for (const core::FaceRef& f : clicked) {
            if (std::ranges::find(m_chosenFaces, f) == m_chosenFaces.end()) {
                m_chosenFaces.push_back(f);
            }
        }
    }
    showChosenFaces();
}

std::optional<setup::SolidFaceTarget> MainWindow::solidFaceOf(const core::FaceRef& face) const
{
    const setup::MeshContext& context = m_model->mesh();
    if (!context.map || !context.mesh) {
        return std::nullopt;
    }
    const auto& origins = context.map->solidFaces;
    const auto origin = std::ranges::find_if(origins, [&face](const mesher::SolidFaceOrigin& o) {
        return std::ranges::find(o.faces, face) != o.faces.end();
    });
    if (origin == origins.end()) {
        return std::nullopt;
    }
    setup::SolidFaceTarget target{.solid = origin->solid, .face = origin->face};
    if (m_model->meshInStep()) {
        return target;
    }
    // The drawing changed after MESH: a cut or a boolean numbers the faces of
    // the solid anew, so the number in the map may be of another one. The face
    // where the element face lies, if the solid is still there; the numbers of
    // a region stay while it is swept.
    target.face = setup::kLostFace;
    const geom::Entity* entity = m_model->drawing().find(origin->solid);
    if (entity == nullptr) {
        return target;
    }
    if (const auto* region = std::get_if<geom::RegionEntity>(&entity->shape)) {
        if (region->mesh.sweep) {
            target.face = origin->face;
        }
        return target;
    }
    const auto* solid = std::get_if<geom::SolidEntity>(&entity->shape);
    const std::array<core::FaceRef, 1> one{face};
    const std::vector<Eigen::Vector3d> t = render::faceTriangles(*context.mesh, one);
    if (solid == nullptr || t.size() < 3) {
        return target;
    }
    // Straight at the middle of its first triangle, from half its size away
    // on the outer side.
    const Eigen::Vector3d at = (t[0] + t[1] + t[2]) / 3.0;
    Eigen::Vector3d inside = Eigen::Vector3d::Zero();
    const auto nodes = context.mesh->elementNodes(face.element);
    for (const core::NodeIndex n : nodes) {
        inside += context.mesh->nodeCoordinates(n) / static_cast<double>(nodes.size());
    }
    Eigen::Vector3d inward = (t[1] - t[0]).cross(t[2] - t[0]).normalized();
    if (inward.dot(inside - at) < 0.0) {
        inward = -inward;
    }
    const double reach = 0.5 * (t[1] - t[0]).norm();
    const auto hit =
        geom::nearestFace(*solid, geom::Ray{.origin = at - reach * inward, .direction = inward});
    if (hit && hit->t <= 2.0 * reach) {
        target.face = hit->face;
    }
    return target;
}

void MainWindow::solidFaceClicked(quint64 solid, int face, bool additive)
{
    const auto id = static_cast<geom::EntityId>(solid);
    const auto shape = shapeOf(m_model->drawing(), id); // REQ-035-04: of a surface too
    if (!m_pickingFaces || !shape || render::solidFaceTriangles(*shape, face).empty()) {
        return;
    }
    chooseSolidFace({.solid = id, .face = face}, additive);
}

void MainWindow::chooseSolidFace(const setup::SolidFaceTarget& face, bool additive)
{
    const auto found = std::ranges::find(m_chosenSolidFaces, face, &ChosenSolidFace::target);
    if (additive && found != m_chosenSolidFaces.end()) {
        m_chosenSolidFaces.erase(found);
    } else {
        if (!additive) {
            m_chosenFaces.clear();
            m_chosenSolidFaces.clear();
        }
        m_chosenSolidFaces.push_back(
            {.target = face, .shape = shapeOf(m_model->drawing(), face.solid)});
    }
    showChosenFaces();
}

bool MainWindow::hasChosenFaces() const noexcept
{
    return !m_chosenFaces.empty() || !m_chosenSolidFaces.empty();
}

void MainWindow::clearChosenFaces()
{
    if (hasChosenFaces()) {
        m_chosenFaces.clear();
        m_chosenSolidFaces.clear();
        showChosenFaces();
    }
}

void MainWindow::drawingMoved()
{
    const geom::Drawing& drawing = m_model->drawing();
    const auto dropped = std::erase_if(m_chosenSolidFaces, [&drawing](const ChosenSolidFace& f) {
        return drawing.find(f.target.solid) == nullptr ||
               shapeOf(drawing, f.target.solid) != f.shape;
    });
    // The item selected may have other faces now, or be gone.
    if (!m_itemFaces.empty()) {
        m_itemFaces = facesOfItem(m_treeView->currentIndex());
        showFaceHighlight();
    }
    if (dropped > 0) {
        showChosenFaces();
    }
    // REQ-035-06: the edges likewise.
    const auto lost = std::erase_if(m_chosenSurfaceEdges, [&](const ChosenSurfaceEdge& e) {
        return drawing.find(e.target.surface) == nullptr ||
               shapeOf(drawing, e.target.surface) != e.shape;
    });
    if (!m_itemEdges.empty() || !m_itemSurfaceEdges.empty()) {
        takeEdgesOfItem(m_treeView->currentIndex());
    }
    if (lost > 0) {
        showChosenEdges();
    } else {
        showEdgeHighlight(); // where the edges are now
    }
}

void MainWindow::takeEdgesOfItem(const QModelIndex& index)
{
    const auto id = m_tree->itemAt(index);
    const setup::Item* item = id ? m_model->document().find(*id) : nullptr;
    const setup::Targets* targets = item != nullptr ? setup::targetsOf(*item) : nullptr;
    m_itemEdges =
        targets != nullptr ? targets->regionEdges : std::vector<setup::RegionEdgeTarget>{};
    m_itemSurfaceEdges =
        targets != nullptr ? targets->surfaceEdges : std::vector<setup::SurfaceEdgeTarget>{};
}

std::vector<setup::SolidFaceTarget> MainWindow::facesOfItem(const QModelIndex& index) const
{
    const auto id = m_tree->itemAt(index);
    const setup::Item* item = id ? m_model->document().find(*id) : nullptr;
    const setup::Targets* targets = item != nullptr ? setup::targetsOf(*item) : nullptr;
    return targets != nullptr ? targets->solidFaces : std::vector<setup::SolidFaceTarget>{};
}

std::vector<Eigen::Vector3d>
MainWindow::solidFaceTriangles(const setup::SolidFaceTarget& face) const
{
    const geom::Entity* entity = m_model->drawing().find(face.solid);
    if (entity == nullptr) {
        return {};
    }
    // The element faces when the mesh is of this drawing, and for a swept
    // region, which has no faces of its own in the drawing.
    const setup::MeshContext& context = m_model->mesh();
    const geom::SolidShape* solid = geom::bodyOf(entity->shape);
    if (context.mesh && context.map && (solid == nullptr || m_model->meshInStep())) {
        for (const mesher::SolidFaceOrigin& o : context.map->solidFaces) {
            if (o.solid == face.solid && o.face == face.face) {
                return render::faceTriangles(*context.mesh, o.faces);
            }
        }
    }
    return solid != nullptr ? render::solidFaceTriangles(*solid, face.face)
                            : std::vector<Eigen::Vector3d>{};
}

void MainWindow::showFaceHighlight()
{
    if (m_viewport.isNull()) {
        return;
    }
    std::vector<Eigen::Vector3d> triangles;
    const auto add = [&](const setup::SolidFaceTarget& face) {
        const std::vector<Eigen::Vector3d> more = solidFaceTriangles(face);
        triangles.insert(triangles.end(), more.begin(), more.end());
    };
    if (hasChosenFaces() || m_pickingFaces) {
        if (const auto& mesh = m_model->mesh().mesh) {
            triangles = render::faceTriangles(*mesh, m_chosenFaces);
        }
        for (const ChosenSolidFace& f : m_chosenSolidFaces) {
            add(f.target);
        }
    } else {
        std::ranges::for_each(m_itemFaces, add);
    }
    m_viewport->setFaceHighlight(std::move(triangles));
}

void MainWindow::showChosenFaces()
{
    if (m_viewport.isNull()) {
        return;
    }
    showFaceHighlight();
    const QString chosen = facesText(static_cast<int>(m_chosenSolidFaces.size()),
                                     static_cast<int>(m_chosenFaces.size()));
    if (m_pickingFaces) {
        statusBar()->showMessage(pickFacesPrompt() + QStringLiteral(" (") + chosen +
                                 QLatin1Char(')'));
    } else if (hasChosenFaces()) {
        statusBar()->showMessage(tr("%1 chosen").arg(chosen), 5000);
    } else {
        statusBar()->clearMessage();
    }
}

void MainWindow::chooseFacePickAngle()
{
    bool ok = false;
    const double angle =
        QInputDialog::getDouble(this, tr("Face Pick Angle"),
                                tr("Largest angle between the normals of neighbouring faces "
                                   "(degrees):"),
                                m_faceAngle, 0.0, 180.0, 1, &ok);
    if (ok) {
        m_faceAngle = angle;
        if (m_extendFaces != nullptr) {
            m_extendFaces->setChecked(true);
        }
    }
}

setup::Targets MainWindow::faceSpringTargets() const
{
    if (hasChosenFaces()) {
        return faceTargets();
    }
    setup::Targets targets;
    for (const geom::EntityId id : shellTargets().entities) {
        const auto shape = shapeOf(m_model->drawing(), id);
        if (!shape) {
            targets.groups.push_back({.name = mesher::entityGroupName(id), .dimension = 2});
            continue;
        }
        const auto faces = static_cast<int>(geom::solidMesh(*shape).faceStart.size());
        for (int face = 0; face < faces; ++face) {
            targets.solidFaces.push_back({.solid = id, .face = face});
        }
    }
    return targets;
}

setup::Targets MainWindow::faceTargets() const
{
    setup::Targets targets;
    if (!m_chosenFaces.empty()) {
        targets = m_model->targetsFrom({}, {}, false, m_chosenFaces);
    }
    for (const ChosenSolidFace& f : m_chosenSolidFaces) {
        targets.solidFaces.push_back(f.target);
    }
    return targets;
}

std::vector<setup::GroupTarget> MainWindow::nodeGroups() const
{
    std::vector<setup::GroupTarget> groups = m_model->meshGroups(0);
    if (m_model->meshHasSolids()) {
        for (setup::GroupTarget& g : m_model->meshGroups(2)) {
            groups.push_back(std::move(g));
        }
    }
    return groups;
}

void MainWindow::selectItem(setup::ItemId id)
{
    const QModelIndex index = m_tree->indexOf(id);
    if (index.isValid()) {
        m_treeView->setCurrentIndex(index);
        m_treeView->scrollTo(index);
    }
}

setup::Targets MainWindow::selectedTargets(bool withRegions, bool withSolids,
                                           bool withSurfaces) const
{
    if (m_viewport.isNull()) {
        return {};
    }
    if (m_viewport->selectionTarget() == render::SelectionTarget::Drawing) {
        const std::vector<geom::EntityId> selection = m_viewport->drawingSelection();
        // REQ-019-28, REQ-019b-24: the regions and the solids are left
        // out, with a warning, but where they are taken (REQ-026-20).
        const auto notSwept = [](const geom::Entity& entity) {
            const auto* region = std::get_if<geom::RegionEntity>(&entity.shape);
            return region != nullptr && !region->mesh.sweep;
        };
        const auto count = [&](bool (*kind)(const geom::Entity&)) {
            return static_cast<int>(std::ranges::count_if(selection, [&](geom::EntityId id) {
                const geom::Entity* entity = m_drafting->drawing().find(id);
                return entity != nullptr && kind(*entity);
            }));
        };
        QStringList warnings;
        const int regions = withSolids ? count(notSwept) : count(&geom::isRegion);
        if (regions > 0 && !withRegions) {
            warnings.append(regionsIgnored(regions));
        }
        // REQ-035-03: with the surfaces, the solids meshed as surfaces too.
        const auto otherSolid = [](const geom::Entity& entity) {
            return geom::isSolid(entity) && !takesShells(entity);
        };
        if (const int solids = withSurfaces ? count(otherSolid) : count(&geom::isSolid);
            solids > 0 && !withSolids) {
            warnings.append(solidsIgnored(solids));
        }
        // REQ-027-28, REQ-035-13: the surfaces take only shells and what acts
        // on them.
        if (const int surfaces = count(&geom::isSurface); surfaces > 0 && !withSurfaces) {
            warnings.append(surfacesIgnored(surfaces));
        }
        if (!warnings.isEmpty()) {
            statusBar()->showMessage(warnings.join(QLatin1Char(' ')), 5000);
        }
        return m_model->targetsFrom(selection, {}, withRegions, {}, withSolids, withSurfaces);
    }
    // Picked in the mesh shown, only if it is the model's.
    const auto& scene = m_viewport->scene();
    if (!scene || !m_model->mesh().mesh || scene->sharedMesh() != m_model->mesh().mesh) {
        return {};
    }
    render::SelectionItems picked;
    for (const render::SelectionKind kind :
         {render::SelectionKind::Element, render::SelectionKind::Node}) {
        picked[kind] = m_viewport->selection().items(kind);
    }
    return m_model->targetsFrom({}, picked);
}

void MainWindow::newMaterial()
{
    auto material = chooseMaterial(this, m_model->document().units());
    if (!material) {
        return;
    }
    material->data.name = setup::freeName(m_model->document(), *material, material->data.name);
    if (const auto id = m_model->add(std::move(*material), tr("new material"))) {
        selectItem(*id);
    }
}

void MainWindow::newSection()
{
    const auto shape = chooseSectionShape(this);
    if (!shape) {
        return;
    }
    setup::SectionItem section{.id = {}, .data = {}};
    const std::string name =
        setup::freeName(m_model->document(), section, engineText("Section").toStdString());
    section.data = app::newSection(name, *shape, m_model->document().units());
    const auto id = m_model->add(std::move(section), tr("new section"));
    if (!id) {
        return;
    }
    // REQ-010-05: a solid polygon takes the closed polylines selected, if any.
    if (*shape == static_cast<int>(std::variant_size_v<core::SectionShape>) - 1 &&
        !m_viewport.isNull() && !m_viewport->drawingSelection().empty()) {
        if (const auto problem =
                m_model->setSolidFromPolylines(*id, m_viewport->drawingSelection())) {
            showMessage(tr("Section from polylines"), *problem, true);
        }
    }
    selectItem(*id);
}

void MainWindow::assignBars()
{
    const setup::Targets targets = selectedTargets();
    const std::vector<setup::GroupTarget> groups = m_model->meshGroups(1);
    auto choice = chooseBars(this, m_model->document(), targets, groups);
    if (!choice) {
        return;
    }
    setup::BarAssignment bars{.id = {}, .targets = targets, .data = std::move(choice->data)};
    if (bars.targets.empty()) {
        bars.targets.groups = std::move(choice->groups);
    }
    m_model->push(setup::assign(m_model->documentForIds(), std::move(bars)), tr("assign bars"));
}

void MainWindow::showUnits()
{
    const setup::UnitNames names = setup::unitNames(m_model->document().units());
    m_units->setText(
        tr("Units: %1, %2, %3, %4, %5")
            .arg(QString::fromStdString(names.force), QString::fromStdString(names.length),
                 QString::fromStdString(names.mass), QString::fromStdString(names.time),
                 QString::fromStdString(names.temperature)));
}

void MainWindow::chooseUnits()
{
    QStringList labels;
    for (const setup::UnitSystem system : setup::kUnitSystems) {
        const setup::UnitNames n = setup::unitNames(system);
        labels.append(QStringLiteral("%1, %2, %3, %4, %5")
                          .arg(QString::fromStdString(n.force), QString::fromStdString(n.length),
                               QString::fromStdString(n.mass), QString::fromStdString(n.time),
                               QString::fromStdString(n.temperature)));
    }
    const setup::UnitSystem current = m_model->document().units();
    const auto currentIndex = static_cast<int>(std::ranges::find(setup::kUnitSystems, current) -
                                               setup::kUnitSystems.begin());
    bool ok = false;
    const QString chosen = QInputDialog::getItem(this, tr("Units"), tr("Unit system:"), labels,
                                                 currentIndex, false, &ok);
    if (!ok) {
        return;
    }
    const auto at = static_cast<std::size_t>(labels.indexOf(chosen));
    const setup::UnitSystem to = setup::kUnitSystems.at(at);
    if (to == current) {
        return;
    }
    // REQ-010-03: the values of the model are converted, the drawing is not.
    const QString length = QString::fromStdString(setup::unitNames(to).length);
    const auto answer = QMessageBox::question(
        this, tr("Change the units"),
        tr("The values of the model will be converted to the new units. The drawing is not "
           "converted: its coordinates stay as drawn, read in %1 from now on. Change the "
           "units?")
            .arg(length));
    if (answer == QMessageBox::Yes) {
        m_model->push(setup::changeUnits(m_model->document(), to), tr("change units"));
    }
}

void MainWindow::activateItem(const QModelIndex& index)
{
    // REQ-010-16: a double click on a load case or combination makes it the
    // active one.
    const auto id = m_tree->itemAt(index);
    if (!id) {
        return;
    }
    const setup::Item* item = m_model->document().find(*id);
    if (item != nullptr && (std::holds_alternative<setup::LoadCase>(*item) ||
                            std::holds_alternative<setup::Combination>(*item))) {
        m_model->push(setup::setActiveCase(m_model->document(), *id), tr("activate load case"));
    }
}

void MainWindow::highlightTargets(const QModelIndex& index)
{
    // REQ-010-19: the targets of the item selected in the tree, selected in
    // the viewport. REQ-026-21: and its faces of solids, highlighted.
    m_itemFaces = facesOfItem(index);
    showFaceHighlight();
    const auto id = m_tree->itemAt(index);
    // REQ-035-06: the edges among its targets; REQ-035-12: the axes of a
    // shell assignment.
    const setup::Item* selected = id ? m_model->document().find(*id) : nullptr;
    takeEdgesOfItem(index);
    showEdgeHighlight();
    const bool shell =
        selected != nullptr && std::holds_alternative<setup::ShellAssignmentItem>(*selected);
    if (const auto shown = shell ? id : std::nullopt;
        shown != m_model->symbolOptions().shellAxesOf) {
        SymbolOptions options = m_model->symbolOptions();
        options.shellAxesOf = shown;
        m_model->setSymbolOptions(std::move(options));
    }
    if (!id || m_viewport.isNull()) {
        return;
    }
    const setup::Item* item = m_model->document().find(*id);
    const setup::Targets* targets = item != nullptr ? setup::targetsOf(*item) : nullptr;
    if (targets == nullptr) {
        return;
    }
    if (!targets->entities.empty()) {
        m_viewport->setDrawingSelection(targets->entities);
    }
    // Groups and picked items, on the mesh shown, if it is the model's.
    const setup::MeshContext& mesh = m_model->mesh();
    const auto& scene = m_viewport->scene();
    if (!mesh.mesh || !scene || scene->sharedMesh() != mesh.mesh) {
        return;
    }
    render::SelectionItems items;
    auto& elements = items[render::SelectionKind::Element];
    auto& nodes = items[render::SelectionKind::Node];
    for (const setup::GroupTarget& g : targets->groups) {
        if (const core::Group* group = mesh.mesh->findGroup(g.name, g.dimension)) {
            elements.insert(elements.end(), group->elements.begin(), group->elements.end());
        }
    }
    if (targets->meshGeneration == mesh.generation) {
        for (const core::ExternalId e : targets->elements) {
            if (const auto found = mesh.mesh->findElement(e)) {
                elements.push_back(*found);
            }
        }
        for (const core::ExternalId n : targets->nodes) {
            if (const auto found = mesh.mesh->findNode(n)) {
                nodes.push_back(*found);
            }
        }
    }
    if (!items.empty()) {
        m_viewport->setSelection(items);
    }
}

void MainWindow::showModelMenu(const QPoint& position)
{
    // REQ-010-18: new, rename, duplicate, copy and delete, from the tree.
    const QModelIndex index = m_treeView->indexAt(position);
    const auto group = m_tree->groupAt(index);
    const auto id = m_tree->itemAt(index);
    const setup::Document& document = m_model->document();
    const setup::Item* item = id ? document.find(*id) : nullptr;
    QMenu menu;
    if (item == nullptr && group == ModelTree::Group::LoadCases) {
        menu.addAction(tr("New load case..."), this, [this] {
            bool ok = false;
            const QString name = QInputDialog::getText(
                this, tr("New load case"), tr("Name:"), QLineEdit::Normal,
                QString::fromStdString(setup::freeName(m_model->document(), setup::LoadCase{},
                                                       engineText("Load case").toStdString())),
                &ok);
            if (ok && !name.isEmpty()) {
                m_model->push(setup::addItem(m_model->documentForIds(),
                                             setup::LoadCase{.id = {},
                                                             .name = name.toStdString(),
                                                             .standard = {},
                                                             .category = {}}),
                              tr("new load case"));
            }
        });
    }
    if (item != nullptr) {
        const setup::ItemId itemId = id.value_or(setup::ItemId{});
        if (std::holds_alternative<setup::LoadCase>(*item) ||
            std::holds_alternative<setup::Combination>(*item)) {
            menu.addAction(tr("Activate"), this, [this, index] { activateItem(index); });
        }
        if (std::holds_alternative<setup::LoadCase>(*item)) {
            menu.addAction(tr("Function of time..."), this,
                           [this, itemId] { editTimeFunction(this, m_model, itemId); });
        }
        if (std::holds_alternative<setup::Combination>(*item)) {
            menu.addAction(tr("Edit factors..."), this,
                           [this, itemId] { editCombination(itemId); });
        }
        if (!setup::nameOf(*item).empty()) {
            menu.addAction(tr("Rename..."), this, [this, itemId] {
                const setup::Item* current = m_model->document().find(itemId);
                if (current == nullptr) {
                    return;
                }
                bool ok = false;
                const QString name =
                    QInputDialog::getText(this, tr("Rename"), tr("Name:"), QLineEdit::Normal,
                                          QString::fromStdString(setup::nameOf(*current)), &ok);
                if (!ok || name.isEmpty()) {
                    return;
                }
                setup::Item renamed = *current;
                std::visit(
                    [&](auto& i) {
                        using T = std::decay_t<decltype(i)>;
                        if constexpr (std::is_same_v<T, setup::MaterialItem> ||
                                      std::is_same_v<T, setup::SectionItem>) {
                            i.data.name = name.toStdString();
                        } else if constexpr (std::is_same_v<T, setup::LoadCase> ||
                                             std::is_same_v<T, setup::Combination>) {
                            i.name = name.toStdString();
                        }
                    },
                    renamed);
                m_model->push(setup::changeItem(m_model->document(), renamed), tr("rename"));
            });
        }
        if (setup::targetsOf(*item) == nullptr || std::holds_alternative<setup::LoadItem>(*item)) {
            menu.addAction(tr("Duplicate"), this, [this, itemId] {
                m_model->push(setup::duplicateItem(m_model->documentForIds(), itemId),
                              tr("duplicate"));
            });
        }
        if (const auto* load = std::get_if<setup::LoadItem>(item)) {
            menu.addAction(tr("Copy to load case..."), this, [this, itemId, from = load->loadCase] {
                QStringList names;
                std::vector<setup::ItemId> cases;
                for (const setup::Item& other : m_model->document().items()) {
                    const auto* c = std::get_if<setup::LoadCase>(&other);
                    if (c != nullptr && c->id != from) {
                        names.append(QString::fromStdString(c->name));
                        cases.push_back(c->id);
                    }
                }
                if (cases.empty()) {
                    showMessage(tr("Copy loads"), tr("There is no other load case."), false);
                    return;
                }
                bool ok = false;
                const QString chosen = QInputDialog::getItem(
                    this, tr("Copy loads"), tr("Load case:"), names, 0, false, &ok);
                if (!ok) {
                    return;
                }
                const auto at = static_cast<std::size_t>(names.indexOf(chosen));
                const std::array<setup::ItemId, 1> loads{itemId};
                m_model->push(setup::copyLoads(m_model->documentForIds(), loads, cases.at(at)),
                              tr("copy loads"));
            });
        }
        menu.addSeparator();
        menu.addAction(tr("Delete"), this, [this, itemId] {
            m_model->push(setup::removeItem(m_model->document(), itemId), tr("delete"));
        });
    }
    if (!menu.isEmpty()) {
        menu.exec(m_treeView->viewport()->mapToGlobal(position));
    }
}

void MainWindow::createDraftingUi()
{
    // REQ-005-04: the command line, docked at the bottom.
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by their Qt parents.
    m_commandLine = new CommandLineWidget(this);
    auto* dock = new QDockWidget(tr("Command Line"), this);
    m_drafting = new DraftingController(m_viewport, m_commandLine, this);
    // Feature 010: the model document shares the undo stack of the drawing.
    m_model = new ModelController(m_drafting->undoStack(), m_drafting->drawing(), this);
    // REQ-017-29 to 32: the targets follow the edits of the drawing.
    m_drafting->setFollowTargets(
        [this](std::span<const geom::Derivation> derived,
               std::span<const std::pair<geom::EntityId, geom::EntityId>> copies,
               QUndoCommand* parent) { return m_model->followEntities(derived, copies, parent); });
    // REQ-019-15: REGION keeps the entities with an assignment.
    m_drafting->setKeepEntity(
        [this](geom::EntityId entity) { return m_model->hasAssignment(entity); });
    // REQ-018-05: the measurements in the length unit of the model.
    const auto lengthUnit = [this] {
        m_drafting->setLengthUnit(QString::fromStdString(
            setup::unitLabel(m_model->document().units(), setup::quantity::kLength)));
    };
    lengthUnit();
    connect(m_model, &ModelController::documentChanged, this, lengthUnit);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    dock->setObjectName(QStringLiteral("commandLine"));
    dock->setWidget(m_commandLine);
    dock->setFeatures(QDockWidget::DockWidgetMovable | QDockWidget::DockWidgetFloatable);
    addDockWidget(Qt::BottomDockWidgetArea, dock);

    // REQ-016-24: the layers, docked on the right, shown by LAYER.
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by their Qt parents.
    m_layerModel = new LayerModel(m_drafting->editableDrawing(), m_drafting->undoStack(), this);
    m_layerPanel = new LayerPanel(m_layerModel, this);
    m_layerDock = new QDockWidget(tr("Layers"), this);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    m_layerDock->setObjectName(QStringLiteral("layers"));
    m_layerDock->setWidget(m_layerPanel);
    addDockWidget(Qt::RightDockWidgetArea, m_layerDock);
    m_layerDock->hide();
    // REQ-020-01, 21: IMPORT and EXPORT typed.
    connect(m_drafting, &DraftingController::cadImportRequested, this, &MainWindow::chooseCadFile);
    connect(m_drafting, &DraftingController::cadExportRequested, this,
            [this](bool selectionOnly) { exportCad(selectionOnly); });
    connect(m_drafting, &DraftingController::layerPanelRequested, this, [this] {
        m_layerDock->show();
        m_layerDock->raise();
        m_layerPanel->view()->setFocus();
    });
    connect(m_drafting, &DraftingController::drawingRestored, m_layerModel, &LayerModel::refresh);
    // REQ-016-24: a refusal, in the status bar and the console.
    connect(m_layerModel, &LayerModel::refused, this, [this](const QString& message) {
        statusBar()->showMessage(message, 5000);
        m_commandLine->appendHistory(message);
    });

    // REQ-018-26: the dimension styles, docked on the right, shown by
    // DIMSTYLE; REQ-018-27: a refusal in the status bar and the console.
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by their Qt parents.
    m_dimStyleModel =
        new DimStyleModel(m_drafting->editableDrawing(), m_drafting->undoStack(), this);
    m_dimStylePanel = new DimStylePanel(m_dimStyleModel, this);
    m_dimStyleDock = new QDockWidget(tr("Dimension Styles"), this);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    m_dimStyleDock->setObjectName(QStringLiteral("dimStyles"));
    m_dimStyleDock->setWidget(m_dimStylePanel);
    addDockWidget(Qt::RightDockWidgetArea, m_dimStyleDock);
    m_dimStyleDock->hide();
    connect(m_drafting, &DraftingController::dimStylePanelRequested, this, [this] {
        m_dimStyleDock->show();
        m_dimStyleDock->raise();
        m_dimStylePanel->view()->setFocus();
    });
    connect(m_drafting, &DraftingController::drawingRestored, m_dimStyleModel,
            &DimStyleModel::refresh);
    connect(m_dimStyleModel, &DimStyleModel::refused, this, [this](const QString& message) {
        statusBar()->showMessage(message, 5000);
        m_commandLine->appendHistory(message);
    });

    // REQ-019-33: the named UCS, docked on the right, shown by Tools >
    // UCS > Named UCS; Set Current goes to the command session.
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by their Qt parents.
    m_ucsModel = new UcsModel(
        m_drafting->editableDrawing(), m_drafting->undoStack(),
        [this](std::optional<geom::UcsId> ucs) { m_drafting->makeUcsCurrent(ucs); }, this);
    m_ucsPanel = new UcsPanel(m_ucsModel, this);
    m_ucsDock = new QDockWidget(tr("UCS"), this);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    m_ucsDock->setObjectName(QStringLiteral("ucs"));
    m_ucsDock->setWidget(m_ucsPanel);
    addDockWidget(Qt::RightDockWidgetArea, m_ucsDock);
    m_ucsDock->hide();
    connect(m_drafting, &DraftingController::drawingRestored, m_ucsModel, &UcsModel::refresh);
    connect(m_drafting, &DraftingController::currentUcsChanged, m_ucsModel, &UcsModel::refresh);
    connect(m_ucsModel, &UcsModel::refused, this, [this](const QString& message) {
        statusBar()->showMessage(message, 5000);
        m_commandLine->appendHistory(message);
    });

    // Keys typed on the viewport go to the command line (as in AutoCAD).
    m_viewport->installEventFilter(this);
}

void MainWindow::createDraftingMenus()
{
    using geom::CommandName;
    const auto command = [this](QMenu* menu, const QString& text, CommandName name) {
        QAction* action =
            menu->addAction(text, m_drafting, [this, name] { m_drafting->run(name); });
        m_viewActions.append(action);
        return action;
    };

    // REQ-005-15 to 17
    QMenu* drawMenu = menuBar()->addMenu(tr("&Draw"));
    command(drawMenu, tr("&Point"), CommandName::Point);
    command(drawMenu, tr("&Line"), CommandName::Line);
    command(drawMenu, tr("P&olyline"), CommandName::Pline);
    // REQ-016-07 to 12
    command(drawMenu, tr("&Circle"), CommandName::Circle);
    command(drawMenu, tr("&Arc"), CommandName::Arc);
    command(drawMenu, tr("&Ellipse"), CommandName::Ellipse);
    command(drawMenu, tr("&Rectangle"), CommandName::Rectang);
    command(drawMenu, tr("Pol&ygon"), CommandName::Polygon);
    command(drawMenu, tr("&Spline"), CommandName::Spline);
    // REQ-019-32
    command(drawMenu, tr("Re&gion"), CommandName::Region);
    // REQ-019b-28: the solids.
    QMenu* solidsMenu = drawMenu->addMenu(tr("Sol&ids"));
    command(solidsMenu, tr("&Box"), CommandName::Box);
    command(solidsMenu, tr("&Cylinder"), CommandName::Cylinder);
    command(solidsMenu, tr("C&one"), CommandName::Cone);
    command(solidsMenu, tr("&Sphere"), CommandName::Sphere);
    command(solidsMenu, tr("&Wedge"), CommandName::Wedge);
    command(solidsMenu, tr("&Torus"), CommandName::Torus);
    solidsMenu->addSeparator();
    command(solidsMenu, tr("E&xtrude"), CommandName::Extrude);
    command(solidsMenu, tr("&Revolve"), CommandName::Revolve);
    // REQ-027-32: the surfaces (EXTRUDE and REVOLVE make them with their
    // option Mode).
    QMenu* surfacesMenu = drawMenu->addMenu(tr("Sur&faces"));
    command(surfacesMenu, tr("&Planar Surface"), CommandName::PlaneSurf)
        ->setStatusTip(tr("Make a planar surface from two corners or from regions (PLANESURF)"));
    command(surfacesMenu, tr("&Edge Surface"), CommandName::EdgeSurf)
        ->setStatusTip(tr("Make a surface between four curves that meet end to end (EDGESURF)"));
    command(surfacesMenu, tr("E&xtract Faces"), CommandName::ExtractFaces)
        ->setStatusTip(tr("Copy faces of solids as surfaces (EXTRACTFACES)"));
    drawMenu->addSeparator();
    // REQ-016-24
    command(drawMenu, tr("Layers..."), CommandName::Layer);

    // A command started with an option typed (as the measurements below).
    const auto withOption = [this](QMenu* menu, const QString& text, CommandName name,
                                   const QStringList& options) {
        QAction* action = menu->addAction(text, m_drafting, [this, name, options] {
            m_drafting->run(name);
            for (const QString& option : options) {
                if (m_drafting->isCommandActive()) {
                    m_drafting->enterText(option);
                }
            }
        });
        m_viewActions.append(action);
        return action;
    };
    // REQ-019-10, 32: the plan view.
    QMenu* planMenu = m_viewMenu->addMenu(tr("&Plan View"));
    withOption(planMenu, tr("&Current UCS"), CommandName::Plan, {QStringLiteral("C")});
    withOption(planMenu, tr("&World"), CommandName::Plan, {QStringLiteral("W")});

    // REQ-019b-18, 29, 30: the visual style of the solids, saved and out of
    // the undo, and the number of isolines, asked by ISOLINES.
    QMenu* styleMenu = m_viewMenu->addMenu(tr("&Visual Style"));
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by its Qt parent.
    auto* styleGroup = new QActionGroup(styleMenu);
    const std::array<std::pair<QString, geom::VisualStyle>, 2> styles{{
        {tr("Shaded with &Edges"), geom::VisualStyle::ShadedWithEdges},
        {tr("&Wireframe"), geom::VisualStyle::Wireframe},
    }};
    for (const auto& [text, style] : styles) {
        QAction* action = styleMenu->addAction(
            text, m_drafting, [this, style = style] { m_drafting->setVisualStyle(style); });
        action->setCheckable(true);
        action->setData(static_cast<int>(style));
        styleGroup->addAction(action);
        m_viewActions.append(action);
        m_styleActions.append(action);
    }
    const auto showStyle = [this] {
        const auto style = static_cast<int>(m_drafting->drawing().solidSettings().style);
        for (QAction* action : std::as_const(m_styleActions)) {
            action->setChecked(action->data().toInt() == style);
        }
    };
    showStyle();
    connect(m_drafting, &DraftingController::solidSettingsChanged, this, showStyle);
    connect(m_drafting, &DraftingController::drawingRestored, this, showStyle);
    styleMenu->addSeparator();
    command(styleMenu, tr("&Isolines..."), CommandName::Isolines);

    // REQ-005-28 to 30
    QMenu* modifyMenu = menuBar()->addMenu(tr("&Modify"));
    command(modifyMenu, tr("&Move"), CommandName::Move);
    command(modifyMenu, tr("&Copy"), CommandName::Copy);
    QAction* erase =
        modifyMenu->addAction(tr("&Erase"), m_drafting, &DraftingController::deleteSelection);
    erase->setShortcut(QKeySequence::Delete);
    m_viewActions.append(erase);
    // REQ-017-06 to 28
    modifyMenu->addSeparator();
    command(modifyMenu, tr("&Rotate"), CommandName::Rotate);
    command(modifyMenu, tr("M&irror"), CommandName::Mirror);
    command(modifyMenu, tr("&Scale"), CommandName::Scale);
    command(modifyMenu, tr("&Offset"), CommandName::Offset);
    modifyMenu->addSeparator();
    command(modifyMenu, tr("&Trim"), CommandName::Trim);
    command(modifyMenu, tr("E&xtend"), CommandName::Extend);
    command(modifyMenu, tr("&Fillet"), CommandName::Fillet);
    command(modifyMenu, tr("C&hamfer"), CommandName::Chamfer);
    modifyMenu->addSeparator();
    QMenu* arrayMenu = modifyMenu->addMenu(tr("&Array"));
    command(arrayMenu, tr("&Rectangular"), CommandName::ArrayRect);
    command(arrayMenu, tr("&Polar"), CommandName::ArrayPolar);
    command(modifyMenu, tr("Ex&plode"), CommandName::Explode);
    command(modifyMenu, tr("&Join"), CommandName::Join);
    // REQ-019b-13 to 15, 28: the edits of the solids.
    QMenu* solidEditMenu = modifyMenu->addMenu(tr("So&lid Editing"));
    command(solidEditMenu, tr("&Slice"), CommandName::Slice);
    command(solidEditMenu, tr("&Fillet Edges"), CommandName::FilletEdge);
    command(solidEditMenu, tr("&Chamfer Edges"), CommandName::ChamferEdge);
    // REQ-019-16 to 18, 32, REQ-019b-11, 28: of regions and of solids.
    QMenu* booleanMenu = modifyMenu->addMenu(tr("&Booleans"));
    command(booleanMenu, tr("&Union"), CommandName::Union);
    command(booleanMenu, tr("&Subtract"), CommandName::Subtract);
    command(booleanMenu, tr("&Intersect"), CommandName::Intersect);

    // REQ-018-32: the dimensions.
    QMenu* dimensionMenu = menuBar()->addMenu(tr("Dime&nsion"));
    command(dimensionMenu, tr("&Linear"), CommandName::DimLinear);
    command(dimensionMenu, tr("&Aligned"), CommandName::DimAligned);
    command(dimensionMenu, tr("An&gular"), CommandName::DimAngular);
    command(dimensionMenu, tr("&Radius"), CommandName::DimRadius);
    command(dimensionMenu, tr("&Diameter"), CommandName::DimDiameter);
    dimensionMenu->addSeparator();
    command(dimensionMenu, tr("Reass&ociate"), CommandName::DimReassociate);
    command(dimensionMenu, tr("Di&sassociate"), CommandName::DimDisassociate);
    dimensionMenu->addSeparator();
    command(dimensionMenu, tr("Dimension &Style..."), CommandName::DimStyle);

    // REQ-005-21 to 24: toggles in the Tools menu and on the status bar.
    QMenu* toolsMenu = menuBar()->addMenu(tr("&Tools"));
    const auto toggle = [&](const QString& text, const QString& button, Qt::Key key, bool on,
                            void (DraftingController::*slot)(bool)) {
        QAction* action = toolsMenu->addAction(text);
        action->setCheckable(true);
        action->setChecked(on);
        action->setShortcut(QKeySequence(key));
        connect(action, &QAction::toggled, m_drafting, slot);
        // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by the status bar.
        auto* toolButton = new QToolButton(this);
        toolButton->setText(button);
        toolButton->setCheckable(true);
        toolButton->setChecked(on);
        toolButton->setAutoRaise(true);
        toolButton->setToolTip(text);
        connect(toolButton, &QToolButton::toggled, action, &QAction::setChecked);
        connect(action, &QAction::toggled, toolButton, &QToolButton::setChecked);
        statusBar()->addPermanentWidget(toolButton);
        m_viewActions.append(action);
        return action;
    };
    const geom::DraftingSettings& settings = m_drafting->settings();
    toggle(tr("&Object Snap"), tr("SNAP"), Qt::Key_F3, settings.objectSnap,
           &DraftingController::setObjectSnap);
    toggle(tr("&Grid Snap"), tr("GRID"), Qt::Key_F9, settings.gridSnap,
           &DraftingController::setGridSnap);
    QAction* ortho = toggle(tr("O&rtho"), tr("ORTHO"), Qt::Key_F8, settings.ortho,
                            &DraftingController::setOrtho);
    // REQ-016-18, 19
    QAction* polar = toggle(tr("&Polar Tracking"), tr("POLAR"), Qt::Key_F10, settings.polar,
                            &DraftingController::setPolar);
    // REQ-016-20
    toggle(tr("D&ynamic Input"), tr("DYN"), Qt::Key_F12, m_drafting->dynamicInput(),
           &DraftingController::setDynamicInput);
    // REQ-016-19: turning one on turned the other off in the settings.
    connect(m_drafting, &DraftingController::settingsChanged, this, [this, ortho, polar] {
        ortho->setChecked(m_drafting->settings().ortho);
        polar->setChecked(m_drafting->settings().polar);
    });

    // REQ-016-17: the seven modes, in the order of SnapMode.
    QMenu* modes = toolsMenu->addMenu(tr("Object Snap &Modes"));
    const std::array<QString, geom::kSnapModes> modeTexts = {
        tr("&Endpoint"),      tr("&Midpoint"), tr("&Intersection"), tr("&Center"),
        tr("&Perpendicular"), tr("&Tangent"),  tr("&Nearest"),
    };
    std::array<QAction*, geom::kSnapModes> modeActions{};
    for (std::size_t i = 0; i < geom::kSnapModes; ++i) {
        QAction* action = modes->addAction(modeTexts.at(i));
        action->setCheckable(true);
        action->setChecked(settings.modes.at(i));
        const auto mode = static_cast<geom::SnapMode>(i);
        connect(action, &QAction::toggled, m_drafting,
                [this, mode](bool on) { m_drafting->setSnapMode(mode, on); });
        m_viewActions.append(action);
        modeActions.at(i) = action;
    }

    // REQ-026-18: how the solids are meshed, and the regions swept.
    toolsMenu->addSeparator();
    command(toolsMenu, tr("Solid &Mesh Options"), CommandName::MeshSolid)
        ->setStatusTip(tr("Set the size, the element, the layers and the sweep of the mesh of "
                          "solids (MESHSOLID)"));
    // REQ-027-12, 32: how the surfaces are meshed.
    command(toolsMenu, tr("Sur&face Mesh Options"), CommandName::MeshSurface)
        ->setStatusTip(tr("Set the size, the element and the method of the mesh of surfaces "
                          "(MESHSURFACE)"));
    command(toolsMenu, tr("Region S&weep"), CommandName::MeshSweep)
        ->setStatusTip(tr("Sweep regions into 3D elements when they are meshed, by extrusion or "
                          "revolution (MESHSWEEP)"));
    // REQ-028-13: the order of the elements MESH makes, by MESHORDER (one
    // undo step); the check follows the drawing (an undo, a project opened).
    // REQ-029-10: and, after a separator, the quadratic family, likewise.
    QMenu* orderMenu = toolsMenu->addMenu(tr("Mesh &Order"));
    orderMenu->menuAction()->setStatusTip(
        tr("Set the order of the elements made by MESH: linear, or quadratic with mid-edge nodes "
           "(MESHORDER)"));
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by its Qt parent.
    auto* orderGroup = new QActionGroup(orderMenu);
    const std::array<std::tuple<QString, QString, geom::ElementOrder>, 2> orders{{
        {tr("&Linear"), QStringLiteral("L"), geom::ElementOrder::Linear},
        {tr("&Quadratic"), QStringLiteral("Q"), geom::ElementOrder::Quadratic},
    }};
    std::array<std::pair<QAction*, geom::ElementOrder>, 2> orderActions{};
    for (std::size_t i = 0; i < orders.size(); ++i) {
        const auto& [text, option, order] = orders.at(i);
        QAction* action = withOption(orderMenu, text, CommandName::MeshOrder, {option});
        action->setCheckable(true);
        action->setStatusTip(order == geom::ElementOrder::Linear
                                 ? tr("Mesh with linear elements (MESHORDER)")
                                 : tr("Mesh with quadratic elements, with a node in the middle "
                                      "of each edge (MESHORDER)"));
        orderGroup->addAction(action);
        orderActions.at(i) = {action, order};
    }
    orderMenu->addSeparator();
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by its Qt parent.
    auto* familyGroup = new QActionGroup(orderMenu);
    const std::array<std::tuple<QString, QString, geom::ElementFamily>, 2> families{{
        {tr("&Serendipity"), QStringLiteral("S"), geom::ElementFamily::Serendipity},
        {tr("L&agrange"), QStringLiteral("L"), geom::ElementFamily::Lagrange},
    }};
    std::array<std::pair<QAction*, geom::ElementFamily>, 2> familyActions{};
    for (std::size_t i = 0; i < families.size(); ++i) {
        const auto& [text, option, family] = families.at(i);
        QAction* action =
            withOption(orderMenu, text, CommandName::MeshOrder, {QStringLiteral("F"), option});
        action->setCheckable(true);
        action->setStatusTip(family == geom::ElementFamily::Serendipity
                                 ? tr("Quadratic elements with nodes on the edges only: Quad8, "
                                      "Hex20, Wedge15, Pyramid13 (MESHORDER)")
                                 : tr("Quadratic elements with nodes also at the centres of the "
                                      "quadrilaterals, of the quadrilateral faces and of the "
                                      "hexahedra: Quad9, Hex27, Wedge18, Pyramid14 (MESHORDER)"));
        familyGroup->addAction(action);
        familyActions.at(i) = {action, family};
    }
    connect(orderMenu, &QMenu::aboutToShow, this, [this, orderActions, familyActions] {
        const geom::MeshSettings& mesh = m_drafting->drawing().meshSettings();
        for (const auto& [action, order] : orderActions) {
            action->setChecked(order == mesh.order);
        }
        for (const auto& [action, family] : familyActions) {
            action->setChecked(family == mesh.family);
        }
    });

    // REQ-018-32: the measurements.
    toolsMenu->addSeparator();
    QMenu* inquiryMenu = toolsMenu->addMenu(tr("In&quiry"));
    // Radius and Angle are the options of MEASUREGEOM.
    const auto measure = [this, inquiryMenu](const QString& text, const QString& option) {
        QAction* action = inquiryMenu->addAction(text, m_drafting, [this, option] {
            m_drafting->run(CommandName::MeasureGeom);
            if (m_drafting->isCommandActive()) {
                m_drafting->enterText(option);
            }
        });
        m_viewActions.append(action);
    };
    command(inquiryMenu, tr("&Distance"), CommandName::Dist);
    measure(tr("&Radius"), QStringLiteral("R"));
    measure(tr("An&gle"), QStringLiteral("A"));
    command(inquiryMenu, tr("A&rea"), CommandName::Area);
    // REQ-019-20, 32
    command(inquiryMenu, tr("Region/&Mass Properties"), CommandName::MassProp);

    // REQ-019-02 to 05, 32: the UCS, each option of the command.
    QMenu* ucsMenu = toolsMenu->addMenu(tr("&UCS"));
    withOption(ucsMenu, tr("&World"), CommandName::Ucs, {QStringLiteral("W")});
    withOption(ucsMenu, tr("&Origin"), CommandName::Ucs, {QStringLiteral("O")});
    withOption(ucsMenu, tr("&3 Point"), CommandName::Ucs, {QStringLiteral("3P")});
    withOption(ucsMenu, tr("O&bject"), CommandName::Ucs, {QStringLiteral("OB")});
    withOption(ucsMenu, tr("&View", "UCS option"), CommandName::Ucs, {QStringLiteral("V")});
    withOption(ucsMenu, tr("&Previous"), CommandName::Ucs, {QStringLiteral("P")});
    ucsMenu->addSeparator();
    QAction* namedUcs = ucsMenu->addAction(tr("&Named UCS..."), this, [this] {
        m_ucsModel->refresh();
        m_ucsDock->show();
        m_ucsDock->raise();
        m_ucsPanel->view()->setFocus();
    });
    m_viewActions.append(namedUcs);

    toolsMenu->addSeparator();
    QAction* settingsAction =
        toolsMenu->addAction(tr("&Drafting Settings..."), this, [this, modeActions] {
            const geom::DraftingSettings& current = m_drafting->settings();
            DraftingSettingsDialog dialog(current, this);
            if (dialog.exec() == QDialog::Accepted) {
                m_drafting->setGridStep(dialog.gridStep());
                m_drafting->setAperture(dialog.aperturePx());
                m_drafting->setPolarIncrement(dialog.polarIncrementDeg());
                // Through the menu, so that it stays in step.
                const std::array<bool, geom::kSnapModes> chosen = dialog.modes();
                for (std::size_t i = 0; i < geom::kSnapModes; ++i) {
                    modeActions.at(i)->setChecked(chosen.at(i));
                }
            }
        });
    m_viewActions.append(settingsAction);

    // REQ-041-02: each language by its own name, whatever the current one.
    QMenu* languageMenu = toolsMenu->addMenu(tr("&Language"));
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by its Qt parent.
    auto* languageGroup = new QActionGroup(languageMenu);
    const Language saved = savedLanguage(QSettings());
    const std::array<std::pair<QString, Language>, 2> languages{
        {{QStringLiteral("English"), Language::English},
         {QStringLiteral("Portugu\u00eas (Brasil)"), Language::Portuguese}}};
    for (const auto& [name, language] : languages) {
        QAction* action = languageMenu->addAction(
            name, this, [this, chosen = language] { chooseLanguage(chosen); });
        action->setCheckable(true);
        action->setChecked(language == saved);
        languageGroup->addAction(action);
    }

    // REQ-005-24: coordinates of the point a click would give.
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by the status bar.
    m_coordinates = new QLabel(this);
    m_coordinates->setMinimumWidth(m_coordinates->fontMetrics().horizontalAdvance(
        QStringLiteral("-000000.0000, -000000.0000, -000000.0000")));
    statusBar()->insertPermanentWidget(0, m_coordinates);
    connect(m_drafting, &DraftingController::cursorPointChanged, m_coordinates, &QLabel::setText);
    // Feature 010 (design §5.8): the mesh of MESH and its map, for the model.
    connect(m_drafting, &DraftingController::drawingMeshed, m_model,
            [this](const std::shared_ptr<const render::MeshScene>& scene,
                   std::shared_ptr<const mesher::LineMeshMap> map,
                   const std::shared_ptr<const mesher::MeshQuality>& /*quality*/,
                   std::uint64_t revision) {
                m_model->meshGenerated(scene, std::move(map), revision);
            });
    // REQ-009-13: the mesh of MESH, as an imported one is shown (REQ-004-08).
    connect(m_drafting, &DraftingController::meshGenerated, this,
            [this](int nodes, int elements, int groups) {
                m_meshInfo->setText(tr("Drawing: %1 nodes, %2 elements, %3 groups")
                                        .arg(nodes)
                                        .arg(elements)
                                        .arg(groups));
            });
}

void MainWindow::createFileMenu()
{
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by this window.
    m_session = new ProjectSession(m_drafting->undoStack(), this);
    m_projectJob = new ProjectJob(this);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    m_prompts = std::make_unique<DialogPrompts>();
    // REQ-014-10: in the organization and application main() names.
    m_settings = new QSettings(this); // NOLINT(cppcoreguidelines-owning-memory)
    m_recent = std::make_unique<RecentFiles>(m_settings);
    createRecovery(Recovery::defaultFolder());

    auto* fileMenu = menuBar()->findChild<QMenu*>(QStringLiteral("fileMenu"));
    QAction* newAction = fileMenu->addAction(tr("&New"), this, &MainWindow::newProject);
    newAction->setShortcut(QKeySequence::New);
    QAction* openAction = fileMenu->addAction(tr("&Open..."), this, &MainWindow::chooseProject);
    openAction->setShortcut(QKeySequence::Open);
    QAction* saveAction = fileMenu->addAction(tr("&Save"), this, &MainWindow::saveProject);
    saveAction->setShortcut(QKeySequence::Save);
    QAction* saveAsAction =
        fileMenu->addAction(tr("Save &As..."), this, &MainWindow::saveProjectAs);
    m_recentMenu = fileMenu->addMenu(tr("Recent &Files"));
    m_recentMenu->setObjectName(QStringLiteral("recentMenu"));
    showRecentFiles();
    // REQ-014-13 (design §5.8): Off, 2, 5, 10 or 30 minutes, kept.
    QMenu* autosaveMenu = fileMenu->addMenu(tr("Auto&save"));
    autosaveMenu->setObjectName(QStringLiteral("autosaveMenu"));
    auto* autosaveGroup = new QActionGroup(autosaveMenu); // NOLINT(cppcoreguidelines-owning-memory)
    const int minutes = m_settings
                            ->value(QStringLiteral("autosave/minutes"),
                                    static_cast<int>(Recovery::kDefaultInterval.count()))
                            .toInt();
    for (const int choice : {0, 2, 5, 10, 30}) {
        QAction* action = autosaveMenu->addAction(
            choice == 0 ? tr("&Off") : tr("Every %n minute(s)", nullptr, choice), this,
            [this, choice] {
                m_settings->setValue(QStringLiteral("autosave/minutes"), choice);
                m_recovery->setInterval(std::chrono::minutes{choice});
            });
        action->setCheckable(true);
        action->setChecked(choice == minutes);
        autosaveGroup->addAction(action);
    }
    // Not every platform has a standard key for it.
    saveAsAction->setShortcut(QKeySequence::SaveAs);
    if (saveAsAction->shortcut().isEmpty()) {
        saveAsAction->setShortcut(QKeySequence(Qt::CTRL | Qt::SHIFT | Qt::Key_S));
    }
    fileMenu->addSeparator();
    // REQ-004-01
    m_importAction = fileMenu->addAction(tr("&Import Mesh..."), this, &MainWindow::chooseMeshFile);
    m_importAction->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_I));
    // REQ-020-01, 21
    m_importCadAction = fileMenu->addAction(tr("Import &CAD..."), this, &MainWindow::chooseCadFile);
    m_exportCadAction = fileMenu->addAction(tr("Export C&AD..."), this, [this] { exportCad(); });
    // REQ-014-15
    fileMenu->addAction(tr("&Export VTU..."), this, &MainWindow::exportVtu);
    fileMenu->addSeparator();
    m_exitAction = fileMenu->addAction(tr("E&xit"), this, &QWidget::close);
    m_exitAction->setShortcut(QKeySequence::Quit);
    m_exitAction->setMenuRole(QAction::QuitRole);

    // REQ-014-06: the title and its marker.
    connect(m_session, &ProjectSession::pathChanged, this, &MainWindow::showTitle);
    connect(m_session, &ProjectSession::modifiedChanged, this, &QWidget::setWindowModified);
    showTitle();

    // REQ-014-06: what changes the project without the undo stack: a new
    // mesh, a new result (analysisCaseFinished) and the display options
    // the user changes. The camera does not.
    connect(m_model, &ModelController::meshChanged, m_session, &ProjectSession::markChanged);
    // REQ-019b-18, 29, 30: the settings of the solids, out of the undo.
    connect(m_drafting, &DraftingController::solidSettingsChanged, m_session,
            &ProjectSession::markChanged);
    std::vector<QAction*> display{m_orthographicAction, m_nodesAction,       m_gridAction,
                                  m_axesAction,         m_showResultsAction, m_showSectionsAction};
    display.insert(display.end(), m_displayActions.begin(), m_displayActions.end());
    display.insert(display.end(), m_colorActions.begin(), m_colorActions.end());
    display.insert(display.end(), m_dimensionActions.begin(), m_dimensionActions.end());
    for (QAction* action : display) {
        if (action != nullptr) {
            connect(action, &QAction::triggered, m_session, &ProjectSession::markChanged);
        }
    }
    connect(m_resultBar, &ResultDisplayBar::settingsChanged, m_session,
            &ProjectSession::markChanged);
    connect(m_resultBar, &ResultDisplayBar::shownRequested, m_session,
            &ProjectSession::markChanged);

    connect(m_projectJob, &ProjectJob::opened, this, &MainWindow::projectJobOpened);
    connect(m_projectJob, &ProjectJob::saved, this, &MainWindow::projectJobSaved);
    connect(m_projectJob, &ProjectJob::exported, this, &MainWindow::projectJobExported);
    connect(m_projectJob, &ProjectJob::failed, this, &MainWindow::projectJobFailed);
}

void MainWindow::showRecentFiles()
{
    m_recentMenu->clear();
    const QStringList paths = m_recent->paths();
    for (qsizetype i = 0; i < paths.size(); ++i) {
        const QString& path = paths.at(i);
        // "&1 frame.femapp" ... "1&0 ...": a key for each.
        const QString number = QString::number(i + 1);
        const QString label =
            number.left(number.size() - 1) + QLatin1Char('&') + number.right(1) + QLatin1Char(' ') +
            QFileInfo(path).fileName().replace(QLatin1Char('&'), QStringLiteral("&&"));
        QAction* action = m_recentMenu->addAction(label, this, [this, path] { openRecent(path); });
        action->setToolTip(QDir::toNativeSeparators(path));
        action->setStatusTip(QDir::toNativeSeparators(path));
    }
    m_recentMenu->menuAction()->setEnabled(!paths.isEmpty());
}

void MainWindow::openRecent(const QString& path)
{
    if (!QFileInfo::exists(path)) {
        // REQ-014-10: told, and out of the list.
        m_recent->remove(path);
        showRecentFiles();
        showMessage(tr("Could not open the project"),
                    tr("%1 no longer exists. It was removed from the recent files.")
                        .arg(QDir::toNativeSeparators(path)),
                    true);
        return;
    }
    openProject(path);
}

void MainWindow::createRecovery(const QString& folder)
{
    delete m_recovery;                       // NOLINT(cppcoreguidelines-owning-memory)
    m_recovery = new Recovery(folder, this); // NOLINT(cppcoreguidelines-owning-memory)
    connect(m_recovery, &Recovery::due, this, &MainWindow::autosaveDue);
    const int minutes = m_settings
                            ->value(QStringLiteral("autosave/minutes"),
                                    static_cast<int>(Recovery::kDefaultInterval.count()))
                            .toInt();
    m_recovery->setInterval(std::chrono::minutes{minutes});
}

void MainWindow::setRecoveryFolder(const QString& folder)
{
    createRecovery(folder);
}

void MainWindow::autosaveDue(const QString& path)
{
    // REQ-014-13: only with changes, and never over a job of the project.
    if (!m_session->isModified() || isProjectBusy() || m_projectJob->isRunning() ||
        !m_recovery->prepare(m_session->path())) {
        return;
    }
    io::Project snapshot = m_model->snapshot();
    snapshot.view = toJson(viewState());
    m_autosaving = m_projectJob->autosave(std::move(snapshot), path);
}

void MainWindow::exportVtu()
{
    // One job of the project at a time; the window is locked during the
    // others, and a copy for the recovery is short.
    if (isProjectBusy() || isBackgroundJobRunning() || m_projectJob->isRunning()) {
        showMessage(tr("Export VTU"), tr("Try again once the project is written."), false);
        return;
    }
    const std::shared_ptr<const core::Mesh>& mesh = m_model->mesh().mesh;
    const auto all = m_model->results().all();
    if (!mesh && std::ranges::empty(all)) {
        showMessage(tr("Export VTU"), tr("There is no mesh to export."), false);
        return;
    }
    const QString stem = m_session->path().isEmpty()
                             ? tr("Untitled")
                             : projectPathFor(m_session->path(), io::ProjectFormat::Binary)
                                   .chopped(kBinarySuffix.size());
    QString path = m_prompts->exportPath(this, stem + QStringLiteral(".vtu"));
    if (path.isEmpty()) {
        return;
    }
    if (!path.endsWith(QStringLiteral(".vtu"), Qt::CaseInsensitive)) {
        path += QStringLiteral(".vtu");
    }

    // REQ-014-15, 16: every result, the out-of-date ones marked, with the
    // names of their cases and combinations and the units of the document.
    io::VtuExport what;
    std::vector<std::shared_ptr<const void>> keepAlive{mesh};
    what.mesh = mesh.get();
    what.units = m_model->document().units();
    // REQ-026-27: the faces with something assigned, on the current mesh; the
    // map of the mesh of an older result is gone.
    const auto surfacesOf = [this](const std::shared_ptr<const core::Mesh>& of) {
        const setup::MeshContext& context = m_model->mesh();
        return of && of == context.mesh && context.map
                   ? setup::assignedSurfaces(m_model->document(), *context.map)
                   : std::vector<setup::SurfaceGroup>{};
    };
    if (std::ranges::empty(all)) {
        what.surfaces.push_back(surfacesOf(mesh));
    }
    const setup::AnalysedState now = m_model->state();
    for (const setup::AnalysisResult& result : all) {
        std::shared_ptr<const setup::AnalysisResult> shared = m_model->results().share(result.item);
        const setup::Item* item = m_model->document().find(result.item);
        what.results.push_back(shared.get());
        what.current.push_back(setup::ResultSet::isCurrent(result, now));
        what.surfaces.push_back(surfacesOf(result.mesh));
        what.names.push_back(item != nullptr ? setup::nameOf(*item) : std::string());
        keepAlive.push_back(std::move(shared));
    }
    m_exporting = m_projectJob->exportVtu(std::move(what), std::move(keepAlive), path);
    if (m_exporting) {
        statusBar()->showMessage(tr("Exporting %1...").arg(QFileInfo(path).fileName()));
    }
}

void MainWindow::projectJobExported(const QString& path, const QStringList& warnings)
{
    backgroundJobDone();
    const QString name = QFileInfo(path).fileName();
    statusBar()->showMessage(tr("Exported %1.").arg(name), 5000);
    if (!warnings.isEmpty()) {
        // REQ-014-16: what was exported otherwise.
        showMessage(
            tr("Export VTU"),
            tr("%1 was exported with warnings:\n\n%2").arg(name, warnings.join(QLatin1Char('\n'))),
            false);
    }
    emit vtuExported(path, warnings);
}

void MainWindow::backgroundJobDone()
{
    m_autosaving = false;
    m_exporting = false;
    if (m_closeAfterJob) {
        m_closeAfterJob = false;
        QTimer::singleShot(0, this, &QWidget::close);
        return;
    }
    if (m_afterBackgroundJob) {
        const std::function<void()> then = std::move(m_afterBackgroundJob);
        m_afterBackgroundJob = nullptr;
        then();
    }
}

bool MainWindow::offerRecovery()
{
    for (const Recovery::Orphan& orphan : m_recovery->orphans()) {
        switch (m_prompts->askToRecover(this, orphan.original, orphan.saved)) {
        case ProjectPrompts::RecoveryAnswer::Discard:
            m_recovery->remove(orphan);
            break;
        case ProjectPrompts::RecoveryAnswer::Recover:
            if (isProjectBusy() || !m_projectJob->open(orphan.copy)) {
                return false;
            }
            m_recovering = orphan;
            setProjectBusy(JobKind::Open, tr("Recovering..."));
            return true;
        }
    }
    return false;
}

void MainWindow::setProjectPrompts(std::unique_ptr<ProjectPrompts> prompts)
{
    m_prompts = std::move(prompts);
}

void MainWindow::showTitle()
{
    setWindowTitle(m_session->windowTitle());
    setWindowModified(m_session->isModified());
}

bool MainWindow::refuseWhileRunning()
{
    if (isProjectBusy()) {
        return true;
    }
    if (m_import->isRunning() || m_analysis->isRunning()) {
        showMessage(tr("Project"),
                    tr("Wait for the mesh import or the analysis to finish, or cancel it."), true);
        return true;
    }
    return false;
}

void MainWindow::maybeSave(std::function<void()> then)
{
    if (!m_session->isModified()) {
        then();
        return;
    }
    const QString name =
        m_session->path().isEmpty() ? tr("Untitled") : QFileInfo(m_session->path()).fileName();
    switch (m_prompts->askToSave(this, name)) {
    case ProjectPrompts::Answer::Cancel:
        return;
    case ProjectPrompts::Answer::Discard:
        then();
        return;
    case ProjectPrompts::Answer::Save:
        m_afterSave = std::move(then);
        saveProject();
        return;
    }
}

void MainWindow::newProject()
{
    if (refuseWhileRunning()) {
        return;
    }
    maybeSave([this] {
        m_recovery->discard();
        showProject(io::Project{}, nullptr, QString());
        m_session->reset(QString(), io::ProjectFormat::Binary, false);
    });
}

void MainWindow::chooseProject()
{
    if (refuseWhileRunning()) {
        return;
    }
    maybeSave([this] {
        const QString path = m_prompts->openPath(this);
        if (!path.isEmpty()) {
            startOpen(path);
        }
    });
}

void MainWindow::openProject(const QString& path)
{
    if (refuseWhileRunning()) {
        return;
    }
    maybeSave([this, path] { startOpen(path); });
}

void MainWindow::saveProject()
{
    if (m_session->path().isEmpty()) {
        saveProjectAs();
        return;
    }
    startSave(m_session->path(), m_session->format());
}

void MainWindow::saveProjectAs()
{
    const QString suggested =
        m_session->path().isEmpty() ? tr("Untitled") + kBinarySuffix : m_session->path();
    const auto target = m_prompts->savePath(this, suggested, m_session->format());
    if (!target) {
        m_afterSave = nullptr;
        return;
    }
    startSave(target->path, target->format);
}

void MainWindow::startOpen(const QString& path)
{
    if (isBackgroundJobRunning()) {
        // After the copy or the export.
        m_afterBackgroundJob = [this, path] { startOpen(path); };
        return;
    }
    if (!m_projectJob->open(path)) {
        return;
    }
    setProjectBusy(JobKind::Open, tr("Opening %1...").arg(QFileInfo(path).fileName()));
}

void MainWindow::startSave(const QString& path, io::ProjectFormat format)
{
    if (isBackgroundJobRunning()) {
        m_afterBackgroundJob = [this, path, format] { startSave(path, format); };
        return;
    }
    // REQ-014-18: the snapshot is taken here; the edits wait for the save.
    io::Project snapshot = m_model->snapshot();
    snapshot.view = toJson(viewState());
    if (isProjectBusy() || !m_projectJob->save(std::move(snapshot), path, format)) {
        m_afterSave = nullptr;
        return;
    }
    m_savingFormat = format;
    setProjectBusy(JobKind::Save, tr("Saving %1...").arg(QFileInfo(path).fileName()));
}

void MainWindow::setProjectBusy(JobKind kind, const QString& message)
{
    m_jobKind = kind;
    // Design §5.9: the viewport, the docks and the actions, but Exit.
    for (QAction* action : findChildren<QAction*>()) {
        if (action != m_exitAction && action->menu() == nullptr && action->isEnabled()) {
            action->setEnabled(false);
            m_lockedActions.append(action);
        }
    }
    QList<QWidget*> widgets{centralWidget()};
    for (QDockWidget* dock : findChildren<QDockWidget*>()) {
        widgets.append(dock);
    }
    for (QWidget* widget : widgets) {
        if (widget != nullptr && widget->isEnabled()) {
            widget->setEnabled(false);
            m_lockedWidgets.append(widget);
        }
    }
    m_progress->show();
    statusBar()->showMessage(message);
}

void MainWindow::jobDone()
{
    m_jobKind = JobKind::None;
    for (const QPointer<QAction>& action : std::as_const(m_lockedActions)) {
        if (action) {
            action->setEnabled(true);
        }
    }
    for (const QPointer<QWidget>& widget : std::as_const(m_lockedWidgets)) {
        if (widget) {
            widget->setEnabled(true);
        }
    }
    m_lockedActions.clear();
    m_lockedWidgets.clear();
    m_progress->setVisible(m_import->isRunning());
    statusBar()->clearMessage();
    if (m_waitDialog) {
        m_waitDialog->deleteLater();
    }
    if (m_closeAfterJob) {
        m_closeAfterJob = false;
        QTimer::singleShot(0, this, &QWidget::close);
    }
}

void MainWindow::projectJobOpened(const QString& path, io::ProjectFormat format,
                                  const std::shared_ptr<io::Project>& project,
                                  const std::shared_ptr<const render::MeshScene>& scene)
{
    // The actions come back first: the restore sets some of them.
    jobDone();
    // REQ-014-13: the changes of the project before are gone.
    m_recovery->discard();
    if (m_recovering) {
        // REQ-014-14: the copy opens with changes, bound to its original in
        // the original's format; its files go at the next save or discard.
        const Recovery::Orphan orphan = *m_recovering;
        m_recovering.reset();
        const QString name =
            orphan.original.isEmpty() ? tr("Untitled") : QFileInfo(orphan.original).fileName();
        showProject(*project, scene, name);
        m_session->reset(orphan.original, projectFormatOfFile(orphan.original), true);
        (void)m_recovery->adopt(orphan);
        statusBar()->showMessage(tr("Recovered %1.").arg(name), 5000);
        emit projectOpened(path);
        return;
    }
    showProject(*project, scene, QFileInfo(path).fileName());
    m_session->reset(path, format, false);
    m_recent->add(path);
    showRecentFiles();
    statusBar()->showMessage(tr("Opened %1.").arg(QFileInfo(path).fileName()), 5000);
    emit projectOpened(path);
}

void MainWindow::showProject(const io::Project& project,
                             const std::shared_ptr<const render::MeshScene>& scene,
                             const QString& name)
{
    // REQ-014-02, 03 (design §5.4): the drawing, then the model on it.
    const io::ProjectMesh* mesh = project.mesh && *project.mesh < project.meshes.size()
                                      ? &project.meshes.at(*project.mesh)
                                      : nullptr;
    m_drafting->restore(project.drawing,
                        project.meshCurrent && mesh != nullptr && mesh->map != nullptr);
    m_model->restore(project, scene);
    if (m_viewport) {
        m_viewport->clearDrawingSelection();
        m_viewport->setScene(scene);
    }
    // REQ-023-12: recomputed on open, without a report.
    if (m_quality != nullptr) {
        m_quality->setMesh(scene, nullptr, false);
    }
    if (scene) {
        const core::Mesh& shown = scene->mesh();
        m_meshInfo->setText(tr("%1: %2 nodes, %3 elements, %4 groups")
                                .arg(name)
                                .arg(shown.nodeCount())
                                .arg(shown.elementCount())
                                .arg(shown.groups().size()));
    } else {
        m_meshInfo->clear();
    }
    // REQ-014-12: the view as it was saved, after the scene.
    applyViewState(viewStateFrom(project.view));
}

void MainWindow::projectJobSaved(const QString& path)
{
    if (m_autosaving) {
        backgroundJobDone();
        emit autosaved(path);
        return;
    }
    jobDone();
    m_session->saved(path, m_savingFormat);
    m_recovery->discard();
    m_recent->add(path);
    showRecentFiles();
    statusBar()->showMessage(tr("Saved %1.").arg(QFileInfo(path).fileName()), 5000);
    emit projectSaved(path);
    if (m_afterSave) {
        const std::function<void()> then = std::move(m_afterSave);
        m_afterSave = nullptr;
        then();
    }
}

void MainWindow::projectJobFailed(const QString& path, const QString& message)
{
    if (m_autosaving) {
        // Not worth a dialog: the next one tries again.
        backgroundJobDone();
        statusBar()->showMessage(tr("Could not write the recovery copy: %1").arg(message), 5000);
        return;
    }
    if (m_exporting) {
        // REQ-014-17: why, and no file of the names chosen.
        backgroundJobDone();
        statusBar()->clearMessage();
        showMessage(tr("Could not export"), message, true);
        emit projectFailed(path, message);
        return;
    }
    m_recovering.reset();
    const bool saving = m_jobKind == JobKind::Save;
    // A close waiting for a save that failed does not happen.
    m_closeAfterJob = m_closeAfterJob && !saving;
    jobDone();
    m_afterSave = nullptr;
    // REQ-014-07, 08: the project open stays as it was.
    showMessage(saving ? tr("Could not save the project") : tr("Could not open the project"),
                message, true);
    emit projectFailed(path, message);
}

void MainWindow::chooseLanguage(Language language)
{
    QSettings settings;
    if (savedLanguage(settings) == language) {
        return;
    }
    saveLanguage(settings, language);
    // REQ-041-03: the texts already on screen stay as they are.
    const QString message = tr("The language changes the next time femapp is opened.");
    statusBar()->showMessage(message);
    if (!m_quietMessages) {
        QMessageBox::information(this, tr("Language"), message);
    }
}

void MainWindow::closeEvent(QCloseEvent* event)
{
    // Design §5.9: a job of the project is waited for.
    if (isProjectBusy()) {
        event->ignore();
        m_closeAfterJob = true;
        if (!m_waitDialog && !m_quietMessages) {
            // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by this window.
            m_waitDialog =
                new QProgressDialog(m_jobKind == JobKind::Save ? tr("Saving...") : tr("Opening..."),
                                    QString(), 0, 0, this);
            // NOLINTEND(cppcoreguidelines-owning-memory)
            m_waitDialog->setWindowModality(Qt::WindowModal);
            m_waitDialog->show();
        }
        return;
    }
    // Feature 020: a CAD job is stopped, then the window closes.
    if (m_cad->isRunning()) {
        event->ignore();
        m_closeAfterJob = true;
        m_cad->cancel();
        return;
    }
    // The copy or the export being written would outlive the close.
    if (isBackgroundJobRunning()) {
        event->ignore();
        m_closeAfterJob = true;
        return;
    }
    if (!m_session->isModified()) {
        // REQ-014-13: closed normally.
        m_recovery->discard();
        event->accept();
        return;
    }
    const QString name =
        m_session->path().isEmpty() ? tr("Untitled") : QFileInfo(m_session->path()).fileName();
    switch (m_prompts->askToSave(this, name)) {
    case ProjectPrompts::Answer::Cancel:
        event->ignore();
        return;
    case ProjectPrompts::Answer::Discard:
        m_recovery->discard();
        event->accept();
        return;
    case ProjectPrompts::Answer::Save:
        // Closed once saved; not when the save is cancelled or fails.
        event->ignore();
        m_afterSave = [this] { QTimer::singleShot(0, this, &QWidget::close); };
        saveProject();
        return;
    }
}

bool MainWindow::eventFilter(QObject* watched, QEvent* event)
{
    // REQ-025-09: Enter confirms the faces picked, Esc cancels.
    if (watched == m_viewport && m_pickingFaces &&
        (event->type() == QEvent::KeyPress || event->type() == QEvent::ShortcutOverride)) {
        const auto* key = static_cast<QKeyEvent*>(event);
        const bool enter = key->key() == Qt::Key_Return || key->key() == Qt::Key_Enter;
        if (enter || key->key() == Qt::Key_Escape) {
            if (event->type() == QEvent::ShortcutOverride) {
                event->accept();
                return true;
            }
            finishFacePick(enter);
            return true;
        }
    }
    // REQ-024-10: Enter confirms the region edges picked, Esc cancels.
    if (watched == m_viewport && m_pickingEdges &&
        (event->type() == QEvent::KeyPress || event->type() == QEvent::ShortcutOverride)) {
        const auto* key = static_cast<QKeyEvent*>(event);
        const bool enter = key->key() == Qt::Key_Return || key->key() == Qt::Key_Enter;
        const bool escape = key->key() == Qt::Key_Escape;
        if (enter || escape) {
            if (event->type() == QEvent::ShortcutOverride) {
                event->accept();
                return true;
            }
            finishRegionEdgePick(enter);
            return true;
        }
    }
    // Text typed with the viewport focused goes to the command line, or to
    // the dynamic input when it is on; Enter and Space send it (REQ-005-04,
    // 06; REQ-016-20).
    if (watched == m_viewport && event->type() == QEvent::KeyPress && m_commandLine) {
        const auto* key = static_cast<QKeyEvent*>(event);
        const bool plain = (key->modifiers() & ~(Qt::ShiftModifier | Qt::KeypadModifier)) == 0;
        // REQ-016-20: with the dynamic input on, its boxes take the keys.
        if (plain && m_drafting->dynamicKey(key->key(), key->text())) {
            return true;
        }
        if (plain && (key->key() == Qt::Key_Return || key->key() == Qt::Key_Enter ||
                      key->key() == Qt::Key_Space)) {
            m_drafting->enterText(QString());
            return true;
        }
        if (plain && key->key() == Qt::Key_Delete) {
            m_drafting->deleteSelection();
            return true;
        }
        const QString text = key->text();
        if (plain && !text.isEmpty() && text.at(0).isPrint()) {
            m_commandLine->typeText(text);
            return true;
        }
    }
    return QMainWindow::eventFilter(watched, event);
}

// --- Feature 020: CAD files ----------------------------------------------------

double MainWindow::drawingUnit() const
{
    // REQ-020-03: the drawing is in the length unit of the project.
    return setup::conversionFactor(m_model->document().units(), setup::UnitSystem::NewtonMetre,
                                   setup::quantity::kLength);
}

bool MainWindow::refuseCad(const QString& title)
{
    if (m_drafting == nullptr) {
        return true;
    }
    if (m_cad->isRunning()) {
        showMessage(title, cadAlreadyRunning(), true);
        return true;
    }
    // Design §6: not with a job of the project, a mesh import or an analysis.
    if (isProjectBusy() || m_projectJob->isRunning()) {
        showMessage(title, tr("Try again once the project is written."), true);
        return true;
    }
    if (m_import->isRunning() || m_analysis->isRunning()) {
        showMessage(title, tr("Wait for the mesh import or the analysis to finish, or cancel it."),
                    true);
        return true;
    }
    return false;
}

void MainWindow::chooseCadFile()
{
    if (refuseCad(tr("Import CAD"))) {
        return;
    }
    const QString path = m_prompts->cadImportPath(this);
    if (!path.isEmpty()) {
        importCad(path);
    }
}

void MainWindow::importCad(const QString& path)
{
    if (refuseCad(tr("Import CAD"))) {
        return;
    }
    m_cadExporting = false;
    m_cad->import(path, drawingUnit());
    cadStarted(tr("Importing %1...").arg(QFileInfo(path).fileName()));
}

void MainWindow::exportCad(std::optional<bool> selectionOnly)
{
    if (refuseCad(tr("Export CAD"))) {
        return;
    }
    // REQ-020-21: nothing to export is said without asking for a file.
    if (m_drafting->drawing().size() == 0) {
        showMessage(tr("Export CAD"), cadWriteErrorText({.reason = geom::CadWriteReason::Nothing}),
                    false);
        return;
    }
    std::vector<geom::EntityId> selection =
        m_viewport ? m_viewport->drawingSelection() : std::vector<geom::EntityId>{};
    if (!selection.empty()) {
        const std::optional<bool> only =
            selectionOnly ? selectionOnly
                          : m_prompts->askExportSelection(this, static_cast<int>(selection.size()));
        if (!only) {
            return;
        }
        if (!*only) {
            selection.clear();
        }
    }
    const QString stem = m_session->path().isEmpty()
                             ? tr("Untitled")
                             : projectPathFor(m_session->path(), io::ProjectFormat::Binary)
                                   .chopped(kBinarySuffix.size());
    QString path = m_prompts->cadExportPath(this, stem + QStringLiteral(".step"));
    if (path.isEmpty()) {
        return;
    }
    const QString suffix = QFileInfo(path).suffix().toLower();
    if (suffix != QStringLiteral("step") && suffix != QStringLiteral("stp")) {
        path += QStringLiteral(".step");
    }
    // Design §5.8: a copy of the drawing goes to the thread.
    auto snapshot = std::make_shared<const geom::Drawing>(m_drafting->drawing());
    m_cadExporting = true;
    m_cad->exportTo(std::move(snapshot), std::move(selection), path, drawingUnit());
    cadStarted(tr("Exporting %1...").arg(QFileInfo(path).fileName()));
}

void MainWindow::cancelCad()
{
    m_cad->cancel();
}

void MainWindow::cadStarted(const QString& text)
{
    m_importCadAction->setEnabled(false);
    m_exportCadAction->setEnabled(false);
    statusBar()->showMessage(text);
    m_commandLine->appendHistory(text);
    if (m_quietMessages) {
        return;
    }
    // REQ-020-06: the progress, with Cancel.
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by this window.
    m_cadProgress = new QProgressDialog(text, tr("Cancel"), 0, 1000, this);
    m_cadProgress->setWindowModality(Qt::WindowModal);
    m_cadProgress->setMinimumDuration(300);
    m_cadProgress->setAutoClose(false);
    m_cadProgress->setAutoReset(false);
    connect(m_cadProgress, &QProgressDialog::canceled, m_cad, &CadJob::cancel);
}

void MainWindow::cadFinished()
{
    m_importCadAction->setEnabled(true);
    m_exportCadAction->setEnabled(true);
    statusBar()->clearMessage();
    if (m_cadProgress) {
        m_cadProgress->disconnect(m_cad);
        m_cadProgress->deleteLater();
        m_cadProgress = nullptr;
    }
    if (m_closeAfterJob && !isProjectBusy() && !isBackgroundJobRunning()) {
        m_closeAfterJob = false;
        QTimer::singleShot(0, this, &QWidget::close);
    }
}

void MainWindow::showCadReport(const QString& title, const QString& path, const QStringList& lines)
{
    for (const QString& line : lines) {
        m_commandLine->appendHistory(line);
    }
    if (m_quietMessages || m_closeAfterJob) {
        return;
    }
    // REQ-020-04: the report, apart from the console.
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): deleted on close.
    auto* dialog = new CadReportDialog(title, QDir::toNativeSeparators(path), lines, this);
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->open();
}

void MainWindow::cadImportDone(const QString& path,
                               const std::shared_ptr<const geom::CadImport>& result)
{
    cadFinished();
    if (m_closeAfterJob) {
        return;
    }
    QStringList lines = cadReportLines(result->report, true);
    // Design §5.7: one step of the undo, the new entities selected.
    m_drafting->cancelCommand();
    geom::Drawing& drawing = m_drafting->editableDrawing();
    geom::DrawingEdit edit = geom::importEdit(drawing, *result);
    const int added = static_cast<int>(edit.added.size());
    if (added == 0) {
        // REQ-020-07: only the report.
        lines.prepend(cadNothingImported());
    } else {
        std::vector<geom::EntityId> ids;
        ids.reserve(edit.added.size());
        for (const geom::Entity& entity : edit.added) {
            ids.push_back(entity.id);
        }
        // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by the undo stack.
        m_drafting->undoStack()->push(new DrawingUndoCommand(
            drawing, std::move(edit), tr("import %1").arg(QFileInfo(path).fileName()), false));
        if (m_viewport) {
            m_viewport->setDrawingSelection(std::move(ids));
        }
    }
    showCadReport(tr("Import CAD"), path, lines);
    emit cadImported(path, added, lines);
}

void MainWindow::cadExportDone(const QString& path, const geom::CadReport& report)
{
    cadFinished();
    const QStringList lines = cadReportLines(report, false);
    showCadReport(tr("Export CAD"), path, lines);
    emit cadExported(path, lines);
}

void MainWindow::cadJobFailed(const QString& path, const QString& message)
{
    cadFinished();
    m_commandLine->appendHistory(message);
    // REQ-020-05: the drawing stays as it was; a cancel is no error.
    const bool cancelled =
        message == cadReadErrorText({.reason = geom::CadReadReason::Cancelled}) ||
        message == cadWriteErrorText({.reason = geom::CadWriteReason::Cancelled});
    if (!cancelled && !m_closeAfterJob) {
        showMessage(m_cadExporting ? tr("Could not export %1").arg(QFileInfo(path).fileName())
                                   : tr("Could not import %1").arg(QFileInfo(path).fileName()),
                    message, true);
    }
    emit cadFailed(path, message);
}

void MainWindow::chooseMeshFile()
{
    const QString path = QFileDialog::getOpenFileName(this, tr("Import Mesh"), QString(),
                                                      tr("Gmsh meshes (*.msh);;All files (*)"));
    if (!path.isEmpty()) {
        importMesh(path);
    }
}

void MainWindow::importMesh(const QString& path)
{
    if (m_viewport.isNull() || m_import->isRunning()) {
        return;
    }
    // REQ-004-04: one import at a time, with a progress indicator.
    m_importAction->setEnabled(false);
    m_progress->show();
    statusBar()->showMessage(tr("Importing %1...").arg(QFileInfo(path).fileName()));
    m_import->start(path);
}

void MainWindow::meshImported(const QString& path,
                              const std::shared_ptr<const render::MeshScene>& scene,
                              const QStringList& warnings)
{
    m_importAction->setEnabled(true);
    m_progress->hide();
    statusBar()->clearMessage();
    if (m_viewport.isNull()) {
        return;
    }
    // REQ-004-08
    const core::Mesh& mesh = scene->mesh();
    m_meshInfo->setText(tr("%1: %2 nodes, %3 elements, %4 groups")
                            .arg(QFileInfo(path).fileName())
                            .arg(mesh.nodeCount())
                            .arg(mesh.elementCount())
                            .arg(mesh.groups().size()));
    // Feature 010: a new mesh generation, without a map to the drawing.
    m_model->meshImported(scene);
    // REQ-004-05
    m_viewport->setScene(scene);
    // REQ-023-12, 17: the quality of the imported mesh, with its report.
    if (m_quality != nullptr) {
        m_quality->setMesh(scene, nullptr, true);
    }
    // REQ-009-15: the mesh of MESH is no longer the one shown.
    m_drafting->meshReplaced();
    // REQ-004-06
    if (!warnings.isEmpty()) {
        showMessage(tr("Mesh imported with warnings"), warnings.join(QLatin1Char('\n')), false);
    }
}

void MainWindow::meshFailed(const QString& /*path*/, const QString& message)
{
    m_importAction->setEnabled(true);
    m_progress->hide();
    statusBar()->clearMessage();
    // REQ-004-07: the mesh shown stays as it was.
    showMessage(tr("Could not import the mesh"), message, true);
    emit meshImportFailed(message);
}

void MainWindow::showSelection()
{
    // REQ-004-27: one part per kind with items.
    if (m_viewport.isNull()) {
        return;
    }
    const render::Selection& selection = m_viewport->selection();
    QStringList parts;
    const auto add = [&](render::SelectionKind kind, const char* text) {
        const int count = selection.count(kind);
        if (count > 0) {
            parts.append(tr(text, nullptr, count));
        }
    };
    add(render::SelectionKind::Element, QT_TR_NOOP("%n element(s)"));
    add(render::SelectionKind::Face, QT_TR_NOOP("%n face(s)"));
    add(render::SelectionKind::Edge, QT_TR_NOOP("%n edge(s)"));
    add(render::SelectionKind::Node, QT_TR_NOOP("%n node(s)"));
    if (parts.isEmpty()) {
        m_selectionInfo->clear();
        return;
    }
    m_selectionInfo->setText(tr("Selected: %1").arg(parts.join(QStringLiteral(", "))));
}

void MainWindow::createQualityUi()
{
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by their Qt parents.
    m_quality = new QualityController(m_viewport, m_settings, this);
    m_qualityPanel = new QualityPanel(m_quality, this);
    m_qualityDock = new QDockWidget(tr("Mesh Quality"), this);
    m_meshTimer = new QTimer(this);
    m_meshStage = new QLabel(this);
    m_meshProgress = new QProgressBar(this);
    m_meshCancel = new QToolButton(this);
    // NOLINTEND(cppcoreguidelines-owning-memory)

    // REQ-023-13: the panel, docked on the right, hidden until asked for.
    m_qualityDock->setObjectName(QStringLiteral("meshQuality"));
    m_qualityDock->setWidget(m_qualityPanel);
    addDockWidget(Qt::RightDockWidgetArea, m_qualityDock);
    m_qualityDock->hide();

    // REQ-023-09, 10, 13: View > Mesh Quality.
    QMenu* menu = m_viewMenu->addMenu(tr("Mesh &Quality"));
    QMenu* metricMenu = menu->addMenu(tr("&Metric"));
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by its Qt parent.
    auto* metricGroup = new QActionGroup(metricMenu);
    const std::array metrics{mesher::QualityMetric::ScaledJacobian,
                             mesher::QualityMetric::AspectRatio, mesher::QualityMetric::MinAngle,
                             mesher::QualityMetric::MaxAngle};
    for (std::size_t k = 0; k < metrics.size(); ++k) {
        const mesher::QualityMetric metric = metrics.at(k);
        QAction* action = metricMenu->addAction(qualityMetricName(metric), m_quality,
                                                [this, metric] { m_quality->setMetric(metric); });
        action->setCheckable(true);
        metricGroup->addAction(action);
        m_metricActions.at(k) = action;
    }
    m_highlightAction = menu->addAction(tr("&Highlight Poor Elements"));
    m_highlightAction->setCheckable(true);
    connect(m_highlightAction, &QAction::toggled, m_quality, &QualityController::setHighlight);
    QAction* panelAction = m_qualityDock->toggleViewAction();
    panelAction->setText(tr("&Panel"));
    menu->addAction(panelAction);
    const auto syncMenu = [this, metrics] {
        for (std::size_t k = 0; k < metrics.size(); ++k) {
            m_metricActions.at(k)->setChecked(m_quality->metric() == metrics.at(k));
        }
        const QSignalBlocker blocker(m_highlightAction);
        m_highlightAction->setChecked(m_quality->highlight());
    };
    syncMenu();
    connect(m_quality, &QualityController::changed, this, syncMenu);
    connect(m_quality, &QualityController::changed, this, &MainWindow::showElementQuality);
    connect(m_viewport, &render::Viewport::selectionChanged, this, &MainWindow::showElementQuality);

    // REQ-023-12, 17: the mesh of MESH, once shown; the report in the console.
    connect(m_drafting, &DraftingController::meshShown, m_quality,
            [this](std::shared_ptr<const render::MeshScene> scene,
                   std::shared_ptr<const mesher::MeshQuality> quality) {
                m_quality->setMesh(std::move(scene), std::move(quality), true);
            });
    connect(m_quality, &QualityController::reportReady, this, [this](const QStringList& lines) {
        if (m_commandLine) {
            for (const QString& line : lines) {
                m_commandLine->appendHistory(line);
            }
        }
    });

    // REQ-023-19, 20: the stage, the percentage and Cancel while MESH runs.
    m_meshProgress->setRange(0, 100);
    m_meshProgress->setMaximumWidth(kProgressWidth);
    m_meshCancel->setText(tr("Cancel"));
    m_meshCancel->setAutoRaise(true);
    m_meshStage->hide();
    m_meshProgress->hide();
    m_meshCancel->hide();
    statusBar()->addPermanentWidget(m_meshStage);
    statusBar()->addPermanentWidget(m_meshProgress);
    statusBar()->addPermanentWidget(m_meshCancel);
    m_meshTimer->setInterval(kAnalysisProgressMs);
    MeshRunner* runner = m_drafting->meshRunner();
    connect(m_meshTimer, &QTimer::timeout, this, &MainWindow::showMeshProgress);
    connect(m_meshCancel, &QToolButton::clicked, runner, &MeshRunner::cancel);
    connect(runner, &MeshRunner::started, this, [this] {
        m_meshStage->show();
        m_meshProgress->setValue(0);
        m_meshProgress->show();
        m_meshCancel->show();
        showMeshProgress();
        m_meshTimer->start();
    });
    connect(runner, &MeshRunner::finished, this, &MainWindow::meshRunFinished);
    connect(runner, &MeshRunner::failed, this, &MainWindow::meshRunFinished);
}

void MainWindow::showMeshProgress()
{
    const MeshRunner::Progress p = m_drafting->meshRunner()->progress();
    m_meshStage->setText(meshStageText(p.stage, p.done, p.total));
    m_meshProgress->setValue(static_cast<int>(100.0 * p.fraction));
}

void MainWindow::meshRunFinished()
{
    m_meshTimer->stop();
    m_meshStage->hide();
    m_meshProgress->hide();
    m_meshCancel->hide();
}

void MainWindow::showElementQuality()
{
    if (m_viewport.isNull() || m_quality == nullptr || m_properties == nullptr) {
        return;
    }
    const render::Selection& selection = m_viewport->selection();
    const std::shared_ptr<const render::MeshScene>& scene = m_viewport->scene();
    const bool one = selection.count(render::SelectionKind::Element) == 1 &&
                     selection.count(render::SelectionKind::Face) == 0 &&
                     selection.count(render::SelectionKind::Edge) == 0 &&
                     selection.count(render::SelectionKind::Node) == 0;
    if (!one || !scene || scene != m_quality->scene()) {
        m_properties->showElementQuality(std::nullopt);
        return;
    }
    const core::ElementIndex element = selection.items(render::SelectionKind::Element).front();
    const auto view = m_quality->elementView(element);
    if (!view) {
        m_properties->showElementQuality(std::nullopt);
        return;
    }
    const core::Mesh& mesh = scene->mesh();
    m_properties->showElementQuality(PropertyPanel::ElementQualityView{
        .element = element,
        .id = mesh.elementId(element),
        .type = QString::fromUtf8(core::elementTypeInfo(mesh.elementType(element)).name),
        .quality = view->quality,
        .poor = view->poor,
    });
}

void MainWindow::showMessage(const QString& title, const QString& text, bool error)
{
    if (m_quietMessages) {
        std::cout << "femapp: " << title.toStdString() << ": " << text.toStdString() << '\n'
                  << std::flush;
        return;
    }
    if (error) {
        QMessageBox::warning(this, title, text);
    } else {
        QMessageBox::information(this, title, text);
    }
}

void MainWindow::dragEnterEvent(QDragEnterEvent* event)
{
    const QString path = droppedFile(event->mimeData());
    if (path.isEmpty() || isProjectBusy()) {
        return;
    }
    if (isProjectFile(path) || !m_import->isRunning()) {
        event->acceptProposedAction();
    }
}

void MainWindow::dropEvent(QDropEvent* event)
{
    const QString path = droppedFile(event->mimeData());
    if (path.isEmpty() || isProjectBusy()) {
        return;
    }
    event->acceptProposedAction();
    if (isProjectFile(path)) {
        // REQ-014-11: asks to save the changes first, as Open does.
        openProject(path);
    } else if (const QString suffix = QFileInfo(path).suffix().toLower();
               suffix == QStringLiteral("step") || suffix == QStringLiteral("stp") ||
               suffix == QStringLiteral("iges") || suffix == QStringLiteral("igs")) {
        // Feature 020: a CAD file dropped is imported.
        importCad(path);
    } else {
        importMesh(path);
    }
}

void MainWindow::showViewportFailure(const QString& reason)
{
    if (m_viewport.isNull()) {
        return;
    }

    // REQ-002-06: the window stays open and explains what happened.
    auto* message = new QLabel(tr("The 3D viewport is not available.\n\n%1").arg(reason), this);
    message->setAlignment(Qt::AlignCenter);
    message->setWordWrap(true);
    message->setMargin(kFailureMessageMargin);
    // Replacing the central widget deletes the viewport.
    setCentralWidget(message);
    m_viewport = nullptr;

    for (QAction* action : std::as_const(m_viewActions)) {
        action->setEnabled(false);
    }
    emit viewportUnavailable(reason);
}

void MainWindow::showAbout()
{
    const std::string_view version = core::versionString();
    // REQ-002-07
    QString backend = m_viewport.isNull() ? QString() : m_viewport->backendName();
    if (backend.isEmpty()) {
        backend = tr("not available");
    }
    const QString text =
        tr("<b>femapp</b> %1<br>Finite element analysis application.<br><br>"
           "Qt %2<br>Graphics backend: %3<br>License: MIT")
            .arg(QString::fromUtf8(version.data(), static_cast<qsizetype>(version.size())),
                 QString::fromLatin1(qVersion()), backend);
    QMessageBox::about(this, tr("About femapp"), text);
}

} // namespace fem::app
