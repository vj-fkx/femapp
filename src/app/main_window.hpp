#pragma once

#include "check_issues.hpp"
#include "fields.hpp"
#include "recovery.hpp"
#include "symbol_builder.hpp"
#include "view_state.hpp"

#include <fem/core/mesh_surface.hpp>
#include <fem/geom/cad_exchange.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/io/project.hpp>
#include <fem/render/display_options.hpp>
#include <fem/render/region_edge_pick.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/document.hpp>

#include <QDateTime>
#include <QList>
#include <QMainWindow>
#include <QPointer>
#include <QString>
#include <QStringList>

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

class QDockWidget;

class QAction;
class QCloseEvent;
class QEvent;
class QMenu;
class QProgressDialog;
class QSettings;
class QLabel;
class QModelIndex;
class QPoint;
class QProgressBar;
class QTimer;
class QToolButton;
class QTreeView;

namespace fem::render {
class MeshScene;
class Viewport;
} // namespace fem::render

namespace fem::app {

class AnalysisJob;
enum class Language : std::uint8_t;
class ResultsPanel;
class ResultDisplayBar;
class ResultSink;
class ResultView;
class TimeHistoryPanel;
class ModelSectionView;
class SectionSink;
class CommandLineWidget;
class DraftingController;
class DimStyleModel;
class DimStylePanel;
class UcsModel;
class UcsPanel;
class LayerModel;
class LayerPanel;
class ModelController;
class ModelTree;
class PropertyPanel;
class CheckPanel;
class MeshImport;
class CadJob;
class ProjectJob;
class ProjectSession;
class QualityController;
class QualityPanel;
class RecentFiles;

// REQ-014-05, 20 (design §6): the questions of the File menu about the
// project. The window asks them through this interface, so that the tests
// can answer them (design §8).
class ProjectPrompts
{
public:
    enum class Answer : std::uint8_t { Save, Discard, Cancel };
    enum class RecoveryAnswer : std::uint8_t { Recover, Discard };
    struct Target
    {
        QString path;
        io::ProjectFormat format = io::ProjectFormat::Binary;
    };

    ProjectPrompts() = default;
    virtual ~ProjectPrompts() = default;
    ProjectPrompts(const ProjectPrompts&) = delete;
    ProjectPrompts& operator=(const ProjectPrompts&) = delete;
    ProjectPrompts(ProjectPrompts&&) = delete;
    ProjectPrompts& operator=(ProjectPrompts&&) = delete;

    // Save the changes to `name` first?
    [[nodiscard]] virtual Answer askToSave(QWidget* parent, const QString& name) = 0;
    // REQ-014-14: recover the copy of `original` (empty: untitled) made at
    // `saved` by a session that did not end normally, or discard it?
    [[nodiscard]] virtual RecoveryAnswer askToRecover(QWidget* parent, const QString& original,
                                                      const QDateTime& saved) = 0;
    // REQ-014-15: the .vtu to export to, from `suggested`; empty when
    // cancelled.
    [[nodiscard]] virtual QString exportPath(QWidget* parent, const QString& suggested) = 0;
    // The project to open; empty when cancelled.
    [[nodiscard]] virtual QString openPath(QWidget* parent) = 0;
    // Save As: the file and the format its filter gives, the extension
    // completed (projectPathFor); none when cancelled.
    [[nodiscard]] virtual std::optional<Target> savePath(QWidget* parent, const QString& suggested,
                                                         io::ProjectFormat format) = 0;
    // REQ-020-01: the STEP or IGES file to import; empty when cancelled.
    [[nodiscard]] virtual QString cadImportPath(QWidget* parent) = 0;
    // REQ-020-21: the STEP file to export to, from `suggested`;
    // empty when cancelled.
    [[nodiscard]] virtual QString cadExportPath(QWidget* parent, const QString& suggested) = 0;
    // REQ-020-21: only the `count` entities selected (true) or all of the
    // drawing (false); none when cancelled.
    [[nodiscard]] virtual std::optional<bool> askExportSelection(QWidget* parent, int count) = 0;
};

// REQ-014-20: `path` with the extension of `format`: ".femapp" or
// ".femapp.json", added, or put in place of the other one.
[[nodiscard]] QString projectPathFor(const QString& path, io::ProjectFormat format);

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit MainWindow(QWidget* parent = nullptr);
    ~MainWindow() override;
    MainWindow(const MainWindow&) = delete;
    MainWindow& operator=(const MainWindow&) = delete;
    MainWindow(MainWindow&&) = delete;
    MainWindow& operator=(MainWindow&&) = delete;

    // False when no graphics backend could be initialized and the window shows
    // a message in place of the 3D viewport.
    [[nodiscard]] bool isViewportAvailable() const;

    // Smoke test: messages go to the standard output instead of dialogs.
    void setQuietMessages(bool quiet) noexcept { m_quietMessages = quiet; }

    // REQ-014-12: the view saved with the project, and put back on opening
    // it, after the scene: the camera, the display options and their menu
    // items, and the result chosen, when it still exists.
    [[nodiscard]] ViewState viewState() const;
    void applyViewState(const ViewState& state);

    // Feature 014: the file of the project and its unsaved changes; the
    // questions of the File menu (the tests answer them).
    [[nodiscard]] const ProjectSession& projectSession() const noexcept { return *m_session; }
    void setProjectPrompts(std::unique_ptr<ProjectPrompts> prompts);
    // While a project is opened or saved (design §5.9).
    [[nodiscard]] bool isProjectBusy() const noexcept { return m_jobKind != JobKind::None; }
    // REQ-014-13: the recovery copy of this session; another folder for the
    // tests (the default is Recovery::defaultFolder()).
    [[nodiscard]] Recovery& recovery() noexcept { return *m_recovery; }
    void setRecoveryFolder(const QString& folder);
    // REQ-014-14: at start-up, offers the copies of the sessions that did
    // not end normally, the newest first. True when one is being opened.
    bool offerRecovery();

public slots:
    // REQ-004-01 to 03: imports a .msh file in the background.
    void importMesh(const QString& path);
    // REQ-014-01, 05, 20: the File menu. Each asks to save the changes
    // first, when there are some (Save, Discard or Cancel).
    void newProject();
    void chooseProject();
    // REQ-014-11: also from the command line and a drop.
    void openProject(const QString& path);
    void saveProject();
    void saveProjectAs();
    // REQ-014-15 to 17: the mesh and the results for ParaView, in the
    // background, from a snapshot (the edits go on).
    void exportVtu();
    // REQ-020-01 to 07: a STEP or IGES file into the drawing, in the
    // background, as one step of the undo.
    void importCad(const QString& path);
    // REQ-020-21 to 25: the drawing, or the selection, to STEP;
    // asks which when there is a selection and `selectionOnly` is none.
    void exportCad(std::optional<bool> selectionOnly = std::nullopt);
    // REQ-020-06: stops the CAD import or export running.
    void cancelCad();

signals:
    void viewportFrameRendered();
    void viewportUnavailable(const QString& reason);
    // The imported mesh appeared on screen.
    void meshShown();
    void meshImportFailed(const QString& message);
    // Feature 014: a project opened or saved, or why not.
    void projectOpened(const QString& path);
    void projectSaved(const QString& path);
    void projectFailed(const QString& path, const QString& message);
    // REQ-014-13: the recovery copy was written to `path`.
    void autosaved(const QString& path);
    // REQ-014-15: exported to `path` (a failure is projectFailed); the
    // warnings of REQ-014-16, if any.
    void vtuExported(const QString& path, const QStringList& warnings);
    // Feature 020: `added` entities came in (0: only the report); the
    // lines of the report.
    void cadImported(const QString& path, int added, const QStringList& report);
    void cadExported(const QString& path, const QStringList& report);
    void cadFailed(const QString& path, const QString& message);

private slots:
    void showAbout();
    void showViewportFailure(const QString& reason);
    void chooseMeshFile();
    void meshImported(const QString& path,
                      const std::shared_ptr<const fem::render::MeshScene>& scene,
                      const QStringList& warnings);
    void meshFailed(const QString& path, const QString& message);
    void showSelection();
    void chooseCadFile();
    void cadImportDone(const QString& path,
                       const std::shared_ptr<const fem::geom::CadImport>& result);
    void cadExportDone(const QString& path, const fem::geom::CadReport& report);
    void cadJobFailed(const QString& path, const QString& message);

protected:
    bool eventFilter(QObject* watched, QEvent* event) override;
    // REQ-014-05: asks to save the changes; waits for a job of the project.
    void closeEvent(QCloseEvent* event) override;
    void dragEnterEvent(QDragEnterEvent* event) override;
    void dropEvent(QDropEvent* event) override;

private:
    void createViewMenu();
    void createEditMenu();
    void createDraftingUi();
    void createDraftingMenus();
    // Feature 010: the model tree dock, its menu and the highlight of the
    // targets of the item selected.
    void createModelUi();
    void createModelMenu();
    // REQ-010-03: the unit system, chosen and converted after a warning.
    void chooseUnits();
    // REQ-041-02, 03: kept for the next start.
    void chooseLanguage(Language language);
    // REQ-010-04, 05, 07: the items made from the Model menu.
    void newMaterial();
    void newSection();
    void assignBars();
    // REQ-010-08, 15: a beam detail or a support, from `item` as the
    // dialog starts it, on the selection or the groups of `dimension`.
    void assignDetail(const QString& title, setup::Item item, int dimension, const QString& undo);
    // REQ-010-16: a load in the active load case. REQ-024-11: `start` the
    // action the dialog starts with (none: newAction(kind)).
    void addLoad(LoadKind kind, const QString& title,
                 std::optional<setup::Action> start = std::nullopt);
    // Feature 024 (REQ-024-06, 10, 13, 14): the 2D assignment of the regions
    // selected (or of 2D groups), the springs, and the region edges picked
    // in the viewport as targets.
    void assignPlaneRegions();
    void assignSprings(bool onEdges);
    // REQ-035-03: the shells of the regions, surfaces and solids meshed as
    // surfaces selected, of the 2D elements picked, or of 2D groups.
    void assignShells();
    void connectToSolids(); // REQ-036-02
    // An assignment of `item` (its targets already set, or else the groups
    // of `dimension` checked in the dialog) as one step of the undo.
    // REQ-025-13: `faceSpring` shows the fields of a face spring.
    void assignItem(const QString& title, setup::Item item, int dimension, const QString& undo,
                    bool faceSpring = false);
    // REQ-024-10: the pick of region edges: clicks choose them (Shift or
    // Ctrl adds), Enter confirms and runs `then` (if any), Esc cancels.
    // REQ-035-06: with `surfaces`, the edges of surfaces too.
    void startRegionEdgePick(std::function<void()> then = {}, bool surfaces = true);
    void finishRegionEdgePick(bool confirmed);
    void regionEdgeClicked(const render::RegionEdgePick& edge, bool additive);
    void surfaceEdgeClicked(quint64 surface, int edge, bool additive);
    void showChosenEdges();
    // The highlight: the edges chosen, or else those of the item selected in
    // the tree.
    void showEdgeHighlight();
    // m_itemEdges and m_itemSurfaceEdges of the item at `index`.
    void takeEdgesOfItem(const QModelIndex& index);
    [[nodiscard]] bool hasChosenEdges(bool surfaces = true) const noexcept;
    void clearChosenEdges();
    // Runs `command` on the edges chosen (of regions, and with `surfaces` of
    // surfaces), or picks them first.
    void onRegionEdges(const std::function<void()>& command, bool surfaces = false);
    // Feature 025 (REQ-025-06, 09, 11 to 13): the 3D assignment of volume
    // groups (or of 3D elements picked), the face springs, and the faces of
    // 3D elements picked in the viewport as targets.
    void assignSolids();
    void assignFaceSprings();
    // REQ-025-09: the pick of faces: clicks choose them (Shift or Ctrl
    // adds), extended to the neighbours within the angle when that option
    // is on; Enter confirms and runs `then` (if any), Esc cancels.
    // REQ-026-21: a face of a solid or of a swept region is chosen whole, on
    // the drawing or on the mesh made from it; the element faces and the
    // angle are for the other meshes.
    void startFacePick(std::function<void()> then = {});
    void finishFacePick(bool confirmed);
    void faceClicked(const core::FaceRef& face, bool additive);
    void solidFaceClicked(quint64 solid, int face, bool additive);
    void chooseSolidFace(const setup::SolidFaceTarget& face, bool additive);
    // The face of a solid or of a swept region an element face is on: none
    // when it comes from no solid; kLostFace when the drawing has changed
    // since and the face cannot be told.
    [[nodiscard]] std::optional<setup::SolidFaceTarget>
    solidFaceOf(const core::FaceRef& face) const;
    [[nodiscard]] bool hasChosenFaces() const noexcept;
    void clearChosenFaces();
    // REQ-026-23, REQ-035-06: drops the faces and the edges chosen of the
    // solids and surfaces that changed.
    void drawingMoved();
    void showChosenFaces();
    // The highlight: the faces chosen, or else those of the item selected in
    // the tree.
    void showFaceHighlight();
    [[nodiscard]] std::vector<setup::SolidFaceTarget> facesOfItem(const QModelIndex& index) const;
    [[nodiscard]] std::vector<Eigen::Vector3d>
    solidFaceTriangles(const setup::SolidFaceTarget& face) const;
    // Runs `command` on the faces chosen (or, with none, on what is selected
    // that takes shells, REQ-035-04, or on the surface groups of an imported
    // mesh, if it has some), or picks faces first.
    // `spring`: for a spring per area (faceSpringTargets).
    void onFaces(const std::function<void()>& command, bool spring = false);
    void chooseFacePickAngle();
    // REQ-010-09: the local axes shown, of the selection or of all.
    void createResultDisplay();
    void showLocalAxes(AxesShown shown);
    // REQ-010-21: the check of the model in its dock, and what a problem of
    // the core names shown in the mesh.
    void checkModel();
    void highlightIds(const NamedIds& ids);
    // REQ-034-15, 16: the playback of the instants and the Time History dock.
    void createTimeHistory();
    // REQ-010-17: a new combination, or the terms of `id` edited.
    void editCombination(std::optional<setup::ItemId> id);
    // The new item selected in the tree, for its properties.
    void selectItem(setup::ItemId id);
    // REQ-010-12: the targets of the viewport selection.
    // REQ-024-06, 12: `withRegions` keeps the regions of the selection.
    // REQ-026-20: `withSolids` the solids and the swept regions.
    // REQ-035-03: `withSurfaces` the surfaces and the solids meshed as ones.
    [[nodiscard]] setup::Targets selectedTargets(bool withRegions = false, bool withSolids = false,
                                                 bool withSurfaces = false) const;
    // REQ-024-10, REQ-035-06: the edges chosen, as targets.
    [[nodiscard]] setup::Targets edgeTargets(bool ofRegions = true, bool ofSurfaces = true) const;
    // REQ-025-09: the faces chosen, as targets.
    [[nodiscard]] setup::Targets faceTargets() const;
    // REQ-035-04, 05: what is selected that takes shells: the regions, the
    // surfaces and the solids meshed as surfaces, or the 2D elements picked.
    [[nodiscard]] setup::Targets shellTargets() const;
    // REQ-035-05: the targets of a spring per area: the faces chosen, or all
    // those of the surfaces and of the solids meshed as surfaces selected, and
    // the groups MESH makes of the regions selected (a spring on a whole
    // entity is one at its nodes).
    [[nodiscard]] setup::Targets faceSpringTargets() const;
    // The groups an item on nodes can take: of points, and with 3D elements
    // in the mesh also the surface groups (REQ-025-12).
    [[nodiscard]] std::vector<setup::GroupTarget> nodeGroups() const;
    void showUnits();
    void showModelMenu(const QPoint& position);
    void activateItem(const QModelIndex& index);
    void highlightTargets(const QModelIndex& index);
    void showMessage(const QString& title, const QString& text, bool error);
    // Feature 011: the Analysis menu, the progress on the status bar and
    // what each case gives in the console and the check (REQ-011-01, 03 to
    // 08, 10, 13, 17).
    void createAnalysisMenu();
    void chooseAnalysis();
    void runAnalysis(std::vector<setup::ItemId> items);
    // Whether the analysis chosen runs without a load case: the modal one
    // (REQ-033-07), and the transient one of a moving base (REQ-034-06).
    [[nodiscard]] bool runsWithoutLoads() const;
    // The item to run then: the active case or combination, else the first
    // one, else a new empty load case (which holds the result).
    [[nodiscard]] std::optional<setup::ItemId> caseWithoutLoads();
    // A first load case, empty.
    std::optional<setup::ItemId> addFirstCase();
    void cancelAnalysis();
    void showAnalysisProgress();
    void analysisCaseFinished(const setup::CaseOutcome& outcome);
    void analysisFinished(bool cancelled);
    // Feature 023: the quality of the mesh shown, the View > Mesh Quality
    // menu, its dock and the progress of MESH on the status bar
    // (REQ-023-09 to 15, 19).
    void createQualityUi();
    void showMeshProgress();
    void meshRunFinished();
    // REQ-023-15: one element selected and nothing else: its quality.
    void showElementQuality();

    // The View menu's items checked from the viewport's state (REQ-014-12).
    void syncViewActions();

    // Feature 014 (design §5.7, §5.9, §6).
    enum class JobKind : std::uint8_t { None, Open, Save };
    void createFileMenu();
    // REQ-014-10: the submenu, from the list; a file gone leaves it.
    void showRecentFiles();
    void openRecent(const QString& path);
    // REQ-014-13 (design §5.8): the copy, its timer and the Autosave menu.
    void createRecovery(const QString& folder);
    void autosaveDue(const QString& path);
    // The copy and the export: they do not lock the window; an open or a
    // save asked for meanwhile runs after them.
    [[nodiscard]] bool isBackgroundJobRunning() const noexcept
    {
        return m_autosaving || m_exporting;
    }
    void backgroundJobDone();
    // Feature 020: the length of a drawing unit in metres; a CAD job
    // refused with the reason; its start and end.
    [[nodiscard]] double drawingUnit() const;
    bool refuseCad(const QString& title);
    void cadStarted(const QString& text);
    void cadFinished();
    void showCadReport(const QString& title, const QString& path, const QStringList& lines);
    void projectJobExported(const QString& path, const QStringList& warnings);
    // Runs `then` when there are no changes, or they were saved or
    // discarded; not when cancelled or the save failed.
    void maybeSave(std::function<void()> then);
    // Opening or New while an import or an analysis runs would mix them.
    [[nodiscard]] bool refuseWhileRunning();
    void startOpen(const QString& path);
    void startSave(const QString& path, io::ProjectFormat format);
    void projectJobOpened(const QString& path, io::ProjectFormat format,
                          const std::shared_ptr<io::Project>& project,
                          const std::shared_ptr<const render::MeshScene>& scene);
    void projectJobSaved(const QString& path);
    void projectJobFailed(const QString& path, const QString& message);
    // The project of `path`, or a new one (null), in the window.
    void showProject(const io::Project& project,
                     const std::shared_ptr<const render::MeshScene>& scene, const QString& name);
    void setProjectBusy(JobKind kind, const QString& message);
    void jobDone();
    void showTitle();

    QPointer<render::Viewport> m_viewport;
    QList<QAction*> m_viewActions;
    // REQ-019b-18: View > Visual Style, checked as the drawing says.
    QList<QAction*> m_styleActions;
    QAction* m_orthographicAction = nullptr;
    std::array<QAction*, 3> m_displayActions{};
    std::array<QAction*, 3> m_colorActions{};
    std::array<QAction*, 4> m_dimensionActions{};
    QAction* m_nodesAction = nullptr;
    QAction* m_gridAction = nullptr;
    QAction* m_axesAction = nullptr;
    MeshImport* m_import = nullptr;
    QAction* m_importAction = nullptr;
    QAction* m_importCadAction = nullptr;
    QAction* m_exportCadAction = nullptr;
    CadJob* m_cad = nullptr;
    QPointer<QProgressDialog> m_cadProgress;
    bool m_cadExporting = false;
    QProgressBar* m_progress = nullptr;
    QLabel* m_meshInfo = nullptr;
    QLabel* m_selectionInfo = nullptr;
    QLabel* m_coordinates = nullptr;
    QPointer<CommandLineWidget> m_commandLine;
    DraftingController* m_drafting = nullptr;
    // Feature 016: the layer panel (REQ-016-24).
    LayerModel* m_layerModel = nullptr;
    LayerPanel* m_layerPanel = nullptr;
    QDockWidget* m_layerDock = nullptr;
    // REQ-018-26: the dimension styles, shown by DIMSTYLE.
    DimStyleModel* m_dimStyleModel = nullptr;
    DimStylePanel* m_dimStylePanel = nullptr;
    QDockWidget* m_dimStyleDock = nullptr;
    // Feature 010: the model document and the mesh it is built on.
    ModelController* m_model = nullptr;
    ModelTree* m_tree = nullptr;
    QTreeView* m_treeView = nullptr;
    PropertyPanel* m_properties = nullptr;
    CheckPanel* m_check = nullptr;
    QDockWidget* m_checkDock = nullptr;
    QLabel* m_units = nullptr;
    // Feature 011: the analysis job and the run in progress.
    AnalysisJob* m_analysis = nullptr;
    QTimer* m_analysisTimer = nullptr;
    QProgressBar* m_analysisProgress = nullptr;
    QToolButton* m_analysisCancel = nullptr;
    QAction* m_cancelAnalysisAction = nullptr;
    ResultsPanel* m_results = nullptr; // REQ-011-14
    QDockWidget* m_resultsDock = nullptr;
    // Feature 023: the quality of the mesh shown and the progress of MESH.
    QualityController* m_quality = nullptr;
    QualityPanel* m_qualityPanel = nullptr;
    QDockWidget* m_qualityDock = nullptr;
    std::array<QAction*, 4> m_metricActions{};
    QAction* m_highlightAction = nullptr;
    QTimer* m_meshTimer = nullptr;
    QLabel* m_meshStage = nullptr;
    QProgressBar* m_meshProgress = nullptr;
    QToolButton* m_meshCancel = nullptr;
    // Feature 012: the display of a result in the viewport.
    ResultDisplayBar* m_resultBar = nullptr;
    std::unique_ptr<ResultSink> m_resultSink;
    ResultView* m_resultView = nullptr;
    // Feature 034 (REQ-034-16): the plot of a node in time.
    TimeHistoryPanel* m_timeHistory = nullptr;
    QDockWidget* m_timeHistoryDock = nullptr;
    QAction* m_timeHistoryAction = nullptr;
    QAction* m_showResultsAction = nullptr;
    // Feature 013: the extruded sections, of the model or of the result.
    SectionSink* m_sectionSink = nullptr; // the same object as m_resultSink
    ModelSectionView* m_modelSections = nullptr;
    QAction* m_showSectionsAction = nullptr;
    std::vector<setup::ItemId> m_runItems;
    setup::AnalysisType m_runType = setup::AnalysisType::Linear; // the one running
    std::size_t m_runIndex = 0;
    int m_runAnalysed = 0;
    QStringList m_runNotAnalysed;
    bool m_quietMessages = false;
    // Feature 014: the project.
    ProjectSession* m_session = nullptr;
    ProjectJob* m_projectJob = nullptr;
    std::unique_ptr<ProjectPrompts> m_prompts;
    QAction* m_exitAction = nullptr;
    JobKind m_jobKind = JobKind::None;
    io::ProjectFormat m_savingFormat = io::ProjectFormat::Binary;
    std::function<void()> m_afterSave;
    QList<QPointer<QAction>> m_lockedActions;
    QList<QPointer<QWidget>> m_lockedWidgets;
    bool m_closeAfterJob = false;
    QPointer<QProgressDialog> m_waitDialog;
    QSettings* m_settings = nullptr;
    std::unique_ptr<RecentFiles> m_recent;
    QMenu* m_recentMenu = nullptr;
    QMenu* m_viewMenu = nullptr; // REQ-019-32: Plan View goes in it
    // REQ-019-33: the named UCS, docked on the right.
    UcsModel* m_ucsModel = nullptr;
    UcsPanel* m_ucsPanel = nullptr;
    QDockWidget* m_ucsDock = nullptr;
    Recovery* m_recovery = nullptr;
    bool m_autosaving = false;
    bool m_exporting = false;
    // An open or a save asked for while the copy or the export runs.
    std::function<void()> m_afterBackgroundJob;
    // The copy being recovered (REQ-014-14).
    std::optional<Recovery::Orphan> m_recovering;
    // REQ-024-10: the region edges chosen, the pick running and what runs
    // when it is confirmed.
    std::vector<setup::RegionEdgeTarget> m_chosenEdges;
    // REQ-035-06: the edges of surfaces chosen, with the shape the surface
    // had, as the faces below; and the edges of the item selected in the tree.
    struct ChosenSurfaceEdge
    {
        setup::SurfaceEdgeTarget target;
        std::shared_ptr<const geom::SolidShape> shape;
    };
    std::vector<ChosenSurfaceEdge> m_chosenSurfaceEdges;
    std::vector<setup::RegionEdgeTarget> m_itemEdges;
    std::vector<setup::SurfaceEdgeTarget> m_itemSurfaceEdges;
    bool m_pickingSurfaceEdges = true; // the pick running takes them too
    bool m_pickingEdges = false;
    std::function<void()> m_afterEdgePick;
    // REQ-025-09: the faces chosen (of the current mesh), the pick running,
    // what runs when it is confirmed, and the extension by angle (degrees).
    std::vector<core::FaceRef> m_chosenFaces;
    // REQ-026-21: the faces of solids and swept regions chosen, with the
    // shape the solid had: they outlive a new mesh, not a change of the solid.
    struct ChosenSolidFace
    {
        setup::SolidFaceTarget target;
        std::shared_ptr<const geom::SolidShape> shape;
    };
    std::vector<ChosenSolidFace> m_chosenSolidFaces;
    // The faces of the item selected in the tree.
    std::vector<setup::SolidFaceTarget> m_itemFaces;
    bool m_pickingFaces = false;
    std::function<void()> m_afterFacePick;
    QAction* m_extendFaces = nullptr;
    double m_faceAngle = 30.0;
};

} // namespace fem::app
