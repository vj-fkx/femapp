#pragma once

#include <fem/geom/commands.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/dynamic_input.hpp>
#include <fem/geom/point_resolver.hpp>
#include <fem/mesher/line_mesher.hpp>
#include <fem/mesher/mesh_quality.hpp>
#include <fem/render/camera.hpp>
#include <fem/render/mesh_scene.hpp>
#include <fem/setup/follow_entities.hpp>

#include <QObject>
#include <QPointer>
#include <QString>

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <utility>
#include <vector>

class QUndoCommand;
class QUndoStack;

namespace fem::render {
class Viewport;
} // namespace fem::render

namespace fem::app {

class CommandLineWidget;
class MeshRunner;

// REQ-018-05: how the measurements are written: the places of the current
// dimension style and the symbol of the length unit.
struct MeasureFormat
{
    int decimals = 2;
    int angleDecimals = 0;
    QString unit;
};

// Ties the drafting pieces together (design 005 §5.7, §6): the command line,
// the viewport, the command session, the point resolver and the undo stack.
class DraftingController : public QObject
{
    Q_OBJECT

public:
    DraftingController(render::Viewport* viewport, CommandLineWidget* commandLine,
                       QObject* parent = nullptr);
    ~DraftingController() override;
    // REQ-023-19, 20: the runner of MESH, for its progress and Cancel.
    [[nodiscard]] MeshRunner* meshRunner() const noexcept { return m_meshJob; }
    DraftingController(const DraftingController&) = delete;
    DraftingController& operator=(const DraftingController&) = delete;
    DraftingController(DraftingController&&) = delete;
    DraftingController& operator=(DraftingController&&) = delete;

    [[nodiscard]] QUndoStack* undoStack() const noexcept { return m_undo; }
    [[nodiscard]] const geom::DraftingSettings& settings() const noexcept { return m_settings; }
    [[nodiscard]] const geom::Drawing& drawing() const noexcept { return *m_drawing; }
    // REQ-016-24: for the layer panel, which changes it through the stack.
    [[nodiscard]] geom::Drawing& editableDrawing() noexcept { return *m_drawing; }
    [[nodiscard]] bool isCommandActive() const noexcept { return m_session.isActive(); }
    // REQ-011-17: asked first on Esc; true when it took the key (the
    // cancel of a running analysis), and the drawing does not see it.
    void setEscapeHandler(std::function<bool()> handler) { m_escapeHandler = std::move(handler); }

    // REQ-017-29 to 32 (design §4.5, §6): the targets of the model follow
    // an edit with lineage or, REQ-026-23, with copies. Given its derivations,
    // its copies (original, copy) and the parent undo step (whose first child
    // is the drawing's), adds the child that changes the document, if any,
    // and gives what to warn about.
    using FollowTargets = std::function<setup::FollowReport(
        std::span<const geom::Derivation>,
        std::span<const std::pair<geom::EntityId, geom::EntityId>> copies, QUndoCommand* parent)>;
    void setFollowTargets(FollowTargets follow) { m_follow = std::move(follow); }
    // REQ-019-15: whether an entity has an assignment of the model, which
    // REGION then keeps.
    void setKeepEntity(std::function<bool(geom::EntityId)> keep);
    // REQ-019-33: the UCS dock's Set Current, as UCS World or UCS Named
    // Restore typed (a running command is finished first).
    void makeUcsCurrent(std::optional<geom::UcsId> ucs);

    // REQ-014-03 (design §5.4), 016-35, 018-29: the drawing of an opened
    // project, with its ids, layers, current layer and dimension styles, in place of this one. A
    // command or the MESH prompt is cancelled and the undo stack is cleared. `meshCurrent`: the
    // project's mesh is of MESH and was in step with the drawing, so an edit warns that it is out
    // of date (REQ-009-15); otherwise there is no mesh of MESH to warn about.
    void restore(const geom::Drawing& drawing, bool meshCurrent);

    // REQ-016-20, 21: the dynamic input (F12). While it is on, the keys
    // typed with the focus on the viewport come here, and not to the command
    // line: the printable ones fill the boxes, Tab locks a box, Backspace
    // takes a character back, and Enter or Space sends the line of the boxes
    // (or nothing, as Enter on the command line, when they are empty). True
    // when the key was taken.
    [[nodiscard]] bool dynamicInput() const noexcept { return m_dynamicOn; }
    [[nodiscard]] const geom::DynamicInput& dynamicBoxes() const noexcept { return m_dynamic; }
    bool dynamicKey(int key, const QString& text);

    using MeasureFormat = app::MeasureFormat;
    [[nodiscard]] MeasureFormat measureFormat() const;
    // REQ-018-05: the symbol of the length unit of the model ("m", "mm").
    void setLengthUnit(const QString& symbol) { m_lengthUnit = symbol; }

    // REQ-016-38: the translated texts of the prompts (without options),
    // the messages and the options.
    [[nodiscard]] static QString promptIdText(geom::PromptId id);
    [[nodiscard]] static QString messageText(const geom::Message& message,
                                             const MeasureFormat& format = {});
    [[nodiscard]] static QString optionText(geom::OptionId option);

public slots:
    // Menus, toolbar and shortcuts.
    void run(fem::geom::CommandName name);
    void enterText(const QString& text);
    void escape();
    // REQ-005-07: right click on the viewport.
    void cancelCommand();
    void deleteSelection();
    void undo();
    void redo();

    void setObjectSnap(bool on);
    void setSnapMode(fem::geom::SnapMode mode, bool on);
    void setGridSnap(bool on);
    // REQ-016-19: ortho and polar tracking turn each other off.
    void setOrtho(bool on);
    void setPolar(bool on);
    void setPolarIncrement(double degrees);
    void setDynamicInput(bool on);
    void setGridStep(double step);
    void setAperture(double pixels);
    // REQ-019b-18: View > Visual Style, out of the undo.
    void setVisualStyle(fem::geom::VisualStyle style);
    // REQ-009-15: another mesh (an import) replaced the one of MESH.
    void meshReplaced();

signals:
    // REQ-016-24: LAYER typed, for the window to show the layer panel.
    void layerPanelRequested();
    // REQ-018-26: DIMSTYLE typed, for the window to show the style panel.
    void dimStylePanelRequested();
    // The drawing was replaced (a project opened): the layers start over.
    void drawingRestored();
    // REQ-019-33: the current UCS changed (by a command, out of the undo).
    void currentUcsChanged();
    // REQ-019b-18, 30: the settings of the solids changed (by a command or
    // setVisualStyle, out of the undo).
    void solidSettingsChanged();
    // REQ-005-24: the point a click would give, for the status bar.
    void cursorPointChanged(const QString& coordinates);
    void settingsChanged();
    // REQ-020-01: IMPORT typed, for the window to choose a file.
    void cadImportRequested();
    // REQ-020-21: EXPORT typed: only the selection, or all.
    void cadExportRequested(bool selectionOnly);
    // REQ-009-13: the MESH command put a mesh in the viewport.
    void meshGenerated(int nodes, int elements, int groups);
    // Feature 010 (design §5.8): the mesh of MESH, with its map to the
    // drawing and the revision of the drawing meshed. REQ-023-18: and the
    // quality of its elements. Emitted before the viewport shows the mesh.
    void drawingMeshed(std::shared_ptr<const fem::render::MeshScene> scene,
                       std::shared_ptr<const fem::mesher::LineMeshMap> map,
                       std::shared_ptr<const fem::mesher::MeshQuality> quality,
                       std::uint64_t revision);
    // REQ-023-12, 17: after the viewport shows the mesh of MESH and the
    // console has its report, for the quality of that mesh.
    void meshShown(std::shared_ptr<const fem::render::MeshScene> scene,
                   std::shared_ptr<const fem::mesher::MeshQuality> quality);

private:
    std::function<bool()> m_escapeHandler;
    FollowTargets m_follow;
    // REQ-017-30: the warnings of a follow, in the history.
    void report(const setup::FollowReport& report);
    // Emits solidSettingsChanged when the settings are not those last told.
    void tellSolidSettings();
    void cursorMoved(render::Vec2 pixel);
    void pointRequested(render::Vec2 pixel);
    // REQ-017-14 to 22: an entity clicked while the command asks for one.
    // The entity is a geom::EntityId as quint64 (see Viewport::entityPicked).
    void entityPicked(quint64 entity, const geom::Ray& ray);
    // REQ-017-33: a grip of the selection clicked with no command running.
    void gripClicked(const geom::Vec3& grip);
    void drawingSelectionChanged();
    void startCommand(geom::CommandName name);
    // After every call into the session: messages, undo steps, prompt,
    // viewport mode and preview.
    void sync();
    void updatePreview();
    // REQ-016-20: the boxes next to the cursor, or none.
    void updateDynamic();
    // The cursor again, at the last pixel, after the boxes changed.
    void refreshCursor();
    [[nodiscard]] geom::Vec3 dynamicCursor() const;
    [[nodiscard]] QString promptText() const;
    // REQ-018-12: the plane of the dimensions, from the view of the camera.
    void syncWorkPlane();
    // REQ-019-10: PLAN, the camera looking at `ucs`.
    void showPlan(const std::optional<geom::Ucs>& ucs);
    // Feature 009: the MESH command.
    void startMeshPrompt();
    void startExportPrompt();
    void cancelExportPrompt();
    void enterExportChoice(const QString& text);
    void cancelMeshPrompt();
    void enterMeshSize(const QString& text);
    void warnIfMeshOutdated();

    QString m_lengthUnit; // REQ-018-05
    QPointer<render::Viewport> m_viewport;
    QPointer<CommandLineWidget> m_commandLine;
    std::shared_ptr<geom::Drawing> m_drawing;
    geom::CommandSession m_session;
    geom::PointResolver m_resolver;
    geom::DraftingSettings m_settings;
    QUndoStack* m_undo = nullptr;
    std::optional<geom::ResolvedPoint> m_cursor;
    std::optional<render::Vec2> m_lastPixel;
    geom::DynamicInput m_dynamic;
    bool m_dynamicOn = false;
    std::uint64_t m_shownRevision = 0;
    geom::SolidSettings m_shownSolids;   // the settings of the solids last told
    geom::Ucs m_shownUcs;                // REQ-019-33: the current UCS last told
    std::optional<geom::Vec3> m_hotGrip; // REQ-017-33: the grip being edited
    // Feature 009: the size prompt of MESH, its job, and the revision of the
    // drawing in the mesh shown (REQ-009-15).
    bool m_meshPrompt = false;
    bool m_exportPrompt = false; // REQ-020-21: Selection or All
    MeshRunner* m_meshJob = nullptr;
    std::optional<std::uint64_t> m_meshedRevision;
    bool m_outdatedWarned = false;
};

} // namespace fem::app
