#pragma once

#include <fem/core/mesh_surface.hpp>
#include <fem/geom/commands.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/point_resolver.hpp>
#include <fem/render/camera.hpp>
#include <fem/render/cut_scene.hpp>
#include <fem/render/diagram_scene.hpp>
#include <fem/render/display_options.hpp>
#include <fem/render/mesh_scene.hpp>
#include <fem/render/plane_scene.hpp>
#include <fem/render/quality_display.hpp>
#include <fem/render/region_edge_pick.hpp>
#include <fem/render/result_display.hpp>
#include <fem/render/result_picker.hpp>
#include <fem/render/result_scene.hpp>
#include <fem/render/section_scene.hpp>
#include <fem/render/selection.hpp>
#include <fem/render/solid_scene.hpp>
#include <fem/render/symbols.hpp>

#include <QColor>
#include <QRhiWidget>
#include <QString>

#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

namespace fem::render {

// Background of the 3D view: the color the frames are cleared to, and the
// color the widget shows before the first frame is ready.
inline constexpr QColor kViewportBackground(38, 41, 48);

// REQ-005-26: what the left button selects when no command asks for objects.
enum class SelectionTarget : std::uint8_t { Drawing, Mesh };
// REQ-005-14: in PickPoint mode a left click gives a point to the running
// drafting command instead of selecting. REQ-017-14 to 22: in PickEntity
// mode it gives the entity under the cursor and the ray of the click.
enum class MouseMode : std::uint8_t { Select, PickPoint, PickEntity };

// REQ-005-20: object snap shown at a point.
struct SnapMarker
{
    Vec3 point = Vec3::Zero();
    geom::SnapMode mode = geom::SnapMode::Endpoint;
};

// REQ-016-18: polar tracking shown from the previous point through the
// tracked one, with its distance and angle.
struct PolarMarker
{
    Vec3 from = Vec3::Zero();
    Vec3 to = Vec3::Zero();
    double angleDeg = 0.0;
    double distance = 0.0;
};

// REQ-016-20: the boxes of the dynamic input next to the cursor, after the
// prompt. A box shows what was typed or, when nothing was, the value of the
// cursor.
struct DynamicBox
{
    QString text;
    bool typed = false;
    bool active = false;
    bool locked = false;
};
struct DynamicInputMarker
{
    Vec3 at = Vec3::Zero();
    QString prompt;
    std::vector<DynamicBox> boxes;
};

// 3D viewport rendered on the GPU through Qt RHI.
//
// It picks the graphics backend (see planBackends()), turns mouse input into
// camera moves and selections, and draws the mesh, the grid and the axis
// indicator. It only redraws when something changes.
//
// Mouse: middle button drag = pan, Shift + middle button drag = orbit,
// wheel = zoom around the cursor; left click = pick, left drag = window
// (left to right) or crossing (right to left), with Shift to remove.
class Viewport : public QRhiWidget
{
    Q_OBJECT

public:
    explicit Viewport(QWidget* parent = nullptr);
    ~Viewport() override;
    Viewport(const Viewport&) = delete;
    Viewport& operator=(const Viewport&) = delete;
    Viewport(Viewport&&) = delete;
    Viewport& operator=(Viewport&&) = delete;

    // False once every graphics backend has failed; see unavailableReason().
    [[nodiscard]] bool isAvailable() const;
    [[nodiscard]] QString unavailableReason() const;

    // Name of the backend in use, e.g. "Direct3D 11"; empty until the first
    // frame is set up.
    [[nodiscard]] QString backendName() const;
    // Number of frames rendered so far.
    [[nodiscard]] quint64 frameCount() const;

    [[nodiscard]] bool isGridVisible() const;
    [[nodiscard]] bool isAxesVisible() const;
    [[nodiscard]] Projection projection() const;
    [[nodiscard]] const Camera& camera() const;
    // REQ-014-12: takes the pose and the projection of `pose`; the viewport
    // size stays that of the widget.
    void setCamera(const Camera& pose);

    // REQ-004-05: the mesh shown; nullptr for none. Clears the selection.
    void setScene(std::shared_ptr<const MeshScene> scene);
    [[nodiscard]] const std::shared_ptr<const MeshScene>& scene() const;
    [[nodiscard]] const DisplayOptions& displayOptions() const;
    [[nodiscard]] const Selection& selection() const;
    [[nodiscard]] const SelectionFilter& selectionFilter() const;

    // REQ-004-19, 33: turns a selection kind on or off; turning one off takes
    // its items out of the selection. Returns false (and changes nothing) when
    // asked to turn off the last kind that is on.
    bool setSelectionKindEnabled(fem::render::SelectionKind kind, bool enabled);

    // REQ-004-37: only the selection is shown.
    [[nodiscard]] bool isIsolated() const;

    // REQ-005-33: the drawing shown with the mesh; drawingChanged() after
    // every edit of it.
    void setDrawing(std::shared_ptr<const geom::Drawing> drawing);
    // REQ-010-22: the symbols of the model (none for nullptr), shown or not.
    void setSymbols(std::shared_ptr<const SymbolSet> symbols);
    void setSymbolsVisible(bool visible);
    [[nodiscard]] bool symbolsVisible() const;
    [[nodiscard]] const std::shared_ptr<const geom::Drawing>& drawing() const;
    void drawingChanged();
    // REQ-005-18: elastic line and ghosts of the running command.
    void setDrawingPreview(geom::Preview preview);
    [[nodiscard]] const geom::Preview& drawingPreview() const;
    void setSnapMarker(const std::optional<SnapMarker>& marker);
    void setPolarMarker(const std::optional<PolarMarker>& marker);
    void setDynamicInput(const std::optional<DynamicInputMarker>& marker);
    void setMouseMode(MouseMode mode);
    [[nodiscard]] MouseMode mouseMode() const;
    // REQ-017-14, 15: the ray of the click at `pixel` (the fence).
    [[nodiscard]] geom::Ray rayAt(fem::render::Vec2 pixel);
    // REQ-017-33: the hot grip, drawn in its own color; none when no grip
    // is being edited.
    void setHotGrip(const std::optional<geom::Vec3>& grip);
    // REQ-005-25
    [[nodiscard]] const std::vector<geom::EntityId>& drawingSelection() const;
    void setDrawingSelection(std::vector<geom::EntityId> ids);
    void clearDrawingSelection();
    [[nodiscard]] SelectionTarget selectionTarget() const;
    // REQ-005-27: while a command asks for objects, the gestures select
    // drawing entities whatever the target.
    void setCommandSelection(bool on);

    // REQ-012-01, 02: the result shown (nullptr: none) and its values (two
    // per segment, render::segmentValues); drawn in place of the mesh while
    // resultsShown().
    void setResultScene(std::shared_ptr<const ResultScene> scene,
                        std::shared_ptr<const std::vector<float>> values);
    // REQ-012-13: the values of another quantity; the geometry stays.
    void setResultValues(std::shared_ptr<const std::vector<float>> values);
    // REQ-012-06 to 15: uniforms only (REQ-012-08); starts the clock of the
    // animation when it starts playing.
    void setResultDisplay(const ResultDisplay& display);
    [[nodiscard]] const ResultDisplay& resultDisplay() const;
    void setResultsShown(bool shown);
    [[nodiscard]] bool resultsShown() const;
    [[nodiscard]] const std::shared_ptr<const ResultScene>& resultScene() const;
    // REQ-012-15: the factor of the last frame drawn.
    [[nodiscard]] double animatedScale() const;
    // REQ-012-02, 11, 14, 16, 17, 18: the texts drawn over the result.
    void setResultAnnotations(fem::render::ResultAnnotations annotations);

    // REQ-013-01, 04: the force diagram over the result shown (nullptr:
    // none); drawn while the result is.
    void setDiagramScene(std::shared_ptr<const DiagramScene> scene);
    [[nodiscard]] const std::shared_ptr<const DiagramScene>& diagramScene() const;
    // REQ-013-04, 05: a uniform and the labels; sends nothing to the GPU.
    void setDiagramDisplay(const DiagramDisplay& display);
    [[nodiscard]] const DiagramDisplay& diagramDisplay() const;
    // REQ-013-07, 09: the extruded sections, of the model or of the result
    // shown (nullptr: none), and their values per vertex (nullptr: plain).
    // While the result is shown they move with it and take its colors.
    void setSectionScene(std::shared_ptr<const SectionScene> scene,
                         std::shared_ptr<const std::vector<float>> values);
    [[nodiscard]] const std::shared_ptr<const SectionScene>& sectionScene() const;
    // REQ-013-09: the values of another quantity; the geometry stays.
    void setSectionValues(std::shared_ptr<const std::vector<float>> values);
    // REQ-013-07: hidden, the buffers stay on the GPU.
    void setSectionsShown(bool shown);
    [[nodiscard]] bool sectionsShown() const;

    // REQ-024-17, 20: the 2D elements of the result shown (nullptr: none) and
    // their values per corner (render::planeValues); drawn with the result
    // while resultsShown(), with its deformed shape and colors.
    void setPlaneScene(std::shared_ptr<const PlaneScene> scene,
                       std::shared_ptr<const std::vector<float>> values);
    [[nodiscard]] const std::shared_ptr<const PlaneScene>& planeScene() const;
    // REQ-024-17, 18: the values of another quantity or averaging.
    void setPlaneValues(std::shared_ptr<const std::vector<float>> values);
    // REQ-024-19: the 2D element under `pixel` on the shape drawn.
    [[nodiscard]] std::optional<PlanePick> pickPlaneAt(fem::render::Vec2 pixel) const;
    // REQ-024-10: the region edges to highlight (chosen as targets), each a
    // polyline in model coordinates; empty: none.
    void setRegionEdgeHighlight(std::vector<std::vector<Eigen::Vector3d>> polylines);
    [[nodiscard]] int regionEdgeHighlightCount() const; // how many are shown
    // REQ-024-10 (design §5.4): while on, a left click picks the region edge
    // under the cursor (pickRegionEdge on the drawing shown) and emits
    // regionEdgeClicked instead of selecting. REQ-035-06: with `surfaces`
    // also the edges of surfaces (pickEdge), with surfaceEdgeClicked.
    void setRegionEdgePickMode(bool on, bool surfaces = true);
    [[nodiscard]] bool regionEdgePickMode() const;

    // REQ-025-22, 23: the outer faces of the 3D elements of the result shown
    // (nullptr: none) with their values (render::solidValues), drawn like
    // the plane scene; the cut section with its values (render::cutValues);
    // the clip plane removing the positive side of the surface (none: off).
    void setSolidScene(std::shared_ptr<const SolidScene> scene,
                       std::shared_ptr<const std::vector<float>> values);
    [[nodiscard]] const std::shared_ptr<const SolidScene>& solidScene() const;
    void setSolidValues(std::shared_ptr<const std::vector<float>> values);
    void setCutScene(std::shared_ptr<const CutScene> scene,
                     std::shared_ptr<const std::vector<float>> values);
    void setCutValues(std::shared_ptr<const std::vector<float>> values);
    void setClipPlane(std::optional<CutPlane> plane);
    [[nodiscard]] std::optional<CutPlane> clipPlane() const;
    // REQ-025-24: the 3D element under `pixel` (the section first, then the
    // surface left by the clip).
    [[nodiscard]] std::optional<SolidPick> pickSolidAt(fem::render::Vec2 pixel) const;
    // REQ-025-09: the faces to highlight, three points per triangle.
    void setFaceHighlight(std::vector<Eigen::Vector3d> triangles);
    [[nodiscard]] int faceHighlightTriangles() const; // how many are shown
    // REQ-025-09: while on, a left click picks the outer face of a 3D
    // element of the mesh shown (pickFace) and emits faceClicked instead of
    // selecting. REQ-026-21: or the face of a solid of the drawing
    // (pickSolidFace), and emits solidFaceClicked: the nearest of the two,
    // the mesh on a tie.
    void setFacePickMode(bool on);
    [[nodiscard]] bool facePickMode() const;

    // REQ-023-09, 10: the quality of the mesh shown, by element index of its
    // mesh (nothing: plain colors). Only the colors are sent again. setScene
    // clears it.
    void setQualityDisplay(std::optional<fem::render::QualityDisplay> display);
    [[nodiscard]] const std::optional<fem::render::QualityDisplay>& qualityDisplay() const;
    // REQ-023-11: the legend of the quality, drawn while the color mode is
    // ByQuality, a mesh is shown and no result is. Its `min` is the worst value
    // (bottom, red) and its `max` the best (top, blue); min > max is allowed
    // (a metric where lower is worse). `mark` is the limit. setScene keeps it.
    void setQualityLegend(std::optional<fem::render::ResultLegend> legend);
    // REQ-023-14: frames a box (Camera::fit).
    void fitBounds(const fem::render::Aabb& bounds);

public slots:
    void setGridVisible(bool visible);
    void setAxesVisible(bool visible);
    void setStandardView(fem::render::StandardView view);
    void setProjection(fem::render::Projection projection);
    // Frames the whole scene; with nothing to show, the default grid region.
    void fitAll();

    void setDisplayMode(fem::render::DisplayMode mode);
    void setColorMode(fem::render::ColorMode mode);
    void setDimensionVisible(int dimension, bool visible);
    // REQ-004-34
    void setNodesShown(bool shown);
    // REQ-004-37, 39: shows only the selection; refused (and reported by
    // isolationChanged) while the selection is empty.
    void setIsolated(bool isolated);
    void clearSelection();
    // Feature 010 (REQ-010-19): the selection set from outside, as the
    // targets of a model item; replaces the current one.
    void setSelection(const fem::render::SelectionItems& items);
    // REQ-005-26
    void setSelectionTarget(fem::render::SelectionTarget target);

signals:
    void frameRendered();
    void backendChanged(const QString& name);
    // Emitted once, when no graphics backend could be initialized.
    void backendUnavailable(const QString& reason);
    // REQ-004-27: the counts are read from selection().
    void selectionChanged();
    // First frame rendered with the current scene.
    void sceneShown();
    // REQ-004-39: the selection-only display was turned on or off.
    void isolationChanged(bool isolated);
    // REQ-005-14, 24: the cursor moved (every move, in logical pixels).
    void cursorMoved(fem::render::Vec2 pixel);
    // REQ-005-14: left click in PickPoint mode.
    void pointRequested(fem::render::Vec2 pixel);
    void drawingSelectionChanged();
    // REQ-005-07: right button released without dragging.
    void rightClicked(fem::render::Vec2 pixel);
    // REQ-017-14 to 22: a left click on an entity in PickEntity mode. The
    // entity is a geom::EntityId as quint64: the moc cannot stream an enum
    // whose underlying type is unsigned long (Linux).
    void entityPicked(quint64 entity, const fem::geom::Ray& ray);
    // REQ-017-33: a left click, in Select mode with no command asking for
    // objects, on a grip of an editable selected entity: its point.
    void gripClicked(const fem::geom::Vec3& grip);
    // REQ-012-18: a click on the result shown, and a click off it.
    void resultPicked(const fem::render::ResultPick& pick);
    void resultPickMissed();
    // REQ-024-10: a click on a region edge in the region edge pick mode;
    // `additive` with Shift or Ctrl.
    void regionEdgeClicked(fem::render::RegionEdgePick edge, bool additive);
    // REQ-035-06: the same on an edge of a surface (see entityPicked).
    void surfaceEdgeClicked(quint64 surface, int edge, bool additive);
    // REQ-025-09: a click on a face in the face pick mode; `additive` with
    // Shift or Ctrl.
    void faceClicked(fem::core::FaceRef face, bool additive);
    // REQ-026-21: the same on face `face` (geom::solidMesh numbers them) of a
    // solid of the drawing, a geom::EntityId as quint64 (see entityPicked).
    void solidFaceClicked(quint64 solid, int face, bool additive);

protected:
    void initialize(QRhiCommandBuffer* commandBuffer) override;
    void render(QRhiCommandBuffer* commandBuffer) override;
    void releaseResources() override;

    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;

private:
    void handleRenderFailed();
    void tryNextBackend(const QString& failure);
    void finishPick(const QPointF& releasePosition, bool remove);
    // REQ-025-09, REQ-026-21: the click of the face pick mode.
    void pickFaceAt(const Vec2& pixel, bool additive);
    void selectionEdited();
    void rebuildIsolation();
    void finishIsolatedPick(const QPointF& releasePosition, bool remove);
    void finishDrawingPick(const QPointF& releasePosition, bool remove);
    void drawingSelectionEdited();
    // REQ-012-18: a click in the result display; false when it is not shown.
    bool finishResultPick(const QPointF& releasePosition, bool remove);

    class Impl;
    std::unique_ptr<Impl> m_impl;
};

} // namespace fem::render
