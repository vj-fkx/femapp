#include "result_overlay.hpp"
#include "scene_renderer.hpp"
#include "selection_overlay.hpp"
#include "solid_util.hpp"

#include <fem/render/backend.hpp>
#include <fem/render/drawing_picker.hpp>
#include <fem/render/face_pick.hpp>
#include <fem/render/mesh_picker.hpp>
#include <fem/render/solid_face_pick.hpp>
#include <fem/render/viewport.hpp>

#include <QElapsedTimer>
#include <QGuiApplication>
#include <QLocale>
#include <QLoggingCategory>
#include <QMouseEvent>
#include <QPalette>
#include <QPointF>
#include <QWheelEvent>
#include <QWindow>

#include <rhi/qrhi.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace fem::render {

namespace {

Q_LOGGING_CATEGORY(lcRender, "fem.render")

constexpr int kSampleCount = 4;
constexpr double kWheelDegreesPerStep = 15.0;
constexpr double kWheelUnitsPerDegree = 8.0;
// A left-button press that moves less than this is a click (design §5.3).
constexpr double kDragThresholdPx = 4.0;
constexpr double kPickTolerancePx = 5.0;
constexpr std::array<float, 4> kFaceHighlightColor = {1.0F, 0.55F, 0.0F, 1.0F}; // REQ-025-09
// REQ-026-21: two faces closer than this, relative to the distance, are at
// the same place.
constexpr double kFaceTie = 1e-6;

QRhiWidget::Api toApi(Backend backend)
{
    switch (backend) {
    case Backend::Direct3D11:
        return QRhiWidget::Api::Direct3D11;
    case Backend::Direct3D12:
        return QRhiWidget::Api::Direct3D12;
    case Backend::Metal:
        return QRhiWidget::Api::Metal;
    case Backend::Vulkan:
        return QRhiWidget::Api::Vulkan;
    case Backend::OpenGL:
        return QRhiWidget::Api::OpenGL;
    case Backend::Null:
        return QRhiWidget::Api::Null;
    }
    return QRhiWidget::Api::Null;
}

QString toQString(std::string_view text)
{
    return QString::fromUtf8(text.data(), static_cast<qsizetype>(text.size()));
}

Vec2 toVec2(const QPointF& point)
{
    return {point.x(), point.y()};
}

// How far along the ray of `pixel` the first of `triangles` (three points
// each) in view is; infinity when it hits none.
double nearestHit(const Camera& camera, const Vec2& pixel,
                  std::span<const Eigen::Vector3d> triangles)
{
    const Ray ray = camera.rayThrough(pixel);
    double nearest = std::numeric_limits<double>::infinity();
    for (std::size_t k = 0; k + 2 < triangles.size(); k += 3) {
        const auto hit = detail::rayTriangle(ray.origin, ray.direction, triangles[k],
                                             triangles[k + 1], triangles[k + 2]);
        if (hit && detail::inView(camera, hit->s)) {
            nearest = std::min(nearest, hit->s);
        }
    }
    return nearest;
}

enum class DragMode : std::uint8_t { None, Pan, Orbit };

} // namespace

class Viewport::Impl
{
public:
    Camera camera;
    SceneRenderer renderer;

    BackendPlan plan;
    std::size_t attempt = 0;
    bool available = true;
    QString unavailableReason;
    QString backendName;

    QRhi* rhi = nullptr;
    bool initialFitDone = false;
    bool showGrid = false; // REQ-002-26: off by default; the axis lines stay
    bool showAxes = true;
    quint64 frameCount = 0;

    DragMode dragMode = DragMode::None;
    QPointF lastMousePosition;
    std::optional<Vec3> orbitPivot; // REQ-002-13

    // Mesh and selection.
    std::shared_ptr<const MeshScene> scene;
    std::unique_ptr<MeshPicker> picker;
    DisplayOptions display;
    Selection selection;
    std::uint64_t sceneVersion = 0;
    std::uint64_t colorVersion = 0;
    std::uint64_t nodeVersion = 0;
    SelectionFilter filter;
    std::uint64_t shownSceneVersion = 0;

    // Left button: click or rectangle.
    bool leftPressed = false;
    bool rectangle = false;
    bool isolated = false;
    bool commandSelection = false; // REQ-005-27: a command asks for objects
    bool symbolsVisible = true;    // REQ-010-22
    bool resultsShown = false;     // REQ-012-01
    SelectionTarget selectionTarget = SelectionTarget::Drawing;
    MouseMode mouseMode = MouseMode::Select;
    QPointF pressPosition;
    SelectionOverlay* overlay = nullptr;
    ResultOverlay* resultOverlay = nullptr; // Feature 012

    // REQ-004-37: only the selection shown, as a part of its own (on while
    // `isolated`).
    std::shared_ptr<const MeshScene> isolatedScene;
    std::unique_ptr<MeshPicker> isolatedPicker;

    // REQ-005: the drawing, its selection and the drafting interaction.
    std::shared_ptr<const geom::Drawing> drawing;
    std::vector<geom::EntityId> drawingSelection;
    std::uint64_t drawingSelectionVersion = 0;
    std::shared_ptr<const SymbolSet> symbols;
    std::uint64_t symbolsVersion = 0;
    geom::Preview preview;
    std::uint64_t previewVersion = 0;
    std::optional<geom::Vec3> hotGrip; // REQ-017-33

    // Feature 012: the result, its values and how it is drawn.
    std::shared_ptr<const ResultScene> resultScene;
    std::shared_ptr<const std::vector<float>> resultValues;
    std::uint64_t resultSceneVersion = 0;
    std::uint64_t resultValueVersion = 0;
    ResultDisplay resultDisplay;
    QElapsedTimer animationClock; // REQ-012-15
    double frameScale = 1.0;      // the factor of the last frame

    // Feature 013: the force diagram and the extruded sections.
    std::shared_ptr<const DiagramScene> diagramScene;
    std::uint64_t diagramVersion = 0;
    DiagramDisplay diagramDisplay;
    std::shared_ptr<const SectionScene> sectionScene;
    std::shared_ptr<const std::vector<float>> sectionValues;
    std::uint64_t sectionVersion = 0;
    std::uint64_t sectionValueVersion = 0;
    // Feature 024 (T10 wires them to the renderer).
    std::shared_ptr<const PlaneScene> planeScene;
    std::shared_ptr<const std::vector<float>> planeValues;
    std::uint64_t planeValueVersion = 0;
    std::vector<std::vector<Eigen::Vector3d>> regionEdgeHighlight;
    std::uint64_t regionEdgeHighlightVersion = 0;
    // Feature 025 (T10).
    std::shared_ptr<const SolidScene> solidScene;
    std::shared_ptr<const std::vector<float>> solidValues;
    std::uint64_t solidSceneVersion = 0;
    std::uint64_t solidValueVersion = 0;
    std::shared_ptr<const CutScene> cutScene;
    std::shared_ptr<const std::vector<float>> cutValues;
    std::uint64_t cutSceneVersion = 0;
    std::uint64_t cutValueVersion = 0;
    std::optional<CutPlane> clipPlane;
    // REQ-025-09: the chosen faces as a flat scene (none: no highlight).
    std::shared_ptr<const PlaneScene> faceHighlight;
    std::uint64_t faceHighlightVersion = 0;
    bool regionEdgePickMode = false; // REQ-024-10 (T11)
    bool surfaceEdgesToo = true;     // REQ-035-06
    bool facePickMode = false;       // REQ-025-09 (T10)
    bool sectionsShown = false;

    // Feature 023: the quality colors and the legend of the mesh.
    std::optional<QualityDisplay> quality;
    std::optional<ResultLegend> qualityLegend;

    // REQ-011-15: the selection shows on the result when it is on the mesh
    // shown.
    [[nodiscard]] bool resultOnMesh() const
    {
        return resultScene && scene && resultScene->mesh() == scene->sharedMesh();
    }
    [[nodiscard]] bool drawsResult() const { return resultsShown && resultScene != nullptr; }
    // REQ-023-11: the legend of the quality instead of the result's.
    [[nodiscard]] bool drawsQualityLegend() const
    {
        return !drawsResult() && scene != nullptr && qualityLegend.has_value() &&
               display.color == ColorMode::ByQuality;
    }

    // REQ-013-01, 04: the diagram goes with the result shown.
    [[nodiscard]] DiagramFrame diagramFrame() const
    {
        return {.scene = drawsResult() ? diagramScene.get() : nullptr,
                .version = diagramVersion,
                .display = diagramDisplay};
    }
    // REQ-013-07, 09: the sections move with the result shown and take its
    // colors; without it, the model, plain.
    [[nodiscard]] SectionFrame sectionFrame() const
    {
        const bool result = drawsResult();
        return {.scene = sectionScene.get(),
                .version = sectionVersion,
                .values = result ? sectionValues.get() : nullptr,
                .valueVersion = sectionValueVersion,
                .display = resultDisplay,
                .scale = result && resultDisplay.deformed ? frameScale : 0.0,
                .shown = sectionsShown};
    }

    // Where the left button gestures go.
    [[nodiscard]] bool selectsDrawing() const
    {
        return commandSelection || selectionTarget == SelectionTarget::Drawing;
    }

    // The picker of what is drawn.
    [[nodiscard]] const MeshPicker* shownPicker() const
    {
        return isolated ? isolatedPicker.get() : picker.get();
    }
};

Viewport::Viewport(QWidget* parent)
    : QRhiWidget(parent)
    , m_impl(std::make_unique<Impl>())
{
    const QByteArray overrideName = qgetenv("FEM_RHI_BACKEND");
    m_impl->plan = planBackends(currentPlatform(), overrideName.toStdString());
    if (!m_impl->plan.warning.empty()) {
        qCWarning(lcRender, "%s", m_impl->plan.warning.c_str());
    }

    if (m_impl->plan.attempts.empty()) {
        m_impl->available = false;
        m_impl->unavailableReason = tr("No graphics backend is available.");
    } else {
        // Chosen before the widget is shown: switching the API later forces
        // the window to be re-created.
        setApi(toApi(m_impl->plan.attempts.front()));
    }
    setSampleCount(kSampleCount);
    // Until the GPU has produced the first frame the widget shows its
    // background: make it the color of the 3D view instead of the light
    // system color, which flashed at startup.
    QPalette palette = this->palette();
    palette.setColor(QPalette::Window, kViewportBackground);
    setPalette(palette);
    setAutoFillBackground(true);
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by its Qt parent.
    m_impl->overlay = new SelectionOverlay(this);
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by its Qt parent.
    m_impl->resultOverlay = new ResultOverlay(this);
    // REQ-005-24: the cursor position is followed for the status bar and the
    // drafting commands, also without a button pressed.
    setMouseTracking(true);

    connect(this, &QRhiWidget::renderFailed, this, &Viewport::handleRenderFailed);
}

Viewport::~Viewport() = default;

bool Viewport::isAvailable() const
{
    return m_impl->available;
}

QString Viewport::unavailableReason() const
{
    return m_impl->unavailableReason;
}

QString Viewport::backendName() const
{
    return m_impl->backendName;
}

quint64 Viewport::frameCount() const
{
    return m_impl->frameCount;
}

bool Viewport::isGridVisible() const
{
    return m_impl->showGrid;
}

bool Viewport::isAxesVisible() const
{
    return m_impl->showAxes;
}

Projection Viewport::projection() const
{
    return m_impl->camera.projection();
}

const Camera& Viewport::camera() const
{
    return m_impl->camera;
}

void Viewport::setCamera(const Camera& pose)
{
    m_impl->camera = pose;
    m_impl->camera.setViewportSize(width(), height());
    update();
}

void Viewport::setGridVisible(bool visible)
{
    if (m_impl->showGrid != visible) {
        m_impl->showGrid = visible;
        update();
    }
}

void Viewport::setAxesVisible(bool visible)
{
    if (m_impl->showAxes != visible) {
        m_impl->showAxes = visible;
        update();
    }
}

void Viewport::setStandardView(StandardView view)
{
    m_impl->camera.setStandardView(view);
    update();
}

void Viewport::setProjection(Projection projection)
{
    if (m_impl->camera.projection() != projection) {
        m_impl->camera.setProjection(projection);
        update();
    }
}

void Viewport::fitAll()
{
    // REQ-004-17, REQ-005-34: the mesh and the drawing, else the default
    // grid region.
    m_impl->camera.setViewportSize(width(), height());
    std::optional<Aabb> box;
    const auto add = [&box](const Vec3& low, const Vec3& high) {
        box = box ? Aabb{.min = box->min.cwiseMin(low), .max = box->max.cwiseMax(high)}
                  : Aabb{.min = low, .max = high};
    };
    if (m_impl->scene && !m_impl->scene->bounds().isEmpty()) {
        add(m_impl->scene->bounds().min, m_impl->scene->bounds().max);
    }
    if (m_impl->drawing) {
        if (const auto drawn = m_impl->drawing->bounds()) {
            add(drawn->min, drawn->max);
        }
    }
    m_impl->camera.fit(box.value_or(defaultSceneBounds()));
    update();
}

void Viewport::setScene(std::shared_ptr<const MeshScene> scene)
{
    m_impl->scene = std::move(scene);
    m_impl->quality.reset(); // REQ-023-12: the quality of another mesh
    m_impl->isolated = false;
    m_impl->isolatedScene.reset();
    m_impl->isolatedPicker.reset();
    emit isolationChanged(false);
    ++m_impl->sceneVersion;
    ++m_impl->colorVersion;
    if (m_impl->scene) {
        m_impl->picker = std::make_unique<MeshPicker>(m_impl->scene);
        m_impl->selection.reset(m_impl->scene.get());
    } else {
        m_impl->picker.reset();
        m_impl->selection.reset(nullptr);
    }
    m_impl->initialFitDone = true;
    // REQ-004-36: a flat mesh without solids is seen straight on; any other
    // mesh opens in the isometric view, whatever the previous one was.
    if (m_impl->scene) {
        m_impl->camera.setStandardView(initialView(*m_impl->scene));
    }
    fitAll();
    emit selectionChanged();
}

const std::shared_ptr<const MeshScene>& Viewport::scene() const
{
    return m_impl->scene;
}

const DisplayOptions& Viewport::displayOptions() const
{
    return m_impl->display;
}

const Selection& Viewport::selection() const
{
    return m_impl->selection;
}

void Viewport::setDisplayMode(DisplayMode mode)
{
    if (m_impl->display.mode != mode) {
        m_impl->display.mode = mode;
        update();
    }
}

void Viewport::setColorMode(ColorMode mode)
{
    if (m_impl->display.color != mode) {
        m_impl->display.color = mode;
        ++m_impl->colorVersion;
        update();
    }
}

void Viewport::setDimensionVisible(int dimension, bool visible)
{
    if (dimension < 0 || dimension > 3 || m_impl->display.isVisible(dimension) == visible) {
        return;
    }
    m_impl->display.dimensionVisible.at(static_cast<std::size_t>(dimension)) = visible;
    // REQ-004-28: hidden elements leave the selection.
    if (!visible && m_impl->scene) {
        const int before = m_impl->selection.total();
        m_impl->selection.removeElementsOfDimension(*m_impl->scene, dimension);
        if (m_impl->selection.total() != before) {
            selectionEdited();
        }
    }
    ++m_impl->nodeVersion; // the nodes shown follow the visible dimensions
    update();
}

const SelectionFilter& Viewport::selectionFilter() const
{
    return m_impl->filter;
}

bool Viewport::setSelectionKindEnabled(SelectionKind kind, bool enabled)
{
    bool& slot = m_impl->filter.enabled.at(toIndex(kind));
    if (slot == enabled) {
        return true;
    }
    // REQ-004-19: at least one kind stays on.
    if (!enabled && m_impl->filter.enabledCount() == 1) {
        return false;
    }
    slot = enabled;
    // REQ-004-33: a kind turned off leaves the selection.
    if (!enabled && m_impl->selection.count(kind) > 0) {
        m_impl->selection.clear(kind);
        selectionEdited();
    }
    return true;
}

void Viewport::setNodesShown(bool shown)
{
    if (m_impl->display.showNodes != shown) {
        m_impl->display.showNodes = shown;
        ++m_impl->nodeVersion;
        update();
    }
}

void Viewport::clearSelection()
{
    if (m_impl->selection.total() > 0) {
        m_impl->selection.clear();
        selectionEdited();
    }
}

void Viewport::setSelection(const SelectionItems& items)
{
    m_impl->selection.clear();
    m_impl->selection.add(items);
    selectionEdited();
}

void Viewport::selectionEdited()
{
    ++m_impl->colorVersion;
    if (m_impl->isolated) {
        // REQ-004-39: without selected elements the whole mesh comes back.
        if (m_impl->selection.count(SelectionKind::Element) == 0) {
            setIsolated(false);
        } else {
            rebuildIsolation();
        }
    }
    update();
    emit selectionChanged();
}

bool Viewport::isIsolated() const
{
    return m_impl->isolated;
}

void Viewport::setIsolated(bool isolated)
{
    // REQ-004-39: only with selected elements.
    const bool on =
        isolated && m_impl->scene && m_impl->selection.count(SelectionKind::Element) > 0;
    if (on == m_impl->isolated) {
        if (on != isolated) {
            emit isolationChanged(on);
        }
        return;
    }
    m_impl->isolated = on;
    if (on) {
        rebuildIsolation();
    } else {
        m_impl->isolatedScene.reset();
        m_impl->isolatedPicker.reset();
        ++m_impl->sceneVersion;
        ++m_impl->colorVersion;
        ++m_impl->nodeVersion;
    }
    update();
    emit isolationChanged(on);
}

void Viewport::rebuildIsolation()
{
    // REQ-004-37: the selected elements as a part of their own.
    const core::Mesh& mesh = m_impl->scene->mesh();
    std::vector<bool> include(static_cast<std::size_t>(mesh.elementCount()), false);
    for (const int element : m_impl->selection.items(SelectionKind::Element)) {
        include[static_cast<std::size_t>(element)] = true;
    }
    m_impl->isolatedScene = buildMeshScene(m_impl->scene->sharedMesh(), &include);
    m_impl->isolatedPicker = std::make_unique<MeshPicker>(m_impl->isolatedScene);
    ++m_impl->sceneVersion;
    ++m_impl->colorVersion;
    ++m_impl->nodeVersion;
}

void Viewport::finishPick(const QPointF& releasePosition, bool remove)
{
    if (finishResultPick(releasePosition, remove)) {
        return;
    }
    if (m_impl->selectsDrawing()) {
        finishDrawingPick(releasePosition, remove);
        return;
    }
    if (!m_impl->picker) {
        return;
    }
    m_impl->camera.setViewportSize(width(), height());
    if (m_impl->isolated) {
        finishIsolatedPick(releasePosition, remove);
        return;
    }
    SelectionItems items;
    if (m_impl->rectangle) {
        const PickRect rect{.from = toVec2(m_impl->pressPosition), .to = toVec2(releasePosition)};
        items = m_impl->picker->pickRect(m_impl->camera, rect, m_impl->filter, m_impl->display);
    } else if (const auto item =
                   m_impl->picker->pick(m_impl->camera, toVec2(releasePosition), m_impl->filter,
                                        m_impl->display, kPickTolerancePx)) {
        items[item->kind].push_back(item->index);
    } else if (!remove) {
        // REQ-004-25: a plain click off the mesh clears the selection.
        clearSelection();
        return;
    }
    if (items.empty()) {
        return;
    }
    if (remove) {
        m_impl->selection.remove(items);
    } else {
        m_impl->selection.add(items);
    }
    selectionEdited();
}

void Viewport::finishIsolatedPick(const QPointF& releasePosition, bool remove)
{
    // REQ-004-38: only removing, with Shift.
    if (!remove || !m_impl->isolatedPicker) {
        return;
    }
    SelectionItems items;
    if (m_impl->rectangle) {
        // Removing an item that is not selected changes nothing, so the whole
        // mesh can be searched.
        const PickRect rect{.from = toVec2(m_impl->pressPosition), .to = toVec2(releasePosition)};
        items = m_impl->picker->pickRect(m_impl->camera, rect, m_impl->filter, m_impl->display);
    } else {
        // A click on the part shown: its elements and nodes.
        SelectionFilter filter = m_impl->filter;
        filter.enabled.at(toIndex(SelectionKind::Face)) = false;
        filter.enabled.at(toIndex(SelectionKind::Edge)) = false;
        if (const auto item =
                m_impl->isolatedPicker->pick(m_impl->camera, toVec2(releasePosition), filter,
                                             m_impl->display, kPickTolerancePx)) {
            items[item->kind].push_back(item->index);
        }
    }
    if (items.empty()) {
        return;
    }
    m_impl->selection.remove(items);
    selectionEdited();
}

void Viewport::handleRenderFailed()
{
    if (!m_impl->available) {
        return;
    }

    // "Surface type 0" (raster) here means the top-level window was never
    // switched to GPU composition; see the note in MainWindow's constructor.
    const QWindow* topLevel = window()->windowHandle();
    qCWarning(lcRender,
              "no QRhi for the viewport (platform %s, window surface type %d, exposed %d)",
              qUtf8Printable(QGuiApplication::platformName()),
              topLevel != nullptr ? static_cast<int>(topLevel->surfaceType()) : -1,
              static_cast<int>(topLevel != nullptr && topLevel->isExposed()));
    tryNextBackend(tr("The graphics backend could not be initialized."));
}

void Viewport::tryNextBackend(const QString& failure)
{
    if (!m_impl->available) {
        return;
    }

    const std::vector<Backend>& attempts = m_impl->plan.attempts;
    if (m_impl->attempt < attempts.size()) {
        qCWarning(lcRender, "%s backend failed: %s",
                  std::string(backendDisplayName(attempts.at(m_impl->attempt))).c_str(),
                  qUtf8Printable(failure));
    }

    ++m_impl->attempt;
    if (m_impl->attempt < attempts.size()) {
        m_impl->renderer.release();
        m_impl->rhi = nullptr;
        setApi(toApi(attempts.at(m_impl->attempt)));
        update();
        return;
    }

    m_impl->available = false;
    m_impl->unavailableReason = failure;
    m_impl->backendName.clear();
    emit backendUnavailable(failure);
}

void Viewport::initialize(QRhiCommandBuffer* /*commandBuffer*/)
{
    if (!m_impl->available || m_impl->rhi == rhi()) {
        return;
    }

    // First call, or the QRhi was re-created (e.g. the widget moved to
    // another top-level window).
    m_impl->rhi = rhi();
    if (!m_impl->renderer.initialize(rhi(), renderTarget()->renderPassDescriptor(),
                                     renderTarget()->sampleCount())) {
        const QString failure = m_impl->renderer.errorString();
        m_impl->rhi = nullptr;
        tryNextBackend(failure);
        return;
    }

    m_impl->backendName = toQString(backendDisplayName(m_impl->plan.attempts.at(m_impl->attempt)));
    emit backendChanged(m_impl->backendName);
}

void Viewport::render(QRhiCommandBuffer* commandBuffer)
{
    if (!m_impl->available || !m_impl->renderer.isInitialized()) {
        return;
    }

    // The camera works in logical pixels, the unit of the mouse events.
    m_impl->camera.setViewportSize(width(), height());
    if (!m_impl->initialFitDone) {
        m_impl->camera.fit(defaultSceneBounds());
        m_impl->initialFitDone = true;
    }

    MeshFrame mesh;
    mesh.scene = m_impl->isolated ? m_impl->isolatedScene.get() : m_impl->scene.get();
    mesh.indexScene = m_impl->scene.get();
    mesh.isolated = m_impl->isolated;
    mesh.sceneVersion = m_impl->sceneVersion;
    mesh.colorVersion = m_impl->colorVersion;
    mesh.nodeVersion = m_impl->nodeVersion;
    mesh.display = m_impl->display;
    if (m_impl->isolated) {
        // REQ-004-37: the isolated part always shows its edges and nodes.
        mesh.display.showNodes = true;
        if (mesh.display.mode == DisplayMode::Shaded) {
            mesh.display.mode = DisplayMode::ShadedWithEdges;
        }
    }
    mesh.selection = &m_impl->selection;
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked in the same line.
    mesh.quality = m_impl->quality ? &*m_impl->quality : nullptr; // REQ-023-09, 10
    // REQ-012-15: the factor of this frame.
    const bool animating = m_impl->drawsResult() && m_impl->resultDisplay.playing &&
                           m_impl->resultDisplay.animation != Animation::Off;
    if (animating && !m_impl->animationClock.isValid()) {
        m_impl->animationClock.start();
    }
    m_impl->frameScale = fem::render::animatedScale(
        m_impl->resultDisplay,
        animating ? static_cast<double>(m_impl->animationClock.elapsed()) / 1000.0 : 0.0);
    const FrameParams params{.camera = &m_impl->camera,
                             .pixelSize = renderTarget()->pixelSize(),
                             .devicePixelRatio = devicePixelRatioF(),
                             .showGrid = m_impl->showGrid,
                             .showAxes = m_impl->showAxes,
                             .mesh = mesh,
                             .drawing = {.drawing = m_impl->drawing.get(),
                                         .selectionVersion = m_impl->drawingSelectionVersion,
                                         .selection = &m_impl->drawingSelection,
                                         .preview = &m_impl->preview,
                                         .previewVersion = m_impl->previewVersion,
                                         .hotGrip = m_impl->hotGrip},
                             .symbols = {.symbols = m_impl->symbols.get(),
                                         .version = m_impl->symbolsVersion,
                                         .visible = m_impl->symbolsVisible},
                             .results = {.scene = m_impl->resultScene.get(),
                                         .sceneVersion = m_impl->resultSceneVersion,
                                         .values = m_impl->resultValues.get(),
                                         .valueVersion = m_impl->resultValueVersion,
                                         .selection = &m_impl->selection,
                                         .selectionVersion = m_impl->colorVersion,
                                         .highlight = m_impl->resultOnMesh(),
                                         .display = m_impl->resultDisplay,
                                         .scale = m_impl->frameScale},
                             .resultsShown = m_impl->resultsShown,
                             .diagram = m_impl->diagramFrame(),
                             .sections = m_impl->sectionFrame(),
                             .plane = {.scene = m_impl->planeScene.get(),
                                       .shown = m_impl->resultsShown,
                                       .values = m_impl->planeValues.get(),
                                       .valueVersion = m_impl->planeValueVersion,
                                       .display = m_impl->resultDisplay,
                                       .scale = m_impl->frameScale,
                                       .highlight = &m_impl->regionEdgeHighlight,
                                       .highlightVersion = m_impl->regionEdgeHighlightVersion},
                             .solid = {.scene = m_impl->solidScene && !m_impl->solidScene->empty()
                                                    ? &m_impl->solidScene->surface()
                                                    : nullptr,
                                       .sceneVersion = m_impl->solidSceneVersion,
                                       .shown = m_impl->resultsShown,
                                       .values = m_impl->solidValues.get(),
                                       .valueVersion = m_impl->solidValueVersion,
                                       .display = m_impl->resultDisplay,
                                       .scale = m_impl->frameScale,
                                       .clip = m_impl->clipPlane,
                                       .shaded = true},
                             .cut = {.scene = m_impl->cutScene && !m_impl->cutScene->empty()
                                                  ? &m_impl->cutScene->section()
                                                  : nullptr,
                                     .sceneVersion = m_impl->cutSceneVersion,
                                     .shown = m_impl->resultsShown,
                                     .values = m_impl->cutValues.get(),
                                     .valueVersion = m_impl->cutValueVersion,
                                     .display = m_impl->resultDisplay,
                                     .scale = m_impl->frameScale,
                                     .shaded = true},
                             .faces = {.scene = m_impl->faceHighlight.get(),
                                       .sceneVersion = m_impl->faceHighlightVersion,
                                       .display = {},
                                       .shaded = true,
                                       .overlay = true,
                                       .plainColor = kFaceHighlightColor}};
    if (!m_impl->renderer.render(commandBuffer, renderTarget(), params)) {
        tryNextBackend(m_impl->renderer.errorString());
        return;
    }

    ++m_impl->frameCount;
    // Feature 012: the texts of the result follow this frame.
    m_impl->resultOverlay->setFrame(m_impl->camera, m_impl->frameScale,
                                    m_impl->diagramDisplay.scale, m_impl->drawsResult(),
                                    m_impl->drawsQualityLegend());
    emit frameRendered();
    if (animating) {
        update(); // the next frame of the animation
    }
    if (m_impl->scene && m_impl->shownSceneVersion != m_impl->sceneVersion) {
        m_impl->shownSceneVersion = m_impl->sceneVersion;
        emit sceneShown();
    }
}

void Viewport::releaseResources()
{
    m_impl->renderer.release();
    m_impl->rhi = nullptr;
}

void Viewport::mousePressEvent(QMouseEvent* event)
{
    if (event->button() == Qt::LeftButton) {
        m_impl->leftPressed = true;
        m_impl->rectangle = false;
        m_impl->pressPosition = event->position();
        event->accept();
        return;
    }
    if (event->button() == Qt::RightButton) {
        event->accept();
        return;
    }
    if (event->button() != Qt::MiddleButton) {
        QRhiWidget::mousePressEvent(event);
        return;
    }
    m_impl->dragMode =
        event->modifiers().testFlag(Qt::ShiftModifier) ? DragMode::Orbit : DragMode::Pan;
    if (m_impl->dragMode == DragMode::Orbit) {
        // REQ-002-13: orbit around the centre of the mesh in view, else the
        // work plane point at the centre of the screen, else the target.
        m_impl->camera.setViewportSize(width(), height());
        m_impl->orbitPivot.reset();
        if (const MeshPicker* picker = m_impl->shownPicker()) {
            m_impl->orbitPivot = picker->visibleCenter(m_impl->camera, m_impl->display);
        }
        if (!m_impl->orbitPivot) {
            m_impl->orbitPivot = m_impl->camera.workPlanePoint(Vec2(0.5 * width(), 0.5 * height()));
        }
    }
    m_impl->lastMousePosition = event->position();
    event->accept();
}

void Viewport::mouseMoveEvent(QMouseEvent* event)
{
    emit cursorMoved(toVec2(event->position()));
    if (m_impl->leftPressed && m_impl->mouseMode != MouseMode::Select) {
        event->accept();
        return;
    }
    if (m_impl->leftPressed) {
        const QPointF delta = event->position() - m_impl->pressPosition;
        if (!m_impl->rectangle && std::hypot(delta.x(), delta.y()) > kDragThresholdPx) {
            m_impl->rectangle = true;
        }
        if (m_impl->rectangle) {
            // REQ-004-23: right to left is a crossing.
            const bool crossing = event->position().x() < m_impl->pressPosition.x();
            m_impl->overlay->showRect(
                QRect(m_impl->pressPosition.toPoint(), event->position().toPoint()), crossing);
        }
        event->accept();
        return;
    }
    if (m_impl->dragMode == DragMode::None) {
        QRhiWidget::mouseMoveEvent(event);
        return;
    }

    const QPointF position = event->position();
    const QPointF delta = position - m_impl->lastMousePosition;
    if (delta.isNull()) {
        return;
    }

    m_impl->camera.setViewportSize(width(), height());
    if (m_impl->dragMode == DragMode::Orbit) {
        if (const std::optional<Vec3> pivot = m_impl->orbitPivot) {
            m_impl->camera.orbitAbout(*pivot, delta.x(), delta.y());
        } else {
            m_impl->camera.orbit(delta.x(), delta.y());
        }
    } else {
        m_impl->camera.pan(toVec2(m_impl->lastMousePosition), toVec2(position));
    }
    m_impl->lastMousePosition = position;
    event->accept();
    update();
}

void Viewport::mouseReleaseEvent(QMouseEvent* event)
{
    // REQ-024-10 (T11): a click picks a region edge; a click on nothing is
    // ignored.
    if (event->button() == Qt::LeftButton && m_impl->leftPressed && m_impl->regionEdgePickMode) {
        m_impl->leftPressed = false;
        m_impl->rectangle = false;
        m_impl->overlay->hideRect();
        if (m_impl->drawing) {
            m_impl->camera.setViewportSize(width(), height());
            const Vec2 pixel = toVec2(event->position());
            std::optional<EdgePick> picked;
            if (m_impl->surfaceEdgesToo) {
                picked = pickEdge(*m_impl->drawing, m_impl->camera, pixel);
            } else if (const auto edge = pickRegionEdge(*m_impl->drawing, m_impl->camera, pixel)) {
                picked = *edge;
            }
            const bool additive = event->modifiers().testFlag(Qt::ShiftModifier) ||
                                  event->modifiers().testFlag(Qt::ControlModifier);
            if (picked && std::holds_alternative<RegionEdgePick>(*picked)) {
                emit regionEdgeClicked(std::get<RegionEdgePick>(*picked), additive);
            } else if (picked) {
                const auto& edge = std::get<SurfaceEdgePick>(*picked);
                emit surfaceEdgeClicked(static_cast<quint64>(edge.surface), edge.edge, additive);
            }
        }
        event->accept();
        return;
    }
    // REQ-025-09, REQ-026-21: a click picks the nearest of the outer faces of
    // the 3D elements of the mesh shown and of the faces of the solids of the
    // drawing; a click on nothing is ignored.
    if (event->button() == Qt::LeftButton && m_impl->leftPressed && m_impl->facePickMode) {
        m_impl->leftPressed = false;
        m_impl->rectangle = false;
        m_impl->overlay->hideRect();
        m_impl->camera.setViewportSize(width(), height());
        const bool additive = event->modifiers().testFlag(Qt::ShiftModifier) ||
                              event->modifiers().testFlag(Qt::ControlModifier);
        pickFaceAt(toVec2(event->position()), additive);
        event->accept();
        return;
    }
    if (event->button() == Qt::LeftButton && m_impl->leftPressed &&
        m_impl->mouseMode == MouseMode::PickPoint) {
        // REQ-005-14: a click gives a point to the running command.
        m_impl->leftPressed = false;
        m_impl->rectangle = false;
        emit pointRequested(toVec2(event->position()));
        event->accept();
        return;
    }
    if (event->button() == Qt::LeftButton && m_impl->leftPressed &&
        m_impl->mouseMode == MouseMode::PickEntity) {
        // REQ-017-14 to 22: the entity under the cursor and the ray of the
        // click go to the running command; a click on nothing is ignored.
        m_impl->leftPressed = false;
        m_impl->rectangle = false;
        if (m_impl->drawing) {
            m_impl->camera.setViewportSize(width(), height());
            const Vec2 pixel = toVec2(event->position());
            if (const auto id = DrawingPicker{}.pick(*m_impl->drawing, m_impl->camera, pixel,
                                                     kPickTolerancePx)) {
                emit entityPicked(static_cast<quint64>(*id), render::rayAt(m_impl->camera, pixel));
            }
        }
        event->accept();
        return;
    }
    if (event->button() == Qt::LeftButton && m_impl->leftPressed && !m_impl->rectangle &&
        !m_impl->commandSelection && m_impl->drawing && !m_impl->drawingSelection.empty()) {
        // REQ-017-33: a click on a grip of the selection starts its edit.
        m_impl->camera.setViewportSize(width(), height());
        if (const auto grip =
                DrawingPicker{}.gripAt(*m_impl->drawing, m_impl->drawingSelection, m_impl->camera,
                                       toVec2(event->position()), kPickTolerancePx)) {
            m_impl->leftPressed = false;
            emit gripClicked(*grip);
            event->accept();
            return;
        }
    }
    if (event->button() == Qt::LeftButton && m_impl->leftPressed) {
        m_impl->leftPressed = false;
        m_impl->overlay->hideRect();
        // REQ-004-24: Shift removes instead of adding.
        finishPick(event->position(), event->modifiers().testFlag(Qt::ShiftModifier));
        m_impl->rectangle = false;
        event->accept();
        return;
    }
    if (event->button() == Qt::RightButton) {
        emit rightClicked(toVec2(event->position()));
        event->accept();
        return;
    }
    if (event->button() == Qt::MiddleButton && m_impl->dragMode != DragMode::None) {
        m_impl->dragMode = DragMode::None;
        event->accept();
        return;
    }
    QRhiWidget::mouseReleaseEvent(event);
}

void Viewport::pickFaceAt(const Vec2& pixel, bool additive)
{
    const Camera& camera = m_impl->camera;
    const MeshScene* shown = m_impl->isolated && m_impl->isolatedScene ? m_impl->isolatedScene.get()
                                                                       : m_impl->scene.get();
    const std::optional<core::FaceRef> face =
        shown != nullptr ? pickFace(shown->mesh(), shown->surface(), camera, pixel) : std::nullopt;
    const std::optional<SolidFacePick> solid =
        m_impl->drawing ? pickSolidFace(*m_impl->drawing, camera, pixel) : std::nullopt;
    if (face && solid) {
        const std::array<core::FaceRef, 1> one{*face};
        const double ofMesh = nearestHit(camera, pixel, faceTriangles(shown->mesh(), one));
        // Of a solid or, REQ-035-04, of a surface.
        const geom::SolidShape* body = geom::bodyOf(m_impl->drawing->find(solid->solid)->shape);
        const double ofSolid =
            body != nullptr ? nearestHit(camera, pixel, solidFaceTriangles(*body, solid->face))
                            : std::numeric_limits<double>::infinity();
        // The mesh of the solid lies on it, but for the chords of its curves:
        // the mesh wins a tie.
        const double tie = kFaceTie * std::max(std::abs(ofMesh), camera.distance());
        if (ofSolid < ofMesh - tie) {
            emit solidFaceClicked(static_cast<quint64>(solid->solid), solid->face, additive);
            return;
        }
        emit faceClicked(*face, additive);
    } else if (face) {
        emit faceClicked(*face, additive);
    } else if (solid) {
        emit solidFaceClicked(static_cast<quint64>(solid->solid), solid->face, additive);
    }
}

void Viewport::wheelEvent(QWheelEvent* event)
{
    // angleDelta() is in eighths of a degree; one mouse wheel notch is 15 degrees.
    const double steps = event->angleDelta().y() / (kWheelUnitsPerDegree * kWheelDegreesPerStep);
    if (steps == 0.0) {
        QRhiWidget::wheelEvent(event);
        return;
    }

    m_impl->camera.setViewportSize(width(), height());
    // REQ-002-14: anchored on the mesh under the cursor when there is one, so
    // that zooming in never goes through it.
    const Vec2 cursor = toVec2(event->position());
    std::optional<Vec3> anchor;
    if (const MeshPicker* picker = m_impl->shownPicker()) {
        anchor = picker->surfacePoint(m_impl->camera, cursor, m_impl->display);
    }
    m_impl->camera.zoomAt(cursor, steps, anchor);
    m_impl->overlay->hideSnap();
    m_impl->overlay->hidePolar();
    event->accept();
    update();
    emit cursorMoved(cursor);
}

void Viewport::setDrawing(std::shared_ptr<const geom::Drawing> drawing)
{
    m_impl->drawing = std::move(drawing);
    m_impl->drawingSelection.clear();
    ++m_impl->drawingSelectionVersion;
    update();
}

void Viewport::setSymbols(std::shared_ptr<const SymbolSet> symbols)
{
    m_impl->symbols = std::move(symbols);
    ++m_impl->symbolsVersion;
    update();
}

void Viewport::setSymbolsVisible(bool visible)
{
    m_impl->symbolsVisible = visible;
    update();
}

bool Viewport::symbolsVisible() const
{
    return m_impl->symbolsVisible;
}

const std::shared_ptr<const geom::Drawing>& Viewport::drawing() const
{
    return m_impl->drawing;
}

void Viewport::drawingChanged()
{
    // Entities that are gone leave the selection.
    if (m_impl->drawing) {
        const auto gone =
            std::ranges::remove_if(m_impl->drawingSelection, [this](geom::EntityId id) {
                return m_impl->drawing->find(id) == nullptr;
            });
        if (!gone.empty()) {
            m_impl->drawingSelection.erase(gone.begin(), gone.end());
            emit drawingSelectionChanged();
        }
    }
    ++m_impl->drawingSelectionVersion;
    update();
}

void Viewport::setDrawingPreview(geom::Preview preview)
{
    m_impl->preview = std::move(preview);
    ++m_impl->previewVersion;
    update();
}

const geom::Preview& Viewport::drawingPreview() const
{
    return m_impl->preview;
}

void Viewport::setPolarMarker(const std::optional<PolarMarker>& marker)
{
    if (!marker) {
        m_impl->overlay->hidePolar();
        return;
    }
    const Mat4 clipOf = m_impl->camera.projectionMatrix() * m_impl->camera.viewMatrix();
    const auto pixelOf = [&](const Vec3& p) -> std::optional<QPointF> {
        const Eigen::Vector4d clip = clipOf * p.homogeneous();
        if (!(clip.w() > 0.0)) {
            return std::nullopt;
        }
        return QPointF((clip.x() / clip.w() + 1.0) * 0.5 * width(),
                       (1.0 - clip.y() / clip.w()) * 0.5 * height());
    };
    const auto from = pixelOf(marker->from);
    const auto to = pixelOf(marker->to);
    if (!from || !to) {
        m_impl->overlay->hidePolar();
        return;
    }
    // REQ-016-18: "Polar: <distance> < <angle>°".
    const QLocale locale;
    m_impl->overlay->showPolar(*from, *to,
                               tr("Polar: %1 < %2°")
                                   .arg(locale.toString(marker->distance, 'g', 6),
                                        locale.toString(marker->angleDeg, 'g', 6)));
}

void Viewport::setDynamicInput(const std::optional<DynamicInputMarker>& marker)
{
    if (!marker) {
        m_impl->overlay->hideDynamic();
        return;
    }
    const Mat4 clipOf = m_impl->camera.projectionMatrix() * m_impl->camera.viewMatrix();
    const Eigen::Vector4d clip = clipOf * marker->at.homogeneous();
    if (!(clip.w() > 0.0)) {
        m_impl->overlay->hideDynamic();
        return;
    }
    const QPointF pixel((clip.x() / clip.w() + 1.0) * 0.5 * width(),
                        (1.0 - clip.y() / clip.w()) * 0.5 * height());
    m_impl->overlay->showDynamic(pixel, marker->prompt, marker->boxes);
}

void Viewport::setSnapMarker(const std::optional<SnapMarker>& marker)
{
    if (!marker) {
        m_impl->overlay->hideSnap();
        return;
    }
    // REQ-005-20: drawn in pixels over the 3D view.
    const Eigen::Vector4d clip = m_impl->camera.projectionMatrix() * m_impl->camera.viewMatrix() *
                                 marker->point.homogeneous();
    if (!(clip.w() > 0.0)) {
        m_impl->overlay->hideSnap();
        return;
    }
    const QPointF pixel((clip.x() / clip.w() + 1.0) * 0.5 * width(),
                        (1.0 - clip.y() / clip.w()) * 0.5 * height());
    QString label;
    switch (marker->mode) {
    case geom::SnapMode::Endpoint:
        label = tr("Endpoint");
        break;
    case geom::SnapMode::Midpoint:
        label = tr("Midpoint");
        break;
    case geom::SnapMode::Intersection:
        label = tr("Intersection");
        break;
    case geom::SnapMode::Center:
        label = tr("Center");
        break;
    case geom::SnapMode::Perpendicular:
        label = tr("Perpendicular");
        break;
    case geom::SnapMode::Tangent:
        label = tr("Tangent");
        break;
    case geom::SnapMode::Nearest:
        label = tr("Nearest");
        break;
    }
    m_impl->overlay->showSnap(pixel, marker->mode, label);
}

geom::Ray Viewport::rayAt(fem::render::Vec2 pixel)
{
    m_impl->camera.setViewportSize(width(), height());
    return render::rayAt(m_impl->camera, pixel);
}

void Viewport::setHotGrip(const std::optional<geom::Vec3>& grip)
{
    m_impl->hotGrip = grip;
    ++m_impl->drawingSelectionVersion;
    update();
}

void Viewport::setMouseMode(MouseMode mode)
{
    m_impl->mouseMode = mode;
    if (mode == MouseMode::Select) {
        m_impl->overlay->hideSnap();
        m_impl->overlay->hidePolar();
    }
}

MouseMode Viewport::mouseMode() const
{
    return m_impl->mouseMode;
}

const std::vector<geom::EntityId>& Viewport::drawingSelection() const
{
    return m_impl->drawingSelection;
}

void Viewport::setDrawingSelection(std::vector<geom::EntityId> ids)
{
    m_impl->drawingSelection = std::move(ids);
    drawingSelectionEdited();
}

void Viewport::clearDrawingSelection()
{
    if (!m_impl->drawingSelection.empty()) {
        m_impl->drawingSelection.clear();
        drawingSelectionEdited();
    }
}

void Viewport::setSelectionTarget(SelectionTarget target)
{
    m_impl->selectionTarget = target;
}

SelectionTarget Viewport::selectionTarget() const
{
    return m_impl->selectionTarget;
}

void Viewport::setCommandSelection(bool on)
{
    m_impl->commandSelection = on;
}

void Viewport::drawingSelectionEdited()
{
    ++m_impl->drawingSelectionVersion;
    update();
    emit drawingSelectionChanged();
}

void Viewport::finishDrawingPick(const QPointF& releasePosition, bool remove)
{
    // REQ-005-25: the gestures of the mesh selection, on the drawing.
    if (!m_impl->drawing) {
        return;
    }
    m_impl->camera.setViewportSize(width(), height());
    const DrawingPicker picker;
    std::vector<geom::EntityId> ids;
    if (m_impl->rectangle) {
        const PickRect rect{.from = toVec2(m_impl->pressPosition), .to = toVec2(releasePosition)};
        ids = picker.pickRect(*m_impl->drawing, m_impl->camera, rect);
    } else if (const auto id = picker.pick(*m_impl->drawing, m_impl->camera,
                                           toVec2(releasePosition), kPickTolerancePx)) {
        ids.push_back(*id);
    } else if (!remove) {
        // A plain click off the drawing clears its selection (REQ-004-25).
        clearDrawingSelection();
        return;
    }
    if (ids.empty()) {
        return;
    }
    auto& selection = m_impl->drawingSelection;
    for (const geom::EntityId id : ids) {
        const auto found = std::ranges::find(selection, id);
        if (remove && found != selection.end()) {
            selection.erase(found);
        } else if (!remove && found == selection.end()) {
            selection.push_back(id);
        }
    }
    drawingSelectionEdited();
}

bool Viewport::finishResultPick(const QPointF& releasePosition, bool remove)
{
    // A window selects on the original mesh, as without the result.
    if (!m_impl->drawsResult() || m_impl->rectangle) {
        return false;
    }
    m_impl->camera.setViewportSize(width(), height());
    const auto pick = pickResult(*m_impl->resultScene, m_impl->frameScale, m_impl->camera,
                                 toVec2(releasePosition), kPickTolerancePx);
    if (!pick) {
        emit resultPickMissed();
        return true;
    }
    // REQ-012-18 (design §6): the click also selects the node or the bar,
    // when the result is on the mesh shown.
    if (m_impl->resultOnMesh()) {
        SelectionItems items;
        if (pick->node >= 0) {
            items[SelectionKind::Node].push_back(pick->node);
        } else {
            items[SelectionKind::Element].push_back(pick->element);
        }
        if (remove) {
            m_impl->selection.remove(items);
        } else {
            m_impl->selection.add(items);
        }
        selectionEdited();
    }
    emit resultPicked(*pick);
    return true;
}

void Viewport::setResultScene(std::shared_ptr<const ResultScene> scene,
                              std::shared_ptr<const std::vector<float>> values)
{
    m_impl->resultScene = std::move(scene);
    m_impl->resultValues = std::move(values);
    ++m_impl->resultSceneVersion;
    ++m_impl->resultValueVersion;
    update();
}

void Viewport::setResultValues(std::shared_ptr<const std::vector<float>> values)
{
    m_impl->resultValues = std::move(values);
    ++m_impl->resultValueVersion;
    update();
}

void Viewport::setResultDisplay(const ResultDisplay& display)
{
    const bool starts = display.playing && !m_impl->resultDisplay.playing;
    m_impl->resultDisplay = display;
    if (starts || !display.playing) {
        m_impl->animationClock.invalidate();
    }
    update();
}

const ResultDisplay& Viewport::resultDisplay() const
{
    return m_impl->resultDisplay;
}

void Viewport::setResultsShown(bool shown)
{
    if (m_impl->resultsShown == shown) {
        return;
    }
    m_impl->resultsShown = shown;
    m_impl->animationClock.invalidate();
    update();
}

bool Viewport::resultsShown() const
{
    return m_impl->resultsShown;
}

const std::shared_ptr<const ResultScene>& Viewport::resultScene() const
{
    return m_impl->resultScene;
}

double Viewport::animatedScale() const
{
    return m_impl->frameScale;
}

void Viewport::setResultAnnotations(ResultAnnotations annotations)
{
    m_impl->resultOverlay->setAnnotations(std::move(annotations));
}

void Viewport::setQualityDisplay(std::optional<QualityDisplay> display)
{
    m_impl->quality = std::move(display);
    ++m_impl->colorVersion;
    update();
}

const std::optional<QualityDisplay>& Viewport::qualityDisplay() const
{
    return m_impl->quality;
}

void Viewport::setQualityLegend(std::optional<ResultLegend> legend)
{
    m_impl->qualityLegend = legend;
    m_impl->resultOverlay->setQualityLegend(std::move(legend));
    update();
}

void Viewport::fitBounds(const Aabb& bounds)
{
    m_impl->camera.setViewportSize(width(), height());
    m_impl->camera.fit(bounds);
    update();
}

void Viewport::setDiagramScene(std::shared_ptr<const DiagramScene> scene)
{
    m_impl->diagramScene = std::move(scene);
    ++m_impl->diagramVersion;
    update();
}

const std::shared_ptr<const DiagramScene>& Viewport::diagramScene() const
{
    return m_impl->diagramScene;
}

void Viewport::setDiagramDisplay(const DiagramDisplay& display)
{
    m_impl->diagramDisplay = display;
    update();
}

const DiagramDisplay& Viewport::diagramDisplay() const
{
    return m_impl->diagramDisplay;
}

void Viewport::setSectionScene(std::shared_ptr<const SectionScene> scene,
                               std::shared_ptr<const std::vector<float>> values)
{
    m_impl->sectionScene = std::move(scene);
    m_impl->sectionValues = std::move(values);
    ++m_impl->sectionVersion;
    ++m_impl->sectionValueVersion;
    update();
}

const std::shared_ptr<const SectionScene>& Viewport::sectionScene() const
{
    return m_impl->sectionScene;
}

void Viewport::setPlaneScene(std::shared_ptr<const PlaneScene> scene,
                             std::shared_ptr<const std::vector<float>> values)
{
    m_impl->planeScene = std::move(scene);
    m_impl->planeValues = std::move(values);
    ++m_impl->planeValueVersion;
    update();
}

const std::shared_ptr<const PlaneScene>& Viewport::planeScene() const
{
    return m_impl->planeScene;
}

void Viewport::setPlaneValues(std::shared_ptr<const std::vector<float>> values)
{
    m_impl->planeValues = std::move(values);
    ++m_impl->planeValueVersion;
    update();
}

std::optional<PlanePick> Viewport::pickPlaneAt(fem::render::Vec2 pixel) const
{
    // REQ-024-19: on the shape drawn this frame.
    if (!m_impl->planeScene || !m_impl->resultsShown) {
        return std::nullopt;
    }
    Camera camera = m_impl->camera;
    camera.setViewportSize(width(), height());
    const double scale = m_impl->resultDisplay.deformed ? m_impl->frameScale : 0.0;
    return pickPlane(*m_impl->planeScene, scale, camera, pixel);
}

// REQ-025-22, 23: drawn by the solid and cut layers of the renderer; only
// what changed is sent again (the scene versions, the value versions).
void Viewport::setSolidScene(std::shared_ptr<const SolidScene> scene,
                             std::shared_ptr<const std::vector<float>> values)
{
    m_impl->solidScene = std::move(scene);
    m_impl->solidValues = std::move(values);
    ++m_impl->solidSceneVersion;
    ++m_impl->solidValueVersion;
    update();
}

const std::shared_ptr<const SolidScene>& Viewport::solidScene() const
{
    return m_impl->solidScene;
}

void Viewport::setSolidValues(std::shared_ptr<const std::vector<float>> values)
{
    m_impl->solidValues = std::move(values);
    ++m_impl->solidValueVersion;
    update();
}

void Viewport::setCutScene(std::shared_ptr<const CutScene> scene,
                           std::shared_ptr<const std::vector<float>> values)
{
    m_impl->cutScene = std::move(scene);
    m_impl->cutValues = std::move(values);
    ++m_impl->cutSceneVersion;
    ++m_impl->cutValueVersion;
    update();
}

void Viewport::setCutValues(std::shared_ptr<const std::vector<float>> values)
{
    m_impl->cutValues = std::move(values);
    ++m_impl->cutValueVersion;
    update();
}

void Viewport::setClipPlane(std::optional<CutPlane> plane)
{
    // Only a uniform changes.
    m_impl->clipPlane = plane;
    update();
}

std::optional<CutPlane> Viewport::clipPlane() const
{
    return m_impl->clipPlane;
}

std::optional<SolidPick> Viewport::pickSolidAt(fem::render::Vec2 pixel) const
{
    // REQ-025-24: on the shapes drawn this frame, the section first.
    if (!m_impl->resultsShown) {
        return std::nullopt;
    }
    Camera camera = m_impl->camera;
    camera.setViewportSize(width(), height());
    const double scale = m_impl->resultDisplay.deformed ? m_impl->frameScale : 0.0;
    if (m_impl->cutScene) {
        if (auto pick = pickCut(*m_impl->cutScene, scale, camera, pixel)) {
            return pick;
        }
    }
    if (m_impl->solidScene) {
        return pickSolid(*m_impl->solidScene, scale, camera, pixel, m_impl->clipPlane);
    }
    return std::nullopt;
}

void Viewport::setFaceHighlight(std::vector<Eigen::Vector3d> triangles)
{
    // REQ-025-09: a flat scene of the triangles, from the first point.
    m_impl->faceHighlight.reset();
    if (triangles.size() >= 3) {
        const Eigen::Vector3d origin = triangles.front();
        std::vector<PlaneVertex> vertices;
        std::vector<std::uint32_t> indices;
        vertices.reserve(triangles.size());
        indices.reserve(triangles.size());
        for (std::size_t k = 0; k + 2 < triangles.size(); k += 3) {
            for (std::size_t j = 0; j < 3; ++j) {
                const Eigen::Vector3f p = (triangles[k + j] - origin).cast<float>();
                indices.push_back(static_cast<std::uint32_t>(vertices.size()));
                vertices.push_back({.position = {p.x(), p.y(), p.z()}, .displacement = {}});
            }
        }
        std::vector<std::uint32_t> elements(indices.size() / 3, 0U);
        m_impl->faceHighlight = PlaneScene::fromParts(origin, std::move(vertices),
                                                      std::move(indices), {}, std::move(elements));
    }
    ++m_impl->faceHighlightVersion;
    update();
}

int Viewport::faceHighlightTriangles() const
{
    return m_impl->faceHighlight ? static_cast<int>(m_impl->faceHighlight->triangles().size() / 3)
                                 : 0;
}

void Viewport::setFacePickMode(bool on)
{
    m_impl->facePickMode = on;
}

bool Viewport::facePickMode() const
{
    return m_impl->facePickMode;
}

void Viewport::setRegionEdgePickMode(bool on, bool surfaces)
{
    m_impl->regionEdgePickMode = on;
    m_impl->surfaceEdgesToo = surfaces;
}

bool Viewport::regionEdgePickMode() const
{
    return m_impl->regionEdgePickMode;
}

int Viewport::regionEdgeHighlightCount() const
{
    return static_cast<int>(m_impl->regionEdgeHighlight.size());
}

void Viewport::setRegionEdgeHighlight(std::vector<std::vector<Eigen::Vector3d>> polylines)
{
    m_impl->regionEdgeHighlight = std::move(polylines);
    ++m_impl->regionEdgeHighlightVersion;
    update();
}

void Viewport::setSectionValues(std::shared_ptr<const std::vector<float>> values)
{
    m_impl->sectionValues = std::move(values);
    ++m_impl->sectionValueVersion;
    update();
}

void Viewport::setSectionsShown(bool shown)
{
    if (m_impl->sectionsShown == shown) {
        return;
    }
    m_impl->sectionsShown = shown;
    update();
}

bool Viewport::sectionsShown() const
{
    return m_impl->sectionsShown;
}

} // namespace fem::render
