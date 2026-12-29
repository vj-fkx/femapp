#include "drafting_controller.hpp"

#include "cad_text.hpp"
#include "command_line_widget.hpp"
#include "drawing_undo_command.hpp"
#include "line_mesh_text.hpp"
#include "mesh_runner.hpp"

#include <fem/geom/associate.hpp>
#include <fem/geom/command_input.hpp>
#include <fem/geom/dimension.hpp>
#include <fem/render/viewport.hpp>

#include <QStringList>
#include <QUndoStack>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace fem::app {

namespace {

QString commandName(geom::CommandName name)
{
    const std::string_view text = geom::commandText(name);
    return QString::fromUtf8(text.data(), static_cast<qsizetype>(text.size()));
}

QString coordinate(double value)
{
    return QString::number(value, 'f', 4);
}

// REQ-018-05: a number with `places` decimals, "-0" written as "0".
QString fixed(double value, int places)
{
    QString text = QString::number(value, 'f', std::clamp(places, 0, 8));
    if (text.startsWith(QLatin1Char('-')) &&
        !std::ranges::any_of(text, [](QChar c) { return c.isDigit() && c != QLatin1Char('0'); })) {
        text.remove(0, 1);
    }
    return text;
}

// REQ-018-12: the plane of the dimensions in a standard view; none in the
// isometric one and after an orbit.
std::optional<geom::StandardPlane> planeOf(std::optional<render::StandardView> view)
{
    if (!view) {
        return std::nullopt;
    }
    switch (*view) {
    case render::StandardView::Top:
        return geom::StandardPlane::Top;
    case render::StandardView::Bottom:
        return geom::StandardPlane::Bottom;
    case render::StandardView::Front:
        return geom::StandardPlane::Front;
    case render::StandardView::Back:
        return geom::StandardPlane::Back;
    case render::StandardView::Left:
        return geom::StandardPlane::Left;
    case render::StandardView::Right:
        return geom::StandardPlane::Right;
    case render::StandardView::Isometric:
        break;
    }
    return std::nullopt;
}

} // namespace

DraftingController::DraftingController(render::Viewport* viewport, CommandLineWidget* commandLine,
                                       QObject* parent)
    : QObject(parent)
    , m_viewport(viewport)
    , m_commandLine(commandLine)
    , m_drawing(std::make_shared<geom::Drawing>())
    , m_session(*m_drawing)
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by its Qt parent.
    , m_undo(new QUndoStack(this))
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by its Qt parent.
    , m_meshJob(new MeshRunner(this))
{
    m_viewport->setDrawing(m_drawing);
    connect(m_viewport, &render::Viewport::cursorMoved, this, &DraftingController::cursorMoved);
    connect(m_viewport, &render::Viewport::pointRequested, this,
            &DraftingController::pointRequested);
    connect(m_viewport, &render::Viewport::drawingSelectionChanged, this,
            &DraftingController::drawingSelectionChanged);
    connect(m_viewport, &render::Viewport::entityPicked, this, &DraftingController::entityPicked);
    connect(m_viewport, &render::Viewport::gripClicked, this, &DraftingController::gripClicked);
    connect(m_commandLine, &CommandLineWidget::textEntered, this, &DraftingController::enterText);
    connect(m_commandLine, &CommandLineWidget::escapePressed, this, &DraftingController::escape);
    connect(m_commandLine, &CommandLineWidget::deletePressed, this,
            &DraftingController::deleteSelection);
    connect(m_viewport, &render::Viewport::rightClicked, this, &DraftingController::cancelCommand);
    // Undo and redo change the drawing behind the session's back.
    connect(m_undo, &QUndoStack::indexChanged, this, [this] {
        if (m_viewport) {
            m_shownRevision = m_drawing->revision();
            m_viewport->drawingChanged();
        }
        warnIfMeshOutdated();
    });
    // REQ-009-13, 14: the mesh of MESH, or why there is none.
    connect(m_meshJob, &MeshRunner::finished, this,
            [this](std::shared_ptr<const render::MeshScene> scene,
                   const mesher::DrawingMeshReport& report,
                   std::shared_ptr<const mesher::LineMeshMap> map,
                   std::shared_ptr<const mesher::MeshQuality> quality, std::uint64_t revision) {
                const core::Mesh& mesh = scene->mesh();
                emit meshGenerated(mesh.nodeCount(), mesh.elementCount(),
                                   static_cast<int>(mesh.groups().size()));
                // REQ-023-18: the quality goes with the mesh, before it is shown.
                emit drawingMeshed(scene, std::move(map), quality, revision);
                if (m_viewport) {
                    m_viewport->setScene(scene);
                }
                // REQ-026-16, REQ-027-26: the solids and the surfaces by name.
                for (const QString& line : meshReportLines(report, 20, m_drawing.get())) {
                    m_commandLine->appendHistory(line);
                }
                // REQ-023-12, 17: shown, and its report written.
                emit meshShown(std::move(scene), std::move(quality));
                m_meshedRevision = revision;
                m_outdatedWarned = false;
                // Edited while it was being meshed.
                warnIfMeshOutdated();
            });
    connect(m_meshJob, &MeshRunner::failed, this, [this](const mesher::DrawingMeshError& error) {
        // REQ-G-10: the mesh shown stays as it was.
        for (const QString& line : meshErrorLines(error, m_drawing.get())) {
            m_commandLine->appendHistory(line);
        }
    });
    sync();
}

DraftingController::~DraftingController()
{
    // The stack is deleted after the drawing, as a child, and empties itself
    // then: no one is told, since its commands and the drawing are gone.
    m_undo->disconnect();
}

void DraftingController::run(geom::CommandName name)
{
    m_commandLine->appendHistory(commandName(name));
    startCommand(name);
}

void DraftingController::startCommand(geom::CommandName name)
{
    m_meshPrompt = false;
    syncWorkPlane();
    // REQ-005-27: objects selected before the command are used by it.
    const std::vector<geom::EntityId> selection =
        m_viewport ? m_viewport->drawingSelection() : std::vector<geom::EntityId>{};
    m_session.start(name, selection);
    sync();
}

void DraftingController::enterText(const QString& text)
{
    m_commandLine->appendHistory(text.isEmpty() ? promptText()
                                                : promptText() + QLatin1Char(' ') + text);
    const std::string input = text.toStdString();
    syncWorkPlane();
    if (m_meshPrompt) {
        enterMeshSize(text);
        return;
    }
    if (m_exportPrompt) {
        enterExportChoice(text);
        return;
    }
    // A command name with nothing running starts it with the current
    // selection; the rest goes to the session. MESH belongs to the app
    // (REQ-009-17).
    if (!m_session.isActive()) {
        if (isMeshCommand(text)) {
            startMeshPrompt();
            return;
        }
        // REQ-020-01, 21: IMPORT and EXPORT belong to the window.
        if (isCadImportCommand(text)) {
            emit cadImportRequested();
            return;
        }
        if (isCadExportCommand(text)) {
            startExportPrompt();
            return;
        }
        if (const auto name = geom::findCommand(input)) {
            startCommand(*name);
            return;
        }
    }
    geom::Vec3 direction = geom::Vec3::UnitX();
    if (const std::optional<geom::Vec3> reference = m_session.referencePoint();
        m_cursor && reference) {
        direction = m_cursor->point - *reference;
    }
    m_session.feedText(input, direction);
    sync();
}

void DraftingController::escape()
{
    // REQ-016-20: Esc empties the boxes first, then cancels.
    if (m_dynamicOn && !m_dynamic.empty()) {
        m_dynamic.reset(m_session.inputKind());
        refreshCursor();
        return;
    }
    if (m_escapeHandler && m_escapeHandler()) {
        return;
    }
    if (m_meshPrompt) {
        cancelMeshPrompt();
        return;
    }
    if (m_exportPrompt) {
        cancelExportPrompt();
        return;
    }
    if (m_session.isActive()) {
        m_session.cancel();
        m_commandLine->appendHistory(tr("*Cancel*"));
        sync();
        return;
    }
    // REQ-G-05 (021): Esc stops a MESH that is running.
    if (m_meshJob->isRunning()) {
        m_meshJob->cancel();
        m_commandLine->appendHistory(meshCancelling());
        return;
    }
    // REQ-004-25, REQ-005-25: Esc clears the selections.
    if (m_viewport) {
        m_viewport->clearDrawingSelection();
        m_viewport->clearSelection();
    }
}

void DraftingController::cancelCommand()
{
    if (m_meshPrompt) {
        cancelMeshPrompt();
        return;
    }
    if (m_exportPrompt) {
        cancelExportPrompt();
        return;
    }
    if (m_session.isActive()) {
        m_session.cancel();
        m_commandLine->appendHistory(tr("*Cancel*"));
        sync();
    }
}

void DraftingController::deleteSelection()
{
    // REQ-005-30
    if (!m_session.isActive() && m_viewport && !m_viewport->drawingSelection().empty()) {
        run(geom::CommandName::Erase);
    }
}

void DraftingController::undo()
{
    if (m_session.isActive()) {
        m_session.cancel();
        sync();
    }
    if (!m_undo->canUndo()) {
        m_commandLine->appendHistory(tr("Nothing to undo."));
        return;
    }
    m_undo->undo();
}

void DraftingController::redo()
{
    if (m_session.isActive()) {
        m_session.cancel();
        sync();
    }
    if (!m_undo->canRedo()) {
        m_commandLine->appendHistory(tr("Nothing to redo."));
        return;
    }
    m_undo->redo();
}

void DraftingController::setObjectSnap(bool on)
{
    m_settings.objectSnap = on;
    emit settingsChanged();
}

void DraftingController::setSnapMode(geom::SnapMode mode, bool on)
{
    m_settings.modes.at(static_cast<std::size_t>(mode)) = on;
    emit settingsChanged();
}

void DraftingController::setGridSnap(bool on)
{
    m_settings.gridSnap = on;
    emit settingsChanged();
}

void DraftingController::setOrtho(bool on)
{
    m_settings.setOrtho(on);
    emit settingsChanged();
}

void DraftingController::setPolar(bool on)
{
    m_settings.setPolar(on);
    emit settingsChanged();
}

void DraftingController::setPolarIncrement(double degrees)
{
    if (degrees > 0.0 && degrees <= 360.0) {
        m_settings.polarIncrementDeg = degrees;
        emit settingsChanged();
    }
}

void DraftingController::setDynamicInput(bool on)
{
    m_dynamicOn = on;
    m_dynamic.reset(m_session.inputKind());
    refreshCursor();
    emit settingsChanged();
}

bool DraftingController::dynamicKey(int key, const QString& text)
{
    if (!m_dynamicOn || m_meshPrompt || m_exportPrompt) {
        return false;
    }
    if (key == Qt::Key_Return || key == Qt::Key_Enter || key == Qt::Key_Space) {
        if (m_dynamic.empty()) {
            enterText(QString());
            return true;
        }
        const std::optional<std::string> line =
            m_dynamic.accept(dynamicCursor(), m_session.referencePoint(), m_drawing->currentUcs());
        if (!line) {
            m_commandLine->appendHistory(
                messageText(geom::Message{.id = geom::MessageId::InvalidInput}));
            return true;
        }
        // REQ-016-21: in the history, as if typed on the command line.
        enterText(QString::fromStdString(*line));
        return true;
    }
    if (key == Qt::Key_Tab) {
        m_dynamic.tab();
        refreshCursor();
        return true;
    }
    if (key == Qt::Key_Backspace) {
        m_dynamic.backspace();
        refreshCursor();
        return true;
    }
    if (!text.isEmpty() && text.at(0).isPrint()) {
        for (const QChar c : text) {
            m_dynamic.type(c.unicode());
        }
        refreshCursor();
        return true;
    }
    return false;
}

void DraftingController::refreshCursor()
{
    if (m_lastPixel) {
        cursorMoved(*m_lastPixel);
    } else {
        updateDynamic();
    }
}

geom::Vec3 DraftingController::dynamicCursor() const
{
    if (m_cursor) {
        return m_cursor->point;
    }
    return m_session.referencePoint().value_or(geom::Vec3::Zero());
}

void DraftingController::updateDynamic()
{
    if (!m_viewport) {
        return;
    }
    const bool shown = m_dynamicOn && !m_meshPrompt && !m_exportPrompt &&
                       (m_session.isActive() || !m_dynamic.empty());
    const std::optional<geom::Vec3> reference = m_session.referencePoint();
    const std::optional<geom::Vec3> at =
        m_cursor ? std::optional<geom::Vec3>(m_cursor->point) : reference;
    if (!shown || !at) {
        m_viewport->setDynamicInput(std::nullopt);
        return;
    }
    // The values of the cursor, for the boxes nothing was typed into.
    const geom::Vec3 cursor = *at;
    const auto number = [](double value) { return QString::number(value, 'f', 4); };
    const auto distance = [&]() -> QString {
        return reference ? number((cursor - *reference).head<2>().norm()) : QString();
    };
    const auto angle = [&]() -> QString {
        if (!reference) {
            return {};
        }
        const geom::Vec3 d = cursor - *reference;
        double degrees = std::atan2(d.y(), d.x()) * 180.0 / std::numbers::pi;
        if (degrees < 0.0) {
            degrees += 360.0;
        }
        return number(degrees) + QChar(0x00B0);
    };
    std::vector<QString> values;
    switch (m_dynamic.kind()) {
    case geom::InputKind::Point:
        values = {number(cursor.x()), number(cursor.y())};
        break;
    case geom::InputKind::PointFromPrevious:
        values = {distance(), angle()};
        break;
    case geom::InputKind::Number:
        values = {distance()};
        break;
    case geom::InputKind::Angle:
        values = {angle()};
        break;
    case geom::InputKind::Text:
    case geom::InputKind::Pick:
    case geom::InputKind::Ray:
        break;
    }
    render::DynamicInputMarker marker{.at = cursor, .prompt = promptText(), .boxes = {}};
    const auto boxes = m_dynamic.boxes();
    for (std::size_t i = 0; i < boxes.size(); ++i) {
        const bool typed = !boxes[i].empty();
        render::DynamicBox box;
        box.typed = typed;
        box.text = typed ? QString::fromStdString(boxes[i])
                         : (i < values.size() ? values.at(i) : QString());
        box.active = i == m_dynamic.active();
        box.locked = m_dynamic.locked(i);
        marker.boxes.push_back(std::move(box));
    }
    m_viewport->setDynamicInput(marker);
}

void DraftingController::setGridStep(double step)
{
    if (step > 0.0) {
        m_settings.gridStep = step;
        emit settingsChanged();
    }
}

void DraftingController::setAperture(double pixels)
{
    if (pixels > 0.0) {
        m_settings.aperturePx = pixels;
        emit settingsChanged();
    }
}

void DraftingController::meshReplaced()
{
    m_meshedRevision.reset();
}

void DraftingController::restore(const geom::Drawing& drawing, bool meshCurrent)
{
    m_meshPrompt = false;
    m_exportPrompt = false;
    if (m_session.isActive()) {
        m_session.cancel();
        // Its messages are of the drawing before.
        static_cast<void>(m_session.takeMessages());
        static_cast<void>(m_session.takeFinishedEdits());
    }
    m_undo->clear();
    // REQ-019-29, REQ-019b-25: the UCS, the option of REGION and the
    // settings of the solids come with the project.
    m_drawing->restore({drawing.entities().begin(), drawing.entities().end()},
                       {drawing.layers().begin(), drawing.layers().end()}, drawing.currentLayer(),
                       {drawing.dimStyles().begin(), drawing.dimStyles().end()},
                       drawing.currentDimStyle(), drawing.lastId(),
                       {.current = drawing.currentUcs(),
                        .named = {drawing.namedUcs().begin(), drawing.namedUcs().end()},
                        .lastId = drawing.lastUcsId()},
                       drawing.keepRegionSources(), drawing.solidSettings());
    m_shownSolids = m_drawing->solidSettings();
    m_meshedRevision = meshCurrent ? std::optional(m_drawing->geometryRevision()) : std::nullopt;
    m_outdatedWarned = false;
    m_cursor.reset();
    if (m_viewport) {
        m_viewport->clearDrawingSelection();
    }
    sync();
    emit drawingRestored();
}

void DraftingController::startExportPrompt()
{
    // REQ-020-21: the selection, or all of the drawing.
    const bool selected = m_viewport && !m_viewport->drawingSelection().empty();
    if (!selected) {
        emit cadExportRequested(false);
        return;
    }
    m_exportPrompt = true;
    m_commandLine->setPrompt(promptText());
    m_dynamic.reset(geom::InputKind::Text);
    updateDynamic();
}

void DraftingController::cancelExportPrompt()
{
    m_exportPrompt = false;
    m_commandLine->appendHistory(tr("*Cancel*"));
    m_commandLine->setPrompt(promptText());
    updateDynamic();
}

void DraftingController::enterExportChoice(const QString& text)
{
    const QString word = text.trimmed().toUpper();
    bool selection = true;
    if (word.isEmpty() || QStringLiteral("SELECTION").startsWith(word)) {
        selection = true;
    } else if (QStringLiteral("ALL").startsWith(word)) {
        selection = false;
    } else {
        m_commandLine->appendHistory(tr("Type S for the selection or A for all."));
        return;
    }
    m_exportPrompt = false;
    m_commandLine->setPrompt(promptText());
    updateDynamic();
    emit cadExportRequested(selection);
}

void DraftingController::startMeshPrompt()
{
    // REQ-009-13: one at a time.
    if (m_meshJob->isRunning()) {
        m_commandLine->appendHistory(meshAlreadyRunning());
        return;
    }
    m_meshPrompt = true;
    m_commandLine->setPrompt(promptText());
    m_dynamic.reset(geom::InputKind::Text);
    updateDynamic();
}

void DraftingController::cancelMeshPrompt()
{
    m_meshPrompt = false;
    m_commandLine->appendHistory(tr("*Cancel*"));
    m_commandLine->setPrompt(promptText());
    updateDynamic();
}

void DraftingController::enterMeshSize(const QString& text)
{
    // REQ-009-12: Enter for one element per piece, or a target length.
    const MeshSize size = parseMeshSize(text);
    if (size.kind == MeshSize::Kind::Invalid) {
        m_commandLine->appendHistory(meshInvalidSize());
        return;
    }
    m_meshPrompt = false;
    // REQ-021-06, 19: the size is also that of the regions, meshed with the bars.
    mesher::DrawingMeshOptions options;
    options.order = m_drawing->meshSettings().order;   // REQ-028-13, 14
    options.family = m_drawing->meshSettings().family; // REQ-029-10
    if (size.kind == MeshSize::Kind::Length) {
        options.lines.defaults.length = size.length;
    }
    if (m_meshJob->start(*m_drawing, options)) {
        m_commandLine->appendHistory(meshStarted());
    } else {
        m_commandLine->appendHistory(meshAlreadyRunning());
    }
    m_commandLine->setPrompt(promptText());
    updateDynamic();
}

void DraftingController::warnIfMeshOutdated()
{
    // REQ-009-15: once per mesh, the first time the drawing differs from it;
    // not for a dimension (REQ-018-33).
    if (m_meshedRevision && *m_meshedRevision != m_drawing->geometryRevision() &&
        !m_outdatedWarned) {
        m_outdatedWarned = true;
        m_commandLine->appendHistory(meshOutOfDate());
    }
}

void DraftingController::cursorMoved(render::Vec2 pixel)
{
    if (!m_viewport) {
        return;
    }
    // REQ-005-14, 19, 22, 23: the point a click would give.
    const render::Camera& camera = m_viewport->camera();
    const render::Ray ray = camera.rayThrough(pixel);
    geom::ScreenView view;
    view.viewProjection = camera.projectionMatrix() * camera.viewMatrix();
    view.width = camera.viewportWidth();
    view.height = camera.viewportHeight();
    view.orthographic = camera.projection() == render::Projection::Orthographic;
    view.rayOrigin = ray.origin;
    view.rayDirection = ray.direction;
    view.cursor = pixel;
    // Object snaps only while a point is asked for (REQ-005-19).
    geom::DraftingSettings settings = m_settings;
    settings.objectSnap = m_settings.objectSnap && m_session.wantsPoint();
    m_lastPixel = pixel;
    // REQ-019-07: the cursor on the work plane of the view and the UCS.
    syncWorkPlane();
    m_cursor = m_resolver.resolve(*m_drawing, view, settings, m_session.referencePoint(),
                                  m_session.workPlane());
    // REQ-016-20: the values locked in the boxes hold the cursor.
    if (m_cursor && m_dynamicOn && m_session.wantsPoint()) {
        const geom::Vec3 held = m_dynamic.constrain(m_cursor->point, m_session.referencePoint(),
                                                    m_drawing->currentUcs());
        if (held != m_cursor->point) {
            m_cursor->point = held;
            m_cursor->snap.reset();
            m_cursor->polar.reset();
        }
    }

    if (m_cursor) {
        // REQ-019-09: in the current UCS.
        const geom::Vec3 local = m_drawing->currentUcs().toLocal(m_cursor->point);
        emit cursorPointChanged(
            QStringLiteral("%1, %2, %3")
                .arg(coordinate(local.x()), coordinate(local.y()), coordinate(local.z())));
    } else {
        emit cursorPointChanged(QString());
    }
    if (m_cursor && m_cursor->snap) {
        m_viewport->setSnapMarker(
            render::SnapMarker{.point = m_cursor->point, .mode = *m_cursor->snap});
    } else {
        m_viewport->setSnapMarker(std::nullopt);
    }
    // REQ-016-18: the tracking line from the previous point.
    const auto reference = m_session.referencePoint();
    if (m_cursor && m_cursor->polar && reference) {
        m_viewport->setPolarMarker(render::PolarMarker{.from = *reference,
                                                       .to = m_cursor->point,
                                                       .angleDeg = m_cursor->polar->angleDeg,
                                                       .distance = m_cursor->polar->distance});
    } else {
        m_viewport->setPolarMarker(std::nullopt);
    }
    if (m_session.isActive()) {
        updatePreview();
    }
    updateDynamic();
}

void DraftingController::entityPicked(quint64 picked, const geom::Ray& ray)
{
    const auto entity = static_cast<geom::EntityId>(picked);
    if (m_session.inputKind() == geom::InputKind::Pick) {
        m_session.feedPick(entity, ray);
        sync();
    }
}

void DraftingController::gripClicked(const geom::Vec3& grip)
{
    if (m_session.isActive() || m_meshPrompt || !m_viewport) {
        return;
    }
    m_session.startGrip(m_viewport->drawingSelection(), grip);
    if (m_session.gripActive()) {
        m_hotGrip = grip;
    }
    sync();
}

void DraftingController::pointRequested(render::Vec2 pixel)
{
    // REQ-017-14, 15: the fence takes the ray of the click.
    if (m_session.inputKind() == geom::InputKind::Ray && m_viewport) {
        m_session.feedRay(m_viewport->rayAt(pixel));
        sync();
        return;
    }
    cursorMoved(pixel);
    if (m_cursor && m_session.wantsPoint()) {
        // REQ-018-19: what the point snapped to, for a dimension to follow.
        const std::optional<geom::Anchor> anchor =
            m_cursor->source ? geom::anchorAt(*m_drawing, *m_cursor->source, m_cursor->point)
                             : std::nullopt;
        syncWorkPlane();
        m_session.feedPoint(m_cursor->point, anchor);
        sync();
    }
}

void DraftingController::showPlan(const std::optional<geom::Ucs>& ucs)
{
    if (!ucs || !m_viewport) {
        return;
    }
    // REQ-019-10: the plan view of the UCS, framing the drawing.
    render::Camera camera = m_viewport->camera();
    const auto box = m_drawing->bounds();
    camera.setPlanView(ucs->origin, ucs->x, ucs->y,
                       box ? render::Aabb{.min = box->min, .max = box->max} : render::Aabb{});
    m_viewport->setCamera(camera);
    syncWorkPlane();
}

void DraftingController::setKeepEntity(std::function<bool(geom::EntityId)> keep)
{
    m_session.setKeepEntity(std::move(keep));
}

void DraftingController::makeUcsCurrent(std::optional<geom::UcsId> ucs)
{
    const geom::NamedUcs* named = ucs ? m_drawing->findUcs(*ucs) : nullptr;
    if (ucs && named == nullptr) {
        return;
    }
    m_session.start(geom::CommandName::Ucs);
    if (named == nullptr) {
        m_session.feedText("W");
    } else {
        m_session.feedText("NA");
        m_session.feedText("R");
        m_session.feedText(named->name);
    }
    sync();
}

void DraftingController::syncWorkPlane()
{
    if (m_viewport) {
        // REQ-019-07: the work plane comes from the view and the UCS.
        const render::Camera& camera = m_viewport->camera();
        m_session.setViewOrientation(
            geom::ViewOrientation{.standard = planeOf(camera.standardView()),
                                  .right = camera.right(),
                                  .up = camera.up(),
                                  .toward = -camera.forward()});
    }
}

DraftingController::MeasureFormat DraftingController::measureFormat() const
{
    const geom::DimStyle* style = m_drawing->findDimStyle(m_drawing->currentDimStyle());
    const geom::DimStyle standard;
    return {.decimals = (style != nullptr ? *style : standard).decimals,
            .angleDecimals = (style != nullptr ? *style : standard).angleDecimals,
            .unit = m_lengthUnit};
}

void DraftingController::drawingSelectionChanged()
{
    if (m_session.wantsSelection() && m_viewport) {
        m_session.feedSelection(m_viewport->drawingSelection());
    }
}

void DraftingController::sync()
{
    for (const geom::Message& message : m_session.takeMessages()) {
        m_commandLine->appendHistory(messageText(message, measureFormat()));
    }
    bool finished = false;
    for (geom::DrawingEdit& edit : m_session.takeFinishedEdits()) {
        finished = true;
        if ((edit.derived.empty() && edit.copies.empty()) || !m_follow) {
            // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): the stack takes it.
            m_undo->push(new DrawingUndoCommand(*m_drawing, std::move(edit), tr("drafting"), true));
            continue;
        }
        // REQ-017-32: the drawing and the targets in one step.
        auto parent = std::make_unique<QUndoCommand>(tr("drafting"));
        const std::vector<geom::Derivation> derived = edit.derived;
        const std::vector<std::pair<geom::EntityId, geom::EntityId>> copies = edit.copies;
        // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by its parent.
        new DrawingUndoCommand(*m_drawing, std::move(edit), tr("drafting"), true, parent.get());
        const setup::FollowReport followed = m_follow(derived, copies, parent.get());
        m_undo->push(parent.release());
        report(followed);
    }
    if (const auto request = m_session.takeApplicationRequest()) {
        if (*request == geom::CommandName::Undo) {
            undo();
        } else if (*request == geom::CommandName::Redo) {
            redo();
        } else if (*request == geom::CommandName::Layer) {
            emit layerPanelRequested();
        } else if (*request == geom::CommandName::DimStyle) {
            emit dimStylePanelRequested();
        } else if (*request == geom::CommandName::Plan) {
            showPlan(m_session.takePlanRequest());
        }
    }
    if (m_viewport) {
        if (m_drawing->revision() != m_shownRevision) {
            m_shownRevision = m_drawing->revision();
            m_viewport->drawingChanged();
        }
        // After a command the selection is dropped, as in AutoCAD; after
        // the edit of a grip it stays, with its grips (REQ-017-33).
        const bool wasGrip = m_hotGrip.has_value();
        if (!m_session.gripActive()) {
            m_hotGrip.reset();
        }
        if (finished && !m_session.isActive() && !wasGrip) {
            m_viewport->clearDrawingSelection();
        }
        m_viewport->setHotGrip(m_hotGrip);
        const geom::InputKind kind = m_session.inputKind();
        m_viewport->setMouseMode(kind == geom::InputKind::Pick ? render::MouseMode::PickEntity
                                 : m_session.wantsPoint() || kind == geom::InputKind::Ray
                                     ? render::MouseMode::PickPoint
                                     : render::MouseMode::Select);
        m_viewport->setCommandSelection(m_session.wantsSelection());
        if (!m_session.wantsPoint()) {
            m_viewport->setSnapMarker(std::nullopt);
            m_viewport->setPolarMarker(std::nullopt);
        }
        updatePreview();
    }
    warnIfMeshOutdated();
    tellSolidSettings();
    if (m_drawing->currentUcs() != m_shownUcs) {
        m_shownUcs = m_drawing->currentUcs();
        if (m_viewport) {
            m_viewport->drawingChanged(); // the UCS icon
        }
        emit currentUcsChanged();
    }
    m_commandLine->setPrompt(promptText());
    // Every step of the session starts the boxes over.
    m_dynamic.reset(m_session.inputKind());
    updateDynamic();
}

void DraftingController::setVisualStyle(geom::VisualStyle style)
{
    geom::SolidSettings settings = m_drawing->solidSettings();
    settings.style = style;
    m_drawing->setSolidSettings(settings);
    tellSolidSettings();
}

void DraftingController::tellSolidSettings()
{
    // REQ-019b-18, 29, 30: the visual style, the isolines or a measure of
    // FILLETEDGE or CHAMFEREDGE changed, out of the undo: the project
    // changed, and the solids are drawn again when they look different.
    const geom::SolidSettings& settings = m_drawing->solidSettings();
    if (settings == m_shownSolids) {
        return;
    }
    const bool drawn =
        settings.style != m_shownSolids.style || settings.isolines != m_shownSolids.isolines;
    m_shownSolids = settings;
    if (drawn && m_viewport) {
        m_viewport->drawingChanged();
    }
    emit solidSettingsChanged();
}

void DraftingController::report(const setup::FollowReport& report)
{
    const auto ids = [](const std::vector<geom::EntityId>& list) {
        QStringList texts;
        for (const geom::EntityId id : list) {
            texts.append(QString::number(static_cast<qulonglong>(id)));
        }
        return texts.join(QStringLiteral(", "));
    };
    if (!report.lostAssignments.empty()) {
        m_commandLine->appendHistory(tr("Joined entities that lost their own assignments: %1")
                                         .arg(ids(report.lostAssignments)));
    }
    if (!report.endDetails.empty()) {
        m_commandLine->appendHistory(
            tr("Split bars with end connections, offsets or warping ends, now at the ends of "
               "each piece; check them: %1")
                .arg(ids(report.endDetails)));
    }
    if (!report.lostFaces.empty()) {
        // REQ-026-23
        m_commandLine->appendHistory(
            tr("Assigned faces or edges of %n solid(s) or surface(s) no longer exist: assign them "
               "again: %1",
               nullptr, static_cast<int>(report.lostFaces.size()))
                .arg(ids(report.lostFaces)));
    }
}

void DraftingController::updatePreview()
{
    if (!m_viewport) {
        return;
    }
    const std::optional<geom::Vec3> cursor = m_cursor && m_session.wantsPoint()
                                                 ? std::optional<geom::Vec3>(m_cursor->point)
                                                 : std::nullopt;
    geom::Preview preview = m_session.preview(cursor);
    // REQ-019b-14, 15: the edges picked by FILLETEDGE and CHAMFEREDGE are
    // drawn as ghosts, in the color of the preview.
    for (const geom::EdgeShape& edge : m_session.pickedEdges()) {
        preview.ghosts.push_back(
            {.id = geom::EntityId{},
             .shape =
                 std::visit([](const auto& shape) -> geom::EntityShape { return shape; }, edge),
             .layer = geom::LayerId{},
             .color = std::nullopt});
    }
    m_viewport->setDrawingPreview(std::move(preview));
}

QString DraftingController::promptText() const
{
    if (m_meshPrompt) {
        return meshPrompt();
    }
    if (m_exportPrompt) {
        return tr("EXPORT [Selection/All] <Selection>:");
    }
    const geom::Prompt prompt = m_session.prompt();
    QString text = promptIdText(prompt.id);
    if (!prompt.options.empty()) {
        QStringList options;
        for (const geom::OptionId option : prompt.options) {
            options.append(optionText(option));
        }
        text += QLatin1Char(' ') + tr("or [%1]").arg(options.join(QLatin1Char('/')));
    }
    if (prompt.id != geom::PromptId::Command) {
        text += QLatin1Char(':');
    }
    return text;
}

QString DraftingController::promptIdText(geom::PromptId id)
{
    QString text;
    switch (id) {
    case geom::PromptId::Command:
        text = tr("Command:");
        break;
    case geom::PromptId::Point:
        text = tr("Specify a point");
        break;
    case geom::PromptId::FirstPoint:
        text = tr("Specify the first point");
        break;
    case geom::PromptId::NextPoint:
        text = tr("Specify the next point");
        break;
    case geom::PromptId::SelectObjects:
        text = tr("Select objects (Enter to finish)");
        break;
    case geom::PromptId::BasePoint:
        text = tr("Specify the base point");
        break;
    case geom::PromptId::SecondPoint:
        text = tr("Specify the second point");
        break;
    case geom::PromptId::SecondPointOrEnter:
        text = tr("Specify the second point or Enter to finish");
        break;
    case geom::PromptId::CenterPoint:
        text = tr("Specify the center point");
        break;
    case geom::PromptId::Radius:
        text = tr("Specify the radius");
        break;
    case geom::PromptId::Diameter:
        text = tr("Specify the diameter");
        break;
    case geom::PromptId::FirstDiameterPoint:
        text = tr("Specify the first end of the diameter");
        break;
    case geom::PromptId::SecondDiameterPoint:
        text = tr("Specify the second end of the diameter");
        break;
    case geom::PromptId::FirstCirclePoint:
        text = tr("Specify the first point on the circle");
        break;
    case geom::PromptId::SecondCirclePoint:
        text = tr("Specify the second point on the circle");
        break;
    case geom::PromptId::ThirdCirclePoint:
        text = tr("Specify the third point on the circle");
        break;
    case geom::PromptId::ArcStart:
        text = tr("Specify the start point of the arc");
        break;
    case geom::PromptId::ArcSecond:
        text = tr("Specify the second point of the arc");
        break;
    case geom::PromptId::ArcEnd:
        text = tr("Specify the end point of the arc");
        break;
    case geom::PromptId::ArcCenter:
        text = tr("Specify the center point of the arc");
        break;
    case geom::PromptId::IncludedAngle:
        text = tr("Specify the included angle");
        break;
    case geom::PromptId::ChordLength:
        text = tr("Specify the length of the chord");
        break;
    case geom::PromptId::ArcRadius:
        text = tr("Specify the radius of the arc");
        break;
    case geom::PromptId::TangentDirection:
        text = tr("Specify the tangent direction at the start point");
        break;
    case geom::PromptId::AxisEnd:
        text = tr("Specify the end point of an axis");
        break;
    case geom::PromptId::OtherAxisEnd:
        text = tr("Specify the other end point of the axis");
        break;
    case geom::PromptId::OtherHalfAxis:
        text = tr("Specify the distance to the other axis");
        break;
    case geom::PromptId::StartAngle:
        text = tr("Specify the start angle");
        break;
    case geom::PromptId::EndAngle:
        text = tr("Specify the end angle");
        break;
    case geom::PromptId::FirstCorner:
        text = tr("Specify the first corner");
        break;
    case geom::PromptId::OtherCorner:
        text = tr("Specify the other corner");
        break;
    case geom::PromptId::SideCount:
        text = tr("Enter the number of sides");
        break;
    case geom::PromptId::PolygonCenter:
        text = tr("Specify the center of the polygon");
        break;
    case geom::PromptId::PolygonRadius:
        text = tr("Specify the radius of the circle");
        break;
    case geom::PromptId::EdgeStart:
        text = tr("Specify the first end point of the edge");
        break;
    case geom::PromptId::EdgeEnd:
        text = tr("Specify the second end point of the edge");
        break;
    case geom::PromptId::FirstFitPoint:
        text = tr("Specify the first fit point");
        break;
    case geom::PromptId::NextFitPoint:
        text = tr("Specify the next fit point or Enter to finish");
        break;
    case geom::PromptId::FirstControlPoint:
        text = tr("Specify the first control point");
        break;
    case geom::PromptId::NextControlPoint:
        text = tr("Specify the next control point or Enter to finish");
        break;
    case geom::PromptId::SplineDegree:
        text = tr("Enter the degree (1 to 5)");
        break;
    case geom::PromptId::SplineMethod:
        text = tr("Enter the method");
        break;
    case geom::PromptId::ArcSegmentEnd:
        text = tr("Specify the end point of the arc");
        break;
    case geom::PromptId::ArcSegmentSecond:
        text = tr("Specify the second point of the arc");
        break;
    case geom::PromptId::ArcSegmentThird:
        text = tr("Specify the end point of the arc");
        break;
    case geom::PromptId::RotationAngle:
        text = tr("Specify the rotation angle");
        break;
    case geom::PromptId::ReferenceAngle:
        text = tr("Specify the reference angle");
        break;
    case geom::PromptId::NewAngle:
        text = tr("Specify the new angle");
        break;
    case geom::PromptId::ScaleFactor:
        text = tr("Specify the scale factor");
        break;
    case geom::PromptId::ReferenceLength:
        text = tr("Specify the reference length");
        break;
    case geom::PromptId::NewLength:
        text = tr("Specify the new length");
        break;
    case geom::PromptId::MirrorFirst:
        text = tr("Specify the first point of the mirror line");
        break;
    case geom::PromptId::MirrorSecond:
        text = tr("Specify the second point of the mirror line");
        break;
    case geom::PromptId::EraseSource:
        text = tr("Erase the source objects? <No>");
        break;
    case geom::PromptId::OffsetDistance:
        text = tr("Specify the offset distance");
        break;
    case geom::PromptId::OffsetObject:
        text = tr("Select the object to offset (Enter to finish)");
        break;
    case geom::PromptId::OffsetSide:
        text = tr("Specify a point on the side to offset");
        break;
    case geom::PromptId::ThroughPoint:
        text = tr("Specify the through point");
        break;
    case geom::PromptId::TrimObject:
        text = tr("Select the part to trim (Enter to finish)");
        break;
    case geom::PromptId::ExtendObject:
        text = tr("Select the end to extend (Enter to finish)");
        break;
    case geom::PromptId::FenceFirst:
        text = tr("Specify the first fence point");
        break;
    case geom::PromptId::FenceSecond:
        text = tr("Specify the second fence point");
        break;
    case geom::PromptId::FirstObject:
        text = tr("Select the first object");
        break;
    case geom::PromptId::SecondObject:
        text = tr("Select the second object");
        break;
    case geom::PromptId::PolylineObject:
        text = tr("Select the polyline");
        break;
    case geom::PromptId::FilletRadius:
        text = tr("Specify the fillet radius (Enter to keep it)");
        break;
    case geom::PromptId::ChamferFirst:
        text = tr("Specify the first chamfer distance (Enter to keep it)");
        break;
    case geom::PromptId::ChamferSecond:
        text = tr("Specify the second chamfer distance (Enter: the same as the first)");
        break;
    case geom::PromptId::ChamferLength:
        text = tr("Specify the chamfer length on the first object (Enter to keep it)");
        break;
    case geom::PromptId::ChamferAngle:
        text = tr("Specify the chamfer angle from the first object (Enter to keep it)");
        break;
    case geom::PromptId::Columns:
        text = tr("Enter the number of columns (Enter to keep it)");
        break;
    case geom::PromptId::ColumnSpacing:
        text = tr("Specify the distance between columns, or the first corner of a cell");
        break;
    case geom::PromptId::Rows:
        text = tr("Enter the number of rows (Enter to keep it)");
        break;
    case geom::PromptId::RowSpacing:
        text = tr("Specify the distance between rows (Enter to keep it)");
        break;
    case geom::PromptId::Levels:
        text = tr("Enter the number of levels (Enter to keep it)");
        break;
    case geom::PromptId::LevelSpacing:
        text = tr("Specify the distance between levels (Enter to keep it)");
        break;
    case geom::PromptId::ArrayCenter:
        text = tr("Specify the center of the array");
        break;
    case geom::PromptId::Items:
        text = tr("Enter the number of items (Enter to keep it)");
        break;
    case geom::PromptId::FillAngle:
        text = tr("Specify the angle to fill, + counterclockwise, - clockwise (Enter to keep it)");
        break;
    case geom::PromptId::RotateItems:
        text = tr("Rotate the items as they are copied?");
        break;
    case geom::PromptId::GripStretch:
        text = tr("** STRETCH ** Specify the stretch point");
        break;
    case geom::PromptId::GripMove:
        text = tr("** MOVE ** Specify the move point");
        break;
    case geom::PromptId::GripRotate:
        text = tr("** ROTATE ** Specify the rotation angle");
        break;
    case geom::PromptId::GripScale:
        text = tr("** SCALE ** Specify the scale factor");
        break;
    case geom::PromptId::GripMirror:
        text = tr("** MIRROR ** Specify the second point");
        break;
    case geom::PromptId::MeasureOption:
        text = tr("Enter an option");
        break;
    case geom::PromptId::SelectArcOrCircle:
        text = tr("Select an arc or a circle");
        break;
    case geom::PromptId::SelectArcLineOrVertex:
        text = tr("Select an arc, a circle or a line, or Enter to specify the vertex");
        break;
    case geom::PromptId::SecondLine:
        text = tr("Select the second line");
        break;
    case geom::PromptId::AngleVertex:
        text = tr("Specify the vertex of the angle");
        break;
    case geom::PromptId::AngleFirstEnd:
        text = tr("Specify the first end point of the angle");
        break;
    case geom::PromptId::AngleSecondEnd:
        text = tr("Specify the second end point of the angle");
        break;
    case geom::PromptId::AreaFirstCorner:
        text = tr("Specify the first corner point");
        break;
    case geom::PromptId::AreaNextCorner:
        text = tr("Specify the next corner point or Enter for the total");
        break;
    case geom::PromptId::AreaObject:
        text = tr("Select an object");
        break;
    case geom::PromptId::FirstOrigin:
        text = tr("Specify the first extension line origin or Enter to select an object");
        break;
    case geom::PromptId::SecondOrigin:
        text = tr("Specify the second extension line origin");
        break;
    case geom::PromptId::SelectObject:
        text = tr("Select the object to dimension");
        break;
    case geom::PromptId::DimensionLine:
        text = tr("Specify the dimension line location");
        break;
    case geom::PromptId::ArcLocation:
        text = tr("Specify the dimension arc line location");
        break;
    case geom::PromptId::DimText:
        text = tr("Enter the dimension text (<> for the measurement)");
        break;
    case geom::PromptId::TextAngle:
        text = tr("Specify the angle of the dimension text");
        break;
    case geom::PromptId::DimRotation:
        text = tr("Specify the angle of the dimension line");
        break;
    case geom::PromptId::ReassociateOrigin:
        text = tr("Specify the point to associate the origin with (Enter: the next)");
        break;
    case geom::PromptId::UcsOrigin:
        text = tr("Specify the origin of the UCS (Enter: World)");
        break;
    case geom::PromptId::UcsNewOrigin:
        text = tr("Specify the new origin (Enter: the current one)");
        break;
    case geom::PromptId::UcsXAxisPoint:
        text = tr("Specify a point on the positive X axis");
        break;
    case geom::PromptId::UcsXYPoint:
        text = tr("Specify a point on the positive Y side of the XY plane");
        break;
    case geom::PromptId::UcsObject:
        text = tr("Select the object to align the UCS with");
        break;
    case geom::PromptId::UcsRotation:
        text = tr("Specify the rotation angle about the axis (Enter: 90)");
        break;
    case geom::PromptId::UcsZAxisPoint:
        text = tr("Specify a point on the positive Z axis (Enter: the current Z)");
        break;
    case geom::PromptId::UcsNamedOption:
        text = tr("Enter an option for the named UCS");
        break;
    case geom::PromptId::UcsName:
        text = tr("Enter the name of the UCS");
        break;
    case geom::PromptId::UcsReplace:
        text = tr("A UCS of this name exists. Replace it?");
        break;
    case geom::PromptId::PlanOption:
        text = tr("Plan view of the UCS (Enter: the current one)");
        break;
    case geom::PromptId::PlanName:
        text = tr("Enter the name of the UCS");
        break;
    case geom::PromptId::RegionKeepSources:
        text = tr("Keep the objects the regions are made of?");
        break;
    case geom::PromptId::SelectRegionsToSubtract:
        text = tr("Select the regions or solids to subtract");
        break;
    case geom::PromptId::SideLength:
        text = tr("Specify the length");
        break;
    case geom::PromptId::SideWidth:
        text = tr("Specify the width");
        break;
    case geom::PromptId::SolidHeight:
        text = tr("Specify the height");
        break;
    case geom::PromptId::AxisEndpoint:
        text = tr("Specify the axis endpoint");
        break;
    case geom::PromptId::TopRadius:
        text = tr("Specify the top radius");
        break;
    case geom::PromptId::TubeRadius:
        text = tr("Specify the tube radius");
        break;
    case geom::PromptId::TubeDiameter:
        text = tr("Specify the tube diameter");
        break;
    case geom::PromptId::AxisStart:
        text = tr("Specify the axis start point");
        break;
    case geom::PromptId::AxisObject:
        text = tr("Select a line for the axis");
        break;
    case geom::PromptId::RevolveAngle:
        text = tr("Specify the angle of revolution <360>");
        break;
    case geom::PromptId::SliceStart:
        text = tr("Specify the start point of the slicing plane");
        break;
    case geom::PromptId::ThirdPoint:
        text = tr("Specify the third point");
        break;
    case geom::PromptId::SlicePlanePoint:
        text = tr("Specify a point on the plane <0,0,0>");
        break;
    case geom::PromptId::SliceObject:
        text = tr("Select a planar object");
        break;
    case geom::PromptId::SliceSide:
        text = tr("Specify a point on the side to keep");
        break;
    case geom::PromptId::SelectEdge:
        text = tr("Select an edge (Enter to apply)");
        break;
    case geom::PromptId::SelectEdgeChain:
        text = tr("Select an edge chain (Enter to apply)");
        break;
    case geom::PromptId::Isolines:
        text = tr("Enter the number of isolines, 0 to 2047 (Enter to keep it)");
        break;
    // REQ-021-20, 22 (design 021 §5.10): MESHREGION.
    case geom::PromptId::SelectRegions:
        text = tr("Select regions");
        break;
    case geom::PromptId::MeshRegionOption:
        text = tr("Choose an option <exit>");
        break;
    case geom::PromptId::MeshCorner1:
        text = tr("Pick corner 1");
        break;
    case geom::PromptId::MeshCorner2:
        text = tr("Pick corner 2");
        break;
    case geom::PromptId::MeshCorner3:
        text = tr("Pick corner 3");
        break;
    case geom::PromptId::MeshCorner4:
        text = tr("Pick corner 4 <three corners>");
        break;
    case geom::PromptId::MeshDivisions1:
        text = tr("Enter the divisions along direction 1");
        break;
    case geom::PromptId::MeshDivisions2:
        text = tr("Enter the divisions along direction 2");
        break;
    case geom::PromptId::MeshElementType:
        text = tr("Choose the element <Quad>");
        break;
    case geom::PromptId::MeshMethod:
        text = tr("Choose the mesh method (Enter keeps it)");
        break;
    case geom::PromptId::MeshSize:
        text = tr("Enter the element size (Enter keeps it)");
        break;
    // REQ-026-18: MESHSOLID and MESHSWEEP.
    case geom::PromptId::SelectSolids:
        text = tr("Select solids");
        break;
    case geom::PromptId::MeshSolidOption:
        text = tr("Choose an option <exit>");
        break;
    case geom::PromptId::MeshSolidElement:
        text = tr("Choose the element (Enter keeps it)");
        break;
    case geom::PromptId::MeshLayers:
        text = tr("Enter the number of layers (Enter keeps it)");
        break;
    case geom::PromptId::MeshGrading:
        text = tr("Choose where the layers get thin (Enter keeps it)");
        break;
    case geom::PromptId::MeshGradingRatio:
        text = tr("Enter the ratio of the thickest layer to the thinnest");
        break;
    case geom::PromptId::MeshSweepMode:
        text = tr("Choose how the solid is swept (Enter keeps it)");
        break;
    case geom::PromptId::SweepDirectionStart:
        text = tr("Pick the first point of the sweep direction");
        break;
    case geom::PromptId::MeshSweepOption:
        text = tr("Choose the sweep <exit>");
        break;
    // REQ-027-03 to 06, 12, 13: the surfaces.
    case geom::PromptId::CreationMode:
        text = tr("Choose what to make (Enter keeps it)");
        break;
    case geom::PromptId::EdgeSurfCurve1:
        text = tr("Select curve 1 of the surface edges");
        break;
    case geom::PromptId::EdgeSurfCurve2:
        text = tr("Select curve 2 of the surface edges");
        break;
    case geom::PromptId::EdgeSurfCurve3:
        text = tr("Select curve 3 of the surface edges");
        break;
    case geom::PromptId::EdgeSurfCurve4:
        text = tr("Select curve 4 of the surface edges");
        break;
    case geom::PromptId::PlaneSurfFirstCorner:
        text = tr("Specify the first corner");
        break;
    case geom::PromptId::PlaneSurfOtherCorner:
        text = tr("Specify the other corner");
        break;
    case geom::PromptId::SelectFaces:
        text = tr("Select faces of solids");
        break;
    case geom::PromptId::SelectSurfaces:
        text = tr("Select surfaces");
        break;
    case geom::PromptId::MeshSurfaceOption:
        text = tr("Choose an option <exit>");
        break;
    case geom::PromptId::MeshSolidKind:
        text = tr("Choose the mesh type (Enter keeps it)");
        break;
    case geom::PromptId::MeshOrder: // REQ-028-13
        text = tr("Choose the element order (Enter keeps it)");
        break;
    case geom::PromptId::MeshFamily: // REQ-029-10
        text = tr("Choose the quadratic family (Enter keeps it)");
        break;
    }
    return text;
}

QString DraftingController::messageText(const geom::Message& message, const MeasureFormat& format)
{
    // REQ-018-05: the values measured, with the places and the unit.
    const auto value = [&](std::size_t i) {
        return i < message.values.size() ? message.values[i] : 0.0;
    };
    const QString unit = format.unit.isEmpty() ? QString() : QLatin1Char(' ') + format.unit;
    const auto length = [&](std::size_t i) { return fixed(value(i), format.decimals) + unit; };
    const auto angle = [&](std::size_t i) {
        return fixed(value(i), format.angleDecimals) + QChar(0x00B0);
    };
    const auto area = [&](std::size_t i) {
        return fixed(value(i), format.decimals) +
               (format.unit.isEmpty() ? QString() : unit + QChar(0x00B2));
    };
    switch (message.id) {
    case geom::MessageId::InvalidInput:
        return tr("Invalid input.");
    case geom::MessageId::UnknownCommand:
        return tr("Unknown command.");
    case geom::MessageId::NoPreviousPoint:
        return tr("There is no previous point.");
    case geom::MessageId::NeedTwoSegments:
        return tr("At least two segments are needed.");
    case geom::MessageId::NothingSelected:
        return tr("No object selected.");
    case geom::MessageId::PointsCreated:
        return tr("%n point(s) created.", nullptr, message.count);
    case geom::MessageId::LinesCreated:
        return tr("%n line(s) created.", nullptr, message.count);
    case geom::MessageId::PolylineCreated:
        return tr("Polyline created.");
    case geom::MessageId::EntitiesMoved:
        return tr("%n object(s) moved.", nullptr, message.count);
    case geom::MessageId::EntitiesCopied:
        return tr("%n copy(ies) created.", nullptr, message.count);
    case geom::MessageId::EntitiesErased:
        return tr("%n object(s) erased.", nullptr, message.count);
    case geom::MessageId::LockedSkipped:
        return tr("%n object(s) on locked or hidden layers left out.", nullptr, message.count);
    case geom::MessageId::CirclesCreated:
        return tr("%n circle(s) created.", nullptr, message.count);
    case geom::MessageId::ArcCreated:
        return tr("Arc created.");
    case geom::MessageId::EllipseCreated:
        return tr("Ellipse created.");
    case geom::MessageId::RectangleCreated:
        return tr("Rectangle created.");
    case geom::MessageId::PolygonCreated:
        return tr("Polygon created.");
    case geom::MessageId::SplineCreated:
        return tr("Spline created.");
    case geom::MessageId::ZeroLength:
        return tr("The size is zero or too small.");
    case geom::MessageId::Collinear:
        return tr("The points are on a line.");
    case geom::MessageId::Coincident:
        return tr("Two points coincide.");
    case geom::MessageId::BadRatio:
        return tr("The value is out of range.");
    case geom::MessageId::TooFewPoints:
        return tr("Too few points.");
    case geom::MessageId::OutOfPlane:
        return tr("The point is out of the plane.");
    case geom::MessageId::BadSides:
        return tr("The number of sides must be 3 to 1024.");
    case geom::MessageId::BadAngle:
        return tr("The angle makes no arc.");
    case geom::MessageId::EntitiesRotated:
        return tr("%n object(s) rotated.", nullptr, message.count);
    case geom::MessageId::EntitiesScaled:
        return tr("%n object(s) scaled.", nullptr, message.count);
    case geom::MessageId::EntitiesMirrored:
        return tr("%n object(s) mirrored.", nullptr, message.count);
    case geom::MessageId::OffsetCreated:
        return tr("%n offset(s) created.", nullptr, message.count);
    case geom::MessageId::OffsetVanishes:
        return tr("The offset vanishes at this distance.");
    case geom::MessageId::NotPlanar:
        return tr("The object is not planar.");
    case geom::MessageId::OnTheCurve:
        return tr("The point is on the object.");
    case geom::MessageId::EntitiesTrimmed:
        return tr("%n object(s) trimmed.", nullptr, message.count);
    case geom::MessageId::EntitiesExtended:
        return tr("%n object(s) extended.", nullptr, message.count);
    case geom::MessageId::NoCut:
        return tr("The object has no cutting edge there.");
    case geom::MessageId::OneCutOnClosed:
        return tr("A closed object needs two cuts.");
    case geom::MessageId::NotExtendable:
        return tr("The object cannot be extended.");
    case geom::MessageId::NoBoundary:
        return tr("The object does not reach a boundary edge.");
    case geom::MessageId::NothingToUndo:
        return tr("Nothing to undo.");
    case geom::MessageId::NotCoplanar:
        return tr("The objects are not in one plane.");
    case geom::MessageId::Parallel:
        return tr("The objects are parallel.");
    case geom::MessageId::TooLarge:
        return tr("The value is too large for the objects.");
    case geom::MessageId::NotSupported:
        return tr("This kind of object cannot be used here.");
    case geom::MessageId::NotAdjacent:
        return tr("Only adjacent pieces, or the end piece of an open polyline, can be used.");
    case geom::MessageId::CornersFilleted:
        return tr("%n corner(s) filleted.", nullptr, message.count);
    case geom::MessageId::CornersChamfered:
        return tr("%n corner(s) chamfered.", nullptr, message.count);
    case geom::MessageId::CornersTooShort:
        return tr("%n corner(s) too short.", nullptr, message.count);
    case geom::MessageId::ArrayCreated:
        return tr("%n copy(ies) made.", nullptr, message.count);
    case geom::MessageId::TooManyCopies:
        return tr("The array would make more than 1 000 000 objects.");
    case geom::MessageId::Exploded:
        return tr("%n object(s) exploded.", nullptr, message.count);
    case geom::MessageId::NotExploded:
        return tr("%n object(s) cannot be exploded.", nullptr, message.count);
    case geom::MessageId::Joined:
        return tr("%n object(s) joined into one.", nullptr, message.count);
    case geom::MessageId::JoinLeftOut:
        return tr("%n object(s) left out of the join.", nullptr, message.count);
    case geom::MessageId::Disassociated:
        return tr("%n dimension(s) disassociated.", nullptr, message.count);
    case geom::MessageId::DistanceMeasured:
        return tr("Distance = %1, Delta X = %2, Delta Y = %3, Delta Z = %4, Angle in XY plane = "
                  "%5, Angle from XY plane = %6")
            .arg(length(0), length(1), length(2), length(3), angle(4), angle(5));
    case geom::MessageId::RadiusMeasured:
        return tr("Radius = %1, Diameter = %2").arg(length(0), length(1));
    case geom::MessageId::AngleMeasured:
        return tr("Angle = %1").arg(angle(0));
    case geom::MessageId::AreaMeasured:
        return tr("Area = %1, Perimeter = %2").arg(area(0), length(1));
    case geom::MessageId::AreaTotal:
        return tr("Total area = %1").arg(area(0));
    case geom::MessageId::ClosedByChord:
        return tr("The object is open: its area is closed by the chord between its ends.");
    case geom::MessageId::NoArea:
        return tr("There is no area: fewer than three points, or all on a line.");
    case geom::MessageId::NotACurve:
        return tr("This object cannot be measured or dimensioned so.");
    case geom::MessageId::DimensionCreated:
        return tr("Dimension text = %1")
            .arg(static_cast<int>(value(1)) == static_cast<int>(geom::DimensionKind::Angular)
                     ? angle(0)
                     : length(0));
    case geom::MessageId::DimensionsSkipped:
        return tr("%n dimension(s) left out.", nullptr, message.count);
    case geom::MessageId::DimensionsReassociated:
        return tr("%n origin(s) associated again.", nullptr, message.count);
    case geom::MessageId::DimensionsDisassociated:
        return tr("%n dimension(s) no longer associated with their objects.", nullptr,
                  message.count);
    case geom::MessageId::UcsPointsInvalid:
        return tr("The points are the same or on a line: they give no UCS.");
    case geom::MessageId::UcsObjectNotPlanar:
        return tr("This object has no plane to align the UCS with.");
    case geom::MessageId::NoPreviousUcs:
        return tr("There is no previous UCS.");
    case geom::MessageId::UcsNameInvalid:
        return tr("Invalid name: it cannot be empty nor have any of < > / \\ \" : ; ? * | , = `.");
    case geom::MessageId::UcsNameReserved:
        return tr("\"World\" is reserved.");
    case geom::MessageId::UcsNameTaken:
        return tr("Another named UCS has this name.");
    case geom::MessageId::UcsUnknown:
        return tr("No named UCS is called \"%1\".")
            .arg(message.names.empty() ? QString() : QString::fromStdString(message.names[0]));
    case geom::MessageId::UcsList: {
        if (message.names.empty()) {
            return tr("There are no named UCS.");
        }
        QStringList names;
        for (const std::string& name : message.names) {
            names.append(QString::fromStdString(name));
        }
        return tr("Named UCS: %1").arg(names.join(QStringLiteral(", ")));
    }
    case geom::MessageId::RegionsCreated:
        return tr("%1 loop(s) extracted, %2 region(s) created.")
            .arg(static_cast<int>(value(0)))
            .arg(static_cast<int>(value(1)));
    case geom::MessageId::RegionsLeftOut:
        return tr("Objects left out: %1 not in a plane, %2 crossing themselves, %3 crossing "
                  "others, %4 not closed, %5 branched.")
            .arg(static_cast<int>(value(0)))
            .arg(static_cast<int>(value(1)))
            .arg(static_cast<int>(value(2)))
            .arg(static_cast<int>(value(3)))
            .arg(static_cast<int>(value(4)));
    case geom::MessageId::NoRegionsCreated:
        return tr("No closed loop found: no region created.");
    case geom::MessageId::RegionSourcesKept:
        return tr("%n object(s) kept: they have model assignments.", nullptr, message.count);
    case geom::MessageId::NotRegionsSkipped:
        return tr("%n object(s) that are not regions left out.", nullptr, message.count);
    case geom::MessageId::RegionsNotCoplanar:
        return tr("The regions are not in one plane.");
    case geom::MessageId::RegionBooleanEmpty:
        return tr("The result is empty: the regions were removed.");
    case geom::MessageId::RegionBooleanFailed:
        return tr("The operation on the regions failed.");
    case geom::MessageId::MassProperties:
        return tr("Area = %1, Perimeter = %2, Bounding box X: %3 to %4, Y: %5 to %6, Centroid = "
                  "(%7, %8), Moments of inertia X = %9, Y = %10, Product of inertia XY = %11, "
                  "Radii of gyration X = %12, Y = %13, Principal moments I = %14 along (%15, "
                  "%16), J = %17 along (%18, %19)")
            .arg(area(0), length(1), length(2), length(4), length(3), length(5), length(6),
                 length(7))
            .arg(fixed(value(8), format.decimals), fixed(value(9), format.decimals),
                 fixed(value(10), format.decimals), length(11), length(12),
                 fixed(value(13), format.decimals), fixed(value(15), 4), fixed(value(16), 4),
                 fixed(value(14), format.decimals))
            .arg(fixed(value(17), 4), fixed(value(18), 4));
    case geom::MessageId::RegionsSkipped:
        return tr("%n region(s) left out.", nullptr, message.count);
    case geom::MessageId::SolidsCreated:
        return tr("%n solid(s) created.", nullptr, message.count);
    case geom::MessageId::TubeTooLarge:
        return tr("The tube radius must be smaller than the torus radius.");
    case geom::MessageId::ProfilesLeftOut:
        return tr("Objects left out: %1 open, %2 not planar, %3 crossing themselves, %4 not "
                  "closed curves or regions, %5 with the direction in their plane, %6 with the "
                  "axis out of their plane, %7 crossed by the axis, %8 failed.")
            .arg(static_cast<int>(value(0)))
            .arg(static_cast<int>(value(1)))
            .arg(static_cast<int>(value(2)))
            .arg(static_cast<int>(value(3)))
            .arg(static_cast<int>(value(4)))
            .arg(static_cast<int>(value(5)))
            .arg(static_cast<int>(value(6)))
            .arg(static_cast<int>(value(7)));
    case geom::MessageId::MixedBoolean:
        return tr("Regions and solids cannot be combined: nothing was changed.");
    case geom::MessageId::NotSolidsSkipped:
        return tr("%n object(s) that are not solids left out.", nullptr, message.count);
    case geom::MessageId::SolidBooleanEmpty:
        return tr("The result is empty: the solids were removed.");
    case geom::MessageId::SolidBooleanFailed:
        return tr("The operation on the solids failed.");
    case geom::MessageId::SolidsSliced:
        return tr("%n solid(s) sliced.", nullptr, message.count);
    case geom::MessageId::SolidsNotSliced:
        return tr("%n solid(s) not crossed by the plane.", nullptr, message.count);
    case geom::MessageId::EdgesFilleted:
        return tr("%n edge(s) filleted.", nullptr, message.count);
    case geom::MessageId::EdgesChamfered:
        return tr("%n edge(s) chamfered.", nullptr, message.count);
    case geom::MessageId::SolidsSkipped:
        return tr("%n solid(s) left out.", nullptr, message.count);
    case geom::MessageId::BadIsolines:
        return tr("Requires an integer between 0 and 2047.");
    case geom::MessageId::IsolinesSet:
        return tr("%n isoline(s) per direction.", nullptr, message.count);
    case geom::MessageId::MeshCornersOneRegion:
        return tr("Pick the corners of one region at a time.");
    case geom::MessageId::MeshCornerOffBoundary:
        return tr("The point is not on the outer boundary of the region.");
    case geom::MessageId::BadDivisions:
        return tr("Requires a whole number of 1 or more.");
    case geom::MessageId::BadSize:
        return tr("Requires a number greater than 0.");
    // REQ-026-05, 17, 18: MESHSOLID and MESHSWEEP.
    case geom::MessageId::SolidMeshOptionsSet:
        return tr("Mesh options of %n solid(s) set.", nullptr, message.count);
    case geom::MessageId::SolidsNotSweepable:
        return tr("%n solid(s) that cannot be swept: cut them into simpler parts with SLICE.",
                  nullptr, message.count);
    case geom::MessageId::SweepModeMissing:
        return tr("%n solid(s) that cannot be swept that way.", nullptr, message.count);
    case geom::MessageId::SweepsSet:
        return tr("Sweep of %n region(s) set.", nullptr, message.count);
    case geom::MessageId::SweepsRemoved:
        return tr("Sweep of %n region(s) removed.", nullptr, message.count);
    case geom::MessageId::SweepDirectionInPlane:
        return tr("%n region(s) left out: the direction lies in their plane.", nullptr,
                  message.count);
    case geom::MessageId::SweepAxisOutOfPlane:
        return tr("%n region(s) left out: the axis is not in their plane.", nullptr, message.count);
    case geom::MessageId::SweepAxisCrosses:
        return tr("%n region(s) left out: the axis crosses them.", nullptr, message.count);
    case geom::MessageId::BadGradingRatio:
        return tr("Requires a number of 1 or more.");
    case geom::MessageId::SurfacesCreated:
        return tr("%n surface(s) created.", nullptr, message.count);
    case geom::MessageId::SurfacesSkipped:
        return tr("%n surface(s) left out.", nullptr, message.count);
    case geom::MessageId::NotSurfacesSkipped:
        return tr("%n object(s) that are not surfaces left out.", nullptr, message.count);
    case geom::MessageId::SurfaceMeshOptionsSet:
        return tr("Mesh options of %n surface(s) set.", nullptr, message.count);
    case geom::MessageId::EdgeSurfCount:
        return tr("Requires four curves.");
    case geom::MessageId::EdgeSurfGap:
        // The end that meets no other, in the WCS.
        return tr("The curves do not meet end to end: the end at %1, %2, %3 meets no other.")
            .arg(fixed(value(0), format.decimals), fixed(value(1), format.decimals),
                 fixed(value(2), format.decimals));
    case geom::MessageId::EdgeSurfDegenerate:
        return tr("A curve has no length, or two curves are the same.");
    case geom::MessageId::EdgeSurfFailed:
        return tr("The surface could not be made.");
    case geom::MessageId::FacesExtracted:
        return tr("%n face(s) extracted.", nullptr, message.count);
    case geom::MessageId::MeshOrderLinear: // REQ-028-13
        return tr("Element order: linear.");
    case geom::MessageId::MeshOrderQuadratic:
        return tr("Element order: quadratic.");
    case geom::MessageId::MeshFamilySerendipity: // REQ-029-10
        return tr("Quadratic family: Serendipity.");
    case geom::MessageId::MeshFamilyLagrange:
        return tr("Quadratic family: Lagrange.");
    case geom::MessageId::MeshOptionsSet:
        return tr("Mesh options of %n region(s) set.", nullptr, message.count);
    case geom::MessageId::MeshRegionHoles:
        return tr("%n region(s) with holes: they are not meshed structured.", nullptr,
                  message.count);
    case geom::MessageId::MeshCornersFound:
        return tr("%1 corner(s) found: pick 3 or 4 with Corners.").arg(static_cast<int>(value(0)));
    case geom::MessageId::SolidMassProperties: {
        // REQ-019b-17: the lines of MASSPROP, in the current UCS.
        const auto number = [&](std::size_t i) { return fixed(value(i), format.decimals); };
        const auto triple = [&](std::size_t i) {
            return QStringLiteral("%1, %2, %3").arg(number(i), number(i + 1), number(i + 2));
        };
        const auto direction = [&](std::size_t i) {
            return QStringLiteral("[%1 %2 %3]")
                .arg(fixed(value(i), 4), fixed(value(i + 1), 4), fixed(value(i + 2), 4));
        };
        return tr("Mass = %1, Volume = %2, Surface area = %3, Bounding box X: %4 to %5, Y: %6 "
                  "to %7, Z: %8 to %9")
                   .arg(number(0), number(1), number(2), length(3), length(6), length(4), length(7),
                        length(5), length(8)) +
               QLatin1Char('\n') +
               tr("Centroid = (%1), Moments of inertia X, Y, Z = %2, Products of inertia XY, "
                  "YZ, ZX = %3, Radii of gyration X, Y, Z = %4")
                   .arg(triple(9), triple(12), triple(15), triple(18)) +
               QLatin1Char('\n') +
               tr("Principal moments and X-Y-Z directions about centroid: I = %1 along %2, J = "
                  "%3 along %4, K = %5 along %6")
                   .arg(number(21), direction(24), number(22), direction(27), number(23),
                        direction(30));
    }
    }
    return {};
}

QString DraftingController::optionText(geom::OptionId option)
{
    switch (option) {
    case geom::OptionId::Undo:
        return tr("Undo (U)");
    case geom::OptionId::Close:
        return tr("Close (C)");
    case geom::OptionId::Diameter:
        return tr("Diameter (D)");
    case geom::OptionId::TwoPoint:
        return tr("2P");
    case geom::OptionId::ThreePoint:
        return tr("3P");
    case geom::OptionId::Center:
        return tr("Center (C)");
    case geom::OptionId::End:
        return tr("End (E)");
    case geom::OptionId::Angle:
        return tr("Angle (A)");
    case geom::OptionId::Length:
        return tr("chord Length (L)");
    case geom::OptionId::Radius:
        return tr("Radius (R)");
    case geom::OptionId::Direction:
        return tr("Direction (D)");
    case geom::OptionId::Arc:
        return tr("Arc (A)");
    case geom::OptionId::Inscribed:
        return tr("Inscribed in circle (I)");
    case geom::OptionId::Circumscribed:
        return tr("Circumscribed about circle (C)");
    case geom::OptionId::Edge:
        return tr("Edge (E)");
    case geom::OptionId::Method:
        return tr("Method (M)");
    case geom::OptionId::Fit:
        return tr("Fit (F)");
    case geom::OptionId::ControlVertices:
        return tr("CV");
    case geom::OptionId::Degree:
        return tr("Degree (D)");
    case geom::OptionId::Line:
        return tr("Line (L)");
    case geom::OptionId::SecondPoint:
        return tr("Second pt (S)");
    case geom::OptionId::Reference:
        return tr("Reference (R)");
    case geom::OptionId::Copy:
        return tr("Copy (C)");
    case geom::OptionId::Yes:
        return tr("Yes (Y)");
    case geom::OptionId::No:
        return tr("No (N)");
    case geom::OptionId::Through:
        return tr("Through (T)");
    case geom::OptionId::Erase:
        return tr("Erase (E)");
    case geom::OptionId::Fence:
        return tr("Fence (F)");
    case geom::OptionId::Polyline:
        return tr("Polyline (P)");
    case geom::OptionId::Distance:
        return tr("Distance (D)");
    case geom::OptionId::Fillet:
        return tr("Fillet (F)");
    case geom::OptionId::Chamfer:
        return tr("Chamfer (C)");
    case geom::OptionId::BasePoint:
        return tr("Base point (B)");
    case geom::OptionId::Exit:
        return tr("eXit (X)");
    case geom::OptionId::Area:
        return tr("ARea (AR)");
    case geom::OptionId::Object:
        return tr("Object (O)");
    case geom::OptionId::AddArea:
        return tr("Add area (A)");
    case geom::OptionId::SubtractArea:
        return tr("Subtract area (S)");
    case geom::OptionId::Text:
        return tr("Text (T)");
    case geom::OptionId::Horizontal:
        return tr("Horizontal (H)");
    case geom::OptionId::Vertical:
        return tr("Vertical (V)");
    case geom::OptionId::Rotated:
        return tr("Rotated (R)");
    case geom::OptionId::World:
        return tr("World (W)");
    case geom::OptionId::Origin:
        return tr("Origin (O)");
    case geom::OptionId::ObjectPlane:
        return tr("Object (OB)");
    case geom::OptionId::View:
        return tr("View (V)");
    case geom::OptionId::AxisX:
        return tr("X");
    case geom::OptionId::AxisY:
        return tr("Y");
    case geom::OptionId::AxisZ:
        return tr("Z");
    case geom::OptionId::ZAxis:
        return tr("ZAxis (ZA)");
    case geom::OptionId::Previous:
        return tr("Previous (P)");
    case geom::OptionId::Named:
        return tr("Named (NA)");
    case geom::OptionId::Restore:
        return tr("Restore (R)");
    case geom::OptionId::Save:
        return tr("Save (S)");
    case geom::OptionId::Delete:
        return tr("Delete (D)");
    case geom::OptionId::List:
        return tr("? (list)");
    case geom::OptionId::Current:
        return tr("Current (C)");
    case geom::OptionId::KeepSources:
        return tr("Keep objects (K)");
    case geom::OptionId::Cube:
        return tr("Cube (C)");
    case geom::OptionId::SideLength:
        return tr("Length (L)");
    case geom::OptionId::AxisEndpoint:
        return tr("Axis endpoint (A)");
    case geom::OptionId::TopRadius:
        return tr("Top radius (T)");
    case geom::OptionId::PlaneXY:
        return tr("XY");
    case geom::OptionId::PlaneYZ:
        return tr("YZ");
    case geom::OptionId::PlaneZX:
        return tr("ZX");
    case geom::OptionId::BothSides:
        return tr("keep Both sides (B)");
    case geom::OptionId::Chain:
        return tr("Chain (C)");
    case geom::OptionId::Corners:
        return tr("Corners (C)");
    case geom::OptionId::Divisions:
        return tr("Divisions (D)");
    case geom::OptionId::ElementType:
        return tr("Type (T)");
    case geom::OptionId::Auto:
        return tr("Auto (A)");
    case geom::OptionId::Quad:
        return tr("Quad (Q)");
    case geom::OptionId::Tri:
        return tr("Tri (T)");
    case geom::OptionId::Size:
        return tr("Size (S)");
    case geom::OptionId::Free:
        return tr("Free (F)");
    case geom::OptionId::Structured:
        return tr("Structured (S)");
    case geom::OptionId::Element:
        return tr("Element (E)");
    case geom::OptionId::Layers:
        return tr("Layers (L)");
    case geom::OptionId::Grading:
        return tr("Grading (G)");
    case geom::OptionId::SweepMode:
        return tr("sWeep (W)");
    case geom::OptionId::Hexahedra:
        return tr("Hexahedra (H)");
    case geom::OptionId::Prisms:
        return tr("Prisms (P)");
    case geom::OptionId::GradeNone:
        return tr("None (N)");
    case geom::OptionId::GradeStart:
        return tr("Start (S)");
    case geom::OptionId::GradeEnd:
        return tr("End (E)");
    case geom::OptionId::GradeBoth:
        return tr("Both ends (B)");
    case geom::OptionId::Extrusion:
        return tr("Extrusion (E)");
    case geom::OptionId::Revolution:
        return tr("Revolution (R)");
    case geom::OptionId::RemoveSweep:
        return tr("remove the sweep (X)");
    case geom::OptionId::Mode:
        return tr("Mode (MO)");
    case geom::OptionId::ModeSolid:
        return tr("Solid (SO)");
    case geom::OptionId::ModeSurface:
        return tr("Surface (SU)");
    case geom::OptionId::MeshKind:
        return tr("mesh Type (T)");
    case geom::OptionId::KindSweep:
        return tr("Sweep (SW)");
    case geom::OptionId::KindSurface:
        return tr("Surface mesh (SU)");
    case geom::OptionId::KindTetrahedra: // REQ-037-01
        return tr("Tetrahedra (T)");
    case geom::OptionId::OrderLinear: // REQ-028-13
        return tr("Linear (L)");
    case geom::OptionId::OrderQuadratic:
        return tr("Quadratic (Q)");
    case geom::OptionId::OrderFamily: // REQ-029-10
        return tr("Family (F)");
    case geom::OptionId::FamilySerendipity:
        return tr("Serendipity (S)");
    case geom::OptionId::FamilyLagrange:
        return tr("Lagrange (L)");
    }
    return {};
}

} // namespace fem::app
