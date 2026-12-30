#include "model_controller.hpp"

#include "engine_text.hpp"
#include "section_geometry.hpp"
#include "shell_text.hpp"

#include <fem/core/element_type.hpp>
#include <fem/setup/editing.hpp>

#include <QUndoCommand>
#include <QUndoStack>

#include <algorithm>
#include <utility>
#include <variant>
#include <vector>

namespace fem::app {

// REQ-010-23: one edit of the document in the undo stack shared with the
// drawing. Unlike a drafting command, the edit is not applied yet when it
// is pushed: the first redo applies it.
class DocumentUndoCommand : public QUndoCommand
{
public:
    DocumentUndoCommand(ModelController& controller, setup::DocumentEdit edit, const QString& text,
                        QUndoCommand* parent = nullptr)
        : QUndoCommand(text, parent)
        , m_controller(controller)
        , m_edit(std::move(edit))
    {}

    void undo() override
    {
        m_controller.m_document.revert(m_edit);
        m_controller.changed();
    }

    void redo() override
    {
        m_controller.m_document.apply(m_edit);
        m_controller.changed();
    }

private:
    ModelController& m_controller;
    setup::DocumentEdit m_edit;
};

ModelController::ModelController(QUndoStack* undo, const geom::Drawing& drawing, QObject* parent)
    : QObject(parent)
    , m_undo(undo)
    , m_drawing(drawing)
{
    m_symbolTimer.setSingleShot(true);
    m_symbolTimer.setInterval(0);
    connect(&m_symbolTimer, &QTimer::timeout, this, &ModelController::rebuildSymbols);
    // The drawing shares the undo stack: its edits move the symbols too.
    connect(m_undo, &QUndoStack::indexChanged, this, &ModelController::scheduleSymbols);
}

void ModelController::setSymbolOptions(SymbolOptions options)
{
    const bool sameModel = options.axes == m_symbolOptions.axes &&
                           options.axesOf == m_symbolOptions.axesOf &&
                           options.shellAxesOf == m_symbolOptions.shellAxesOf;
    m_symbolOptions = std::move(options);
    // Feature 012 (NFR-012-02): only the loads or the reactions changed: no
    // rebuild of the model's symbols, unless one is due anyway.
    if (sameModel && m_modelSymbols && !m_symbolTimer.isActive()) {
        m_symbols = std::make_shared<const render::SymbolSet>(
            withResults(*m_modelSymbols, m_symbolOptions));
        emit symbolsChanged();
        return;
    }
    scheduleSymbols();
}

void ModelController::scheduleSymbols()
{
    // Many changes in one turn (an edit and its index) build them once.
    m_symbolTimer.start();
}

void ModelController::rebuildSymbols()
{
    m_symbolTimer.stop();
    SymbolOptions model = m_symbolOptions;
    model.loadsShown = true;
    model.reactionForces.clear();
    model.reactionMoments.clear();
    m_modelSymbols = std::make_shared<const render::SymbolSet>(
        buildSymbols(m_document, m_drawing, m_mesh, model));
    m_symbols =
        std::make_shared<const render::SymbolSet>(withResults(*m_modelSymbols, m_symbolOptions));
    emit symbolsChanged();
}

bool ModelController::push(const setup::EditResult& edit, const QString& text)
{
    if (!edit) {
        emit refused(edit.error());
        return false;
    }
    push(*edit, text);
    return true;
}

void ModelController::push(setup::DocumentEdit edit, const QString& text)
{
    if (edit.empty()) {
        return;
    }
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): the stack takes it.
    m_undo->push(new DocumentUndoCommand(*this, std::move(edit), text));
}

setup::FollowReport
ModelController::followEntities(std::span<const geom::Derivation> derived,
                                std::span<const std::pair<geom::EntityId, geom::EntityId>> copies,
                                QUndoCommand* parent)
{
    setup::Followed followed = setup::followEntities(m_document, derived, &m_drawing, copies);
    if (!followed.edit.empty()) {
        // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by its parent.
        new DocumentUndoCommand(*this, std::move(followed.edit), tr("targets"), parent);
    }
    return followed.report;
}

setup::Targets ModelController::targetsFrom(std::span<const geom::EntityId> entities,
                                            const render::SelectionItems& picked, bool withRegions,
                                            std::span<const core::FaceRef> faces, bool withSolids,
                                            bool withSurfaces) const
{
    setup::Targets targets;
    if (!entities.empty()) {
        // REQ-018-18, REQ-019-28, REQ-019b-24: the dimensions, the regions
        // and the solids of the selection are left out, but where they are
        // taken (REQ-024-06, REQ-026-20).
        const auto taken = [&](const geom::Entity& entity) {
            if (const auto* region = std::get_if<geom::RegionEntity>(&entity.shape)) {
                return withRegions || (withSolids && region->mesh.sweep.has_value());
            }
            // REQ-035-03, 13: the surfaces and the solids meshed as surfaces
            // where shells are taken.
            if (geom::isSurface(entity)) {
                return withSurfaces;
            }
            if (geom::isSolid(entity)) {
                return withSolids || (withSurfaces && takesShells(entity));
            }
            return !geom::isDimension(entity);
        };
        for (const geom::EntityId id : entities) {
            const geom::Entity* entity = m_drawing.find(id);
            if (entity == nullptr || taken(*entity)) {
                targets.entities.push_back(id);
            }
        }
        return targets;
    }
    if (!m_mesh.mesh) {
        return targets;
    }
    const core::Mesh& mesh = *m_mesh.mesh;
    for (const int e : picked[render::SelectionKind::Element]) {
        if (e >= 0 && e < mesh.elementCount()) {
            targets.elements.push_back(mesh.elementId(e));
        }
    }
    for (const int n : picked[render::SelectionKind::Node]) {
        if (n >= 0 && n < mesh.nodeCount()) {
            targets.nodes.push_back(mesh.nodeId(n));
        }
    }
    for (const core::FaceRef& f : faces) {
        if (f.element >= 0 && f.element < mesh.elementCount()) {
            targets.faces.push_back({.element = mesh.elementId(f.element), .face = f.face});
        }
    }
    targets.meshGeneration = m_mesh.generation;
    return targets;
}

bool ModelController::meshHasSolids() const
{
    if (!m_mesh.mesh) {
        return false;
    }
    const core::Mesh& mesh = *m_mesh.mesh;
    for (core::ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        if (core::elementTypeInfo(mesh.elementType(e)).dimension == 3) {
            return true;
        }
    }
    return false;
}

bool ModelController::meshInStep() const noexcept
{
    return m_mesh.mesh && m_mesh.drawingRevision &&
           *m_mesh.drawingRevision == m_drawing.geometryRevision();
}

bool ModelController::hasAssignment(geom::EntityId entity) const
{
    return std::ranges::any_of(m_document.items(), [entity](const setup::Item& item) {
        const setup::Targets* targets = setup::targetsOf(item);
        return targets != nullptr &&
               (std::ranges::find(targets->entities, entity) != targets->entities.end() ||
                std::ranges::find(targets->solidFaces, entity, &setup::SolidFaceTarget::solid) !=
                    targets->solidFaces.end() ||
                std::ranges::find(targets->surfaceEdges, entity,
                                  &setup::SurfaceEdgeTarget::surface) !=
                    targets->surfaceEdges.end());
    });
}

std::vector<setup::GroupTarget> ModelController::meshGroups(int dimension) const
{
    std::vector<setup::GroupTarget> groups;
    if (m_mesh.mesh) {
        for (const core::Group& group : m_mesh.mesh->groups()) {
            if (group.dimension == dimension) {
                groups.push_back({.name = group.name, .dimension = group.dimension});
            }
        }
    }
    return groups;
}

std::optional<setup::ItemId> ModelController::add(setup::Item item, const QString& text)
{
    const setup::EditResult edit = setup::addItem(m_document, std::move(item));
    if (!edit || edit->added.empty()) {
        if (!edit) {
            emit refused(edit.error());
        }
        return std::nullopt;
    }
    const setup::ItemId id = setup::idOf(edit->added.front());
    push(*edit, text);
    return id;
}

std::optional<QString>
ModelController::setSolidFromPolylines(setup::ItemId id, std::span<const geom::EntityId> entities)
{
    const setup::Item* item = m_document.find(id);
    const auto* section = item != nullptr ? std::get_if<setup::SectionItem>(item) : nullptr;
    if (section == nullptr) {
        return tr("The item is not a section.");
    }
    auto made = solidFromPolylines(m_drawing, entities);
    if (auto* problem = std::get_if<std::string>(&made)) {
        return engineText(*problem);
    }
    auto solid = std::get<core::SolidPolygon>(std::move(made));
    // The mesh size of a polygon edited before is kept.
    if (section->data.shape) {
        if (const auto* former = std::get_if<core::SolidPolygon>(&*section->data.shape)) {
            solid.meshSize = former->meshSize;
        }
    }
    // A shape and generic properties together are a problem of the model:
    // only the name stays.
    setup::SectionItem changed{.id = section->id, .data = {}};
    changed.data.name = section->data.name;
    changed.data.shape = std::move(solid);
    push(setup::changeItem(m_document, changed), tr("section from polylines"));
    return std::nullopt;
}

void ModelController::meshGenerated(const std::shared_ptr<const render::MeshScene>& scene,
                                    std::shared_ptr<const mesher::LineMeshMap> map,
                                    std::uint64_t revision)
{
    // Design §5.8: every new mesh is a new generation; picked targets of the
    // former one become stale (REQ-010-13).
    m_mesh.mesh = scene ? scene->sharedMesh() : nullptr;
    m_mesh.map = std::move(map);
    ++m_mesh.generation;
    m_mesh.drawingRevision = revision;
    emit meshChanged();
    scheduleSymbols();
}

void ModelController::meshImported(const std::shared_ptr<const render::MeshScene>& scene)
{
    m_mesh.mesh = scene ? scene->sharedMesh() : nullptr;
    m_mesh.map = nullptr;
    ++m_mesh.generation;
    m_mesh.drawingRevision.reset();
    emit meshChanged();
    scheduleSymbols();
}

void ModelController::restore(const io::Project& project,
                              const std::shared_ptr<const render::MeshScene>& scene)
{
    m_undo->clear();
    const setup::Document& document = project.document;
    m_document.restore({document.items().begin(), document.items().end()}, document.lastId(),
                       document.units(), document.activeCase(), document.analysis());

    m_mesh = setup::MeshContext{};
    m_mesh.generation = project.meshGeneration;
    if (project.mesh && *project.mesh < project.meshes.size()) {
        const io::ProjectMesh& saved = project.meshes.at(*project.mesh);
        m_mesh.mesh = scene ? scene->sharedMesh() : saved.mesh;
        m_mesh.map = saved.map;
        // An imported mesh has no revision of the drawing.
        if (saved.map) {
            m_mesh.drawingRevision =
                project.meshCurrent ? m_drawing.geometryRevision() : kNeverRevision;
        }
    }

    m_results = setup::ResultSet{};
    const setup::AnalysedState now = state();
    const setup::AnalysedState never{.documentRevision = kNeverRevision,
                                     .drawingRevision = kNeverRevision,
                                     .meshGeneration = now.meshGeneration};
    for (const io::ProjectResult& saved : project.results) {
        const setup::AnalysedState& stateNow = saved.current ? now : never;
        if (saved.result.use_count() == 1) {
            // Design §12, item 8: held by the project opened alone, and made
            // mutable by the io; taken over, not copied.
            const auto owned = std::const_pointer_cast<setup::AnalysisResult>(saved.result);
            owned->state = stateNow;
            m_results.put(owned);
        } else {
            setup::AnalysisResult result = *saved.result;
            result.state = stateNow;
            m_results.put(std::move(result));
        }
    }

    emit documentChanged();
    emit meshChanged();
    emit resultsChanged();
    scheduleSymbols();
}

io::Project ModelController::snapshot() const
{
    io::Project project;
    project.drawing = m_drawing;
    project.document = m_document;
    if (m_mesh.mesh) {
        project.meshes.push_back(io::ProjectMesh{.mesh = m_mesh.mesh, .map = m_mesh.map});
        project.mesh = 0;
    }
    project.meshGeneration = m_mesh.generation;
    project.meshCurrent = meshInStep();
    const setup::AnalysedState now = state();
    for (const setup::AnalysisResult& result : m_results.all()) {
        const bool known =
            std::ranges::any_of(project.meshes, [&result](const io::ProjectMesh& saved) {
                return saved.mesh == result.mesh;
            });
        if (result.mesh && !known) {
            project.meshes.push_back(io::ProjectMesh{.mesh = result.mesh, .map = nullptr});
        }
        // Design §12, item 8: shared, not copied.
        project.results.push_back(
            io::ProjectResult{.result = m_results.share(result.item),
                              .current = setup::ResultSet::isCurrent(result, now)});
    }
    return project;
}

void ModelController::changed()
{
    // REQ-011-11: the results of the items that left the document go too.
    std::vector<setup::ItemId> gone;
    for (const setup::AnalysisResult& r : m_results.all()) {
        if (m_document.find(r.item) == nullptr) {
            gone.push_back(r.item);
        }
    }
    for (const setup::ItemId item : gone) {
        m_results.erase(item);
    }
    emit documentChanged();
    if (!gone.empty()) {
        emit resultsChanged();
    }
    scheduleSymbols();
}

void ModelController::setAnalysis(const setup::AnalysisSettings& settings)
{
    push(setup::changeAnalysis(m_document, settings), tr("analysis settings"));
}

setup::AnalysedState ModelController::state() const noexcept
{
    return {.documentRevision = m_document.revision(),
            // REQ-018-33: the dimensions leave the results current.
            .drawingRevision = m_drawing.geometryRevision(),
            .meshGeneration = m_mesh.generation};
}

void ModelController::caseFinished(const setup::CaseOutcome& outcome)
{
    if (outcome.result && m_document.find(outcome.result->item) != nullptr) {
        m_results.put(*outcome.result);
    }
    emit resultsChanged();
}

} // namespace fem::app
