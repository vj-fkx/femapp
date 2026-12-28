#include "result_view.hpp"

#include "analysis_text.hpp"
#include "model_controller.hpp"
#include "section_outlines.hpp"
#include "shell_text.hpp"
#include "symbol_builder.hpp"

#include <fem/core/bar_geometry.hpp>

#include <QThread>
#include <QUndoStack>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <variant>

namespace fem::app {

namespace {

// REQ-033-12: the mode `mode` (clamped) of a modal result; nullptr for
// another result, or without modes.
const core::VibrationMode* vibrationMode(const setup::AnalysisResult& result, int mode)
{
    const auto* modal = std::get_if<core::ModalResult>(&result.data);
    if (modal == nullptr || modal->modes.empty()) {
        return nullptr;
    }
    return &modal->modes[static_cast<std::size_t>(
        std::clamp(mode, 0, static_cast<int>(modal->modes.size()) - 1))];
}

// The fields of a result without modes.
core::ResultFields noMode(const setup::AnalysisResult& result)
{
    return core::ResultFields{.mesh = result.mesh,
                              .displacements = {},
                              .rotations = {},
                              .beams = {},
                              .axialForce = {},
                              .mode = true};
}

// The fields of a result: its static result, or one of its modes or
// instants.
core::ResultFields fieldsFor(const setup::AnalysisResult& result, int mode)
{
    if (const auto* modes = std::get_if<core::BucklingResult>(&result.data)) {
        if (modes->modes.empty()) {
            return noMode(result);
        }
        const auto index = static_cast<std::size_t>(
            std::clamp(mode, 0, static_cast<int>(modes->modes.size()) - 1));
        return core::fieldsOf(result.mesh, modes->modes[index]);
    }
    if (const core::VibrationMode* chosen = vibrationMode(result, mode)) {
        return core::fieldsOf(result.mesh, *chosen);
    }
    if (isModeShape(result)) {
        return noMode(result);
    }
    if (const core::StaticResult* solved = staticOf(result, mode)) {
        return core::fieldsOf(*solved);
    }
    return {};
}

// The table of the elements of `role`: how many nodes each has, without the
// values.
template <class Tensors>
void coverElements(Tensors& tensors, const core::Mesh& mesh,
                   const std::vector<core::ElementRole>& roles, core::ElementRole role)
{
    if (std::ranges::find(roles, role) == roles.end()) {
        return;
    }
    tensors.offsets.reserve(roles.size() + 1);
    tensors.offsets.push_back(0U);
    for (core::ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        const bool covered = roles[static_cast<std::size_t>(e)] == role;
        tensors.offsets.push_back(
            tensors.offsets.back() +
            (covered ? static_cast<std::uint32_t>(mesh.elementNodes(e).size()) : 0U));
    }
}

// REQ-033-12: PreparedResult::modeShape, from the roles of the elements in
// the analysis, and the fields without the lines that are no bars.
void makeModeShape(PreparedResult& out)
{
    const auto* modal = std::get_if<core::ModalResult>(&out.result->data);
    const core::VibrationMode* mode = vibrationMode(*out.result, out.mode);
    if (modal == nullptr || mode == nullptr || !out.result->mesh) {
        return;
    }
    const core::Mesh& mesh = *out.result->mesh;
    if (modal->roles.size() != static_cast<std::size_t>(mesh.elementCount())) {
        return;
    }
    auto shape = std::make_shared<core::StaticResult>();
    shape->mesh = out.result->mesh;
    shape->displacements = mode->displacements;
    coverElements(shape->planes, mesh, modal->roles, core::ElementRole::Plane);
    coverElements(shape->solids, mesh, modal->roles, core::ElementRole::Solid);
    coverElements(shape->shells, mesh, modal->roles, core::ElementRole::Shell);
    // The trusses by axialForce, as in a static result; no force is offered.
    shape->axialForce.assign(modal->roles.size(), std::numeric_limits<double>::quiet_NaN());
    for (std::size_t e = 0; e < modal->roles.size(); ++e) {
        if (modal->roles[e] == core::ElementRole::Truss) {
            shape->axialForce[e] = 0.0;
        }
    }
    out.fields.axialForce = shape->axialForce;
    out.fields.mode = false;
    out.modeShape = std::move(shape);
}

// What the scenes of the 2D and 3D elements are made from.
const core::StaticResult* continuumOf(const PreparedResult& prepared)
{
    return prepared.modeShape ? prepared.modeShape.get()
                              : staticOf(*prepared.result, prepared.mode);
}

TransientRanges::Key rangeKey(core::ResultQuantity quantity,
                              core::Averaging averaging = core::Averaging::Nodal,
                              core::ShellSide side = core::ShellSide::Top)
{
    return {.quantity = quantity, .averaging = averaging, .side = side};
}

// REQ-013-01, 04, 05: the diagram of `force` (none: no diagram).
void makeDiagram(PreparedResult& out, std::optional<core::ResultQuantity> force,
                 setup::UnitSystem units)
{
    out.diagram.reset();
    out.diagramLabels.clear();
    out.diagramUnits = units;
    out.diagramField = {};
    out.extremes.clear();
    out.diagramAutoScale = 1.0;
    if (!force) {
        return;
    }
    out.diagramField = core::sampleField(out.fields, *out.shape, *force);
    out.extremes = core::barExtremes(out.fields, *out.shape, out.diagramField);
    out.diagram = render::buildDiagramScene(*out.shape, out.diagramField);
    out.diagramAutoScale = render::diagramAutoScale(*out.shape, out.diagramField);
    if (out.ranges) {
        // REQ-034-15: from the largest ordinate of all the instants.
        const auto range = out.ranges->range(rangeKey(*force));
        const double largest =
            range ? std::max(std::abs(range->first), std::abs(range->second)) : 0.0;
        const core::BoundingBox& bounds = out.shape->bounds;
        const double side = bounds.empty ? 0.0 : (bounds.max - bounds.min).maxCoeff();
        out.diagramAutoScale =
            largest > 0.0 && side > 0.0 ? render::kDiagramScaleFraction * side / largest : 1.0;
    }
    // NFR-013-01: the labels too, off the thread of the interface (two per
    // bar and its extremes: too many to make there).
    DiagramLabelInput in;
    in.result = out.result.get();
    in.fields = &out.fields;
    in.shape = out.shape.get();
    in.field = &out.diagramField;
    in.extremes = out.extremes;
    in.settings.diagram = force;
    in.settings.diagramLabels = true;
    in.units = units;
    out.diagramLabels = diagramAnnotations(in);
}

// REQ-013-08: the outline of each bar of the samples, by the section of its
// element in the model as it is now.
std::vector<render::SectionOutline> outlinesOf(const SectionSource& source,
                                               const core::ShapeSamples& shape)
{
    const setup::BuildResult built =
        setup::buildModel(source.document, source.drawing, source.mesh, {});
    const auto geometry = core::geometryOf(built.model);
    if (!geometry) {
        return std::vector<render::SectionOutline>(shape.bars.size());
    }
    return barOutlines(built.model.sections, geometry->sections, shape);
}

// REQ-013-07, 09: the sections, colored by the quantity of the colors, with
// the outlines given or those of the model.
void makeSections(PreparedResult& out, const SectionSource* source,
                  std::shared_ptr<const std::vector<render::SectionOutline>> outlines = nullptr)
{
    out.sections.reset();
    out.sectionValues.reset();
    out.outlines = std::move(outlines);
    if (!out.outlines && source == nullptr) {
        return;
    }
    if (!out.outlines) {
        out.outlines = std::make_shared<const std::vector<render::SectionOutline>>(
            outlinesOf(*source, *out.shape));
    }
    out.sections = render::buildSectionScene(*out.shape, *out.outlines);
    out.sectionValues = render::sectionValues(*out.sections, out.field);
}

// REQ-024-17, 18, REQ-035-12: the field of `quantity` on the 2D elements and
// the shells (at out.side), if any.
void makePlaneValues(PreparedResult& out, core::ResultQuantity quantity, core::Averaging averaging)
{
    const core::StaticResult* solved = continuumOf(out);
    if (!out.planeScene || solved == nullptr) {
        out.planeField = {};
        out.planeValues.reset();
        return;
    }
    out.planeField =
        core::planeField(*solved, out.planeScene->corners(), quantity, averaging, 0, out.side);
    out.planeValues = render::planeValues(*out.planeScene, out.planeField);
}

// REQ-025-21, 22: the field of `quantity` on the 3D elements, if any.
void makeSolidValues(PreparedResult& out, core::ResultQuantity quantity, core::Averaging averaging)
{
    const core::StaticResult* solved = continuumOf(out);
    if (!out.solidScene || solved == nullptr) {
        out.solidField = {};
        out.solidValues.reset();
        return;
    }
    out.solidField = core::solidField(*solved, out.solidScene->corners(), quantity, averaging);
    out.solidValues = render::solidValues(*out.solidScene, out.solidField);
}

// REQ-034-15: the faces of another instant of the same result, moved; false
// when they are to be made (subdivided faces, or none before).
bool movePlanes(PreparedResult& out, const PreparedResult& previous)
{
    const core::StaticResult* solved = continuumOf(out);
    if (solved == nullptr) {
        return false;
    }
    if (previous.planeScene) {
        out.planeScene = render::withDisplacements(
            *previous.planeScene, previous.planeScene->corners().nodes, solved->displacements);
    }
    if (previous.solidScene) {
        out.solidScene = render::withDisplacements(*previous.solidScene, solved->displacements);
    }
    out.solidMin = previous.solidMin;
    out.solidMax = previous.solidMax;
    out.extent = previous.extent;
    return static_cast<bool>(out.planeScene) == static_cast<bool>(previous.planeScene) &&
           static_cast<bool>(out.solidScene) == static_cast<bool>(previous.solidScene);
}

// REQ-024-17, 20, 025-22: the scenes of the 2D and 3D elements of a static
// result (REQ-033-12: or of a mode of a modal one), and the factor of the deformed shape over the
// bars and them together.
void makePlanes(PreparedResult& out, core::ResultQuantity quantity, core::Averaging averaging,
                const PreparedResult* previous)
{
    if (previous != nullptr && movePlanes(out, *previous)) {
        makePlaneValues(out, quantity, averaging);
        makeSolidValues(out, quantity, averaging);
        return;
    }
    out.planeScene.reset();
    out.solidScene.reset();
    const core::StaticResult* solved = continuumOf(out);
    const bool mode = out.modeShape != nullptr;
    if (solved != nullptr && (mode ? !solved->planes.empty() || !solved->shells.empty()
                                   : solved->planes.any() || solved->shells.any())) {
        std::shared_ptr<const render::PlaneScene> scene = render::buildPlaneScene(*solved);
        if (scene && !scene->empty()) {
            out.planeScene = std::move(scene);
        }
    }
    if (solved != nullptr && (mode ? !solved->solids.empty() : solved->solids.any())) {
        std::shared_ptr<const render::SolidScene> scene =
            render::buildSolidScene(*solved, core::solidCorners(*solved));
        if (scene && !scene->empty()) {
            out.solidScene = std::move(scene);
        }
    }
    makePlaneValues(out, quantity, averaging);
    makeSolidValues(out, quantity, averaging);
    if ((!out.planeScene && !out.solidScene) || !solved->mesh) {
        return;
    }
    // As core::autoScale, over the bar samples and the corners together.
    core::BoundingBox bounds = out.shape->bounds;
    double largest = 0.0;
    for (const Eigen::Vector3d& d : out.shape->displacements) {
        if (std::isfinite(d.norm())) {
            largest = std::max(largest, d.norm());
        }
    }
    core::BoundingBox solidBounds;
    const auto addCorners = [&](const std::vector<core::NodeIndex>& nodes, bool solid) {
        for (const core::NodeIndex node : nodes) {
            const Eigen::Vector3d p = solved->mesh->nodeCoordinates(node);
            for (core::BoundingBox* box : {&bounds, solid ? &solidBounds : &bounds}) {
                box->min = box->empty ? p : Eigen::Vector3d(box->min.cwiseMin(p));
                box->max = box->empty ? p : Eigen::Vector3d(box->max.cwiseMax(p));
                box->empty = false;
            }
            const auto n = static_cast<std::size_t>(node);
            if (n < solved->displacements.size() &&
                std::isfinite(solved->displacements[n].norm())) {
                largest = std::max(largest, solved->displacements[n].norm());
            }
        }
    };
    if (out.planeScene) {
        addCorners(out.planeScene->corners().nodes, false);
    }
    if (out.solidScene) {
        addCorners(out.solidScene->corners().nodes, true);
        out.solidMin = solidBounds.min;
        out.solidMax = solidBounds.max;
    }
    const double side = bounds.empty ? 0.0 : (bounds.max - bounds.min).maxCoeff();
    out.extent = side;
    out.autoScale = largest > 0.0 && side > 0.0 ? core::kAutoScaleFraction * side / largest : 1.0;
}

// REQ-034-15: the ranges of the quantity and of the force of the diagram
// over all the instants; false when cancelled. Nothing without instants.
bool findRanges(PreparedResult& out, core::ResultQuantity quantity, core::Averaging averaging,
                std::optional<core::ResultQuantity> diagram, const std::atomic<bool>* cancel)
{
    if (!out.ranges) {
        return true;
    }
    std::vector<TransientRanges::Key> keys{rangeKey(quantity, averaging, out.side)};
    if (diagram) {
        keys.push_back(rangeKey(*diagram));
    }
    if (!out.ranges->find(keys, cancel)) {
        return false;
    }
    out.range = out.ranges->range(keys.front());
    return true;
}

} // namespace

std::shared_ptr<const PreparedResult>
prepareResult(std::shared_ptr<const setup::AnalysisResult> result, int mode,
              core::ResultQuantity quantity, std::optional<core::ResultQuantity> diagram,
              const SectionSource* sections, setup::UnitSystem units, core::Averaging averaging,
              const PrepareContext& context, core::ShellSide side)
{
    auto out = std::make_shared<PreparedResult>();
    out->side = side;
    out->result = std::move(result);
    out->mode = mode;
    const PreparedResult* previous = nullptr;
    if (instantCount(*out->result) > 0) {
        out->ranges =
            context.ranges ? context.ranges : std::make_shared<TransientRanges>(out->result);
        if (!findRanges(*out, quantity, averaging, diagram, context.cancel)) {
            return nullptr;
        }
        if (context.previous && context.previous->result == out->result) {
            previous = context.previous.get();
        }
    }
    const bool redrawn = context.sections && previous != nullptr && previous->outlines;
    out->fields = fieldsFor(*out->result, mode);
    makeModeShape(*out);
    // REQ-013-02, 09: the frames only for the diagram or the sections.
    const bool frames = diagram.has_value() || sections != nullptr || redrawn;
    auto shape = std::make_shared<core::ShapeSamples>(
        core::sampleShape(out->fields, {.perBeam = 0, .threads = 0, .frames = frames}));
    out->field = core::sampleField(out->fields, *shape, quantity);
    out->autoScale = core::autoScale(*shape);
    out->scene = render::buildResultScene(*shape, out->result->mesh);
    out->values = render::segmentValues(*out->scene, out->field);
    if (!shape->bounds.empty) {
        out->extent = (shape->bounds.max - shape->bounds.min).maxCoeff();
    }
    out->shape = std::move(shape);
    makeDiagram(*out, diagram, units);
    makeSections(*out, sections, redrawn ? previous->outlines : nullptr);
    makePlanes(*out, quantity, averaging, previous);
    if (out->ranges) {
        // REQ-034-15: one factor for all the instants.
        const double largest = out->ranges->largestDisplacement();
        out->autoScale = largest > 0.0 && out->extent > 0.0
                             ? core::kAutoScaleFraction * out->extent / largest
                             : 1.0;
    }
    return out;
}

std::shared_ptr<const PreparedResult>
revalueResult(const PreparedResult& prepared, core::ResultQuantity quantity,
              core::Averaging averaging, const std::atomic<bool>* cancel, core::ShellSide side)
{
    auto out = std::make_shared<PreparedResult>(prepared);
    out->side = side;
    if (!findRanges(*out, quantity, averaging, std::nullopt, cancel)) {
        return nullptr;
    }
    out->field = core::sampleField(out->fields, *out->shape, quantity);
    out->values = render::segmentValues(*out->scene, out->field);
    // REQ-024-18, 025-22: the same scenes of the 2D and 3D elements, other
    // values.
    makePlaneValues(*out, quantity, averaging);
    makeSolidValues(*out, quantity, averaging);
    // REQ-013-09: the sections take the colors of the new quantity.
    if (out->sections) {
        out->sectionValues = render::sectionValues(*out->sections, out->field);
    }
    return out;
}

std::shared_ptr<const PreparedResult> rediagramResult(const PreparedResult& prepared,
                                                      std::optional<core::ResultQuantity> diagram,
                                                      setup::UnitSystem units,
                                                      const std::atomic<bool>* cancel)
{
    auto out = std::make_shared<PreparedResult>(prepared);
    if (diagram && out->ranges && !out->ranges->find(std::array{rangeKey(*diagram)}, cancel)) {
        return nullptr;
    }
    makeDiagram(*out, diagram, units);
    return out;
}

std::shared_ptr<const PreparedResult> resectionResult(const PreparedResult& prepared,
                                                      const SectionSource& sections)
{
    auto out = std::make_shared<PreparedResult>(prepared);
    makeSections(*out, &sections);
    return out;
}

bool hasFrames(const PreparedResult& prepared) noexcept
{
    return prepared.shape && prepared.shape->axes.size() == prepared.shape->positions.size();
}

ResultView::ResultView(ModelController* controller, ResultSink* sink, QObject* parent)
    : QObject(parent)
    , m_controller(controller)
    , m_sink(sink)
{
    connect(controller, &ModelController::resultsChanged, this, &ResultView::resultsChanged);
    // REQ-012-02: the warning follows every change of what was analysed.
    connect(controller, &ModelController::documentChanged, this, &ResultView::modelChanged);
    connect(controller, &ModelController::meshChanged, this, &ResultView::modelChanged);
    connect(controller->undoStack(), &QUndoStack::indexChanged, this, &ResultView::modelChanged);
}

ResultView::~ResultView()
{
    cancelCut(); // a section still being made stops early
    cancelRanges();
}

void ResultView::cancelRanges()
{
    if (m_rangesCancel) {
        *m_rangesCancel = true;
    }
}

bool ResultView::isPrepared(const setup::AnalysisResult& result) const
{
    if (!m_prepared || m_prepared->result->item != result.item ||
        m_prepared->result->state != result.state ||
        m_prepared->result->settings != result.settings) {
        return false;
    }
    // REQ-034-15: a transient one by itself: it is large, and not kept twice.
    return instantCount(result) == 0 || m_prepared->result.get() == &result;
}

const setup::AnalysisResult* ResultView::chosen() const
{
    return m_item ? m_controller->results().find(*m_item) : nullptr;
}

core::ResultQuantity ResultView::quantityFor(const setup::AnalysisResult& result) const
{
    return shownQuantity(result, m_settings.quantity);
}

std::optional<core::ResultQuantity>
ResultView::diagramFor(const setup::AnalysisResult& result) const
{
    return shownDiagram(result, m_settings);
}

bool ResultView::wantsSections(const setup::AnalysisResult& result) const
{
    // Design §5.7: the outlines of the model fit only its own mesh.
    return m_sectionsShown && result.mesh && result.mesh == m_controller->mesh().mesh;
}

ResultView::Job ResultView::missing() const
{
    if (!m_prepared) {
        return kWhole;
    }
    const setup::AnalysisResult& result = *m_prepared->result;
    Job job = kNone;
    const core::ResultQuantity quantity = quantityFor(result);
    if (quantity != m_prepared->field.quantity) {
        job |= kValues;
    }
    // REQ-024-18: another averaging of a stress or strain: the values only.
    if (m_prepared->planeScene && core::isPlaneQuantity(quantity) &&
        m_prepared->planeField.averaging != m_settings.averaging) {
        job |= kValues;
    }
    // REQ-035-10: at another side of the shells.
    if (m_prepared->planeScene && hasShells(result) && dependsOnSide(quantity) &&
        m_prepared->side != m_settings.side) {
        job |= kValues;
    }
    // REQ-025-21: on the 3D elements too.
    if (m_prepared->solidScene && core::isPlaneQuantity(quantity) &&
        m_prepared->solidField.averaging != m_settings.averaging) {
        job |= kValues;
    }
    const std::optional<core::ResultQuantity> diagram = diagramFor(result);
    if (diagram && (!m_prepared->diagram || m_prepared->diagramField.quantity != *diagram ||
                    m_prepared->diagramUnits != m_controller->document().units())) {
        job |= kDiagram;
    }
    if (wantsSections(result) && !m_prepared->sections) {
        job |= kSections;
    }
    if ((job & (kDiagram | kSections)) != 0 && !hasFrames(*m_prepared)) {
        job = kWhole; // the samples need their frames
    }
    return job;
}

// REQ-013-01: the diagram wanted, if the prepared result has it.
void ResultView::sendDiagram()
{
    const render::DiagramScene* wanted = nullptr;
    if (m_prepared && m_prepared->diagram) {
        const std::optional<core::ResultQuantity> diagram = diagramFor(*m_prepared->result);
        if (diagram && m_prepared->diagramField.quantity == *diagram) {
            wanted = m_prepared->diagram.get();
        }
    }
    if (wanted != m_diagramSent) {
        m_diagramSent = wanted;
        m_sink->setDiagramScene(wanted != nullptr ? m_prepared->diagram : nullptr);
    }
}

// REQ-013-07, 09: the sections of the result, while they are wanted.
void ResultView::sendSections()
{
    if (!m_sectionsShown || !m_prepared) {
        return; // the model's, if any (the SectionView), stay
    }
    const render::SectionScene* wanted =
        wantsSections(*m_prepared->result) ? m_prepared->sections.get() : nullptr;
    if (wanted != m_sectionsSent) {
        m_sectionsSent = wanted;
        m_sink->setSectionScene(wanted != nullptr ? m_prepared->sections : nullptr,
                                wanted != nullptr ? m_prepared->sectionValues : nullptr);
    }
}

void ResultView::setSectionsShown(bool shown)
{
    if (shown == m_sectionsShown) {
        return;
    }
    m_sectionsShown = shown;
    m_sectionsSent = nullptr; // the model's sections may have replaced them
    if (!m_shown || !shown) {
        return;
    }
    const Job job = missing();
    if (job != kNone) {
        request(job);
    } else {
        sendSections();
    }
}

void ResultView::updateAvailability()
{
    const bool available = chosen() != nullptr;
    if (available != m_available) {
        m_available = available;
        emit availabilityChanged(available);
    }
    if (!available && m_shown) {
        setShown(false);
    }
}

void ResultView::setShown(bool shown)
{
    if (shown && !m_available) {
        return;
    }
    if (shown == m_shown) {
        return;
    }
    m_shown = shown;
    // Hidden, the viewport keeps nothing of this result to draw.
    m_diagramSent = nullptr;
    m_sectionsSent = nullptr;
    if (!shown) {
        m_sink->setDiagramScene(nullptr);
    }
    m_sink->setResultsShown(shown);
    updateSymbols();
    emit shownChanged(shown);
    updateCut(); // REQ-025-23: off while hidden
    if (!shown) {
        cancelRanges();
    }
    if (shown) {
        const setup::AnalysisResult* result = chosen();
        const bool same = result != nullptr && isPrepared(*result) && m_prepared->mode == m_mode;
        if (!same) {
            request(kWhole);
        } else if (const Job job = missing(); job != kNone) {
            sendDiagram();
            sendSections();
            apply();
            request(job);
        } else {
            sendDiagram();
            sendSections();
            apply();
        }
    }
}

void ResultView::showResult(setup::ItemId item, int mode)
{
    if (m_item == item && m_mode == mode) {
        return;
    }
    // REQ-034-15: another instant of the same result keeps the point
    // queried.
    const setup::AnalysisResult* result = m_controller->results().find(item);
    const bool instant = m_item == item && result != nullptr && instantCount(*result) > 0;
    m_item = item;
    m_mode = mode;
    if (!instant) {
        m_query.reset();
        m_planeQuery.reset();
        m_solidQuery.reset();
    }
    updateAvailability();
    if (m_shown) {
        request(kWhole);
    }
}

void ResultView::setSettings(const ResultDisplaySettings& settings)
{
    const bool reactions = settings.reactions != m_settings.reactions;
    m_settings = settings;
    if (!m_shown) {
        return;
    }
    if (reactions) {
        updateSymbols();
    }
    // REQ-012-13: another quantity: the values only; REQ-013-04: another
    // force: the diagram only; the rest: uniforms and texts (REQ-012-08).
    sendDiagram();
    apply();
    if (const Job job = missing(); job != kNone) {
        request(job);
    }
    updateCut(); // REQ-025-23: another axis, position or side
}

void ResultView::setQuery(std::optional<render::ResultPick> query)
{
    m_query = query;
    m_planeQuery.reset();
    m_solidQuery.reset();
    if (m_shown) {
        apply();
    }
}

void ResultView::setPlaneQuery(std::optional<render::PlanePick> query)
{
    m_planeQuery = query;
    m_query.reset();
    m_solidQuery.reset();
    if (m_shown) {
        apply();
    }
}

void ResultView::setSolidQuery(std::optional<render::SolidPick> query)
{
    m_solidQuery = query;
    m_query.reset();
    m_planeQuery.reset();
    if (m_shown) {
        apply();
    }
}

void ResultView::resultsChanged()
{
    updateAvailability();
    if (!m_shown) {
        // Feature 034: up to gigabytes: not kept once replaced or gone.
        if (m_prepared && instantCount(*m_prepared->result) > 0 &&
            m_controller->results().find(m_prepared->result->item) != m_prepared->result.get()) {
            m_prepared.reset();
            m_ranges.reset();
            m_wanted = {};
        }
        return;
    }
    const setup::AnalysisResult* result = chosen();
    // Another item analysed, or the same result: nothing to make again.
    if (result == nullptr || !isPrepared(*result)) {
        m_query.reset();
        m_planeQuery.reset();
        m_solidQuery.reset();
        request(kWhole);
    }
}

void ResultView::modelChanged()
{
    if (!m_shown) {
        return;
    }
    apply();
    // The units of the labels of the diagram, the mesh of the sections.
    if (const Job job = missing(); job != kNone) {
        request(job);
    }
}

void ResultView::request(Job job)
{
    if (!m_prepared) {
        job = kWhole;
    }
    ++m_requestId;
    if (m_running) {
        // A whole result being made is dropped: made again with this.
        m_pending |= job | (m_runningJob & kWhole);
        const setup::AnalysisResult* result = chosen();
        if (result == nullptr || m_wanted.result.get() != result ||
            m_wanted.quantity != quantityFor(*result) ||
            m_wanted.averaging != m_settings.averaging || m_wanted.side != m_settings.side ||
            m_wanted.diagram != diagramFor(*result)) {
            cancelRanges(); // no longer of use
        }
        return;
    }
    start(job);
}

void ResultView::start(Job job)
{
    const setup::AnalysisResult* result = chosen();
    if (result == nullptr) {
        return;
    }
    const core::ResultQuantity quantity = quantityFor(*result);
    const std::optional<core::ResultQuantity> diagram = diagramFor(*result);
    const std::uint64_t id = m_requestId;
    auto out = std::make_shared<std::shared_ptr<const PreparedResult>>();
    if (!m_prepared || ((job & (kDiagram | kSections)) != 0 && !hasFrames(*m_prepared))) {
        job = kWhole;
    }
    // Shared: the analysis may replace it here while this runs.
    const std::shared_ptr<const setup::AnalysisResult> copy =
        m_controller->results().share(result->item);
    // REQ-034-15: another instant takes what it can from the one before.
    const bool transient = instantCount(*result) > 0;
    const bool instant = transient && m_prepared && m_prepared->result == copy;
    if (!transient) {
        m_ranges.reset();
    } else if (!m_ranges || m_ranges->result() != copy) {
        m_ranges = std::make_shared<TransientRanges>(copy);
    }
    const bool redrawn =
        instant && (job & kWhole) != 0 && wantsSections(*result) && m_prepared->outlines;
    // REQ-013-07: the model as it is now, for the outlines.
    std::shared_ptr<const SectionSource> sections;
    if (!redrawn && wantsSections(*result) && ((job & kWhole) != 0 || (job & kSections) != 0)) {
        auto source = std::make_shared<SectionSource>();
        source->document = m_controller->document();
        source->drawing = m_controller->drawing();
        source->mesh = m_controller->mesh();
        sections = std::move(source);
    }
    const setup::UnitSystem units = m_controller->document().units();
    const core::Averaging averaging = m_settings.averaging;
    const core::ShellSide side = m_settings.side;
    const auto cancel = std::make_shared<std::atomic<bool>>(false);
    m_rangesCancel = cancel;
    m_wanted = {.result = copy,
                .quantity = quantity,
                .averaging = averaging,
                .side = side,
                .diagram = diagram};
    QThread* thread = nullptr;
    if ((job & kWhole) != 0) {
        ++m_sceneBuilds;
        job = kWhole;
        const int mode = m_mode;
        const PrepareContext context{.ranges = m_ranges,
                                     .previous = instant ? m_prepared : nullptr,
                                     .sections = redrawn,
                                     .cancel = cancel.get()};
        thread = QThread::create([out, copy, mode, quantity, diagram, sections, units, averaging,
                                  context, cancel, side] {
            *out = prepareResult(copy, mode, quantity, diagram, sections.get(), units, averaging,
                                 context, side);
        });
    } else {
        const bool values = (job & kValues) != 0;
        const bool newDiagram = (job & kDiagram) != 0;
        m_valueBuilds += values ? 1 : 0;
        m_diagramBuilds += newDiagram ? 1 : 0;
        m_sectionBuilds += sections ? 1 : 0;
        const std::shared_ptr<const PreparedResult> prepared = m_prepared;
        thread = QThread::create([out, prepared, quantity, diagram, sections, values, newDiagram,
                                  units, averaging, cancel, side] {
            std::shared_ptr<const PreparedResult> next = prepared;
            if (values) {
                next = revalueResult(*next, quantity, averaging, cancel.get(), side);
            }
            if (next && newDiagram) {
                next = rediagramResult(*next, diagram, units, cancel.get());
            }
            if (next && sections) {
                next = resectionResult(*next, *sections);
            }
            *out = std::move(next);
        });
    }
    m_running = true;
    m_runningJob = job;
    // Queued: QThread::finished is emitted on the worker thread.
    connect(
        thread, &QThread::finished, this, [this, id, job, out] { finished(id, job, *out); },
        Qt::QueuedConnection);
    connect(thread, &QThread::finished, thread, &QObject::deleteLater);
    thread->start();
}

void ResultView::finished(std::uint64_t id, Job job, std::shared_ptr<const PreparedResult> prepared)
{
    m_running = false;
    m_runningJob = kNone;
    const Job pending = std::exchange(m_pending, kNone);
    // REQ-034-15: an instant older than the last one asked for is shown on
    // the way to it, so that the view follows the slider.
    const setup::AnalysisResult* now = chosen();
    const bool passing = id != m_requestId && pending != kNone && job == kWhole && prepared &&
                         now != nullptr && instantCount(*now) > 0 && prepared->result.get() == now;
    // Older than the last request, or hidden meanwhile: dropped.
    if ((id == m_requestId || passing) && prepared && m_shown) {
        const std::shared_ptr<const PreparedResult> before =
            std::exchange(m_prepared, std::move(prepared));
        if (job == kWhole) {
            m_sink->setResultScene(m_prepared->scene, m_prepared->values);
            // REQ-024-17: the 2D elements, or none.
            m_sink->setPlaneScene(m_prepared->planeScene,
                                  m_prepared->planeScene ? m_prepared->planeValues : nullptr);
            // REQ-025-22: the 3D elements, or none; the section of the old
            // ones goes (made again by updateCut below).
            m_sink->setSolidScene(m_prepared->solidScene,
                                  m_prepared->solidScene ? m_prepared->solidValues : nullptr);
            // REQ-034-15: but that of another instant stays until the new one.
            const bool instant = before && before->result == m_prepared->result &&
                                 m_prepared->ranges && m_prepared->solidScene;
            if (m_cutScene && !instant) {
                m_cutScene.reset();
                m_sink->setCutScene(nullptr, nullptr);
            }
            m_cutStale = m_cutScene != nullptr;
            cancelCut();
            m_sectionsSent = nullptr;
            updateSymbols();
        } else if ((job & kValues) != 0) {
            m_sink->setResultValues(m_prepared->values);
            if (m_prepared->planeScene) {
                m_sink->setPlaneValues(m_prepared->planeValues); // REQ-024-18
            }
            // REQ-025-22, 23: the same faces and section, other values.
            if (m_prepared->solidScene &&
                (before == nullptr || before->solidValues != m_prepared->solidValues)) {
                m_sink->setSolidValues(m_prepared->solidValues);
                if (m_cutScene) {
                    m_sink->setCutValues(render::cutValues(*m_cutScene, m_prepared->solidField));
                }
            }
            // REQ-013-09: the same sections, other values.
            if (m_sectionsSent != nullptr && m_sectionsSent == m_prepared->sections.get() &&
                (before == nullptr || before->sectionValues != m_prepared->sectionValues)) {
                m_sink->setSectionValues(m_prepared->sectionValues);
            }
        }
        sendDiagram();
        sendSections();
        apply();
        updateCut();
        if (passing) {
            start(pending);
            return;
        }
        // A change of the settings meanwhile: what is still missing.
        if (const Job more = missing(); more != kNone && pending == kNone) {
            ++m_requestId;
            start(more);
            return;
        }
        emit ready();
    }
    if (pending != kNone) {
        start(pending);
    }
}

void ResultView::apply()
{
    if (!m_prepared) {
        return;
    }
    const setup::AnalysisResult& result = *m_prepared->result;
    const bool modeShape = isModeShape(result);
    const core::PlaneField* plane = m_prepared->planeScene ? &m_prepared->planeField : nullptr;
    const core::SolidField* solid = m_prepared->solidScene ? &m_prepared->solidField : nullptr;
    render::ResultDisplay display = displayFor(m_settings, m_prepared->field, m_prepared->autoScale,
                                               modeShape, plane, solid, m_prepared->range);
    // REQ-034-15: an instant is not swung, whatever was playing before.
    display.playing = display.playing && instantCount(result) == 0;
    m_sink->setResultDisplay(display);
    AnnotationInput in;
    in.result = &result;
    in.mode = m_prepared->mode;
    in.modeShape = m_prepared->modeShape.get();
    in.fields = &m_prepared->fields;
    in.shape = m_prepared->shape.get();
    in.field = &m_prepared->field;
    in.settings = m_settings;
    in.display = display;
    in.units = m_controller->document().units();
    in.caseName = tr("%1 (%2)").arg(caseName(m_controller->document(), result.item),
                                    analysisTypeName(result.settings.type));
    in.current = setup::ResultSet::isCurrent(result, m_controller->state());
    in.query = m_query;
    if (m_prepared->planeScene) {
        in.planeCorners = &m_prepared->planeScene->corners();
        in.planeField = plane;
        in.planeQuery = m_planeQuery;
    }
    if (m_prepared->solidScene) {
        in.solidCorners = &m_prepared->solidScene->corners();
        in.solidField = solid;
        in.solidQuery = m_solidQuery;
    }
    render::ResultAnnotations annotations = annotationsFor(in);
    // REQ-013-04, 05: the factor and the labels of the diagram.
    const render::DiagramDisplay diagram =
        diagramDisplayFor(m_settings, m_prepared->diagramAutoScale);
    m_sink->setDiagramDisplay(diagram);
    if (m_diagramSent != nullptr && diagram.labels) {
        // Made with the diagram, on the worker thread (NFR-013-01).
        annotations.labels.insert(annotations.labels.end(), m_prepared->diagramLabels.begin(),
                                  m_prepared->diagramLabels.end());
    }
    m_sink->setResultAnnotations(std::move(annotations));
}

std::optional<std::pair<Eigen::Vector3d, double>> ResultView::cutAxis() const
{
    // The direction (unit, in the WCS) and the offset of the origin of the
    // coordinate along it (that of the UCS origin for a UCS axis).
    const auto ucsAxis = [this](int k) -> std::pair<Eigen::Vector3d, double> {
        const geom::Ucs& ucs = m_controller->drawing().currentUcs();
        Eigen::Vector3d axis = k == 0 ? ucs.x : (k == 1 ? ucs.y : ucs.z());
        axis = axis.norm() > 0.0 ? Eigen::Vector3d(axis.normalized())
                                 : Eigen::Vector3d(Eigen::Vector3d::Unit(k));
        return {axis, axis.dot(ucs.origin)};
    };
    switch (m_settings.cutAxis) {
    case CutAxis::Off:
        return std::nullopt;
    case CutAxis::X:
        return std::pair{Eigen::Vector3d(Eigen::Vector3d::UnitX()), 0.0};
    case CutAxis::Y:
        return std::pair{Eigen::Vector3d(Eigen::Vector3d::UnitY()), 0.0};
    case CutAxis::Z:
        return std::pair{Eigen::Vector3d(Eigen::Vector3d::UnitZ()), 0.0};
    case CutAxis::UcsX:
        return ucsAxis(0);
    case CutAxis::UcsY:
        return ucsAxis(1);
    case CutAxis::UcsZ:
        return ucsAxis(2);
    }
    return std::nullopt;
}

std::optional<std::pair<double, double>> ResultView::cutRange() const
{
    if (!m_prepared || !m_prepared->solidScene) {
        return std::nullopt;
    }
    const auto axis = cutAxis();
    if (!axis) {
        // Off: the extent along X, for the controls.
        return std::pair{m_prepared->solidMin.x(), m_prepared->solidMax.x()};
    }
    const auto& [direction, offset] = *axis;
    for (int k = 0; k < 3; ++k) {
        if (direction == Eigen::Vector3d::Unit(k)) {
            return std::pair{m_prepared->solidMin(k) - offset, m_prepared->solidMax(k) - offset};
        }
    }
    // An oblique axis: over the corners, kept for this scene and axis.
    const render::SolidScene* scene = m_prepared->solidScene.get();
    if (scene != m_rangeScene || direction != m_rangeAxis) {
        const core::StaticResult* solved = continuumOf(*m_prepared);
        double low = std::numeric_limits<double>::infinity();
        double high = -low;
        if (solved != nullptr && solved->mesh) {
            for (const core::NodeIndex node : scene->corners().nodes) {
                const double s = direction.dot(solved->mesh->nodeCoordinates(node));
                low = std::min(low, s);
                high = std::max(high, s);
            }
        }
        m_range = low <= high ? std::pair{low, high} : std::pair{0.0, 0.0};
        m_rangeScene = scene;
        m_rangeAxis = direction;
    }
    return std::pair{m_range.first - offset, m_range.second - offset};
}

std::optional<render::CutPlane> ResultView::cutPlane() const
{
    const auto axis = cutAxis();
    const auto range = cutRange();
    if (!axis || !range) {
        return std::nullopt;
    }
    const auto& [direction, offset] = *axis;
    const double fraction = std::clamp(m_settings.cutPosition, 0.0, 1.0);
    const double at = range->first + fraction * (range->second - range->first);
    return render::CutPlane{.point = direction * (offset + at),
                            .normal =
                                m_settings.cutFlipped ? Eigen::Vector3d(-direction) : direction};
}

void ResultView::clearCut()
{
    cancelCut();
    if (m_cutScene || m_clipSent) {
        m_cutScene.reset();
        m_clipSent.reset();
        m_cutStale = false;
        m_sink->setCutScene(nullptr, nullptr);
        m_sink->setClipPlane(std::nullopt);
        emit cutReady();
    }
}

void ResultView::updateCut()
{
    // The controls follow the result shown and the axis.
    const std::optional<std::pair<double, double>> range = cutRange();
    const std::tuple<bool, double, double> sent{range.has_value(), range ? range->first : 0.0,
                                                range ? range->second : 0.0};
    if (m_rangeSent != sent) {
        m_rangeSent = sent;
        emit cutRangeChanged(std::get<0>(sent), std::get<1>(sent), std::get<2>(sent));
    }
    const std::optional<render::CutPlane> wanted = m_shown ? cutPlane() : std::nullopt;
    if (!wanted) {
        clearCut();
        return;
    }
    if (m_cutPending) {
        if (*m_cutPending != *wanted) {
            startCut(*wanted);
        }
        return;
    }
    if (!m_cutScene || m_cutStale || m_cutScene->plane() != *wanted) {
        startCut(*wanted);
    }
}

void ResultView::cancelCut()
{
    if (m_cutCancel) {
        *m_cutCancel = true;
    }
    m_cutCancel.reset();
    m_cutPending.reset();
    ++m_cutId; // what is still running is dropped
}

void ResultView::startCut(const render::CutPlane& plane)
{
    cancelCut();
    auto cancel = std::make_shared<std::atomic<bool>>(false);
    m_cutCancel = cancel;
    m_cutPending = plane;
    ++m_cutBuilds;
    const std::uint64_t id = m_cutId;
    const std::shared_ptr<const PreparedResult> prepared = m_prepared;
    struct Out
    {
        std::shared_ptr<const render::CutScene> scene;
        std::shared_ptr<const std::vector<float>> values;
    };
    auto out = std::make_shared<Out>();
    // ADR 0024: on the CPU, off the thread of the interface.
    QThread* thread = QThread::create([out, prepared, plane, cancel] {
        const core::StaticResult* solved = continuumOf(*prepared);
        if (solved == nullptr || !prepared->solidScene) {
            return;
        }
        out->scene =
            render::buildCutScene(*solved, prepared->solidScene->corners(), plane, cancel.get());
        if (out->scene && !*cancel) {
            out->values = render::cutValues(*out->scene, prepared->solidField);
        }
    });
    connect(
        thread, &QThread::finished, this,
        [this, id, prepared, out] { cutFinished(id, prepared, out->scene, out->values); },
        Qt::QueuedConnection);
    connect(thread, &QThread::finished, thread, &QObject::deleteLater);
    thread->start();
}

void ResultView::cutFinished(std::uint64_t id,
                             const std::shared_ptr<const PreparedResult>& prepared,
                             std::shared_ptr<const render::CutScene> scene,
                             std::shared_ptr<const std::vector<float>> values)
{
    if (id != m_cutId) {
        return; // cancelled, or a later plane asked for
    }
    m_cutPending.reset();
    m_cutCancel.reset();
    if (!scene || !m_shown || !m_prepared || m_prepared->solidScene != prepared->solidScene) {
        updateCut();
        return;
    }
    // Another quantity or averaging meanwhile: its values.
    if (m_prepared->solidValues != prepared->solidValues || !values) {
        values = render::cutValues(*scene, m_prepared->solidField);
    }
    m_cutScene = std::move(scene);
    m_cutStale = false;
    m_clipSent = m_cutScene->plane();
    m_sink->setCutScene(m_cutScene, std::move(values));
    m_sink->setClipPlane(m_clipSent);
    // A change of the plane meanwhile: the latest.
    if (const std::optional<render::CutPlane> wanted = cutPlane();
        wanted && *wanted != m_cutScene->plane()) {
        startCut(*wanted);
        return;
    }
    emit cutReady();
}

void ResultView::updateSymbols()
{
    SymbolOptions options = m_controller->symbolOptions();
    options.loadsShown = !m_shown;
    options.reactionForces.clear();
    options.reactionMoments.clear();
    if (m_shown && m_prepared && m_settings.reactions) {
        ReactionSymbols reactions = reactionSymbols(*m_prepared->result, m_prepared->mode);
        options.reactionForces = std::move(reactions.forces);
        options.reactionMoments = std::move(reactions.moments);
        // REQ-024-20: the forces of the springs, as arrows like the
        // reactions.
        if (const core::StaticResult* solved = staticOf(*m_prepared->result, m_prepared->mode);
            solved != nullptr && m_prepared->result->mesh) {
            const core::Mesh& mesh = *m_prepared->result->mesh;
            double largest = 0.0;
            for (const Eigen::Vector3d& f : solved->springForces) {
                largest = std::max(largest, f.cwiseAbs().maxCoeff());
            }
            constexpr double kNegligible = 1e-9;
            const auto nodes =
                std::min(solved->springForces.size(), static_cast<std::size_t>(mesh.nodeCount()));
            for (std::size_t n = 0; n < nodes && largest > 0.0; ++n) {
                const auto node = static_cast<core::NodeIndex>(n);
                for (int k = 0; k < 3; ++k) {
                    const double v = solved->springForces[n](k);
                    if (std::abs(v) > kNegligible * largest) {
                        options.reactionForces.push_back({.at = mesh.nodeCoordinates(node),
                                                          .vector = v * Eigen::Vector3d::Unit(k)});
                    }
                }
            }
        }
    }
    m_controller->setSymbolOptions(std::move(options));
}

} // namespace fem::app
