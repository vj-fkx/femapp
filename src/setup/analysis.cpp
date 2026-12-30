#include "detail/check.hpp"

#include <fem/setup/analysis.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <utility>

namespace fem::setup {

namespace {

// REQ-034-04: the damping of the settings.
core::Expected<core::Damping> dampingOf(const TransientSettings& s)
{
    switch (s.damping) {
    case DampingChoice::Coefficients:
        return core::Damping{.alpha = s.alpha, .beta = s.beta};
    case DampingChoice::TwoRatios:
        return core::rayleighFrom(s.frequency1, s.ratio1, s.frequency2, s.ratio2);
    case DampingChoice::ModalRatio:
        return core::Damping{.ratio = s.ratio};
    case DampingChoice::None:
        break;
    }
    return core::Damping{};
}

// REQ-034-01 to 09: the transient analysis of the settings.
core::Expected<CoreResult> analyseTransient(const core::Model& model,
                                            const std::vector<core::LoadPart>& parts,
                                            const AnalysisSettings& settings,
                                            const core::StaticOptions& base)
{
    const TransientSettings& s = settings.transient;
    const auto damping = dampingOf(s);
    if (!damping) {
        return tl::unexpected(damping.error());
    }
    core::TransientOptions options{.base = base,
                                   .method = static_cast<core::TimeIntegration>(s.method),
                                   .duration = s.duration,
                                   .step = s.step,
                                   .outputEvery = s.outputEvery,
                                   .initial = static_cast<core::InitialState>(s.initial),
                                   .mass = static_cast<core::MassKind>(settings.mass),
                                   .damping = *damping,
                                   .newmarkBeta = s.newmarkBeta,
                                   .newmarkGamma = s.newmarkGamma,
                                   .modes = s.modes};
    if (s.groundMotion) {
        options.ground =
            core::GroundMotion{.acceleration = s.groundAcceleration, .function = s.groundFunction};
    }
    return core::runTransient(model, parts, options).map([](core::TransientResult r) {
        return CoreResult{std::move(r)};
    });
}

// The analysis of the settings on the model built, as a CoreResult; `parts`
// for the transient one.
core::Expected<CoreResult> analyse(const core::Model& model,
                                   const std::vector<core::LoadPart>& parts,
                                   const AnalysisSettings& settings,
                                   const core::RunControl& control,
                                   const std::shared_ptr<core::SparseAccelerator>& accelerator)
{
    // REQ-025-17: the linear solver of the settings (the same order).
    const core::StaticOptions base{.threads = 0,
                                   .control = control,
                                   .solver = static_cast<core::SolverKind>(settings.solver),
                                   .tolerance = settings.solverTolerance,
                                   .maxIterations = settings.solverIterations,
                                   .accelerator =
                                       settings.gpu == GpuChoice::Auto ? accelerator : nullptr};
    switch (settings.type) {
    case AnalysisType::SecondOrder:
        return core::runSecondOrderStatic(model, {.base = base,
                                                  .tolerance = settings.tolerance,
                                                  .maxIterations = settings.maxIterations})
            .map([](core::SecondOrderResult r) { return CoreResult{std::move(r)}; });
    case AnalysisType::Buckling:
        return core::runLinearBuckling(model, {.base = base, .count = settings.modes})
            .map([](core::BucklingResult r) { return CoreResult{std::move(r)}; });
    case AnalysisType::Modal:
        return core::runModal(model, {.base = base,
                                      .count = settings.frequencies,
                                      .mass = static_cast<core::MassKind>(settings.mass)})
            .map([](core::ModalResult r) { return CoreResult{std::move(r)}; });
    case AnalysisType::Transient:
        return analyseTransient(model, parts, settings, base);
    case AnalysisType::Linear:
        break;
    }
    return core::runLinearStatic(model, base).map([](core::StaticResult r) {
        return CoreResult{std::move(r)};
    });
}

// REQ-011-14: the nodes some restraint holds, sorted and unique.
std::vector<core::NodeIndex> supportedNodes(const core::Model& model, const core::Mesh& mesh)
{
    std::vector<core::NodeIndex> nodes;
    for (const core::Restraint& restraint : model.restraints) {
        if (auto resolved = core::resolve(mesh, restraint.nodes)) {
            nodes.insert(nodes.end(), resolved->begin(), resolved->end());
        }
    }
    std::ranges::sort(nodes);
    const auto [first, last] = std::ranges::unique(nodes);
    nodes.erase(first, last);
    return nodes;
}

} // namespace

CaseOutcome runCase(const Document& document, const geom::Drawing& drawing, const MeshContext& mesh,
                    ItemId item, const core::RunControl& control,
                    const std::shared_ptr<core::SparseAccelerator>& accelerator)
{
    CaseOutcome outcome;
    BuildResult built = buildModel(document, drawing, mesh, {.item = item});
    if (mesh.mesh) {
        detail::addCoreIssues(built);
    }
    outcome.issues = std::move(built.issues);
    // REQ-011-05: errors of the check refuse the case; warnings do not.
    if (std::ranges::any_of(outcome.issues,
                            [](const BuildIssue& i) { return i.severity == Severity::Error; })) {
        return outcome;
    }
    const AnalysisSettings& settings = document.analysis();
    // REQ-034-05: each case apart, with its function of time. The issues are
    // those of the whole, already checked.
    std::vector<core::LoadPart> parts;
    if (settings.type == AnalysisType::Transient) {
        for (const LoadSelection& load : casesOf(document, {.item = item})) {
            const Item* found = document.find(load.item);
            const auto* loadCase = found != nullptr ? std::get_if<LoadCase>(found) : nullptr;
            if (loadCase != nullptr) {
                parts.push_back({.loads = buildModel(document, drawing, mesh, load).model,
                                 .function = loadCase->time});
            }
        }
    }
    auto data = analyse(built.model, parts, settings, control, accelerator);
    if (!data) {
        outcome.error = std::move(data.error()); // REQ-011-10
        return outcome;
    }
    outcome.result = AnalysisResult{.item = item,
                                    .settings = settings,
                                    .state = {.documentRevision = document.revision(),
                                              .drawingRevision = drawing.revision(),
                                              .meshGeneration = mesh.generation},
                                    .mesh = mesh.mesh,
                                    .data = std::move(*data),
                                    .warnings = outcome.issues,
                                    .supported = mesh.mesh ? supportedNodes(built.model, *mesh.mesh)
                                                           : std::vector<core::NodeIndex>{}};
    return outcome;
}

const core::StaticResult* staticOf(const AnalysisResult& result, int index)
{
    if (const auto* linear = std::get_if<core::StaticResult>(&result.data)) {
        return linear;
    }
    if (const auto* second = std::get_if<core::SecondOrderResult>(&result.data)) {
        return &second->result;
    }
    const auto* transient = std::get_if<core::TransientResult>(&result.data);
    if (transient == nullptr || transient->frames.empty()) {
        return nullptr;
    }
    const int last = static_cast<int>(transient->frames.size()) - 1;
    return &transient->frames[static_cast<std::size_t>(std::clamp(index, 0, last))].state;
}

namespace {

ItemId itemOf(const std::shared_ptr<const AnalysisResult>& result)
{
    return result->item;
}

} // namespace

void ResultSet::put(AnalysisResult result)
{
    // Not a const object: one that a project alone holds may be taken over
    // (feature 014, design §12, item 8).
    put(std::make_shared<AnalysisResult>(std::move(result)));
}

void ResultSet::put(std::shared_ptr<const AnalysisResult> shared)
{
    const ItemId item = shared->item;
    const auto at = std::ranges::lower_bound(m_results, item, {}, itemOf);
    if (at != m_results.end() && (*at)->item == item) {
        *at = std::move(shared);
    } else {
        m_results.insert(at, std::move(shared));
    }
}

void ResultSet::erase(ItemId item)
{
    const auto at = std::ranges::lower_bound(m_results, item, {}, itemOf);
    if (at != m_results.end() && (*at)->item == item) {
        m_results.erase(at);
    }
}

std::shared_ptr<const AnalysisResult> ResultSet::share(ItemId item) const
{
    const auto at = std::ranges::lower_bound(m_results, item, {}, itemOf);
    return at != m_results.end() && (*at)->item == item ? *at : nullptr;
}

const AnalysisResult* ResultSet::find(ItemId item) const
{
    return share(item).get();
}

namespace {

// Keeps the value of largest magnitude; equal ones by the smaller id.
void keep(std::optional<Extreme>& best, double value, core::ExternalId id, int direction)
{
    if (!std::isfinite(value)) {
        return;
    }
    constexpr double kEqual = 1e-12;
    const double size = std::abs(value);
    if (best) {
        const double was = std::abs(best->value);
        const bool larger = size > was * (1.0 + kEqual);
        const bool tie = !larger && size >= was * (1.0 - kEqual) && id < best->id;
        if (!larger && !tie) {
            return;
        }
    }
    best = Extreme{.value = value, .id = id, .direction = direction};
}

void nodal(std::optional<Extreme>& best, const std::vector<Eigen::Vector3d>& values,
           const core::Mesh& mesh)
{
    for (std::size_t n = 0; n < values.size(); ++n) {
        const core::ExternalId id = mesh.nodeId(static_cast<core::NodeIndex>(n));
        for (int d = 0; d < 3; ++d) {
            keep(best, values[n][d], id, d);
        }
    }
}

void staticPart(Summary& summary, const core::StaticResult& r, const core::Mesh* analysed)
{
    const core::Mesh* mesh = r.mesh ? r.mesh.get() : analysed;
    if (mesh == nullptr) {
        return;
    }
    nodal(summary.displacement, r.displacements, *mesh);
    nodal(summary.rotation, r.rotations, *mesh);
    for (const Eigen::Vector3d& reaction : r.reactions) {
        summary.reactions += reaction;
    }
    summary.applied = r.appliedForce;
    for (std::size_t e = 0; e < r.beams.size(); ++e) {
        const core::ExternalId id = mesh->elementId(static_cast<core::ElementIndex>(e));
        if (const auto& beam = r.beams[e]) {
            for (const core::BeamForces* f : {&beam->start(), &beam->end()}) {
                const std::array<double, 6> values{f->n, f->vy, f->vz, f->t, f->my, f->mz};
                for (std::size_t k = 0; k < values.size(); ++k) {
                    keep(summary.barForces[k], values[k], id, static_cast<int>(k));
                }
            }
        } else if (e < r.axialForce.size()) {
            keep(summary.barForces[0], r.axialForce[e], id, 0); // a truss: N alone
        }
    }
}

// REQ-033-05, 06: the modes, with the effective masses as fractions of the
// total mass and their running sums (NaN stays NaN).
void modalPart(Summary& summary, const core::ModalResult& r)
{
    constexpr double kNone = std::numeric_limits<double>::quiet_NaN();
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    summary.modal.reserve(r.modes.size());
    for (const core::VibrationMode& mode : r.modes) {
        const Eigen::Vector3d fraction = r.mass > 0.0 ? Eigen::Vector3d(mode.effectiveMass / r.mass)
                                                      : Eigen::Vector3d::Constant(kNone);
        sum += fraction;
        summary.modal.push_back({.frequency = mode.frequency,
                                 .period = mode.frequency > 0.0 ? 1.0 / mode.frequency : kNone,
                                 .omega = 2.0 * std::numbers::pi * mode.frequency,
                                 .massFraction = fraction,
                                 .accumulated = sum});
    }
    summary.rigidModes = r.rigidModes;
    summary.mass = r.mass;
    summary.centre = r.centre;
    summary.note = r.note;
}

// REQ-034-09, 10
void transientPart(Summary& summary, const core::TransientResult& r, const core::Mesh* mesh)
{
    TransientSummary t{.peakTime = r.peak.time,
                       .duration = r.step * static_cast<double>(r.steps),
                       .step = r.step,
                       .steps = r.steps,
                       .instants = static_cast<int>(r.frames.size()),
                       .modes = r.modes,
                       .damping = r.damping,
                       .groundMotion = r.groundMotion};
    if (mesh != nullptr && r.peak.node >= 0 && r.peak.node < mesh->nodeCount()) {
        t.peak = {
            .value = r.peak.value, .id = mesh->nodeId(r.peak.node), .direction = r.peak.direction};
    }
    summary.transient = t;
    summary.note = r.note;
}

} // namespace

Summary summarize(const AnalysisResult& result)
{
    Summary summary;
    if (const auto* linear = std::get_if<core::StaticResult>(&result.data)) {
        staticPart(summary, *linear, result.mesh.get());
    } else if (const auto* second = std::get_if<core::SecondOrderResult>(&result.data)) {
        staticPart(summary, second->result, result.mesh.get());
        summary.iterations = second->iterations;
        summary.change = second->change;
    } else if (const auto* buckling = std::get_if<core::BucklingResult>(&result.data)) {
        for (const core::BucklingMode& mode : buckling->modes) {
            summary.factors.push_back(mode.factor);
        }
        summary.note = buckling->note;
    } else if (const auto* modal = std::get_if<core::ModalResult>(&result.data)) {
        modalPart(summary, *modal);
    } else if (const auto* transient = std::get_if<core::TransientResult>(&result.data)) {
        transientPart(summary, *transient, result.mesh.get());
    }
    return summary;
}

} // namespace fem::setup
