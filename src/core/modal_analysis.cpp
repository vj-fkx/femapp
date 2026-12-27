#include "detail/lanczos.hpp"
#include "detail/static_stages.hpp"

#include <fem/core/iterative_solver.hpp>
#include <fem/core/linear_solver.hpp>
#include <fem/core/mass_matrix.hpp>
#include <fem/core/modal_analysis.hpp>

#include <Eigen/Core>
#include <Eigen/SparseCore>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <numbers>
#include <numeric>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace fem::core {

namespace {

// Design 033 §4.1: the shift -alpha, as a part of the stiffness over the mass
// of the whole model: far below its frequencies, far above the rounding.
// Raised by kRaise while the matrix still looks singular (a mechanism that
// moves little mass).
constexpr double kFirstAlpha = 1e-9;
constexpr double kLastAlpha = 1e-3;
constexpr double kRaise = 100.0;
// The conjugate gradients want the matrix better conditioned.
constexpr double kIterativeAlpha = 1e-7;
// A pivot below this part of its diagonal entry is a mechanism, or cannot be
// told from one: about 1e-9 at the tip of a cantilever of 1000 elements,
// 1e-16 to 1e-13 in a mechanism.
constexpr double kHealthyPivot = 1e-12;
// A dof without stiffness (as in the static analysis).
constexpr double kNoStiffness = 1e-14;
// The motions without stiffness and without mass that may be held.
constexpr int kMaxMassless = 100;
// phi^T K phi of a rigid motion against |phi|^T |K| |phi|: rounding.
constexpr double kRigidEnergy = 1000.0 * std::numeric_limits<double>::epsilon();
// The same against the shift: 1e-15 of the stiffness over the mass at most.
constexpr double kRigidShift = 1e-6;
// The error of omega^2 goes with the square of the residual of the mode:
// the residual asked for is the root of the tolerance times this, 1e-7 by
// default (NFR-033-02 wants 1e-6), and that of the conjugate gradients
// inside kInnerTolerance of it.
constexpr double kResidual = 1e-3;
constexpr double kInnerTolerance = 1e-2;
// Sturm count: how far above the last mode, at most, and the tries.
constexpr double kAbove = 0.05;
constexpr int kSearches = 5;
// Vectors per step.
constexpr int kBlock = 4;

// The free vibration problem and its factorized operator.
struct Vibration
{
    SparseMatrix stiffness;
    SparseMatrix mass;
    std::unique_ptr<LinearSolver> solver; // of stiffness - shift mass
    double shift = 0.0;
    bool iterative = false;
    int massless = 0; // motions without stiffness and mass, held
};

// The sum of the stiffness over that of the mass, on the translations (on
// every dof when none is free).
double stiffnessOverMass(const detail::StaticProblem& problem, const Vibration& v)
{
    const Eigen::VectorXd k = v.stiffness.diagonal();
    const Eigen::VectorXd m = v.mass.diagonal();
    double stiffness = 0.0;
    double mass = 0.0;
    const DofMap& dofs = problem.dofs();
    for (DofIndex d = 0; d < dofs.size(); ++d) {
        if (const auto eq = dofs.equation(d); eq >= 0 && dofs.typeOf(d) <= DofType::W) {
            stiffness += k[eq];
            mass += m[eq];
        }
    }
    if (stiffness <= 0.0 || mass <= 0.0) {
        stiffness = k.sum();
        mass = m.sum();
    }
    return stiffness > 0.0 && mass > 0.0 ? stiffness / mass : 1.0;
}

// A dof with neither stiffness nor mass (the rotation of a node where every
// bar is hinged) has no frequency: held. So is, by factorizeDirect(), one dof
// of a mechanism without mass: its motion can be added to any mode, so that
// holding that dof changes no frequency.
void hold(Vibration& v, std::int32_t equation)
{
    v.stiffness.coeffRef(equation, equation) += v.stiffness.diagonal().cwiseAbs().maxCoeff();
    ++v.massless;
}

void holdEmptyDofs(Vibration& v)
{
    const Eigen::VectorXd k = v.stiffness.diagonal();
    const Eigen::VectorXd m = v.mass.diagonal();
    const double largest = k.size() > 0 ? k.cwiseAbs().maxCoeff() : 0.0;
    for (Eigen::Index eq = 0; eq < k.size(); ++eq) {
        if (!(k[eq] > kNoStiffness * largest) && !(m[eq] > 0.0)) {
            v.stiffness.coeffRef(eq, eq) += largest > 0.0 ? largest : 1.0;
        }
    }
}

// Design 033 §4.1: K itself, or K + alpha M for a structure that can move
// without deforming (REQ-033-03).
Expected<void> factorizeDirect(const detail::StaticProblem& problem, const RunControl& control,
                               Vibration& v)
{
    auto solver = std::make_unique<SparseCholesky>();
    std::int32_t weakest = -1;
    const auto healthy = [&](const SparseMatrix& matrix) {
        if (!solver->factorizeIndefinite(matrix)) {
            weakest = solver->singularEquation().value_or(-1);
            return false;
        }
        weakest = solver->weakestPivot().equation;
        return solver->negativePivots() == 0 && solver->weakestPivot().ratio > kHealthyPivot;
    };
    const double ratio = stiffnessOverMass(problem, v);
    for (int held = 0; held <= kMaxMassless; ++held) {
        if (healthy(v.stiffness)) {
            v.shift = 0.0;
            v.solver = std::move(solver);
            return {};
        }
        double alpha = kFirstAlpha;
        while (alpha < 2.0 * kLastAlpha) {
            if (control.cancelled()) {
                return makeCancelled();
            }
            v.shift = -alpha * ratio;
            if (healthy(v.stiffness - v.shift * v.mass)) {
                v.solver = std::move(solver);
                return {};
            }
            alpha *= kRaise;
        }
        if (weakest < 0) {
            break;
        }
        hold(v, weakest);
    }
    return makeError("The structure has a mechanism that moves no mass near " +
                     (weakest >= 0 ? problem.equationLabel(weakest) : std::string("a node")) +
                     ": a support or a connection may be missing.");
}

double residualTolerance(const ModalOptions& options)
{
    return kResidual * std::sqrt(options.tolerance);
}

Expected<void> factorizeIterative(const detail::StaticProblem& problem, const ModalOptions& options,
                                  Vibration& v)
{
    // Whether K is singular shows only in the solutions; the shift is far
    // below the frequencies of a solid and costs nothing where K is not.
    v.shift = -kIterativeAlpha * stiffnessOverMass(problem, v);
    RunControl control;
    control.cancel = options.base.control.cancel; // the progress is of the modes
    auto solver = std::make_unique<IterativeSolver>(
        IterativeOptions{.tolerance = std::max(1e-13, kInnerTolerance * residualTolerance(options)),
                         .maxIterations = options.base.maxIterations,
                         .threads = options.base.threads,
                         .control = control});
    if (auto factorized = solver->factorize(v.stiffness - v.shift * v.mass); !factorized) {
        return factorized;
    }
    v.solver = std::move(solver);
    return {};
}

std::string number(double value)
{
    std::array<char, 32> text{};
    std::snprintf(text.data(), text.size(), "%.6g", value);
    return text.data();
}

double frequencyOf(double lambda)
{
    return std::sqrt(std::max(0.0, lambda)) / (2.0 * std::numbers::pi);
}

void addNote(std::string& note, const std::string& sentence)
{
    note += (note.empty() ? "" : " ") + sentence;
}

// REQ-033-04: the pairs, confirmed by the count of the negative pivots of
// K - s M with s in the gap above the last one (direct solver), or by a
// search from new vectors orthogonal to the modes (iterative solver).
Expected<detail::EigenPairs> solveModes(const Vibration& v, const ModalOptions& options,
                                        std::string& note)
{
    detail::BlockLanczos lanczos(v.mass, *v.solver, v.shift,
                                 {.count = options.count,
                                  .block = kBlock,
                                  .tolerance = residualTolerance(options),
                                  .control = options.base.control});
    if (auto ran = lanczos.run(); !ran) {
        return tl::unexpected(ran.error());
    }
    detail::EigenPairs pairs = lanczos.pairs();
    SparseCholesky counter;
    for (int search = 0;; ++search) {
        const Eigen::Index found = pairs.values.size();
        if (v.iterative) {
            if (lanczos.exhausted()) {
                return pairs;
            }
            // Done when a search from new vectors changes nothing.
            const Eigen::VectorXd before = pairs.values;
            if (search == kSearches) {
                addNote(note, "It could not be confirmed that no frequency is missing.");
                return pairs;
            }
            lanczos.deflate();
            if (auto ran = lanczos.run(); !ran) {
                return tl::unexpected(ran.error());
            }
            pairs = lanczos.pairs();
            if (pairs.values.size() == before.size() &&
                ((pairs.values - before).array().abs() <=
                 10.0 * residualTolerance(options) * (before.array() - v.shift))
                    .all()) {
                return pairs;
            }
            continue;
        }
        if (found == 0) {
            return pairs;
        }
        // The middle of the first gap after the last mode, near it.
        const double last = pairs.values[found - 1] - v.shift;
        double s = last * (1.0 + kAbove);
        auto below = static_cast<std::int64_t>(found);
        for (int i = static_cast<int>(found);; ++i) {
            const auto next = lanczos.estimate(i);
            if (!next) {
                break;
            }
            const double gap = *next - v.shift;
            const double from = lanczos.estimate(i - 1).value_or(0.0) - v.shift;
            if (gap - from > 1e-6 * from) {
                s = std::min(from * (1.0 + kAbove), (from + gap) / 2.0);
                break;
            }
            ++below; // a repeated frequency, cut by the number asked
        }
        std::optional<std::int64_t> count;
        for (int nudge = 0; nudge < 3 && !count; ++nudge) {
            if (options.base.control.cancelled()) {
                return makeCancelled();
            }
            if (counter.factorizeIndefinite(v.stiffness - (s + v.shift) * v.mass)) {
                count = counter.negativePivots();
            } else {
                s -= (s - last) / 10.0;
            }
        }
        if (count == below) {
            return pairs;
        }
        if (!count || *count < below || search == kSearches) {
            addNote(note, "It could not be confirmed that no frequency is missing below " +
                              number(frequencyOf(s + v.shift)) + " Hz" +
                              (count ? ": the count gives " + std::to_string(*count) + " and " +
                                           std::to_string(below) + " were found."
                                     : "."));
            return pairs;
        }
        lanczos.deflate();
        if (auto ran = lanczos.run(); !ran) {
            return tl::unexpected(ran.error());
        }
        pairs = lanczos.pairs();
    }
}

// REQ-033-03: with a shift, omega^2 = 1 / theta - alpha loses digits where
// alpha is far below it (theta is as exact as the largest, 1 / alpha), and the
// Rayleigh quotient where the energy of the mode is a small difference: the
// better of both. A rigid motion has only rounding for energy: 0. The pairs
// end in increasing order; returns how many are rigid.
int refine(const Vibration& v, detail::EigenPairs& pairs)
{
    if (v.shift == 0.0) {
        return 0;
    }
    const Eigen::Index count = pairs.values.size();
    int rigid = 0;
    for (Eigen::Index i = 0; i < count; ++i) {
        const Eigen::VectorXd x = pairs.vectors.col(i);
        double energy = 0.0;
        double scale = 0.0;
        for (Eigen::Index j = 0; j < v.stiffness.outerSize(); ++j) {
            for (SparseMatrix::InnerIterator it(v.stiffness, j); it; ++it) {
                const double part = (it.row() == j ? 1.0 : 2.0) * it.value() * x[it.row()] * x[j];
                energy += part;
                scale += std::abs(part);
            }
        }
        double& value = pairs.values[i];
        if (energy <= kRigidEnergy * scale || energy <= kRigidShift * -v.shift) {
            value = 0.0;
            ++rigid;
        } else if (scale / energy < value / -v.shift) {
            value = energy;
        }
        value = std::max(0.0, value);
    }
    std::vector<Eigen::Index> order(static_cast<std::size_t>(count));
    std::iota(order.begin(), order.end(), Eigen::Index{0});
    std::ranges::stable_sort(order, {}, [&](Eigen::Index i) { return pairs.values[i]; });
    detail::EigenPairs sorted = pairs;
    for (Eigen::Index i = 0; i < count; ++i) {
        const Eigen::Index from = order[static_cast<std::size_t>(i)];
        sorted.values[i] = pairs.values[from];
        sorted.vectors.col(i) = pairs.vectors.col(from);
    }
    pairs = std::move(sorted);
    return rigid;
}

// REQ-033-07: the model without what does not change its frequencies.
Model unloaded(const Model& model)
{
    Model bare = model;
    bare.gravity.reset();
    bare.nodalForces.clear();
    bare.temperatureChanges.clear();
    bare.initialStrains.clear();
    bare.distributedLoads.clear();
    bare.concentratedLoads.clear();
    bare.temperatureGradients.clear();
    bare.edgeLoads.clear();
    bare.planeInitialStrains.clear();
    bare.faceLoads.clear();
    bare.solidInitialStrains.clear();
    for (Restraint& restraint : bare.restraints) {
        restraint.value = 0.0; // held during the vibration
    }
    return bare;
}

bool useIterative(const detail::StaticProblem& problem, const StaticOptions& options)
{
    if (options.solver == SolverKind::Auto) {
        return problem.hasSolids() && problem.dofs().freeCount() >= kIterativeThreshold;
    }
    return options.solver == SolverKind::Iterative;
}

// REQ-033-06: the unit translations along x, y and z over all dofs.
Eigen::MatrixXd translations(const DofMap& dofs)
{
    Eigen::MatrixXd r = Eigen::MatrixXd::Zero(dofs.size(), 3);
    for (DofIndex d = 0; d < dofs.size(); ++d) {
        if (const auto type = dofs.typeOf(d); type <= DofType::W) {
            r(d, static_cast<Eigen::Index>(type)) = 1.0;
        }
    }
    return r;
}

// The value by which a mode is divided (REQ-033-05), as for a buckling mode:
// the largest translation, or rotation when the translations are rounding.
double scaleOf(const detail::StaticProblem& problem, const Eigen::VectorXd& values)
{
    const DofMap& dofs = problem.dofs();
    const Mesh& mesh = problem.mesh();
    Eigen::Vector3d lowest = Eigen::Vector3d::Constant(1e300);
    Eigen::Vector3d highest = Eigen::Vector3d::Constant(-1e300);
    for (NodeIndex node = 0; node < mesh.nodeCount(); ++node) {
        lowest = lowest.cwiseMin(mesh.nodeCoordinates(node));
        highest = highest.cwiseMax(mesh.nodeCoordinates(node));
    }
    double translation = 0.0;
    double rotation = 0.0;
    for (DofIndex d = 0; d < dofs.size(); ++d) {
        const auto type = dofs.typeOf(d);
        if (type > DofType::RZ) {
            continue; // the warping follows the twist
        }
        double& top = type >= DofType::RX ? rotation : translation;
        if (std::abs(values[d]) > std::abs(top)) {
            top = values[d];
        }
    }
    const double size = (highest - lowest).norm();
    const double scale =
        std::abs(translation) > 1e-6 * std::abs(rotation) * size ? translation : rotation;
    return scale != 0.0 ? scale : 1.0;
}

Expected<ModalResult> modal(const Model& model, const ModalOptions& options)
{
    const RunControl& control = options.base.control;
    if (control.cancelled()) {
        return makeCancelled();
    }
    // Checks the model as given, its loads and densities too.
    const auto summary = massSummary(model, options.base.threads);
    if (!summary) {
        return tl::unexpected(summary.error());
    }
    ModalResult out{.modes = {}, .mass = summary->mass, .centre = summary->centre};
    const Model bare = unloaded(model);
    const auto prepared = detail::StaticProblem::prepare(bare, options.base, false);
    if (!prepared) {
        return tl::unexpected(prepared.error());
    }
    const detail::StaticProblem& problem = **prepared;
    out.roles = problem.roles();
    Vibration v;
    {
        auto system = problem.assemble();
        if (!system) {
            return tl::unexpected(system.error());
        }
        v.stiffness = std::move(system->matrix);
    }
    auto mass = problem.assembleMass(options.mass);
    if (!mass) {
        return tl::unexpected(mass.error());
    }
    v.mass = std::move(*mass);
    holdEmptyDofs(v);

    detail::EigenPairs pairs;
    if (v.stiffness.rows() > 0) {
        control.report({.stage = RunStage::Factorization, .fraction = -1.0, .iteration = 0});
        v.iterative = useIterative(problem, options.base);
        auto ready = v.iterative ? factorizeIterative(problem, options, v)
                                 : factorizeDirect(problem, control, v);
        if (!ready) {
            return tl::unexpected(ready.error());
        }
        auto solved = solveModes(v, options, out.note);
        if (!solved) {
            return tl::unexpected(solved.error());
        }
        pairs = std::move(*solved);
        v.solver.reset();
        out.rigidModes = refine(v, pairs);
    }

    const auto inertia = problem.massTimes(options.mass, translations(problem.dofs()));
    if (!inertia) {
        return tl::unexpected(inertia.error());
    }
    // The directions in which the model can translate as a whole.
    std::array<bool, 3> moves = {true, true, false};
    const DofMap& dofs = problem.dofs();
    for (DofIndex d = 0; d < dofs.size() && !moves[2]; ++d) {
        moves[2] = dofs.typeOf(d) == DofType::W;
    }
    if (std::ranges::any_of(model.planeAssignments, [](const PlaneAssignment& plane) {
            return plane.state == PlaneState::Axisymmetric;
        })) {
        moves = {false, true, false};
    }

    for (Eigen::Index i = 0; i < pairs.values.size(); ++i) {
        const Eigen::VectorXd values = problem.valuesOf(pairs.vectors.col(i), false);
        const double scale = scaleOf(problem, values);
        auto shape = problem.recover(values / scale, false, true);
        if (!shape) {
            return tl::unexpected(shape.error());
        }
        VibrationMode mode{.frequency = frequencyOf(pairs.values[i]),
                           .displacements = std::move(shape->displacements),
                           .rotations = std::move(shape->rotations),
                           .warping = std::move(shape->warping),
                           .beams = std::move(shape->beams)};
        for (int axis = 0; axis < 3; ++axis) {
            // Of the sign of the shape shown.
            const double gamma = moves.at(static_cast<std::size_t>(axis))
                                     ? std::copysign(1.0, scale) * values.dot(inertia->col(axis))
                                     : std::numeric_limits<double>::quiet_NaN();
            mode.participation[axis] = gamma;
            mode.effectiveMass[axis] = gamma * gamma;
        }
        out.modes.push_back(std::move(mode));
        control.report(
            {.stage = RunStage::Recovery,
             .fraction = static_cast<double>(i + 1) / static_cast<double>(pairs.values.size())});
    }
    if (const auto count = static_cast<int>(out.modes.size()); count < options.count) {
        addNote(out.note, "The model has only " + std::to_string(count) + " of the " +
                              std::to_string(options.count) + " natural frequencies asked.");
    }
    if (v.massless > 0) {
        addNote(out.note,
                "The model has " + std::to_string(v.massless) +
                    (v.massless == 1 ? " mechanism that moves" : " mechanisms that move") +
                    " no mass, without a frequency: left out.");
    }
    return out;
}

} // namespace

Expected<ModalResult> runModal(const Model& model, const ModalOptions& options)
{
    if (options.count < 1 || options.count > kMaxFrequencies) {
        return makeError("The number of frequencies must be between 1 and " +
                         std::to_string(kMaxFrequencies) + ", not " +
                         std::to_string(options.count) + ".");
    }
    // NaN too.
    const bool sensible = options.tolerance > 0.0 && options.tolerance < 1.0;
    if (!sensible) {
        return makeError("The tolerance of the frequencies must be between 0 and 1.");
    }
    auto result = modal(model, options);
    // REQ-011-08: an error met after a cancellation is the cancellation.
    if (!result && options.base.control.cancelled()) {
        return makeCancelled();
    }
    return result;
}

} // namespace fem::core
