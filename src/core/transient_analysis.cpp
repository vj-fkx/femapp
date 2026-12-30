#include "detail/fallback_solver.hpp"
#include "detail/modal_step.hpp"
#include "detail/static_stages.hpp"
#include "detail/vibration.hpp"

#include <fem/core/iterative_solver.hpp>
#include <fem/core/linear_solver.hpp>
#include <fem/core/transient_analysis.hpp>

#include <Eigen/Core>
#include <Eigen/SparseCore>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace fem::core {

namespace {

using detail::number;
using Eigen::Index;
using Eigen::MatrixXd;
using Eigen::VectorXd;

// Design 034 §4.3: the residual of the conjugate gradients at most, so that
// the error does not build up over the steps.
constexpr double kStepTolerance = 1e-10;
// A duration this near a whole number of steps is one (1.0 / 0.01).
constexpr double kWholeStep = 1e-9;
// REQ-034-03: the largest part of the smallest period that a step should be.
constexpr double kPeriodPart = 0.1;
// The initial accelerations: the part of the stiffness added to the mass,
// against its fastest motion.
constexpr double kMassShift = 1e-9;
// A load on a dof that nothing holds, against the largest one.
constexpr double kNoLoad = 1e-9;
constexpr std::string_view kAxes = "xyz";

double secondsSince(std::chrono::steady_clock::time_point start)
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

// K x with the lower triangle K.
VectorXd times(const SparseMatrix& lower, const VectorXd& x)
{
    return lower.selfadjointView<Eigen::Lower>() * x;
}

// ---------------------------------------------------------------- options

bool positive(double value)
{
    return std::isfinite(value) && value > 0.0;
}

// REQ-034-02, 04: why the damping or the method is not valid, or empty.
std::string checkMethod(const TransientOptions& options)
{
    const Damping& damping = options.damping;
    if (options.method == TimeIntegration::Newmark) {
        const double beta = options.newmarkBeta;
        const double gamma = options.newmarkGamma;
        const bool stable = std::isfinite(beta) && gamma >= 0.5 && 2.0 * beta >= gamma;
        if (!stable) {
            return "The Newmark coefficients beta = " + number(beta) +
                   " and gamma = " + number(gamma) +
                   " are not unconditionally stable: 2 beta >= gamma >= 1/2 is needed.";
        }
        if (damping.ratio) {
            return "The same damping ratio in every mode needs the modal superposition.";
        }
    } else if (options.modes < 1 || options.modes > kMaxFrequencies) {
        return "The number of modes must be between 1 and " + std::to_string(kMaxFrequencies) +
               ", not " + std::to_string(options.modes) + ".";
    }
    if (damping.ratio) {
        const bool valid = *damping.ratio >= 0.0 && *damping.ratio < 1.0;
        return valid ? "" : "The damping ratio must be zero or more, and below 1.";
    }
    if (!std::isfinite(damping.alpha) || damping.alpha < 0.0) {
        return "The damping coefficient alpha must be zero or more.";
    }
    if (!std::isfinite(damping.beta) || damping.beta < 0.0) {
        return "The damping coefficient beta must be zero or more.";
    }
    return {};
}

// REQ-034-11: why an option is not valid, or empty.
std::string checkOptions(const std::vector<LoadPart>& parts, const TransientOptions& options)
{
    if (!positive(options.step)) {
        return "The time step must be above zero.";
    }
    if (!positive(options.duration)) {
        return "The duration of the analysis must be above zero.";
    }
    if (options.duration / options.step > static_cast<double>(kMaxTimeSteps) * (1.0 + kWholeStep)) {
        return "The duration has more than " + std::to_string(kMaxTimeSteps) +
               " time steps: use a longer time step or a shorter duration.";
    }
    if (options.outputEvery < 1) {
        return "The steps between the instants kept must be 1 or more.";
    }
    if (std::string why = checkMethod(options); !why.empty()) {
        return why;
    }
    for (std::size_t i = 0; i < parts.size(); ++i) {
        if (const std::string why = checkTimeFunction(parts[i].function); !why.empty()) {
            return "Load part " + std::to_string(i + 1) + ": " + why;
        }
    }
    if (options.ground) {
        if (!options.ground->acceleration.allFinite()) {
            return "The acceleration of the base must be three finite numbers.";
        }
        if (const std::string why = checkTimeFunction(options.ground->function); !why.empty()) {
            return "Acceleration of the base: " + why;
        }
    }
    return {};
}

std::int64_t stepCount(double duration, double step)
{
    const double steps = duration / step;
    return std::max<std::int64_t>(
        1, static_cast<std::int64_t>(std::ceil(steps - kWholeStep * std::max(1.0, steps))));
}

// The instants kept: the first, one every `every` steps, and the last.
std::int64_t frameCount(std::int64_t steps, std::int64_t every)
{
    return 1 + (steps + every - 1) / every;
}

// ------------------------------------------------------------------ loads

// The structure with the actions of `loads`, its settlements at zero.
Model withLoads(const Model& structure, const Model& loads)
{
    Model model = detail::unloaded(structure);
    model.gravity = loads.gravity;
    model.nodalForces = loads.nodalForces;
    model.temperatureChanges = loads.temperatureChanges;
    model.initialStrains = loads.initialStrains;
    model.distributedLoads = loads.distributedLoads;
    model.concentratedLoads = loads.concentratedLoads;
    model.temperatureGradients = loads.temperatureGradients;
    model.edgeLoads = loads.edgeLoads;
    model.planeInitialStrains = loads.planeInitialStrains;
    model.faceLoads = loads.faceLoads;
    model.solidInitialStrains = loads.solidInitialStrains;
    model.shellLoads = loads.shellLoads;
    model.shellEdgeLoads = loads.shellEdgeLoads;
    model.shellGradients = loads.shellGradients;
    return model;
}

// The value of a function at a step, which must not miss a jump there by the
// rounding of the time.
double valueAt(const TimeFunction& function, double time)
{
    return function.valueAt(time * (1.0 + 8.0 * std::numeric_limits<double>::epsilon()));
}

// -------------------------------------------------------- the integration

// What the integration needs. The loads are F(t) = sum of f_i(t) F_i over the
// parts, and the motion of the base as the last one, with a_g(t).
struct Problem
{
    SparseMatrix stiffness; // on the free dofs, lower triangles
    SparseMatrix mass;
    MatrixXd loads; // F_i, on the free dofs
    double step = 0.0;
    Damping damping;
    StaticOptions quiet; // of the solutions inside the steps: no progress
    bool iterative = false;
    BlockLayout layout;     // of the iterative solver
    bool mayChange = false; // REQ-038-07: to the direct one, chosen by Auto
};

// The free dofs at an instant.
struct Motion
{
    VectorXd displacements;
    VectorXd velocities;
    VectorXd accelerations;
    VectorXd strainRate; // K times it is the damping of the material
};

class Integrator
{
public:
    Integrator() = default;
    virtual ~Integrator() = default;
    Integrator(const Integrator&) = delete;
    Integrator& operator=(const Integrator&) = delete;
    Integrator(Integrator&&) = delete;
    Integrator& operator=(Integrator&&) = delete;

    // To the next step, with its load factors.
    [[nodiscard]] virtual Expected<void> advance(const VectorXd& factors) = 0;
    [[nodiscard]] virtual const VectorXd& displacements() const = 0;
    [[nodiscard]] virtual Motion motion() const = 0;
    // Of the conjugate gradients, if any, in the last solution.
    [[nodiscard]] virtual IterativeReport report() const { return {}; }
    // False once the direct solver has taken over (REQ-038-07).
    [[nodiscard]] virtual bool iterative() const { return true; }
    [[nodiscard]] virtual std::int64_t factorBytes() const { return 0; }
};

std::unique_ptr<LinearSolver> newSolver(const Problem& p)
{
    if (!p.iterative) {
        return std::make_unique<SparseCholesky>(
            DirectOptions{.threads = p.quiet.threads, .control = p.quiet.control});
    }
    return std::make_unique<detail::FallbackSolver>(
        IterativeOptions{.tolerance = p.quiet.tolerance,
                         .maxIterations = p.quiet.maxIterations,
                         .threads = p.quiet.threads,
                         .control = p.quiet.control,
                         .layout = p.layout,
                         .accelerator = p.quiet.accelerator},
        p.mayChange);
}

// Design 034 §4.3. In displacements, solving for the change against the
// prediction u + dt v + dt^2 (1/2 - beta) a: the same method, but nothing is
// lost to cancellation in the accelerations, however short the step.
class Newmark final : public Integrator
{
public:
    [[nodiscard]] static Expected<std::unique_ptr<Integrator>>
    start(const Problem& problem, const detail::StaticProblem& model,
          const TransientOptions& options, const VectorXd& factors, const VectorXd& initial)
    {
        std::unique_ptr<Newmark> self(new Newmark(problem, options));
        if (auto ready = self->prepare(model, factors, initial); !ready) {
            return tl::unexpected(ready.error());
        }
        return self;
    }

    Expected<void> advance(const VectorXd& factors) override
    {
        const Problem& p = m_p;
        const double dt = p.step;
        const VectorXd u = m_u + dt * m_v + (dt * dt * (0.5 - m_beta)) * m_a;
        const VectorXd v = m_v + (dt * (1.0 - m_gamma)) * m_a;
        VectorXd change = p.loads * factors - times(p.stiffness, u + p.damping.beta * v);
        if (p.damping.alpha > 0.0) {
            change -= p.damping.alpha * times(p.mass, v);
        }
        if (!change.isZero(0.0)) { // the conjugate gradients need a load
            auto solved = m_solver->solve(change);
            if (!solved) {
                return tl::unexpected(solved.error());
            }
            change = std::move(*solved);
        }
        VectorXd next = u + change;
        VectorXd a = change / (m_beta * dt * dt);
        VectorXd rate = v + (dt * m_gamma) * a;
        // A dof without mass follows the others at once, and Newmark's rates
        // there never lose the memory of a jump of the load: by differences
        // instead (of the second order). Nothing else depends on them.
        for (const Index i : m_massless) {
            const auto difference = [&](double now, double last, const VectorXd& before) {
                return m_before.size() == 0 ? (now - last) / dt
                                            : (3.0 * now - 4.0 * last + before[i]) / (2.0 * dt);
            };
            rate[i] = difference(next[i], m_u[i], m_before);
            a[i] = difference(rate[i], m_v[i], m_rateBefore);
        }
        if (!m_massless.empty()) {
            m_before = m_u;
            m_rateBefore = m_v;
        }
        m_u = std::move(next);
        m_v = std::move(rate);
        m_a = std::move(a);
        return {};
    }

    [[nodiscard]] const VectorXd& displacements() const override { return m_u; }
    [[nodiscard]] Motion motion() const override
    {
        return {.displacements = m_u,
                .velocities = m_v,
                .accelerations = m_a,
                .strainRate = m_p.damping.beta * m_v};
    }
    [[nodiscard]] IterativeReport report() const override
    {
        const auto* solver = dynamic_cast<const detail::FallbackSolver*>(m_solver.get());
        return solver != nullptr && solver->direct() == nullptr ? solver->iterative().report()
                                                                : IterativeReport{};
    }
    [[nodiscard]] bool iterative() const override
    {
        const auto* solver = dynamic_cast<const detail::FallbackSolver*>(m_solver.get());
        return solver != nullptr && solver->direct() == nullptr;
    }
    [[nodiscard]] std::int64_t factorBytes() const override
    {
        const auto* solver = dynamic_cast<const detail::FallbackSolver*>(m_solver.get());
        const auto* direct = solver != nullptr
                                 ? solver->direct()
                                 : dynamic_cast<const SparseCholesky*>(m_solver.get());
        return direct != nullptr ? direct->factorBytes() : 0;
    }

private:
    Newmark(const Problem& problem, const TransientOptions& options)
        : m_p(problem)
        , m_beta(options.newmarkBeta)
        , m_gamma(options.newmarkGamma)
    {}

    Expected<void> prepare(const detail::StaticProblem& model, const VectorXd& factors,
                           const VectorXd& initial)
    {
        const Problem& p = m_p;
        const double dt = p.step;
        const Index n = p.stiffness.rows();
        m_u = initial;
        m_v = VectorXd::Zero(n);
        m_a = VectorXd::Zero(n);
        if (n == 0) {
            return {};
        }
        m_solver = newSolver(p);
        const double rate = m_gamma / (m_beta * dt);
        const SparseMatrix matrix = (1.0 + rate * p.damping.beta) * p.stiffness +
                                    (1.0 / (m_beta * dt * dt) + rate * p.damping.alpha) * p.mass;
        if (auto ready = m_solver->factorize(matrix); !ready) {
            const auto* direct = dynamic_cast<const SparseCholesky*>(m_solver.get());
            const auto eq = direct != nullptr ? direct->singularEquation() : std::nullopt;
            if (eq) {
                return makeError("The structure has a mechanism that moves no mass near " +
                                 model.equationLabel(*eq) +
                                 ": a support or a connection may be missing.");
            }
            return ready;
        }
        if (p.damping.beta == 0.0) {
            const VectorXd diagonal = p.mass.diagonal();
            for (Index i = 0; i < n; ++i) {
                if (!(diagonal[i] > 0.0)) {
                    m_massless.push_back(i);
                }
            }
        }
        return accelerate(factors);
    }

    // M a = F - K u at the start (the velocities are zero). The mass may have
    // no part in some motions: with a little of the stiffness, e K, the system
    // is definite, and those motions follow the rest. A load on a dof without
    // mass moves it at once, by a = d / e in this system, and so pushes the
    // masses as it should; that jump is no acceleration, and a second solution
    // with the forces on the masses alone leaves it out (design 034 §4.3).
    // With damping of the material nothing jumps: such a load waits.
    // Scaled to a unit diagonal, since the inertia of a rotation is far below
    // the mass of a translation.
    Expected<void> accelerate(const VectorXd& factors)
    {
        const Problem& p = m_p;
        VectorXd rhs = p.loads * factors - times(p.stiffness, m_u);
        const VectorXd k = p.stiffness.diagonal();
        const VectorXd m = p.mass.diagonal();
        double fastest = 0.0;
        bool jumps = false;
        for (Index i = 0; i < rhs.size(); ++i) {
            if (m[i] > 0.0) {
                fastest = std::max(fastest, k[i] / m[i]);
            } else if (m_massless.empty()) {
                rhs[i] = 0.0;
            } else {
                jumps = jumps || rhs[i] != 0.0;
            }
        }
        if (rhs.isZero(0.0)) {
            return {};
        }
        const double shift = fastest > 0.0 ? kMassShift / fastest : 0.0;
        const SparseMatrix matrix = p.mass + shift * p.stiffness;
        const VectorXd scale = matrix.diagonal().cwiseSqrt().cwiseInverse();
        const SparseMatrix scaled = scale.asDiagonal() * matrix * scale.asDiagonal();
        const auto solver = newSolver(p);
        if (auto ready = solver->factorize(scaled); !ready) {
            return ready;
        }
        for (int pass = jumps ? 0 : 1; pass < 2 && !rhs.isZero(0.0); ++pass) {
            const auto a = solver->solve(scale.cwiseProduct(rhs));
            if (!a) {
                return tl::unexpected(a.error());
            }
            m_a = scale.cwiseProduct(*a);
            rhs = times(p.mass, m_a); // without the dofs that have no mass
        }
        return {};
    }

    const Problem& m_p;
    double m_beta;
    double m_gamma;
    std::unique_ptr<LinearSolver> m_solver;
    VectorXd m_u;
    VectorXd m_v;
    VectorXd m_a;
    std::vector<Index> m_massless; // whose rates are by differences
    VectorXd m_before;             // the displacements and the velocities a step before
    VectorXd m_rateBefore;
};

// Design 034 §4.4: the modal superposition.
class Modal final : public Integrator
{
public:
    // `correction`: the static answer to each load less that of the modes;
    // without columns, none. `before`: the load factors of before the start,
    // whose static solution is `initial`.
    Modal(const Problem& problem, const detail::NaturalModes& modes, MatrixXd correction,
          const VectorXd& before, const VectorXd& factors, const VectorXd& initial)
        : m_shapes(modes.pairs.vectors)
        , m_modalLoads(m_shapes.transpose() * problem.loads)
        , m_correction(std::move(correction))
        , m_omega2(modes.pairs.values)
    {
        const Index count = m_shapes.cols();
        const Damping& damping = problem.damping;
        m_damping.resize(count);
        m_material.resize(count);
        for (Index i = 0; i < count; ++i) {
            // REQ-034-04 (design 034 §4.5): the same ratio in every mode is
            // a damping of the material, beta K, with a beta of each mode.
            const double omega = std::sqrt(m_omega2[i]);
            double beta = damping.beta;
            if (damping.ratio) {
                beta = omega > 0.0 ? 2.0 * *damping.ratio / omega : 0.0;
            }
            m_material[i] = beta;
            m_damping[i] = damping.alpha + beta * m_omega2[i];
            m_steps.push_back(detail::modalStep(m_omega2[i], m_damping[i], problem.step));
        }
        m_q = m_shapes.transpose() * times(problem.mass, initial);
        m_rate = VectorXd::Zero(count);
        m_load = m_modalLoads * factors;
        // The modes left out answer at once, but not before the start.
        compose(before);
    }

    Expected<void> advance(const VectorXd& factors) override
    {
        const VectorXd load = m_modalLoads * factors;
        for (Index i = 0; i < m_q.size(); ++i) {
            const detail::ModalStep& s = m_steps[static_cast<std::size_t>(i)];
            const double q = m_q[i];
            const double v = m_rate[i];
            m_q[i] = s.qq * q + s.qv * v + s.q0p * m_load[i] + s.q1p * load[i];
            m_rate[i] = s.vq * q + s.vv * v + s.v0p * m_load[i] + s.v1p * load[i];
        }
        m_load = load;
        compose(factors);
        return {};
    }

    [[nodiscard]] const VectorXd& displacements() const override { return m_u; }
    [[nodiscard]] Motion motion() const override
    {
        const VectorXd a = m_load - m_damping.cwiseProduct(m_rate) - m_omega2.cwiseProduct(m_q);
        return {.displacements = m_u,
                .velocities = m_shapes * m_rate,
                .accelerations = m_shapes * a,
                .strainRate = m_shapes * m_material.cwiseProduct(m_rate)};
    }

private:
    void compose(const VectorXd& factors)
    {
        m_u = m_shapes * m_q;
        if (m_correction.cols() > 0) {
            m_u += m_correction * factors;
        }
    }

    const MatrixXd& m_shapes;
    MatrixXd m_modalLoads;
    MatrixXd m_correction;
    VectorXd m_omega2;
    VectorXd m_damping;  // c of each mode
    VectorXd m_material; // its part in the material, over omega^2
    std::vector<detail::ModalStep> m_steps;
    VectorXd m_q;
    VectorXd m_rate;
    VectorXd m_load;
    VectorXd m_u;
};

// ------------------------------------------------------------ the results

// REQ-034-10: the largest displacement of the steps seen.
class Peak
{
public:
    Peak(const DofMap& dofs, const VectorXd& settled)
    {
        for (DofIndex d = 0; d < dofs.size(); ++d) {
            if (dofs.typeOf(d) <= DofType::W) {
                m_watched.push_back({.equation = dofs.equation(d),
                                     .settled = settled[d],
                                     .node = dofs.nodeOf(d),
                                     .direction = static_cast<int>(dofs.typeOf(d))});
            }
        }
    }

    void look(const VectorXd& free, double time)
    {
        for (const Watched& w : m_watched) {
            const double value = w.settled + (w.equation >= 0 ? free[w.equation] : 0.0);
            if (std::abs(value) > std::abs(m_peak.value)) {
                m_peak = {.value = value, .node = w.node, .direction = w.direction, .time = time};
            }
        }
    }

    [[nodiscard]] const TransientPeak& peak() const { return m_peak; }

private:
    struct Watched
    {
        std::int32_t equation = -1; // -1: a support
        double settled = 0.0;       // by the settlements
        NodeIndex node = -1;
        int direction = 0;
    };
    std::vector<Watched> m_watched;
    TransientPeak m_peak;
};

std::vector<Eigen::Vector3d> translationsOf(const DofMap& dofs, NodeIndex nodes,
                                            const VectorXd& values)
{
    std::vector<Eigen::Vector3d> out(static_cast<std::size_t>(nodes), Eigen::Vector3d::Zero());
    for (DofIndex d = 0; d < dofs.size(); ++d) {
        if (dofs.typeOf(d) <= DofType::W) {
            out[static_cast<std::size_t>(dofs.nodeOf(d))][static_cast<Index>(dofs.typeOf(d))] =
                values[d];
        }
    }
    return out;
}

// REQ-034-11: why the instants asked take too much, or empty.
std::string checkMemory(std::int64_t perFrame, std::int64_t steps, int every)
{
    const std::int64_t frames = frameCount(steps, every);
    if (frames <= kTransientMemory / perFrame) {
        return {};
    }
    constexpr double kGigabyte = 1024.0 * 1024.0 * 1024.0;
    const std::string message =
        "The " + std::to_string(frames) + " instants asked would take " +
        number(static_cast<double>(frames) * static_cast<double>(perFrame) / kGigabyte) +
        " GB, more than the " + number(static_cast<double>(kTransientMemory) / kGigabyte) +
        " GB allowed";
    const std::int64_t allowed = kTransientMemory / perFrame - 1; // the first one apart
    return allowed < 1 ? message + "."
                       : message + ": keep one instant every " +
                             std::to_string((steps + allowed - 1) / allowed) + " steps or more.";
}

// Design 034 §4.4: the step against the periods of the modes, and the part of
// the mass that they move.
std::string modalNote(const detail::NaturalModes& modes, const MatrixXd& inertia,
                      const Eigen::Vector3d& mass, const std::array<bool, 3>& moves, double step)
{
    std::string note;
    const Index count = modes.pairs.values.size();
    if (count == 0) {
        return note;
    }
    const double period = 1.0 / detail::frequencyOf(modes.pairs.values[count - 1]);
    if (std::isfinite(period) && step > kPeriodPart * period) {
        detail::addNote(note, "The time step is more than 1/10 of the smallest period of the "
                              "modes used, " +
                                  number(period) + " s: a shorter step may be needed.");
    }
    std::string shares;
    for (std::size_t axis = 0; axis < moves.size(); ++axis) {
        const auto i = static_cast<Index>(axis);
        if (moves.at(axis) && mass[i] > 0.0) {
            const double part =
                (modes.pairs.vectors.transpose() * inertia.col(i)).squaredNorm() / mass[i];
            shares += (shares.empty() ? "" : ", ") +
                      number(std::round(1000.0 * std::min(1.0, part)) / 10.0) + "% along " +
                      kAxes[axis];
        }
    }
    if (!shares.empty()) {
        detail::addNote(note, "Effective mass of the " + std::to_string(count) +
                                  (count == 1 ? " mode" : " modes") + " used: " + shares + ".");
    }
    return note;
}

// -------------------------------------------------------------- the whole

// The run of one analysis. The members are filled in the order of the stages.
class Run
{
public:
    Run(const Model& structure, const std::vector<LoadPart>& parts, const TransientOptions& options)
        : m_structure(structure)
        , m_parts(parts)
        , m_options(options)
        , m_control(options.base.control)
        , m_bare(detail::unloaded(structure, true))
        , m_steps(stepCount(options.duration, options.step))
    {}

    Expected<TransientResult> run()
    {
        if (m_control.cancelled()) {
            return makeCancelled();
        }
        m_clock = std::chrono::steady_clock::now();
        for (const auto stage :
             {&Run::prepare, &Run::assemble, &Run::start, &Run::integrator, &Run::integrate}) {
            if (auto done = (this->*stage)(); !done) {
                return tl::unexpected(done.error());
            }
            if (m_control.cancelled()) {
                return makeCancelled();
            }
        }
        return std::move(m_out);
    }

private:
    // The structure and each part of the loads on it, and the memory asked.
    Expected<void> prepare()
    {
        auto prepared = detail::StaticProblem::prepare(m_bare, m_options.base, false);
        if (!prepared) {
            return tl::unexpected(prepared.error());
        }
        m_problem = std::move(*prepared);
        const Mesh& mesh = *m_structure.mesh;
        for (std::size_t i = 0; i < m_parts.size(); ++i) {
            const Model& given = m_parts[i].loads;
            if (given.mesh != m_structure.mesh &&
                (!given.mesh || given.mesh->nodeCount() != mesh.nodeCount() ||
                 given.mesh->elementCount() != mesh.elementCount())) {
                return makeError("Load part " + std::to_string(i + 1) +
                                 " is not on the mesh of the structure.");
            }
            m_models.push_back(std::make_unique<Model>(withLoads(m_structure, given)));
            auto part = detail::StaticProblem::prepare(*m_models.back(), m_options.base, false);
            if (!part) {
                return tl::unexpected(part.error());
            }
            m_loads.push_back(std::move(*part));
        }
        m_problem->combineLoads(m_loads, std::vector<double>(m_loads.size(), 1.0));
        const std::int64_t perFrame =
            m_problem->resultBytes() + static_cast<std::int64_t>(sizeof(TransientFrame)) +
            2 * static_cast<std::int64_t>(sizeof(Eigen::Vector3d)) * mesh.nodeCount();
        if (const std::string why = checkMemory(perFrame, m_steps, m_options.outputEvery);
            !why.empty()) {
            return makeError(why);
        }
        m_problem->combineLoads(m_loads, std::vector<double>(m_loads.size(), 0.0));
        return {};
    }

    // The matrices and the loads, over every dof and on the free ones.
    Expected<void> assemble()
    {
        const DofMap& dofs = m_problem->dofs();
        m_p.step = m_options.step;
        m_p.damping = m_options.damping;
        if (m_p.damping.ratio) {
            m_p.damping.alpha = m_p.damping.beta = 0.0; // not used
        }
        m_p.quiet = m_options.base;
        m_p.quiet.control.progress = nullptr;
        m_p.quiet.tolerance = std::min(m_options.base.tolerance, kStepTolerance);
        auto system = m_problem->assemble();
        if (!system) {
            return tl::unexpected(system.error());
        }
        m_p.stiffness = std::move(system->matrix);
        m_settlementLoad = std::move(system->rhs);
        auto mass = m_problem->assembleMass(m_options.mass);
        if (!mass) {
            return tl::unexpected(mass.error());
        }
        m_p.mass = std::move(*mass);
        m_p.iterative = detail::useIterative(*m_problem, m_options.base, m_p.stiffness);
        m_p.mayChange = m_options.base.solver == SolverKind::Auto;
        m_p.quiet.solver = m_p.iterative ? SolverKind::Iterative : SolverKind::Direct;
        if (m_p.iterative) {
            m_p.layout = detail::blockLayout(*m_problem);
        }

        const Index parts = partCount();
        const Index columns = parts + (m_options.ground ? 1 : 0);
        m_applied.resize(dofs.size(), parts);
        m_p.loads.resize(m_p.stiffness.rows(), columns);
        for (Index i = 0; i < parts; ++i) {
            const auto vector = m_loads[static_cast<std::size_t>(i)]->loadVector();
            if (!vector) {
                return tl::unexpected(vector.error());
            }
            m_applied.col(i) = *vector;
            m_p.loads.col(i) = freeOf(*vector);
        }
        const MatrixXd unit = detail::translations(dofs);
        auto inertia = m_problem->massTimes(m_options.mass, unit);
        if (!inertia) {
            return tl::unexpected(inertia.error());
        }
        m_moves = detail::translatesAlong(m_structure, dofs);
        m_mass = unit.cwiseProduct(*inertia).colwise().sum();
        m_inertia.resize(m_p.stiffness.rows(), 3);
        for (Index axis = 0; axis < 3; ++axis) {
            m_inertia.col(axis) = freeOf(inertia->col(axis));
        }
        if (m_options.ground) {
            const Eigen::Vector3d& direction = m_options.ground->acceleration;
            for (std::size_t axis = 0; axis < m_moves.size(); ++axis) {
                if (direction[static_cast<Index>(axis)] != 0.0 && !m_moves.at(axis)) {
                    return makeError(std::string("The base cannot be accelerated along ") +
                                     kAxes[axis] + ": the model does not move that way.");
                }
            }
            m_ground = unit * direction;
            m_p.loads.col(parts) = -(m_inertia * direction);
        }
        m_report.assembly = secondsSince(m_clock);
        m_report.dofs = m_p.stiffness.rows();
        m_report.threads = detail::threadsOf(m_options.base);
        return {};
    }

    // REQ-034-07, 08: the settlements, there from before the start, and the
    // displacements at the start.
    Expected<void> start()
    {
        m_control.report({.stage = RunStage::Factorization, .fraction = -1.0, .iteration = 0});
        m_clock = std::chrono::steady_clock::now();
        const Index n = m_p.stiffness.rows();
        m_settlement = VectorXd::Zero(n);
        m_initial = VectorXd::Zero(n);
        m_before = VectorXd::Zero(m_p.loads.cols());
        const bool equilibrium = m_options.initial == InitialState::Equilibrium;
        const bool settled = std::ranges::any_of(m_structure.restraints,
                                                 [](const Restraint& r) { return r.value != 0.0; });
        if (n > 0 && (settled || equilibrium)) {
            if (auto stable = m_problem->checkDiagonal(m_p.stiffness); !stable) {
                return stable;
            }
            if (auto ready = factorizeElastic(); !ready) {
                return ready;
            }
            if (m_p.iterative) {
                // The conjugate gradients only meet a mechanism as they solve.
                if (auto probe = solveElastic(m_p.stiffness.diagonal()); !probe) {
                    return tl::unexpected(probe.error());
                }
            }
            auto settlement = solveElastic(m_settlementLoad);
            if (!settlement) {
                return tl::unexpected(settlement.error());
            }
            m_settlement = std::move(*settlement);
            if (equilibrium) {
                for (Index i = 0; i < partCount(); ++i) {
                    m_before[i] = m_parts[static_cast<std::size_t>(i)].function.before();
                }
                auto initial = solveElastic(m_p.loads * m_before);
                if (!initial) {
                    return tl::unexpected(initial.error());
                }
                m_initial = std::move(*initial);
            }
        }
        // A dof that nothing resists cannot take a load.
        const double largest = m_p.loads.size() > 0 ? m_p.loads.cwiseAbs().maxCoeff() : 0.0;
        for (const std::int32_t eq : detail::holdEmptyDofs(m_p.stiffness, m_p.mass)) {
            if (m_p.loads.cols() > 0 &&
                m_p.loads.row(eq).cwiseAbs().maxCoeff() > kNoLoad * largest) {
                return makeError("There is a load on " + m_problem->equationLabel(eq) +
                                 ", which has neither stiffness nor mass.");
            }
        }
        return {};
    }

    Expected<void> integrator()
    {
        m_out.step = m_options.step;
        m_out.steps = m_steps;
        m_out.damping = m_p.damping;
        m_out.groundMotion = m_options.ground.has_value();
        const VectorXd factors = factorsAt(0.0);
        if (m_options.method == TimeIntegration::Newmark) {
            auto started = Newmark::start(m_p, *m_problem, m_options, factors, m_initial);
            if (!started) {
                return tl::unexpected(started.error());
            }
            m_integrator = std::move(*started);
        } else if (auto ready = modes(); !ready) {
            return ready;
        } else {
            m_integrator = std::make_unique<Modal>(m_p, m_modes, std::move(m_correction), m_before,
                                                   factors, m_initial);
        }
        m_elastic.reset();
        // REQ-034-09: the reactions of any instant, by the rows of the supports.
        auto stiffness = m_problem->supportRows(std::nullopt);
        if (!stiffness) {
            return tl::unexpected(stiffness.error());
        }
        m_stiffnessRows = std::move(*stiffness);
        auto mass = m_problem->supportRows(m_options.mass);
        if (!mass) {
            return tl::unexpected(mass.error());
        }
        m_massRows = std::move(*mass);
        m_report.factorization = secondsSince(m_clock);
        return {};
    }

    // REQ-034-03: the modes, the static correction and the notes.
    Expected<void> modes()
    {
        const Index n = m_p.stiffness.rows();
        detail::Vibration v;
        v.stiffness = m_p.stiffness;
        v.mass = m_p.mass;
        auto found = detail::naturalModes(
            *m_problem, v,
            {.base = m_options.base, .count = m_options.modes, .mass = m_options.mass}, m_out.note);
        if (!found) {
            return tl::unexpected(found.error());
        }
        m_modes = std::move(*found);
        if (m_modes.pairs.vectors.rows() != n) {
            m_modes.pairs.vectors.resize(n, 0);
        }
        const Index count = m_modes.pairs.values.size();
        m_out.modes = static_cast<int>(count);
        if (count < m_options.modes) {
            detail::addNote(m_out.note, "The model has only " + std::to_string(count) + " of the " +
                                            std::to_string(m_options.modes) + " modes asked.");
        }
        if (n > 0 && m_p.loads.cols() > 0) {
            std::string missing;
            if (m_modes.rigid > 0 || v.massless > 0) {
                missing = "the structure can move without deforming.";
            } else if (const auto done = correct(); !done) {
                if (m_control.cancelled()) {
                    return makeCancelled();
                }
                missing = done.error().message;
            }
            if (!missing.empty()) {
                m_correction.resize(0, 0);
                detail::addNote(m_out.note,
                                "The static answer of the modes left out was not added: " +
                                    missing);
            }
        }
        if (v.massless > 0) {
            detail::addNote(m_out.note, detail::masslessNote(v.massless));
        }
        if (const std::string note = modalNote(m_modes, m_inertia, m_mass, m_moves, m_p.step);
            !note.empty()) {
            detail::addNote(m_out.note, note);
        }
        return {};
    }

    // The answer of the modes left out to each load, as if they had no mass.
    [[nodiscard]] Expected<void> correct()
    {
        if (!m_elastic) {
            if (auto ready = factorizeElastic(); !ready) {
                return ready;
            }
        }
        const MatrixXd& shapes = m_modes.pairs.vectors;
        m_correction.resize(m_p.loads.rows(), m_p.loads.cols());
        for (Index i = 0; i < m_p.loads.cols(); ++i) {
            const auto whole = solveElastic(m_p.loads.col(i));
            if (!whole) {
                return tl::unexpected(whole.error());
            }
            const VectorXd modal =
                (shapes.transpose() * m_p.loads.col(i)).cwiseQuotient(m_modes.pairs.values);
            m_correction.col(i) = *whole - shapes * modal;
        }
        return {};
    }

    Expected<void> integrate()
    {
        m_clock = std::chrono::steady_clock::now();
        m_out.frames.reserve(static_cast<std::size_t>(frameCount(m_steps, m_options.outputEvery)));
        Peak peak(m_problem->dofs(), m_problem->valuesOf(m_settlement));
        peak.look(m_integrator->displacements(), 0.0);
        if (auto kept = record(0.0, factorsAt(0.0)); !kept) {
            return kept;
        }
        for (std::int64_t step = 1; step <= m_steps; ++step) {
            if (m_control.cancelled()) {
                return makeCancelled();
            }
            const double time = static_cast<double>(step) * m_options.step;
            const VectorXd factors = factorsAt(time);
            if (auto advanced = m_integrator->advance(factors); !advanced) {
                return advanced;
            }
            peak.look(m_integrator->displacements(), time);
            if (step % m_options.outputEvery == 0 || step == m_steps) {
                if (auto kept = record(time, factors); !kept) {
                    return kept;
                }
            }
            m_control.report({.stage = RunStage::Solution,
                              .fraction = static_cast<double>(step) / static_cast<double>(m_steps),
                              .iteration = static_cast<int>(step)});
        }
        m_out.peak = peak.peak();
        return {};
    }

    // REQ-034-09 (design 034 §4.6): keeps the present instant.
    Expected<void> record(double time, const VectorXd& factors)
    {
        const auto began = std::chrono::steady_clock::now();
        const detail::StaticProblem& problem = *m_problem;
        const Motion motion = m_integrator->motion();
        const VectorXd values = problem.valuesOf(motion.displacements + m_settlement);
        const VectorXd velocities = problem.valuesOf(motion.velocities, false);
        const VectorXd accelerations = problem.valuesOf(motion.accelerations, false);
        // K (u + b v) + M (a + alpha v + r a_g) = F + R at the supports.
        detail::KnownForces forces;
        forces.applied = m_applied * factors.head(partCount());
        const VectorXd strained = values + problem.valuesOf(motion.strainRate, false);
        VectorXd moved = accelerations + m_p.damping.alpha * velocities;
        if (m_options.ground) {
            moved += factors[partCount()] * m_ground;
        }
        forces.reactions = m_stiffnessRows * strained;
        forces.reactions += m_massRows * moved;
        forces.reactions -= forces.applied;
        m_problem->combineLoads(m_loads, {factors.data(), m_loads.size()});
        auto state = problem.recover(values, true, false, &forces);
        if (!state) {
            return tl::unexpected(state.error());
        }
        const IterativeReport last = m_integrator->report();
        m_report.iterative = m_p.iterative && m_integrator->iterative();
        m_report.device = last.device;
        m_report.fallback = last.fallback;
        m_report.factorBytes = m_integrator->factorBytes();
        m_report.iterations = last.iterations;
        m_report.residual = last.residual;
        m_report.recovery = secondsSince(began);
        m_report.solution = secondsSince(m_clock);
        state->solver = m_report;
        if (!problem.hasBars()) {
            state->beams = {}; // all without a value
        }
        const DofMap& dofs = problem.dofs();
        const NodeIndex nodes = m_structure.mesh->nodeCount();
        m_out.frames.push_back({.time = time,
                                .state = std::move(*state),
                                .velocities = translationsOf(dofs, nodes, velocities),
                                .accelerations = translationsOf(dofs, nodes, accelerations)});
        return {};
    }

    [[nodiscard]] Index partCount() const { return static_cast<Index>(m_parts.size()); }

    // The factor of each load, the base last.
    [[nodiscard]] VectorXd factorsAt(double time) const
    {
        VectorXd factors(m_p.loads.cols());
        for (Index i = 0; i < partCount(); ++i) {
            factors[i] = valueAt(m_parts[static_cast<std::size_t>(i)].function, time);
        }
        if (m_options.ground) {
            factors[partCount()] = valueAt(m_options.ground->function, time);
        }
        return factors;
    }

    [[nodiscard]] VectorXd freeOf(const VectorXd& values) const
    {
        const DofMap& dofs = m_problem->dofs();
        VectorXd out(m_p.stiffness.rows());
        for (DofIndex d = 0; d < dofs.size(); ++d) {
            if (const auto eq = dofs.equation(d); eq >= 0) {
                out[eq] = values[d];
            }
        }
        return out;
    }

    Expected<void> factorizeElastic()
    {
        auto solver = detail::factorizeStatic(m_structure, *m_problem, m_p.stiffness, m_p.quiet);
        if (!solver) {
            return tl::unexpected(solver.error());
        }
        m_elastic = std::move(*solver);
        return {};
    }

    [[nodiscard]] Expected<VectorXd> solveElastic(const VectorXd& load)
    {
        if (load.isZero(0.0)) { // the conjugate gradients need a load
            return VectorXd(VectorXd::Zero(load.size()));
        }
        auto solution = detail::solveStatic(m_structure, *m_problem, *m_elastic, load);
        // REQ-038-07: the direct solver needs no convergence.
        if (!solution && !solution.error().cancelled && m_p.mayChange &&
            m_p.quiet.solver == SolverKind::Iterative &&
            solution.error().message.starts_with("The iterative solver did not converge")) {
            m_p.quiet.solver = SolverKind::Direct;
            if (auto ready = factorizeElastic(); !ready) {
                return tl::unexpected(ready.error());
            }
            return detail::solveStatic(m_structure, *m_problem, *m_elastic, load);
        }
        return solution;
    }

    const Model& m_structure;
    const std::vector<LoadPart>& m_parts;
    const TransientOptions& m_options;
    const RunControl& m_control;
    Model m_bare; // the structure without loads
    std::int64_t m_steps;

    std::unique_ptr<detail::StaticProblem> m_problem;
    std::vector<std::unique_ptr<Model>> m_models; // of the problems of the loads
    std::vector<std::unique_ptr<detail::StaticProblem>> m_loads;
    Problem m_p;
    VectorXd m_settlementLoad;
    MatrixXd m_applied; // the load of each part, over every dof
    MatrixXd m_inertia; // M r of x, y and z, on the free dofs
    VectorXd m_ground;  // r times the acceleration of the base, over every dof
    Eigen::Vector3d m_mass = Eigen::Vector3d::Zero();
    std::array<bool, 3> m_moves{};

    std::unique_ptr<LinearSolver> m_elastic; // of the static problem
    VectorXd m_settlement;
    VectorXd m_initial;
    VectorXd m_before; // the load factors of the equilibrium at the start

    detail::NaturalModes m_modes;
    MatrixXd m_correction;
    std::unique_ptr<Integrator> m_integrator;
    RowMatrix m_stiffnessRows;
    RowMatrix m_massRows;

    std::chrono::steady_clock::time_point m_clock;
    StaticResult::SolverReport m_report;
    TransientResult m_out;
};

} // namespace

Expected<Damping> rayleighFrom(double frequency1, double ratio1, double frequency2, double ratio2)
{
    if (!positive(frequency1) || !positive(frequency2)) {
        return makeError("The frequencies of the damping ratios must be above zero.");
    }
    if (frequency1 == frequency2) {
        return makeError("The damping ratios must be at two different frequencies.");
    }
    const bool valid = ratio1 >= 0.0 && ratio1 < 1.0 && ratio2 >= 0.0 && ratio2 < 1.0;
    if (!valid) {
        return makeError("The damping ratios must be zero or more, and below 1.");
    }
    // ratio = alpha / (2 w) + beta w / 2 at both. A difference that is only
    // rounding is zero.
    const auto less = [](double x, double y) {
        return std::abs(x - y) <= 1e-12 * std::max(x, y) ? 0.0 : x - y;
    };
    const double w1 = 2.0 * std::numbers::pi * frequency1;
    const double w2 = 2.0 * std::numbers::pi * frequency2;
    const double gap = (w2 - w1) * (w2 + w1);
    const Damping damping{.alpha = 2.0 * w1 * w2 * less(ratio1 * w2, ratio2 * w1) / gap,
                          .beta = 2.0 * less(ratio2 * w2, ratio1 * w1) / gap};
    if (damping.alpha < 0.0 || damping.beta < 0.0) {
        return makeError("No Rayleigh damping has a ratio of " + number(ratio1) + " at " +
                         number(frequency1) + " Hz and of " + number(ratio2) + " at " +
                         number(frequency2) + " Hz: " + (damping.alpha < 0.0 ? "alpha" : "beta") +
                         " would be negative. Use ratios closer to each other.");
    }
    return damping;
}

Expected<TransientResult> runTransient(const Model& structure, const std::vector<LoadPart>& parts,
                                       const TransientOptions& options)
{
    if (const std::string why = checkOptions(parts, options); !why.empty()) {
        return makeError(why);
    }
    auto result = Run(structure, parts, options).run();
    // REQ-011-08: an error met after a cancellation is the cancellation.
    if (!result && options.base.control.cancelled()) {
        return makeCancelled();
    }
    return result;
}

} // namespace fem::core
