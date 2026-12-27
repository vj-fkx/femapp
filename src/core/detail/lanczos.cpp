#include "detail/lanczos.hpp"

#include <Eigen/Eigenvalues>
#include <Eigen/SparseCore>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <utility>

namespace fem::core::detail {

namespace {

// Below this part of its norm, a vector A q orthogonalized against the basis
// is only rounding: the sequence found an invariant subspace.
constexpr double kBreakdown = 1e-13;
// The same for a random vector, whose content is spread over every mode.
constexpr double kNothingNew = 1e-11;
// Repeats the orthogonalization while the norm falls by more than this.
constexpr double kReorthogonalize = 0.5;
constexpr int kPasses = 4;
// After a deflation, only whether it is one of the wanted matters.
constexpr double kDeflatedTolerance = 0.1;
constexpr int kDeflatedSteps = 3;
// The rows multiplied at a time in a restart, to save a copy of the basis.
constexpr Eigen::Index kRows = 4096;

} // namespace

BlockLanczos::BlockLanczos(const SparseMatrix& mass, const LinearSolver& solver, double shift,
                           LanczosOptions options)
    : m_mass(mass)
    , m_solver(solver)
    , m_shift(shift)
    , m_options(std::move(options))
    , m_n(mass.rows())
    , m_random(20260033U)
{
    m_options.count = std::max(1, m_options.count);
    m_options.block = std::max(1, m_options.block);
    // Room for the pairs wanted and a sequence long enough to converge the
    // rest before a restart; a small problem is spanned whole.
    const Eigen::Index sequence =
        std::max<Eigen::Index>({m_options.count, 60, Eigen::Index{10} * m_options.block});
    m_capacity = std::min<Eigen::Index>(m_options.count + sequence, m_n) + m_options.block;
    m_basis.resize(m_n, m_capacity);
    m_projected = Eigen::MatrixXd::Zero(m_capacity, m_capacity);
}

Expected<Eigen::MatrixXd> BlockLanczos::apply(const Eigen::MatrixXd& x)
{
    if (m_options.control.cancelled()) {
        return makeCancelled();
    }
    m_options.control.report(
        {.stage = RunStage::Solution, .fraction = m_fraction, .iteration = m_steps + 1});
    m_solves += static_cast<int>(x.cols());
    const Eigen::MatrixXd rhs = m_mass.selfadjointView<Eigen::Lower>() * x;
    return m_solver.solveMany(rhs);
}

double BlockLanczos::orthogonalize(Eigen::VectorXd& w, Eigen::Index columns,
                                   Eigen::VectorXd& h) const
{
    Eigen::VectorXd mw = m_mass.selfadjointView<Eigen::Lower>() * w;
    double norm = std::sqrt(std::max(0.0, w.dot(mw)));
    for (int pass = 0; pass < kPasses && columns > 0 && norm > 0.0; ++pass) {
        const Eigen::VectorXd c = m_basis.leftCols(columns).transpose() * mw;
        w.noalias() -= m_basis.leftCols(columns) * c;
        h.head(columns) += c;
        mw.noalias() = m_mass.selfadjointView<Eigen::Lower>() * w;
        const double after = std::sqrt(std::max(0.0, w.dot(mw)));
        // At least twice, and until it no longer cancels.
        const bool settled = pass > 0 && after > kReorthogonalize * norm;
        norm = after;
        if (settled) {
            break;
        }
    }
    return norm;
}

Expected<void> BlockLanczos::fill()
{
    if (m_exhausted || m_pending >= m_options.block) {
        return {};
    }
    Eigen::MatrixXd x(m_n, m_options.block - m_pending);
    for (double& value : x.reshaped()) {
        // By hand: the standard distributions differ between libraries.
        value = (static_cast<double>(m_random() >> 11U) * 0x1.0p-52) - 1.0;
    }
    const auto applied = apply(x);
    if (!applied) {
        return tl::unexpected(applied.error());
    }
    for (Eigen::Index j = 0; j < x.cols(); ++j) {
        Eigen::VectorXd w = applied->col(j);
        const Eigen::VectorXd mw = m_mass.selfadjointView<Eigen::Lower>() * w;
        const double before = std::sqrt(std::max(0.0, w.dot(mw)));
        const Eigen::Index columns = m_size + m_pending;
        Eigen::VectorXd h = Eigen::VectorXd::Zero(columns);
        const double norm = orthogonalize(w, columns, h);
        if (columns >= m_n || !(norm > kNothingNew * before)) {
            m_exhausted = true;
            break;
        }
        m_basis.col(columns) = w / norm;
        ++m_pending;
    }
    // Not from A V: no coupling (their rows are zero).
    m_coupling.conservativeResizeLike(Eigen::MatrixXd::Zero(m_pending, m_size));
    return {};
}

Expected<void> BlockLanczos::step()
{
    const Eigen::Index known = m_size + m_pending;
    const Eigen::Index block = m_pending;
    Eigen::MatrixXd coupling = Eigen::MatrixXd::Zero(block, known);
    Eigen::Index found = 0;
    const auto applied = apply(m_basis.middleCols(m_size, block));
    if (!applied) {
        return tl::unexpected(applied.error());
    }
    for (Eigen::Index j = 0; j < block; ++j) {
        Eigen::VectorXd w = applied->col(j);
        const Eigen::VectorXd mw = m_mass.selfadjointView<Eigen::Lower>() * w;
        const double before = std::sqrt(std::max(0.0, w.dot(mw)));
        Eigen::VectorXd h = Eigen::VectorXd::Zero(known + found);
        const double norm = orthogonalize(w, known + found, h);
        m_projected.col(m_size + j).head(known) = h.head(known);
        coupling.col(m_size + j).head(found) = h.tail(found);
        if (known + found < m_n && norm > kBreakdown * before) {
            m_basis.col(known + found) = w / norm;
            coupling(found, m_size + j) = norm;
            ++found;
        }
    }
    // Symmetric but for rounding and the tolerance of the solver.
    const Eigen::MatrixXd corner = m_projected.block(m_size, m_size, block, block);
    m_projected.block(m_size, m_size, block, block) = (corner + corner.transpose()) / 2.0;
    m_projected.block(m_size, 0, block, m_size) =
        m_projected.block(0, m_size, m_size, block).transpose();
    m_size = known;
    m_pending = found;
    m_coupling = coupling.topRows(found);
    ++m_steps;
    return fill();
}

void BlockLanczos::ritz()
{
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigen(
        m_projected.topLeftCorner(m_size, m_size));
    m_theta = eigen.eigenvalues().reverse();
    m_ritz = eigen.eigenvectors().rowwise().reverse();
}

double BlockLanczos::residual(Eigen::Index i) const
{
    return m_pending == 0 ? 0.0 : (m_coupling * m_ritz.col(i)).norm();
}

double BlockLanczos::lambda(Eigen::Index i) const
{
    return m_shift + (1.0 / m_theta[i]);
}

Eigen::Index BlockLanczos::convergedCount() const
{
    const Eigen::Index limit = std::min<Eigen::Index>(m_options.count, m_theta.size());
    Eigen::Index count = 0;
    while (count < limit && m_theta[count] > 0.0 &&
           residual(count) <= m_options.tolerance * m_theta[count]) {
        ++count;
    }
    return count;
}

void BlockLanczos::compress(Eigen::Index keep)
{
    const Eigen::MatrixXd s = m_ritz.leftCols(keep);
    for (Eigen::Index row = 0; row < m_n; row += kRows) {
        const Eigen::Index rows = std::min(kRows, m_n - row);
        const Eigen::MatrixXd part = m_basis.block(row, 0, rows, m_size) * s;
        m_basis.block(row, 0, rows, keep) = part;
    }
    for (Eigen::Index j = 0; j < m_pending; ++j) {
        m_basis.col(keep + j) = m_basis.col(m_size + j); // keep <= m_size: in order
    }
    m_coupling = (m_coupling * s).eval();
    m_projected.setZero();
    m_projected.diagonal().head(keep) = m_theta.head(keep);
    m_theta.conservativeResize(keep);
    m_ritz = Eigen::MatrixXd::Identity(keep, keep);
    m_size = keep;
}

void BlockLanczos::deflate()
{
    const Eigen::Index keep = convergedCount(); // before the coupling goes
    m_pending = 0;
    m_coupling.resize(0, m_size);
    compress(keep);
    m_exhausted = false;
    m_minSteps = kDeflatedSteps;
    m_nextTolerance = kDeflatedTolerance;
}

Expected<void> BlockLanczos::run()
{
    if (m_n == 0) {
        m_exhausted = true;
        return {};
    }
    if (auto filled = fill(); !filled) {
        return filled;
    }
    const Eigen::Index count = m_options.count;
    const int limit =
        m_options.maxSteps > 0 ? m_options.maxSteps : 200 + (20 * m_options.count);
    Eigen::Index nextCheck = std::min(m_size + 1, count + 1);
    for (int steps = 1;; ++steps) {
        if (m_pending > 0) {
            if (auto stepped = step(); !stepped) {
                return stepped;
            }
        }
        const bool whole = m_pending == 0;
        const bool full = m_size + m_pending + m_options.block > m_capacity;
        if (!whole && !full && (m_size < nextCheck || steps < m_minSteps)) {
            continue;
        }
        nextCheck = m_size + std::max<Eigen::Index>(1, m_size / 10);
        ritz();
        if (whole) {
            return {};
        }
        const Eigen::Index converged = convergedCount();
        m_fraction = std::max(m_fraction, static_cast<double>(converged) /
                                              static_cast<double>(count + 1));
        if (steps >= m_minSteps && converged == count && m_size > count &&
            residual(count) <= m_nextTolerance * m_theta[count]) {
            return {};
        }
        if (steps >= limit) {
            return makeError("The search of the frequencies did not converge: " +
                             std::to_string(converged) + " of " + std::to_string(count) +
                             " were found.");
        }
        if (full) {
            const Eigen::Index spare = (m_capacity - m_options.block - count) / 3;
            compress(std::min(m_size, count + std::max<Eigen::Index>(m_options.block, spare)));
            nextCheck = 0;
            ++m_restarts;
        }
    }
}

EigenPairs BlockLanczos::pairs() const
{
    Eigen::Index count = 0;
    while (count < std::min<Eigen::Index>(m_options.count, m_theta.size()) &&
           m_theta[count] > 0.0) {
        ++count;
    }
    EigenPairs out;
    out.values.resize(count);
    for (Eigen::Index i = 0; i < count; ++i) {
        out.values[i] = lambda(i);
    }
    // A x / theta, which the recurrence gives without a solution: one more
    // step of the inverse iteration smooths what is left of the high modes.
    out.vectors = m_basis.leftCols(m_size) * m_ritz.leftCols(count);
    if (m_pending > 0) {
        const Eigen::MatrixXd rest = m_coupling * m_ritz.leftCols(count) *
                                     m_theta.head(count).cwiseInverse().asDiagonal();
        out.vectors += m_basis.middleCols(m_size, m_pending) * rest;
    }
    for (Eigen::Index i = 0; i < count; ++i) {
        const Eigen::VectorXd mx = m_mass.selfadjointView<Eigen::Lower>() * out.vectors.col(i);
        out.vectors.col(i) /= std::sqrt(out.vectors.col(i).dot(mx));
    }
    return out;
}

std::optional<double> BlockLanczos::estimate(int index) const
{
    if (index < 0 || index >= m_theta.size() || !(m_theta[index] > 0.0)) {
        return std::nullopt;
    }
    return lambda(index);
}

} // namespace fem::core::detail
