#include "detail/multifrontal.hpp"

#include <fem/core/linear_solver.hpp>
#include <fem/platform/system_memory.hpp>

#include <tbb/task_arena.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <new>
#include <string>
#include <utility>
#include <vector>

namespace fem::core {

namespace {

constexpr double kNegligiblePivot = 1e-14;
// Not worth asking the system about less than this.
constexpr std::int64_t kSmallFactor = std::int64_t{64} << 20U;

std::string gigabytes(std::int64_t bytes)
{
    std::array<char, 32> text{};
    std::snprintf(text.data(), text.size(), "%.1f GB",
                  static_cast<double>(bytes) / (1024.0 * 1024.0 * 1024.0));
    return text.data();
}

// REQ-038-09: why the factor would not fit, or empty.
std::string lackOfMemory(std::int64_t bytes, std::int64_t allowed)
{
    if (allowed == 0 && bytes < kSmallFactor) {
        return {};
    }
    const auto available =
        allowed > 0 ? allowed : static_cast<std::int64_t>(platform::availableMemory());
    if (available == 0 || bytes <= available) {
        return {};
    }
    return "The direct solver needs about " + gigabytes(bytes) + " of memory for this model, and " +
           gigabytes(available) +
           " are free. Close other programs, use a coarser mesh or, for a "
           "model of solids only, choose the iterative solver.";
}

} // namespace

Expected<Eigen::MatrixXd> LinearSolver::solveMany(const Eigen::MatrixXd& rhs) const
{
    Eigen::MatrixXd solution(rhs.rows(), rhs.cols());
    for (Eigen::Index j = 0; j < rhs.cols(); ++j) {
        auto column = solve(rhs.col(j));
        if (!column) {
            return tl::unexpected(column.error());
        }
        solution.col(j) = *column;
    }
    return solution;
}

struct SparseCholesky::Impl
{
    DirectOptions options;
    detail::Multifrontal factor;
    bool factorized = false;
    std::optional<std::int32_t> singular;
    std::int64_t negative = 0;
    std::optional<std::int32_t> firstNegative;
    WeakestPivot weakest;

    template <typename Run>
    [[nodiscard]] auto inArena(const Run& run) const
    {
        tbb::task_arena arena(options.threads > 0 ? options.threads : tbb::task_arena::automatic);
        return arena.execute(run);
    }

    void reset()
    {
        factorized = false;
        singular.reset();
        negative = 0;
        firstNegative.reset();
        weakest = {};
    }

    void analyze(const SparseMatrix& m)
    {
        if (!factor.analyzed(m)) {
            inArena([&] { factor.analyze(m); });
        }
    }

    // The pivots of a matrix that is not empty.
    Expected<void> run(const SparseMatrix& given)
    {
        SparseMatrix packed;
        if (!given.isCompressed()) {
            packed = given;
            packed.makeCompressed();
        }
        const SparseMatrix& m = given.isCompressed() ? given : packed;
        try {
            analyze(m);
            if (options.control.cancelled()) {
                return makeCancelled();
            }
            if (const auto problem = lackOfMemory(factor.bytes(), options.memory);
                !problem.empty()) {
                return makeError(problem);
            }
            if (!inArena([&] { return factor.factorize(m, options.control); })) {
                return makeCancelled();
            }
        } catch (const std::bad_alloc&) {
            return makeError("There is not enough memory for the direct solver, which needs "
                             "about " +
                             gigabytes(factor.bytes()) + ". Use a coarser mesh.");
        }
        return {};
    }
};

SparseCholesky::SparseCholesky(DirectOptions options)
    : m_impl(std::make_unique<Impl>())
{
    m_impl->options = std::move(options);
}

SparseCholesky::~SparseCholesky() = default;

DirectEstimate SparseCholesky::analyze(const SparseMatrix& lowerTriangle)
{
    if (lowerTriangle.rows() == 0) {
        return {};
    }
    SparseMatrix packed;
    if (!lowerTriangle.isCompressed()) {
        packed = lowerTriangle;
        packed.makeCompressed();
    }
    m_impl->analyze(lowerTriangle.isCompressed() ? lowerTriangle : packed);
    const detail::Multifrontal& factor = m_impl->factor;
    return {.entries = factor.factorEntries(),
            .bytes = factor.bytes(),
            .operations = factor.operations()};
}

std::int64_t SparseCholesky::factorBytes() const
{
    return m_impl->factor.bytes();
}

Expected<void> SparseCholesky::factorize(const SparseMatrix& lowerTriangle)
{
    m_impl->reset();
    if (lowerTriangle.rows() == 0) {
        m_impl->factorized = true;
        return {};
    }
    if (auto done = m_impl->run(lowerTriangle); !done) {
        return done;
    }
    // REQ-006-16: the first pivot, in elimination order, that is not clearly
    // positive, taken back to the numbering of the input.
    const std::vector<double>& d = m_impl->factor.pivots();
    double largest = 0.0;
    for (const double pivot : d) {
        largest = std::max(largest, std::abs(pivot));
    }
    for (std::size_t k = 0; k < d.size(); ++k) {
        if (!(d[k] > kNegligiblePivot * largest)) {
            m_impl->singular = m_impl->factor.order()[k];
            return makeError("The system matrix is singular or not positive definite "
                             "(a support may be missing).");
        }
    }
    m_impl->factorized = true;
    return {};
}

std::optional<std::int32_t> SparseCholesky::singularEquation() const
{
    return m_impl->singular;
}

Expected<void> SparseCholesky::factorizeIndefinite(const SparseMatrix& lowerTriangle)
{
    m_impl->reset();
    if (lowerTriangle.rows() == 0) {
        m_impl->factorized = true;
        return {};
    }
    if (auto done = m_impl->run(lowerTriangle); !done) {
        return done;
    }
    // Feature 008d (T24): a pivot is negligible against the diagonal of its
    // own equation (the largest pivot where that is zero). Against the
    // largest pivot of all, stiff parts of a model (the penalties of the
    // isoparametric beam, very stiff members) widened the band about a
    // buckling factor where the matrix counted as singular.
    const std::vector<double>& d = m_impl->factor.pivots();
    const std::vector<std::int32_t>& order = m_impl->factor.order();
    double largest = 0.0;
    for (const double pivot : d) {
        largest = std::max(largest, std::abs(pivot));
    }
    for (std::size_t k = 0; k < d.size(); ++k) {
        const double own = std::abs(lowerTriangle.coeff(order[k], order[k]));
        const double scale = own > 0.0 ? own : largest;
        if (!(std::abs(d[k]) > kNegligiblePivot * scale)) {
            m_impl->singular = order[k];
            return makeError("The system matrix is singular (a pivot is zero).");
        }
        if (const double ratio = std::abs(d[k]) / scale;
            ratio < m_impl->weakest.ratio || m_impl->weakest.equation < 0) {
            m_impl->weakest = {.ratio = ratio, .equation = order[k]};
        }
        if (d[k] < 0.0) {
            ++m_impl->negative;
            if (!m_impl->firstNegative) {
                m_impl->firstNegative = order[k];
            }
        }
    }
    m_impl->factorized = true;
    return {};
}

std::optional<std::int32_t> SparseCholesky::firstNegativeEquation() const
{
    return m_impl->firstNegative;
}

SparseCholesky::WeakestPivot SparseCholesky::weakestPivot() const
{
    return m_impl->weakest;
}

std::int64_t SparseCholesky::negativePivots() const
{
    return m_impl->negative;
}

Expected<Eigen::VectorXd> SparseCholesky::solve(const Eigen::VectorXd& rhs) const
{
    auto solution = solveMany(rhs);
    if (!solution) {
        return tl::unexpected(solution.error());
    }
    return Eigen::VectorXd(solution->col(0));
}

Expected<Eigen::MatrixXd> SparseCholesky::solveMany(const Eigen::MatrixXd& rhs) const
{
    if (!m_impl->factorized) {
        return makeError("The system has not been factorized.");
    }
    if (rhs.size() == 0) {
        return Eigen::MatrixXd(rhs.rows(), rhs.cols());
    }
    if (rhs.rows() != static_cast<Eigen::Index>(m_impl->factor.order().size())) {
        return makeError("The linear system could not be solved.");
    }
    return m_impl->inArena([&] { return m_impl->factor.solve(rhs); });
}

} // namespace fem::core
