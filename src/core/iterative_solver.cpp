#include <fem/core/iterative_solver.hpp>

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace fem::core {

namespace {

// ADR 0024: the products are summed over chunks of fixed size, combined in
// order, so the result does not depend on the number of threads. A chunk
// holds whole preconditioner blocks (4096 rounded down to the block size).
constexpr std::int64_t kChunk = 4096;
// Design 025 §5.2: at most one progress report every 0.2 s.
constexpr double kReportSeconds = 0.2;
// Design 025 §5.2: stagnation when the smallest relative residual does not
// fall by 1e-3 of itself over 2000 iterations.
constexpr int kStagnationWindow = 2000;
constexpr double kStagnationDrop = 1e-3;
// The negligible pivot of the direct solver, for the Rayleigh quotient of the
// search direction against the largest diagonal entry.
constexpr double kNegligibleCurvature = 1e-14;

struct Sums
{
    double a = 0.0;
    double b = 0.0;
};

std::string residualText(double residual)
{
    std::ostringstream text;
    text << std::setprecision(3) << residual;
    return text.str();
}

} // namespace

struct IterativeSolver::Impl
{
    IterativeOptions options;
    int blockSize = 3;
    IterativeReport report;
    std::optional<std::int32_t> suspect;
    bool cancelled = false;

    bool factorized = false;
    std::int64_t n = 0;
    std::int64_t chunk = kChunk;
    // The full symmetric matrix, by rows.
    std::vector<std::int64_t> rowStart;
    std::vector<std::int32_t> columns;
    std::vector<double> values;
    // The inverse of each diagonal block (row-major, blockSize^2 apart).
    std::vector<double> blockInverse;
    double maxDiagonal = 0.0;

    [[nodiscard]] std::int64_t blockCount() const { return (n + blockSize - 1) / blockSize; }

    [[nodiscard]] std::int64_t chunkCount() const { return (n + chunk - 1) / chunk; }

    // Runs `f(begin, end)` over every chunk in parallel and sums its result
    // in chunk order: the same for any number of threads.
    template <typename F>
    Sums reduce(F&& f) const
    {
        const std::int64_t count = chunkCount();
        std::vector<Sums> partial(static_cast<std::size_t>(count));
        tbb::parallel_for(tbb::blocked_range<std::int64_t>(0, count),
                          [&](const tbb::blocked_range<std::int64_t>& range) {
                              for (std::int64_t c = range.begin(); c != range.end(); ++c) {
                                  const std::int64_t begin = c * chunk;
                                  const std::int64_t end = std::min(n, begin + chunk);
                                  partial[static_cast<std::size_t>(c)] = f(begin, end);
                              }
                          });
        Sums total;
        for (const Sums& s : partial) {
            total.a += s.a;
            total.b += s.b;
        }
        return total;
    }

    // z = M^-1 r on the rows [begin, end) (whole blocks).
    void precondition(const double* r, double* z, std::int64_t begin, std::int64_t end) const
    {
        const auto bs = static_cast<std::int64_t>(blockSize);
        for (std::int64_t start = begin; start < end; start += bs) {
            const std::int64_t m = std::min(bs, n - start);
            const double* inv =
                blockInverse.data() + static_cast<std::size_t>((start / bs) * bs * bs);
            for (std::int64_t i = 0; i < m; ++i) {
                double sum = 0.0;
                for (std::int64_t j = 0; j < m; ++j) {
                    sum += inv[i * bs + j] * r[start + j];
                }
                z[start + i] = sum;
            }
        }
    }

    Expected<void> build(const SparseMatrix& lower);
    Expected<Eigen::VectorXd> run(const Eigen::VectorXd& b);

    // Feature 033: kLanes systems at once, their values interleaved by row.
    static constexpr std::size_t kLanes = 4;
    using Lanes = std::array<double, kLanes>;
    // Shorter chunks than run(): a row has kLanes times the work.
    [[nodiscard]] std::int64_t laneChunk() const
    {
        return std::max<std::int64_t>(blockSize,
                                      chunk / std::int64_t{kLanes} / blockSize * blockSize);
    }
    [[nodiscard]] std::int64_t laneChunks() const { return (n + laneChunk() - 1) / laneChunk(); }
    struct LaneSums
    {
        Lanes a{};
        Lanes b{};
    };
    Expected<void> runLanes(const Eigen::MatrixXd& b, Eigen::Index first, Eigen::Index count,
                            Eigen::MatrixXd& x);
    template <typename F>
    LaneSums reduceLanes(F&& f) const;
    void preconditionLanes(const double* r, double* z, std::int64_t begin, std::int64_t end) const;

    [[nodiscard]] int iterationLimit() const
    {
        return options.maxIterations > 0
                   ? options.maxIterations
                   // Design 025 §5.2: max(2000, 20 * 10 * n^(1/3)).
                   : static_cast<int>(std::max(2000.0, 200.0 * std::cbrt(static_cast<double>(n))));
    }
    [[nodiscard]] tl::unexpected<Error> notConverged() const;
};

tl::unexpected<Error> IterativeSolver::Impl::notConverged() const
{
    return makeError("The iterative solver did not converge in " +
                     std::to_string(report.iterations) + " iterations (residual " +
                     residualText(report.residual) +
                     "). Check the supports and the mesh, or choose the direct solver.");
}

template <typename F>
IterativeSolver::Impl::LaneSums IterativeSolver::Impl::reduceLanes(F&& f) const
{
    const std::int64_t count = laneChunks();
    const std::int64_t length = laneChunk();
    std::vector<LaneSums> partial(static_cast<std::size_t>(count));
    tbb::parallel_for(tbb::blocked_range<std::int64_t>(0, count),
                      [&](const tbb::blocked_range<std::int64_t>& range) {
                          for (std::int64_t c = range.begin(); c != range.end(); ++c) {
                              const std::int64_t begin = c * length;
                              const std::int64_t end = std::min(n, begin + length);
                              partial[static_cast<std::size_t>(c)] = f(begin, end);
                          }
                      });
    LaneSums total;
    for (const LaneSums& s : partial) {
        for (std::size_t l = 0; l < kLanes; ++l) {
            total.a.at(l) += s.a.at(l);
            total.b.at(l) += s.b.at(l);
        }
    }
    return total;
}

void IterativeSolver::Impl::preconditionLanes(const double* r, double* z, std::int64_t begin,
                                              std::int64_t end) const
{
    const auto bs = static_cast<std::int64_t>(blockSize);
    constexpr auto kWidth = static_cast<std::int64_t>(kLanes);
    for (std::int64_t start = begin; start < end; start += bs) {
        const std::int64_t m = std::min(bs, n - start);
        const double* inv = blockInverse.data() + static_cast<std::size_t>((start / bs) * bs * bs);
        for (std::int64_t i = 0; i < m; ++i) {
            Eigen::Array4d sum = Eigen::Array4d::Zero();
            for (std::int64_t j = 0; j < m; ++j) {
                sum += inv[(i * bs) + j] *
                       Eigen::Map<const Eigen::Array4d>(r + ((start + j) * kWidth));
            }
            Eigen::Map<Eigen::Array4d>(z + ((start + i) * kWidth)) = sum;
        }
    }
}

// REQ-025-16 (design 025 §5.2): the full matrix by rows from the lower
// triangle, and the inverses of the diagonal blocks.
Expected<void> IterativeSolver::Impl::build(const SparseMatrix& lower)
{
    // Rows: entry (i, j) of the lower triangle goes to row i and, off the
    // diagonal, (j, i) to row j. Columns in order and rows in order within a
    // column leave every row sorted.
    std::vector<std::int64_t> count(static_cast<std::size_t>(n) + 1, 0);
    for (Eigen::Index j = 0; j < lower.outerSize(); ++j) {
        for (SparseMatrix::InnerIterator it(lower, j); it; ++it) {
            const auto i = static_cast<std::int64_t>(it.row());
            if (i < j) {
                continue; // only the lower triangle is read, as SparseCholesky
            }
            ++count[static_cast<std::size_t>(i) + 1];
            if (i != j) {
                ++count[static_cast<std::size_t>(j) + 1];
            }
        }
    }
    for (std::size_t i = 1; i < count.size(); ++i) {
        count[i] += count[i - 1];
    }
    rowStart = count;
    columns.assign(static_cast<std::size_t>(rowStart.back()), 0);
    values.assign(static_cast<std::size_t>(rowStart.back()), 0.0);
    std::vector<std::int64_t> next(rowStart.begin(), rowStart.end() - 1);
    for (Eigen::Index j = 0; j < lower.outerSize(); ++j) {
        for (SparseMatrix::InnerIterator it(lower, j); it; ++it) {
            const auto i = static_cast<std::int64_t>(it.row());
            if (i < j) {
                continue;
            }
            auto& atI = next[static_cast<std::size_t>(i)];
            columns[static_cast<std::size_t>(atI)] = static_cast<std::int32_t>(j);
            values[static_cast<std::size_t>(atI)] = it.value();
            ++atI;
            if (i != j) {
                auto& atJ = next[static_cast<std::size_t>(j)];
                columns[static_cast<std::size_t>(atJ)] = static_cast<std::int32_t>(i);
                values[static_cast<std::size_t>(atJ)] = it.value();
                ++atJ;
            }
        }
    }

    // The diagonal blocks, inverted in parallel. A block that is not
    // positive definite falls back to its scalar diagonal; a diagonal entry
    // that is not positive is a mechanism, as for the direct solver.
    const auto bs = static_cast<std::int64_t>(blockSize);
    const std::int64_t blocks = blockCount();
    blockInverse.assign(static_cast<std::size_t>(blocks * bs * bs), 0.0);
    std::vector<std::int32_t> badEquation(static_cast<std::size_t>(blocks), -1);
    tbb::parallel_for(
        tbb::blocked_range<std::int64_t>(0, blocks),
        [&](const tbb::blocked_range<std::int64_t>& range) {
            for (std::int64_t k = range.begin(); k != range.end(); ++k) {
                const std::int64_t start = k * bs;
                const std::int64_t m = std::min(bs, n - start);
                Eigen::MatrixXd block = Eigen::MatrixXd::Zero(m, m);
                for (std::int64_t i = 0; i < m; ++i) {
                    const auto row = static_cast<std::size_t>(start + i);
                    for (std::int64_t e = rowStart[row]; e < rowStart[row + 1]; ++e) {
                        const std::int64_t c = columns[static_cast<std::size_t>(e)] - start;
                        if (c >= 0 && c < m) {
                            block(i, c) = values[static_cast<std::size_t>(e)];
                        }
                    }
                }
                double* inv = blockInverse.data() + static_cast<std::size_t>(k * bs * bs);
                const Eigen::LLT<Eigen::MatrixXd> llt(block);
                if (llt.info() == Eigen::Success && block.diagonal().minCoeff() > 0.0) {
                    const Eigen::MatrixXd inverse = llt.solve(Eigen::MatrixXd::Identity(m, m));
                    if (inverse.allFinite()) {
                        for (std::int64_t i = 0; i < m; ++i) {
                            for (std::int64_t j = 0; j < m; ++j) {
                                inv[i * bs + j] = inverse(i, j);
                            }
                        }
                        continue;
                    }
                }
                for (std::int64_t i = 0; i < m; ++i) {
                    const double d = block(i, i);
                    if (!(d > 0.0) || !std::isfinite(1.0 / d)) {
                        badEquation[static_cast<std::size_t>(k)] =
                            static_cast<std::int32_t>(start + i);
                        break;
                    }
                    inv[i * bs + i] = 1.0 / d;
                }
            }
        });
    maxDiagonal = 0.0;
    for (std::int64_t i = 0; i < n; ++i) {
        const auto row = static_cast<std::size_t>(i);
        for (std::int64_t e = rowStart[row]; e < rowStart[row + 1]; ++e) {
            if (columns[static_cast<std::size_t>(e)] == i) {
                maxDiagonal = std::max(maxDiagonal, values[static_cast<std::size_t>(e)]);
            }
        }
    }
    for (const std::int32_t eq : badEquation) {
        if (eq >= 0) {
            suspect = eq;
            return makeError("The system matrix is singular or not positive definite "
                             "(a support may be missing).");
        }
    }
    return {};
}

// REQ-025-16, 18, 19 (design 025 §5.2): preconditioned conjugate gradients
// from x = 0, inside the arena of the requested threads.
Expected<Eigen::VectorXd> IterativeSolver::Impl::run(const Eigen::VectorXd& b)
{
    const RunControl& control = options.control;
    const auto size = static_cast<Eigen::Index>(n);
    Eigen::VectorXd x = Eigen::VectorXd::Zero(size);
    Eigen::VectorXd r = b;
    Eigen::VectorXd z(size);
    Eigen::VectorXd p(size);
    Eigen::VectorXd q(size);
    double* xs = x.data();
    double* rs = r.data();
    double* zs = z.data();
    double* ps = p.data();
    double* qs = q.data();

    const Sums start = reduce([&](std::int64_t begin, std::int64_t end) {
        precondition(rs, zs, begin, end);
        Sums s;
        for (std::int64_t i = begin; i < end; ++i) {
            ps[i] = zs[i];
            s.a += rs[i] * zs[i];
            s.b += rs[i] * rs[i];
        }
        return s;
    });
    const double bNorm = std::sqrt(start.b);
    if (bNorm == 0.0) {
        report = {.iterations = 0, .residual = 0.0, .converged = true};
        control.report(
            {.stage = RunStage::Solution, .fraction = 1.0, .iteration = 0, .residual = 0.0});
        return x;
    }
    const double tolerance = options.tolerance;
    const int maxIterations = iterationLimit();
    const auto fraction = [&](double relative) {
        if (!(relative < 1.0) || !(tolerance < 1.0)) {
            return 0.0;
        }
        return std::clamp(std::log(relative) / std::log(tolerance), 0.0, 1.0);
    };
    const auto progress = [&](int iteration, double relative) {
        control.report({.stage = RunStage::Solution,
                        .fraction = fraction(relative),
                        .iteration = iteration,
                        .residual = relative});
    };
    const auto largest = [&](const Eigen::VectorXd& v) {
        Eigen::Index at = 0;
        v.cwiseAbs().maxCoeff(&at);
        return static_cast<std::int32_t>(at);
    };

    double rz = start.a;
    double relative = 1.0;
    double best = relative;
    double windowBest = relative;
    auto lastReport = std::chrono::steady_clock::now();
    for (int k = 1; k <= maxIterations; ++k) {
        if (control.cancelled()) {
            report = {.iterations = k - 1, .residual = relative, .converged = false};
            cancelled = true;
            return makeCancelled();
        }
        // q = K p and p.q.
        const Sums curvature = reduce([&](std::int64_t begin, std::int64_t end) {
            Sums s;
            for (std::int64_t i = begin; i < end; ++i) {
                double sum = 0.0;
                const auto row = static_cast<std::size_t>(i);
                for (std::int64_t e = rowStart[row]; e < rowStart[row + 1]; ++e) {
                    sum += values[static_cast<std::size_t>(e)] *
                           ps[columns[static_cast<std::size_t>(e)]];
                }
                qs[i] = sum;
                s.a += ps[i] * sum;
                s.b += ps[i] * ps[i];
            }
            return s;
        });
        const double pq = curvature.a;
        if (!(pq > kNegligibleCurvature * maxDiagonal * curvature.b) || !std::isfinite(pq)) {
            // REQ-025-19: non-positive (or negligible, against the largest
            // diagonal entry) curvature: an indefinite or singular matrix.
            report = {.iterations = k, .residual = relative, .converged = false};
            suspect = largest(p);
            progress(k, relative);
            return makeError("The model may be a mechanism near equation " +
                             std::to_string(*suspect) +
                             " (the iterative solver found no positive stiffness there).");
        }
        const double alpha = rz / pq;
        const Sums next = reduce([&](std::int64_t begin, std::int64_t end) {
            Sums s;
            for (std::int64_t i = begin; i < end; ++i) {
                xs[i] += alpha * ps[i];
                rs[i] -= alpha * qs[i];
            }
            precondition(rs, zs, begin, end);
            for (std::int64_t i = begin; i < end; ++i) {
                s.a += rs[i] * zs[i];
                s.b += rs[i] * rs[i];
            }
            return s;
        });
        relative = std::sqrt(next.b) / bNorm;
        report.iterations = k;
        if (relative <= tolerance) {
            report = {.iterations = k, .residual = relative, .converged = true};
            progress(k, relative);
            return x;
        }
        const auto now = std::chrono::steady_clock::now();
        if (k == 1 || std::chrono::duration<double>(now - lastReport).count() >= kReportSeconds) {
            progress(k, relative);
            lastReport = now;
        }
        best = std::min(best, relative);
        if (k % kStagnationWindow == 0) {
            if (!(best < (1.0 - kStagnationDrop) * windowBest)) {
                break; // REQ-025-19: stagnation
            }
            windowBest = best;
        }
        const double beta = next.a / rz;
        rz = next.a;
        tbb::parallel_for(tbb::blocked_range<std::int64_t>(0, n),
                          [&](const tbb::blocked_range<std::int64_t>& range) {
                              for (std::int64_t i = range.begin(); i != range.end(); ++i) {
                                  ps[i] = zs[i] + beta * ps[i];
                              }
                          });
    }
    // REQ-025-19: no convergence (the limit or stagnation).
    report.residual = relative;
    report.converged = false;
    suspect = largest(x);
    progress(report.iterations, relative);
    return notConverged();
}

// The method of run() on `count` columns of b from `first`; the lanes left
// over have a zero right side. A converged lane stays as it is.
Expected<void> IterativeSolver::Impl::runLanes(const Eigen::MatrixXd& b, Eigen::Index first,
                                               Eigen::Index count, Eigen::MatrixXd& x)
{
    using Array = Eigen::Array4d;
    using Values = Eigen::Map<Array>;
    using Constant = Eigen::Map<const Array>;
    constexpr auto kWidth = static_cast<std::int64_t>(kLanes);
    const RunControl& control = options.control;
    const auto size = static_cast<Eigen::Index>(n * kWidth);
    Eigen::VectorXd xs = Eigen::VectorXd::Zero(size);
    Eigen::VectorXd rs = Eigen::VectorXd::Zero(size);
    Eigen::VectorXd zs(size);
    Eigen::VectorXd ps(size);
    Eigen::VectorXd qs(size);
    for (Eigen::Index l = 0; l < count; ++l) {
        Eigen::Map<Eigen::VectorXd, 0, Eigen::InnerStride<kLanes>>(rs.data() + l, n) =
            b.col(first + l);
    }
    const auto store = [](LaneSums& sums, const Array& a, const Array& c) {
        Values(sums.a.data()) = a;
        Values(sums.b.data()) = c;
    };

    const LaneSums start = reduceLanes([&](std::int64_t begin, std::int64_t end) {
        preconditionLanes(rs.data(), zs.data(), begin, end);
        Array rz = Array::Zero();
        Array rr = Array::Zero();
        for (std::int64_t i = begin; i < end; ++i) {
            const Constant r(rs.data() + (i * kWidth));
            const Constant z(zs.data() + (i * kWidth));
            Values(ps.data() + (i * kWidth)) = z;
            rz += r * z;
            rr += r * r;
        }
        LaneSums s;
        store(s, rz, rr);
        return s;
    });
    std::array<bool, kLanes> active{};
    Lanes bNorm{};
    Lanes rz = start.a;
    Lanes relative{};
    for (std::size_t l = 0; l < kLanes; ++l) {
        bNorm.at(l) = std::sqrt(start.b.at(l));
        active.at(l) = bNorm.at(l) > 0.0;
        relative.at(l) = active.at(l) ? 1.0 : 0.0;
    }
    const auto largest = [&](const Eigen::VectorXd& v, std::size_t lane) {
        Eigen::Index at = 0;
        Eigen::Map<const Eigen::VectorXd, 0, Eigen::InnerStride<kLanes>>(v.data() + lane, n)
            .cwiseAbs()
            .maxCoeff(&at);
        return static_cast<std::int32_t>(at);
    };
    const auto worst = [&] { return *std::ranges::max_element(relative); };
    const auto progress = [&](int iteration) {
        const double r = worst();
        const double fraction =
            r > 0.0 && r < 1.0 && options.tolerance < 1.0
                ? std::clamp(std::log(r) / std::log(options.tolerance), 0.0, 1.0)
                : (r > 0.0 ? 0.0 : 1.0);
        control.report({.stage = RunStage::Solution,
                        .fraction = fraction,
                        .iteration = iteration,
                        .residual = r});
    };
    const auto finish = [&](int iterations, bool converged) {
        report.iterations = std::max(report.iterations, iterations);
        report.residual = std::max(report.residual, worst());
        report.converged = converged;
    };

    const int maxIterations = iterationLimit();
    double best = 1.0;
    double windowBest = 1.0;
    auto lastReport = std::chrono::steady_clock::now();
    int k = 0;
    while (std::ranges::any_of(active, [](bool a) { return a; })) {
        if (control.cancelled()) {
            finish(k, false);
            cancelled = true;
            return makeCancelled();
        }
        if (k == maxIterations) {
            finish(k, false);
            progress(k);
            return notConverged();
        }
        ++k;
        const LaneSums curvature = reduceLanes([&](std::int64_t begin, std::int64_t end) {
            Array pq = Array::Zero();
            Array pp = Array::Zero();
            for (std::int64_t i = begin; i < end; ++i) {
                Array sum = Array::Zero();
                const auto row = static_cast<std::size_t>(i);
                for (std::int64_t e = rowStart[row]; e < rowStart[row + 1]; ++e) {
                    sum += values[static_cast<std::size_t>(e)] *
                           Constant(ps.data() +
                                    (std::int64_t{columns[static_cast<std::size_t>(e)]} * kWidth));
                }
                Values(qs.data() + (i * kWidth)) = sum;
                const Constant p(ps.data() + (i * kWidth));
                pq += p * sum;
                pp += p * p;
            }
            LaneSums s;
            store(s, pq, pp);
            return s;
        });
        Lanes alpha{};
        for (std::size_t l = 0; l < kLanes; ++l) {
            if (!active.at(l)) {
                continue;
            }
            const double pq = curvature.a.at(l);
            if (!(pq > kNegligibleCurvature * maxDiagonal * curvature.b.at(l)) ||
                !std::isfinite(pq)) {
                finish(k, false);
                suspect = largest(ps, l);
                progress(k);
                return makeError("The model may be a mechanism near equation " +
                                 std::to_string(*suspect) +
                                 " (the iterative solver found no positive stiffness there).");
            }
            alpha.at(l) = rz.at(l) / pq;
        }
        const Array step = Constant(alpha.data());
        const LaneSums next = reduceLanes([&](std::int64_t begin, std::int64_t end) {
            for (std::int64_t i = begin; i < end; ++i) {
                Values(xs.data() + (i * kWidth)) += step * Constant(ps.data() + (i * kWidth));
                Values(rs.data() + (i * kWidth)) -= step * Constant(qs.data() + (i * kWidth));
            }
            preconditionLanes(rs.data(), zs.data(), begin, end);
            Array rzNext = Array::Zero();
            Array rr = Array::Zero();
            for (std::int64_t i = begin; i < end; ++i) {
                const Constant r(rs.data() + (i * kWidth));
                rzNext += r * Constant(zs.data() + (i * kWidth));
                rr += r * r;
            }
            LaneSums s;
            store(s, rzNext, rr);
            return s;
        });
        Lanes beta{};
        for (std::size_t l = 0; l < kLanes; ++l) {
            if (!active.at(l)) {
                continue;
            }
            relative.at(l) = std::sqrt(next.b.at(l)) / bNorm.at(l);
            if (relative.at(l) <= options.tolerance) {
                active.at(l) = false; // its step is 0 from now on
                continue;
            }
            beta.at(l) = next.a.at(l) / rz.at(l);
            rz.at(l) = next.a.at(l);
        }
        const auto now = std::chrono::steady_clock::now();
        if (k == 1 || std::chrono::duration<double>(now - lastReport).count() >= kReportSeconds) {
            progress(k);
            lastReport = now;
        }
        best = std::min(best, worst());
        if (k % kStagnationWindow == 0) {
            if (!(best < (1.0 - kStagnationDrop) * windowBest)) {
                finish(k, false);
                return notConverged(); // REQ-025-19: stagnation
            }
            windowBest = best;
        }
        const Array direction = Constant(beta.data());
        const std::int64_t length = laneChunk();
        const std::int64_t chunks = laneChunks();
        tbb::parallel_for(tbb::blocked_range<std::int64_t>(0, chunks),
                          [&](const tbb::blocked_range<std::int64_t>& range) {
                              const std::int64_t end = std::min(n, range.end() * length);
                              for (std::int64_t i = range.begin() * length; i < end; ++i) {
                                  Values p(ps.data() + (i * kWidth));
                                  p = Constant(zs.data() + (i * kWidth)) + direction * p;
                              }
                          });
    }
    finish(k, true);
    progress(k);
    for (Eigen::Index l = 0; l < count; ++l) {
        x.col(first + l) =
            Eigen::Map<const Eigen::VectorXd, 0, Eigen::InnerStride<kLanes>>(xs.data() + l, n);
    }
    return {};
}

IterativeSolver::IterativeSolver(IterativeOptions options, int blockSize)
    : m_impl(std::make_unique<Impl>())
{
    m_impl->options = std::move(options);
    m_impl->blockSize = std::max(1, blockSize);
    // Chunks hold whole blocks (deterministic sums, block-wise preconditioner).
    m_impl->chunk =
        std::max<std::int64_t>(m_impl->blockSize, (kChunk / m_impl->blockSize) * m_impl->blockSize);
}

IterativeSolver::~IterativeSolver() = default;

Expected<void> IterativeSolver::factorize(const SparseMatrix& lowerTriangle)
{
    Impl& impl = *m_impl;
    impl.factorized = false;
    impl.suspect.reset();
    impl.cancelled = false;
    impl.report = {};
    if (lowerTriangle.rows() != lowerTriangle.cols()) {
        return makeError("The system matrix is not square.");
    }
    impl.n = lowerTriangle.rows();
    const int threads = impl.options.threads;
    tbb::task_arena arena(threads > 0 ? threads : tbb::task_arena::automatic);
    auto built = arena.execute([&] { return impl.build(lowerTriangle); });
    if (!built) {
        return built;
    }
    impl.factorized = true;
    return {};
}

Expected<Eigen::VectorXd> IterativeSolver::solve(const Eigen::VectorXd& rhs) const
{
    Impl& impl = *m_impl;
    impl.suspect.reset();
    impl.cancelled = false;
    impl.report = {};
    if (!impl.factorized) {
        return makeError("The system has not been factorized.");
    }
    if (rhs.size() != impl.n) {
        return makeError("The linear system could not be solved.");
    }
    if (impl.n == 0) {
        impl.report.converged = true;
        return Eigen::VectorXd();
    }
    const int threads = impl.options.threads;
    tbb::task_arena arena(threads > 0 ? threads : tbb::task_arena::automatic);
    return arena.execute([&] { return impl.run(rhs); });
}

Expected<Eigen::MatrixXd> IterativeSolver::solveMany(const Eigen::MatrixXd& rhs) const
{
    Impl& impl = *m_impl;
    if (rhs.cols() < 2 || !impl.factorized || rhs.rows() != impl.n || impl.n == 0) {
        return LinearSolver::solveMany(rhs);
    }
    impl.suspect.reset();
    impl.cancelled = false;
    impl.report = {};
    Eigen::MatrixXd solution(rhs.rows(), rhs.cols());
    const int threads = impl.options.threads;
    tbb::task_arena arena(threads > 0 ? threads : tbb::task_arena::automatic);
    constexpr auto kWidth = static_cast<Eigen::Index>(Impl::kLanes);
    for (Eigen::Index first = 0; first < rhs.cols(); first += kWidth) {
        const Eigen::Index count = std::min(kWidth, rhs.cols() - first);
        auto done = arena.execute([&] { return impl.runLanes(rhs, first, count, solution); });
        if (!done) {
            return tl::unexpected(done.error());
        }
    }
    return solution;
}

const IterativeReport& IterativeSolver::report() const noexcept
{
    return m_impl->report;
}

std::optional<std::int32_t> IterativeSolver::suspectEquation() const noexcept
{
    return m_impl->suspect;
}

bool IterativeSolver::cancelled() const noexcept
{
    return m_impl->cancelled;
}

} // namespace fem::core
