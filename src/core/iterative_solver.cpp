#include "detail/block_matrix.hpp"

#include <fem/core/iterative_solver.hpp>

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace fem::core {

namespace {

// ADR 0024: the products are summed over chunks of fixed size, combined in
// order, so the result does not depend on the number of threads. A chunk
// holds whole blocks.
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
// Design 038 §5.5: the device goes down to this part of the residual before it
// is taken again in double precision, and to this part of the tolerance.
constexpr double kDeviceReduction = 1e-2;
constexpr double kDeviceMargin = 0.7;
// Single precision has given all it can when the residual does not fall by a
// tenth in this many iterations, or in half of those already done.
constexpr int kDeviceWindow = 200;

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
    std::vector<std::int32_t> place;      // per equation
    std::vector<std::int32_t> equationAt; // per place; -1 without one
    detail::BlockMatrix matrix;
    detail::CoarseSpace coarse;
    std::unique_ptr<AcceleratedMatrix> device;
    std::string noDevice; // why there is none

    template <int Lanes>
    using Values = std::array<double, static_cast<std::size_t>(Lanes)>;
    template <int Lanes>
    struct Sums
    {
        Values<Lanes> a{};
        Values<Lanes> b{};
    };

    // Runs `f(begin, end)` over every chunk of block rows in parallel and sums
    // its result in chunk order: the same for any number of threads.
    template <int Lanes, typename F>
    [[nodiscard]] Sums<Lanes> reduce(const F& f) const
    {
        constexpr std::int64_t kRows = kChunk / 3 / Lanes;
        const std::int64_t count = (matrix.blocks + kRows - 1) / kRows;
        std::vector<Sums<Lanes>> partial(static_cast<std::size_t>(count));
        tbb::parallel_for(tbb::blocked_range<std::int64_t>(0, count),
                          [&](const tbb::blocked_range<std::int64_t>& range) {
                              for (std::int64_t c = range.begin(); c != range.end(); ++c) {
                                  const std::int64_t begin = c * kRows;
                                  const std::int64_t end =
                                      std::min<std::int64_t>(matrix.blocks, begin + kRows);
                                  partial[static_cast<std::size_t>(c)] = f(begin, end);
                              }
                          });
        Sums<Lanes> total;
        for (const auto& s : partial) {
            for (std::size_t l = 0; l < total.a.size(); ++l) {
                total.a.at(l) += s.a.at(l);
                total.b.at(l) += s.b.at(l);
            }
        }
        return total;
    }

    // The systems being solved, one per lane; a lane left over has a zero
    // right side.
    template <int Lanes>
    struct Systems
    {
        Eigen::VectorXd b; // by places, the lanes together
        Eigen::VectorXd x;
        Eigen::VectorXd r;
        Values<Lanes> norm{};     // of b
        Values<Lanes> relative{}; // of r against b
        int iterations = 0;

        [[nodiscard]] double worst() const { return *std::ranges::max_element(relative); }
    };

    void prepareLayout(std::int64_t size);
    Expected<void> build(const SparseMatrix& lower);
    [[nodiscard]] SlicedMatrix sliced() const;

    template <int Lanes>
    Expected<void> solve(const Eigen::MatrixXd& b, Eigen::Index first, Eigen::Index count,
                         Eigen::MatrixXd& x);
    // From the solution that `s` already has.
    template <int Lanes>
    Expected<void> onProcessor(Systems<Lanes>& s);
    // False when the device gave up: `report.fallback` says why.
    template <int Lanes>
    Expected<bool> onDevice(Systems<Lanes>& s);
    // r = b - A x, and its size.
    template <int Lanes>
    void residual(Systems<Lanes>& s) const;
    template <int Lanes>
    void progress(const Systems<Lanes>& s) const;
    template <int Lanes>
    void finish(const Systems<Lanes>& s, bool converged);
    // The equation with the largest value of a lane.
    template <int Lanes>
    [[nodiscard]] std::int32_t largest(const Eigen::VectorXd& v, std::size_t lane) const;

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

void IterativeSolver::Impl::prepareLayout(std::int64_t size)
{
    n = size;
    const auto count = static_cast<std::size_t>(n);
    if (options.layout.place.size() == count) {
        place = options.layout.place;
        matrix.blocks = options.layout.blocks;
    } else {
        // One equation per block, or three.
        const std::int32_t step = blockSize == 1 ? 3 : 1;
        place.resize(count);
        for (std::size_t i = 0; i < count; ++i) {
            place[i] = step * static_cast<std::int32_t>(i);
        }
        matrix.blocks = static_cast<std::int32_t>(blockSize == 1 ? n : (n + 2) / 3);
    }
    equationAt.assign(3 * static_cast<std::size_t>(matrix.blocks), -1);
    for (std::size_t i = 0; i < count; ++i) {
        equationAt[static_cast<std::size_t>(place[i])] = static_cast<std::int32_t>(i);
    }
}

Expected<void> IterativeSolver::Impl::build(const SparseMatrix& lower)
{
    // REQ-038-12: a cancel leaves both early.
    const auto bad = matrix.build(lower, place, matrix.blocks, options.control);
    if (!options.control.cancelled()) {
        if (bad) {
            suspect = *bad;
            return makeError("The system matrix is singular or not positive definite "
                             "(a support may be missing).");
        }
        coarse.build(matrix, options.layout, place, options.control);
    }
    if (options.control.cancelled()) {
        cancelled = true;
        return makeCancelled();
    }
    return {};
}

// Design 038 §5.5: the matrix as the device wants it.
SlicedMatrix IterativeSolver::Impl::sliced() const
{
    constexpr std::size_t kRows = SlicedMatrix::kSliceRows;
    SlicedMatrix s;
    const auto blocks = static_cast<std::size_t>(matrix.blocks);
    const std::size_t slices = (blocks + kRows - 1) / kRows;
    s.rows = static_cast<std::uint32_t>(slices * kRows);
    const auto length = [&](std::size_t row) {
        return row < blocks
                   ? static_cast<std::size_t>(matrix.rowStart[row + 1] - matrix.rowStart[row])
                   : std::size_t{0};
    };
    s.sliceStart.assign(slices + 1, 0);
    for (std::size_t k = 0; k < slices; ++k) {
        std::size_t longest = 0;
        for (std::size_t r = 0; r < kRows; ++r) {
            longest = std::max(longest, length((k * kRows) + r));
        }
        s.sliceStart[k + 1] = s.sliceStart[k] + static_cast<std::uint32_t>(longest * kRows);
    }
    s.columns.assign(s.sliceStart.back(), SlicedMatrix::kNone);
    s.values.assign(9 * std::size_t{s.sliceStart.back()}, 0.0F);
    s.inverse.assign(9 * std::size_t{s.rows}, 0.0F);
    tbb::parallel_for(std::size_t{0}, slices, [&](std::size_t k) {
        for (std::size_t r = 0; r < kRows; ++r) {
            const std::size_t row = (k * kRows) + r;
            for (std::size_t e = 0; e < length(row); ++e) {
                const std::size_t group = s.sliceStart[k] + (e * kRows);
                const std::size_t from = static_cast<std::size_t>(matrix.rowStart[row]) + e;
                s.columns[group + r] = static_cast<std::uint32_t>(matrix.columns[from]);
                for (std::size_t c = 0; c < 9; ++c) {
                    s.values[(9 * group) + (c * kRows) + r] =
                        static_cast<float>(matrix.values[(9 * from) + c]);
                }
            }
            for (std::size_t c = 0; c < 9 && row < blocks; ++c) {
                s.inverse[(9 * k * kRows) + (c * kRows) + r] =
                    static_cast<float>(matrix.inverse[(9 * row) + c]);
            }
        }
    });
    if (coarse.empty()) {
        return s;
    }
    s.groups = static_cast<std::uint32_t>(coarse.groups);
    s.groupStart.assign(coarse.groupStart.begin(), coarse.groupStart.end());
    s.members.assign(coarse.members.begin(), coarse.members.end());
    s.groupOf.assign(s.rows, SlicedMatrix::kNone);
    s.arm.assign(4 * std::size_t{s.rows}, 0.0F);
    for (std::size_t row = 0; row < blocks; ++row) {
        const std::int32_t group = coarse.groupOf[row];
        if (group < 0) {
            continue;
        }
        s.groupOf[row] = static_cast<std::uint32_t>(group);
        const Eigen::Vector3d& arm = coarse.arm[row];
        const Eigen::Vector3d& free = coarse.free[row];
        const double mask = free.x() + (2.0 * free.y()) + (4.0 * free.z()) +
                            (coarse.turns[static_cast<std::size_t>(group)] != 0 ? 8.0 : 0.0);
        for (std::size_t c = 0; c < 4; ++c) {
            s.arm[(4 * row) + c] =
                static_cast<float>(c < 3 ? arm[static_cast<Eigen::Index>(c)] : mask);
        }
    }
    const Eigen::MatrixXf inverse = coarse.inverse.cast<float>();
    s.coarseInverse.assign(inverse.data(), inverse.data() + inverse.size());
    return s;
}

template <int Lanes>
void IterativeSolver::Impl::residual(Systems<Lanes>& s) const
{
    using Array = Eigen::Array<double, Lanes, 1>;
    const Sums<Lanes> sums = reduce<Lanes>([&](std::int64_t begin, std::int64_t end) {
        matrix.times<Lanes>(s.x.data(), s.r.data(), begin, end);
        Array rr = Array::Zero();
        for (std::int64_t i = 3 * begin; i < 3 * end; ++i) {
            Eigen::Map<Array> r(s.r.data() + (i * Lanes));
            r = Eigen::Map<const Array>(s.b.data() + (i * Lanes)) - r;
            rr += r * r;
        }
        Sums<Lanes> part;
        Eigen::Map<Array>(part.a.data()) = rr;
        return part;
    });
    for (std::size_t l = 0; l < sums.a.size(); ++l) {
        s.relative.at(l) = s.norm.at(l) > 0.0 ? std::sqrt(sums.a.at(l)) / s.norm.at(l) : 0.0;
    }
}

template <int Lanes>
void IterativeSolver::Impl::progress(const Systems<Lanes>& s) const
{
    const double r = s.worst();
    const double tolerance = options.tolerance;
    const double fraction = r > 0.0 && r < 1.0 && tolerance < 1.0
                                ? std::clamp(std::log(r) / std::log(tolerance), 0.0, 1.0)
                                : (r > 0.0 ? 0.0 : 1.0);
    options.control.report({.stage = RunStage::Solution,
                            .fraction = fraction,
                            .iteration = s.iterations,
                            .residual = r});
}

template <int Lanes>
void IterativeSolver::Impl::finish(const Systems<Lanes>& s, bool converged)
{
    report.iterations = std::max(report.iterations, s.iterations);
    report.residual = std::max(report.residual, s.worst());
    report.converged = converged;
}

template <int Lanes>
std::int32_t IterativeSolver::Impl::largest(const Eigen::VectorXd& v, std::size_t lane) const
{
    std::int32_t best = 0;
    double size = -1.0;
    for (std::int64_t e = 0; e < n; ++e) {
        const std::int64_t p = place[static_cast<std::size_t>(e)];
        const double value = std::abs(v[(p * Lanes) + static_cast<std::int64_t>(lane)]);
        if (value > size) {
            size = value;
            best = static_cast<std::int32_t>(e);
        }
    }
    return best;
}

// REQ-025-16, 18, 19 (design 025 §5.2): preconditioned conjugate gradients,
// one per lane; they share the products with the matrix, which are mostly
// memory traffic. A converged lane stays as it is.
template <int Lanes>
Expected<void> IterativeSolver::Impl::onProcessor(Systems<Lanes>& s)
{
    using Array = Eigen::Array<double, Lanes, 1>;
    using Map = Eigen::Map<Array>;
    using Constant = Eigen::Map<const Array>;
    const RunControl& control = options.control;
    const Eigen::Index size = s.x.size();
    Eigen::VectorXd zs(size);
    Eigen::VectorXd ps = Eigen::VectorXd::Zero(size);
    Eigen::VectorXd qs(size);
    const auto pack = [](const Array& a, const Array& b) {
        Sums<Lanes> sums;
        Map(sums.a.data()) = a;
        Map(sums.b.data()) = b;
        return sums;
    };
    // x += step p, r -= step q, z = M^-1 r; r.z and r.r.
    const auto advance = [&](const Values<Lanes>& by) {
        const Array step = Constant(by.data());
        Sums<Lanes> sums = reduce<Lanes>([&](std::int64_t begin, std::int64_t end) {
            for (std::int64_t i = 3 * begin; i < 3 * end; ++i) {
                Map(s.x.data() + (i * Lanes)) += step * Constant(ps.data() + (i * Lanes));
                Map(s.r.data() + (i * Lanes)) -= step * Constant(qs.data() + (i * Lanes));
            }
            matrix.precondition<Lanes>(s.r.data(), zs.data(), begin, end);
            Array rz = Array::Zero();
            Array rr = Array::Zero();
            for (std::int64_t i = 3 * begin; i < 3 * end; ++i) {
                const Constant r(s.r.data() + (i * Lanes));
                rz += r * Constant(zs.data() + (i * Lanes));
                rr += r * r;
            }
            return pack(rz, rr);
        });
        if (!coarse.empty()) {
            coarse.add<Lanes>(s.r.data(), zs.data());
            sums.a = reduce<Lanes>([&](std::int64_t begin, std::int64_t end) {
                         Array rz = Array::Zero();
                         for (std::int64_t i = 3 * begin; i < 3 * end; ++i) {
                             rz += Constant(s.r.data() + (i * Lanes)) *
                                   Constant(zs.data() + (i * Lanes));
                         }
                         return pack(rz, rz);
                     }).a;
        }
        return sums;
    };
    // p = z + beta p.
    const auto turn = [&](const Values<Lanes>& by) {
        const Array beta = Constant(by.data());
        static_cast<void>(reduce<Lanes>([&](std::int64_t begin, std::int64_t end) {
            for (std::int64_t i = 3 * begin; i < 3 * end; ++i) {
                Map p(ps.data() + (i * Lanes));
                p = Constant(zs.data() + (i * Lanes)) + beta * p;
            }
            return Sums<Lanes>{};
        }));
    };

    qs.setZero();
    Values<Lanes> rz = advance({}).a;
    turn({});
    std::array<bool, static_cast<std::size_t>(Lanes)> active{};
    for (std::size_t l = 0; l < active.size(); ++l) {
        active.at(l) = s.relative.at(l) > options.tolerance;
    }
    const int maxIterations = iterationLimit();
    double best = s.worst();
    double windowBest = best;
    auto lastReport = std::chrono::steady_clock::now();
    const int before = s.iterations;
    int k = 0;
    while (std::ranges::any_of(active, [](bool a) { return a; })) {
        if (control.cancelled()) {
            finish(s, false);
            cancelled = true;
            return makeCancelled();
        }
        if (k == maxIterations) {
            finish(s, false);
            progress(s);
            return notConverged(); // REQ-025-19
        }
        ++k;
        s.iterations = before + k;
        const Sums<Lanes> curvature = reduce<Lanes>([&](std::int64_t begin, std::int64_t end) {
            matrix.times<Lanes>(ps.data(), qs.data(), begin, end);
            Array pq = Array::Zero();
            Array pp = Array::Zero();
            for (std::int64_t i = 3 * begin; i < 3 * end; ++i) {
                const Constant p(ps.data() + (i * Lanes));
                pq += p * Constant(qs.data() + (i * Lanes));
                pp += p * p;
            }
            return pack(pq, pp);
        });
        Values<Lanes> alpha{};
        for (std::size_t l = 0; l < active.size(); ++l) {
            if (!active.at(l)) {
                continue;
            }
            const double pq = curvature.a.at(l);
            if (!(pq > kNegligibleCurvature * matrix.largestDiagonal * curvature.b.at(l)) ||
                !std::isfinite(pq)) {
                // REQ-025-19: non-positive (or negligible, against the largest
                // diagonal entry) curvature: an indefinite or singular matrix.
                finish(s, false);
                suspect = largest<Lanes>(ps, l);
                progress(s);
                return makeError("The model may be a mechanism near equation " +
                                 std::to_string(*suspect) +
                                 " (the iterative solver found no positive stiffness there).");
            }
            alpha.at(l) = rz.at(l) / pq;
        }
        const Sums<Lanes> next = advance(alpha);
        Values<Lanes> beta{};
        for (std::size_t l = 0; l < active.size(); ++l) {
            if (!active.at(l)) {
                continue;
            }
            s.relative.at(l) = std::sqrt(next.b.at(l)) / s.norm.at(l);
            if (s.relative.at(l) <= options.tolerance) {
                active.at(l) = false; // its step is 0 from now on
                continue;
            }
            beta.at(l) = next.a.at(l) / rz.at(l);
            rz.at(l) = next.a.at(l);
        }
        const auto now = std::chrono::steady_clock::now();
        // The last iteration is reported at the end, once.
        const bool last =
            k == maxIterations || std::ranges::none_of(active, [](bool a) { return a; });
        if (!last &&
            (k == 1 || std::chrono::duration<double>(now - lastReport).count() >= kReportSeconds)) {
            progress(s);
            lastReport = now;
        }
        best = std::min(best, s.worst());
        if (k % kStagnationWindow == 0) {
            if (!(best < (1.0 - kStagnationDrop) * windowBest)) {
                finish(s, false);
                return notConverged(); // REQ-025-19: stagnation
            }
            windowBest = best;
        }
        turn(beta);
    }
    finish(s, true);
    progress(s);
    return {};
}

// Design 038 §5.5: the iterations on the device, in single precision; now and
// then the solution so far comes back, its residual is taken in double
// precision, and the device goes on from it with the same direction.
template <int Lanes>
Expected<bool> IterativeSolver::Impl::onDevice(Systems<Lanes>& s)
{
    const auto give = [&](const std::string& why) {
        report.fallback = why;
        return false;
    };
    const RunControl& control = options.control;
    const auto used = static_cast<std::size_t>(s.x.size());
    constexpr auto kSlice = std::size_t{SlicedMatrix::kSliceRows};
    const std::size_t rows =
        (static_cast<std::size_t>(matrix.blocks) + kSlice - 1) / kSlice * kSlice;
    std::vector<float> values(3 * rows * static_cast<std::size_t>(Lanes), 0.0F);
    const Eigen::Map<Eigen::VectorXf> single(values.data(), static_cast<Eigen::Index>(used));
    if (auto ready = device->start(Lanes); !ready) {
        return give(ready.error().message);
    }
    // Against the norms, every lane is about 1 at the start.
    using Array = Eigen::Array<double, Lanes, 1>;
    Array norm = Eigen::Map<const Array>(s.norm.data());
    norm = (norm > 0.0).select(norm, Array::Ones());
    const auto forEachPlace = [&](const auto& run) {
        tbb::parallel_for(tbb::blocked_range<std::int64_t>(0, 3 * std::int64_t{matrix.blocks}),
                          [&](const tbb::blocked_range<std::int64_t>& range) {
                              for (std::int64_t i = range.begin(); i != range.end(); ++i) {
                                  run(i * Lanes);
                              }
                          });
    };
    int stuck = 0;
    const int most = iterationLimit();
    while (s.worst() > options.tolerance) {
        forEachPlace([&](std::int64_t i) {
            Eigen::Map<Eigen::Array<float, Lanes, 1>>(values.data() + i) =
                (Eigen::Map<const Array>(s.r.data() + i) / norm).template cast<float>();
        });
        if (auto set = device->setResidual(values); !set) {
            return give(set.error().message);
        }
        // Down to a part of the residual that single precision can follow.
        std::array<double, kMostLanes> target{};
        for (std::size_t l = 0; l < s.relative.size(); ++l) {
            target.at(l) =
                std::max(kDeviceMargin * options.tolerance, kDeviceReduction * s.relative.at(l));
        }
        const double before = s.worst();
        double lowest = before;
        int lowestAt = s.iterations;
        while (true) {
            if (control.cancelled()) {
                finish(s, false);
                cancelled = true;
                return makeCancelled();
            }
            const auto step = device->iterate(target, most - s.iterations);
            if (!step) {
                return give(step.error().message);
            }
            if (step->indefinite) {
                return give("Single precision is not enough for this model.");
            }
            s.iterations += step->iterations;
            bool done = true;
            for (std::size_t l = 0; l < s.relative.size(); ++l) {
                s.relative.at(l) = step->residual.at(l);
                done = done && step->residual.at(l) <= target.at(l);
            }
            progress(s);
            if (s.worst() < 0.9 * lowest) {
                lowest = s.worst();
                lowestAt = s.iterations;
            }
            if (done || s.iterations - lowestAt > std::max(kDeviceWindow, lowestAt / 2)) {
                break;
            }
            if (s.iterations >= most || !std::isfinite(s.worst())) {
                return give("The GPU did not converge.");
            }
        }
        if (auto taken = device->takeSolution(values); !taken) {
            return give(taken.error().message);
        }
        if (!single.allFinite()) {
            return give("The GPU gave values that are not numbers.");
        }
        forEachPlace([&](std::int64_t i) {
            Eigen::Map<Array>(s.x.data() + i) +=
                norm * Eigen::Map<const Eigen::Array<float, Lanes, 1>>(values.data() + i)
                           .template cast<double>();
        });
        residual(s); // REQ-038-05
        stuck = s.worst() > 0.5 * before ? stuck + 1 : 0;
        if (stuck == 2) {
            return give("Single precision is not enough for this model.");
        }
    }
    finish(s, true);
    progress(s);
    return true;
}

template <int Lanes>
Expected<void> IterativeSolver::Impl::solve(const Eigen::MatrixXd& b, Eigen::Index first,
                                            Eigen::Index count, Eigen::MatrixXd& x)
{
    const Eigen::Index size = 3 * Eigen::Index{matrix.blocks} * Lanes;
    Systems<Lanes> s;
    s.b = Eigen::VectorXd::Zero(size);
    s.x = Eigen::VectorXd::Zero(size);
    for (Eigen::Index l = 0; l < count; ++l) {
        for (Eigen::Index e = 0; e < n; ++e) {
            s.b[(Eigen::Index{place[static_cast<std::size_t>(e)]} * Lanes) + l] = b(e, first + l);
        }
        s.norm.at(static_cast<std::size_t>(l)) = b.col(first + l).norm();
        s.relative.at(static_cast<std::size_t>(l)) =
            s.norm.at(static_cast<std::size_t>(l)) > 0.0 ? 1.0 : 0.0;
    }
    s.r = s.b;
    bool solved = false;
    if (device) {
        auto there = onDevice(s);
        if (!there) {
            return tl::unexpected(there.error());
        }
        solved = *there;
        if (solved) {
            report.device = options.accelerator->name();
        } else {
            // REQ-038-06: from what the device found, if it is of any use.
            device.reset();
            noDevice = report.fallback;
            if (s.x.allFinite()) {
                residual(s);
            }
            if (!s.x.allFinite() || !(s.worst() < 1.0)) {
                s.x.setZero();
                s.r = s.b;
                for (std::size_t l = 0; l < s.relative.size(); ++l) {
                    s.relative.at(l) = s.norm.at(l) > 0.0 ? 1.0 : 0.0;
                }
            }
        }
    }
    if (!solved) {
        if (auto done = onProcessor(s); !done) {
            return done;
        }
    }
    for (Eigen::Index l = 0; l < count; ++l) {
        for (Eigen::Index e = 0; e < n; ++e) {
            x(e, first + l) = s.x[(Eigen::Index{place[static_cast<std::size_t>(e)]} * Lanes) + l];
        }
    }
    return {};
}

IterativeSolver::IterativeSolver(IterativeOptions options, int blockSize)
    : m_impl(std::make_unique<Impl>())
{
    m_impl->options = std::move(options);
    m_impl->blockSize = std::max(1, blockSize);
}

IterativeSolver::~IterativeSolver() = default;

Expected<void> IterativeSolver::factorize(const SparseMatrix& lowerTriangle)
{
    Impl& impl = *m_impl;
    impl.factorized = false;
    impl.suspect.reset();
    impl.cancelled = false;
    impl.report = {};
    impl.device.reset();
    impl.noDevice.clear();
    if (lowerTriangle.rows() != lowerTriangle.cols()) {
        return makeError("The system matrix is not square.");
    }
    impl.prepareLayout(lowerTriangle.rows());
    const int threads = impl.options.threads;
    tbb::task_arena arena(threads > 0 ? threads : tbb::task_arena::automatic);
    std::optional<SlicedMatrix> sliced;
    auto built = arena.execute([&] {
        auto done = impl.build(lowerTriangle);
        if (done && impl.options.accelerator && impl.n > 0) {
            sliced = impl.sliced();
        }
        return done;
    });
    if (!built) {
        return built;
    }
    if (sliced) {
        // On this thread, outside the arena: a device belongs to its thread.
        if (auto loaded = impl.options.accelerator->load(*sliced, impl.options.control)) {
            impl.device = std::move(*loaded);
        } else if (loaded.error().cancelled) {
            impl.cancelled = true;
            return tl::unexpected(loaded.error());
        } else {
            impl.noDevice = loaded.error().message;
        }
    }
    impl.factorized = true;
    return {};
}

Expected<Eigen::VectorXd> IterativeSolver::solve(const Eigen::VectorXd& rhs) const
{
    auto solution = solveMany(rhs);
    if (!solution) {
        return tl::unexpected(solution.error());
    }
    return Eigen::VectorXd(solution->col(0));
}

Expected<Eigen::MatrixXd> IterativeSolver::solveMany(const Eigen::MatrixXd& rhs) const
{
    Impl& impl = *m_impl;
    impl.suspect.reset();
    impl.cancelled = false;
    impl.report = {};
    impl.report.fallback = impl.noDevice;
    if (!impl.factorized) {
        return makeError("The system has not been factorized.");
    }
    if (rhs.rows() != impl.n) {
        return makeError("The linear system could not be solved.");
    }
    Eigen::MatrixXd solution(rhs.rows(), rhs.cols());
    if (rhs.size() == 0) {
        impl.report.converged = true;
        return solution;
    }
    const int threads = impl.options.threads;
    tbb::task_arena arena(threads > 0 ? threads : tbb::task_arena::automatic);
    for (Eigen::Index first = 0; first < rhs.cols();) {
        const Eigen::Index count = std::min<Eigen::Index>(kMostLanes, rhs.cols() - first);
        auto done = arena.execute([&] {
            return count == 1 ? impl.solve<1>(rhs, first, count, solution)
                              : impl.solve<kMostLanes>(rhs, first, count, solution);
        });
        if (!done) {
            return tl::unexpected(done.error());
        }
        first += count;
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

bool IterativeSolver::suspectIsMechanism() const noexcept
{
    return m_impl->suspect.has_value();
}

SparseMatrix IterativeSolver::matrix() const
{
    return m_impl->matrix.lower(m_impl->place, m_impl->equationAt);
}

bool IterativeSolver::cancelled() const noexcept
{
    return m_impl->cancelled;
}

} // namespace fem::core
