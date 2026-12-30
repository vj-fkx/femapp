#include "detail/block_matrix.hpp"

#include "detail/dense_kernels.hpp"

#include <fem/platform/cpu_features.hpp>

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numeric>
#include <span>
#include <utility>

namespace fem::core::detail {

namespace {

constexpr std::int64_t kSize = 3;
constexpr std::int64_t kValues = kSize * kSize;
// A coarse space for at least this many blocks, with groups of about this
// size and no more than this many of them: its inverse is dense.
constexpr std::int32_t kSmallest = 2000;
constexpr std::int32_t kGroup = 300;
constexpr std::int32_t kMostGroups = 512;
// A group thinner than this part of its size has no rotations of its own.
constexpr double kThin = 1e-3;

std::size_t at(std::int64_t i)
{
    return static_cast<std::size_t>(i);
}

template <typename Run>
void overBlocks(std::int64_t count, std::int64_t grain, const Run& run)
{
    tbb::parallel_for(tbb::blocked_range<std::int64_t>(0, count, grain),
                      [&](const tbb::blocked_range<std::int64_t>& r) { run(r.begin(), r.end()); });
}

class CancelWatch final : public Watch
{
public:
    explicit CancelWatch(const RunControl& control)
        : m_control(&control)
    {}
    [[nodiscard]] bool stopped() override { return m_control->cancelled(); }

private:
    const RunControl* m_control;
};

bool useAvx2()
{
#if defined(FEM_CORE_AVX2)
    return platform::hasAvx2Fma();
#else
    return false;
#endif
}

} // namespace

std::optional<std::int32_t> BlockMatrix::build(const SparseMatrix& lower,
                                               const std::vector<std::int32_t>& place,
                                               std::int32_t blockCount, const RunControl& control)
{
    blocks = blockCount;
    const auto n = static_cast<std::int32_t>(lower.cols());
    const std::int32_t* outer = lower.outerIndexPtr();
    const std::int32_t* inner = lower.innerIndexPtr();
    const double* from = lower.valuePtr();
    // The equations of each block, in order.
    std::vector<std::int32_t> equationAt(at(kSize * blocks), -1);
    for (std::int32_t e = 0; e < n; ++e) {
        equationAt[at(place[at(e)])] = e;
    }
    // The blocks under the diagonal, by block columns, each with its place in
    // the matrix; then those over it, their mirrors.
    std::vector<std::vector<std::int32_t>> under(at(blocks));
    overBlocks(blocks, 512, [&](std::int64_t begin, std::int64_t end) {
        for (std::int64_t b = begin; b < end; ++b) {
            std::vector<std::int32_t>& rows = under[at(b)];
            for (std::int64_t c = 0; c < kSize; ++c) {
                const std::int32_t column = equationAt[at((b * kSize) + c)];
                for (std::int32_t e = column < 0 ? 0 : outer[column];
                     column >= 0 && e < outer[column + 1]; ++e) {
                    if (inner[e] >= column) {
                        rows.push_back(place[at(inner[e])] / static_cast<std::int32_t>(kSize));
                    }
                }
            }
            rows.push_back(static_cast<std::int32_t>(b));
            std::ranges::sort(rows);
            const auto rest = std::ranges::unique(rows);
            rows.erase(rest.begin(), rest.end());
        }
    });
    if (control.cancelled()) {
        return std::nullopt;
    }
    // An equation may come after one of a block with a higher number: such an
    // entry is over the diagonal of the blocks, and counts as its mirror.
    std::vector<std::vector<std::int32_t>> full(at(blocks));
    for (std::int32_t b = 0; b < blocks; ++b) {
        for (const std::int32_t row : under[at(b)]) {
            full[at(row)].push_back(b);
            if (row != b) {
                full[at(b)].push_back(row);
            }
        }
        under[at(b)] = {};
    }
    if (control.cancelled()) {
        return std::nullopt;
    }
    rowStart.assign(at(blocks) + 1, 0);
    overBlocks(blocks, 512, [&](std::int64_t begin, std::int64_t end) {
        for (std::int64_t b = begin; b < end; ++b) {
            std::vector<std::int32_t>& row = full[at(b)];
            std::ranges::sort(row);
            const auto rest = std::ranges::unique(row);
            row.erase(rest.begin(), rest.end());
            rowStart[at(b) + 1] = static_cast<std::int64_t>(row.size());
        }
    });
    std::partial_sum(rowStart.begin(), rowStart.end(), rowStart.begin());
    if (control.cancelled()) {
        return std::nullopt;
    }
    columns.resize(at(rowStart.back()));
    values.assign(at((rowStart.back() * kValues) + 1), 0.0);
    overBlocks(blocks, 512, [&](std::int64_t begin, std::int64_t end) {
        for (std::int64_t b = begin; b < end; ++b) {
            std::ranges::copy(full[at(b)], columns.begin() + rowStart[at(b)]);
            full[at(b)] = {};
        }
    });
    if (control.cancelled()) {
        return std::nullopt;
    }
    const auto blockAt = [&](std::int32_t row, std::int32_t column) {
        const auto begin = columns.begin() + rowStart[at(row)];
        const auto end = columns.begin() + rowStart[at(row) + 1];
        return values.data() + ((std::lower_bound(begin, end, column) - columns.begin()) * kValues);
    };
    // Each entry goes to its block and to the mirror: one writer per value.
    overBlocks(n, 1024, [&](std::int64_t begin, std::int64_t end) {
        for (std::int64_t j = begin; j < end; ++j) {
            const std::int32_t pj = place[at(j)];
            for (std::int32_t e = outer[j]; e < outer[j + 1]; ++e) {
                if (inner[e] < j) {
                    continue; // only the lower triangle is read
                }
                const std::int32_t pi = place[at(inner[e])];
                blockAt(pi / 3, pj / 3)[(pi % 3) + (3 * (pj % 3))] = from[e];
                blockAt(pj / 3, pi / 3)[(pj % 3) + (3 * (pi % 3))] = from[e];
            }
        }
    });
    if (control.cancelled()) {
        return std::nullopt;
    }
    largestDiagonal = 0.0;
    inverse.assign(at(blocks * kValues), 0.0);
    std::vector<std::int32_t> bad(at(blocks), -1);
    std::vector<double> largest(at(blocks), 0.0);
    overBlocks(blocks, 512, [&](std::int64_t begin, std::int64_t end) {
        for (std::int64_t b = begin; b < end; ++b) {
            const auto name = static_cast<std::int32_t>(b);
            double* own = blockAt(name, name);
            for (std::int64_t c = 0; c < kSize; ++c) {
                const std::int32_t equation = equationAt[at((b * kSize) + c)];
                double& d = own[c * (kSize + 1)];
                if (equation < 0) {
                    d = 1.0;
                } else {
                    largest[at(b)] = std::max(largest[at(b)], d);
                    if (bad[at(b)] < 0 && (!(d > 0.0) || !std::isfinite(1.0 / d))) {
                        bad[at(b)] = equation;
                    }
                }
            }
            if (bad[at(b)] >= 0) {
                continue;
            }
            const Eigen::Map<const Eigen::Matrix3d> block(own);
            Eigen::Map<Eigen::Matrix3d> to(inverse.data() + (b * kValues));
            const Eigen::LLT<Eigen::Matrix3d> llt(block);
            if (llt.info() == Eigen::Success) {
                to = llt.solve(Eigen::Matrix3d::Identity());
                to = (0.5 * (to + to.transpose())).eval();
            }
            if (llt.info() != Eigen::Success || !to.allFinite()) {
                to = block.diagonal().cwiseInverse().asDiagonal();
            }
        }
    });
    for (const double d : largest) {
        largestDiagonal = std::max(largestDiagonal, d);
    }
    const auto first = std::ranges::find_if(bad, [](std::int32_t e) { return e >= 0; });
    return first == bad.end() ? std::nullopt : std::optional(*first);
}

SparseMatrix BlockMatrix::lower(const std::vector<std::int32_t>& place,
                                const std::vector<std::int32_t>& equationAt) const
{
    const auto n = static_cast<std::int32_t>(place.size());
    // Calls use(row, value) for the entries of a column: by symmetry, a row.
    const auto visit = [&](std::int32_t j, const auto& use) {
        const std::int32_t p = place[at(j)];
        for (auto e = rowStart[at(p / 3)]; e < rowStart[at(p / 3) + 1]; ++e) {
            for (std::int32_t c = 0; c < 3; ++c) {
                const std::int32_t i = equationAt[at((std::int64_t{3} * columns[at(e)]) + c)];
                if (i >= j) {
                    use(i, values[at((e * kValues) + (p % 3) + (std::int64_t{3} * c))]);
                }
            }
        }
    };
    SparseMatrix matrix(n, n);
    std::int32_t* outer = matrix.outerIndexPtr();
    outer[0] = 0;
    for (std::int32_t j = 0; j < n; ++j) {
        std::int32_t count = 0;
        visit(j, [&](std::int32_t, double) { ++count; });
        outer[j + 1] = outer[j] + count;
    }
    matrix.resizeNonZeros(outer[n]);
    overBlocks(n, 1024, [&](std::int64_t begin, std::int64_t end) {
        std::vector<std::pair<std::int32_t, double>> column;
        for (std::int64_t j = begin; j < end; ++j) {
            column.clear();
            visit(static_cast<std::int32_t>(j),
                  [&](std::int32_t i, double value) { column.emplace_back(i, value); });
            std::ranges::sort(column, {}, &std::pair<std::int32_t, double>::first);
            std::int32_t to = outer[j];
            for (const auto& [i, value] : column) {
                matrix.innerIndexPtr()[to] = i;
                matrix.valuePtr()[to++] = value;
            }
        }
    });
    return matrix;
}

template <int Lanes>
void BlockMatrix::times(const double* x, double* y, std::int64_t begin, std::int64_t end) const
{
#if defined(FEM_CORE_AVX2)
    static const bool wide = useAvx2();
    if (wide) {
        if constexpr (Lanes == 1) {
            blockProductAvx2(rowStart.data(), columns.data(), values.data(), x, y, begin, end);
        } else {
            blockProduct4Avx2(rowStart.data(), columns.data(), values.data(), x, y, begin, end);
        }
        return;
    }
#endif
    using Row = Eigen::Array<double, Lanes, 1>;
    for (std::int64_t b = begin; b < end; ++b) {
        std::array<Row, 3> sum = {Row::Zero(), Row::Zero(), Row::Zero()};
        for (auto e = rowStart[at(b)]; e < rowStart[at(b) + 1]; ++e) {
            const double* a = values.data() + (e * kValues);
            const double* from = x + (kSize * Lanes * columns[at(e)]);
            for (int c = 0; c < 3; ++c) {
                const Eigen::Map<const Row> v(from + (std::ptrdiff_t{c} * Lanes));
                sum[0] += a[0] * v;
                sum[1] += a[1] * v;
                sum[2] += a[2] * v;
                a += kSize;
            }
        }
        for (int c = 0; c < 3; ++c) {
            Eigen::Map<Row>(y + (((b * kSize) + c) * Lanes)) = sum.at(static_cast<std::size_t>(c));
        }
    }
}

template <int Lanes>
void BlockMatrix::precondition(const double* r, double* z, std::int64_t begin,
                               std::int64_t end) const
{
    using Vectors = Eigen::Matrix<double, Lanes, 3>;
    for (std::int64_t b = begin; b < end; ++b) {
        const Eigen::Map<const Eigen::Matrix3d> d(inverse.data() + (b * kValues));
        Eigen::Map<Vectors>(z + (b * kSize * Lanes)).noalias() =
            Eigen::Map<const Vectors>(r + (b * kSize * Lanes)) * d; // symmetric
    }
}

namespace {

// The motion of a block by the rigid motions of its group: 3 x 6.
Eigen::Matrix<double, 3, 6> motionsOf(const Eigen::Vector3d& arm, const Eigen::Vector3d& free,
                                      bool turns)
{
    Eigen::Matrix<double, 3, 6> p = Eigen::Matrix<double, 3, 6>::Zero();
    p.leftCols<3>().setIdentity();
    if (turns) {
        p.rightCols<3>() << 0.0, arm.z(), -arm.y(), //
            -arm.z(), 0.0, arm.x(),                 //
            arm.y(), -arm.x(), 0.0;
    }
    return free.asDiagonal() * p;
}

// Halves of nearly the same size, across the longest side, down to `parts`.
void bisect(std::span<std::int32_t> blocks, const std::vector<Eigen::Vector3d>& points, int parts,
            std::vector<std::int32_t>& sizes)
{
    if (parts <= 1) {
        sizes.push_back(static_cast<std::int32_t>(blocks.size()));
        return;
    }
    Eigen::Vector3d low = points[at(blocks.front())];
    Eigen::Vector3d high = low;
    for (const std::int32_t b : blocks) {
        low = low.cwiseMin(points[at(b)]);
        high = high.cwiseMax(points[at(b)]);
    }
    Eigen::Index axis = 0;
    (high - low).maxCoeff(&axis);
    const std::size_t half = blocks.size() / 2;
    std::nth_element(blocks.begin(), blocks.begin() + static_cast<std::ptrdiff_t>(half),
                     blocks.end(), [&](std::int32_t a, std::int32_t b) {
                         const double xa = points[at(a)][axis];
                         const double xb = points[at(b)][axis];
                         return xa < xb || (xa == xb && a < b);
                     });
    bisect(blocks.first(half), points, parts / 2, sizes);
    bisect(blocks.subspan(half), points, parts / 2, sizes);
}

} // namespace

void CoarseSpace::build(const BlockMatrix& matrix, const BlockLayout& layout,
                        const std::vector<std::int32_t>& place, const RunControl& control)
{
    *this = CoarseSpace{};
    if (layout.points.size() != at(matrix.blocks)) {
        return;
    }
    for (std::int32_t b = 0; b < matrix.blocks; ++b) {
        if (layout.points[at(b)].allFinite()) {
            members.push_back(b);
        }
    }
    const auto count = static_cast<std::int32_t>(members.size());
    if (count < kSmallest) {
        members.clear();
        return;
    }
    int parts = 1;
    while (parts < kMostGroups && count / parts > kGroup) {
        parts *= 2;
    }
    std::vector<std::int32_t> sizes;
    bisect(members, layout.points, parts, sizes);
    groups = parts;
    groupStart.assign(1, 0);
    for (const std::int32_t size : sizes) {
        groupStart.push_back(groupStart.back() + size);
    }
    groupOf.assign(at(matrix.blocks), -1);
    arm.assign(at(matrix.blocks), Eigen::Vector3d::Zero());
    free.assign(at(matrix.blocks), Eigen::Vector3d::Zero());
    turns.assign(at(groups), 0);
    for (const std::int32_t p : place) {
        free[at(p / 3)][p % 3] = 1.0;
    }
    const auto blocksOf = [&](std::int64_t g) {
        return std::span(members).subspan(at(groupStart[at(g)]),
                                          at(groupStart[at(g) + 1] - groupStart[at(g)]));
    };
    overBlocks(groups, 1, [&](std::int64_t begin, std::int64_t end) {
        for (std::int64_t g = begin; g < end; ++g) {
            const auto own = blocksOf(g);
            Eigen::Vector3d middle = Eigen::Vector3d::Zero();
            for (const std::int32_t b : own) {
                middle += layout.points[at(b)];
            }
            middle /= static_cast<double>(own.size());
            Eigen::Matrix3d spread = Eigen::Matrix3d::Zero();
            for (const std::int32_t b : own) {
                const Eigen::Vector3d d = layout.points[at(b)] - middle;
                spread += d * d.transpose();
            }
            const Eigen::Vector3d sizesOf =
                Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(spread, Eigen::EigenvaluesOnly)
                    .eigenvalues();
            const double size = std::sqrt(sizesOf[2] / static_cast<double>(own.size()));
            // Two directions at least: a row of nodes does not feel its spin.
            turns[at(g)] = size > 0.0 && sizesOf[1] > kThin * kThin * sizesOf[2] ? 1 : 0;
            for (const std::int32_t b : own) {
                groupOf[at(b)] = static_cast<std::int32_t>(g);
                if (size > 0.0) {
                    arm[at(b)] = (layout.points[at(b)] - middle) / size;
                }
            }
        }
    });

    if (control.cancelled()) {
        *this = CoarseSpace{};
        return;
    }
    // P^T A P, and its inverse as the part that the elimination of A leaves in
    // [A I; I 0], with the sign changed.
    const std::int64_t n = std::int64_t{groups} * kMotions;
    const std::int64_t total = 2 * n;
    Eigen::MatrixXd front = Eigen::MatrixXd::Zero(total, n);
    overBlocks(groups, 1, [&](std::int64_t begin, std::int64_t end) {
        for (std::int64_t g = begin; g < end; ++g) {
            if (control.cancelled()) {
                return;
            }
            // By columns of the group, the matrix being symmetric.
            auto to = front.middleCols<kMotions>(g * kMotions);
            for (const std::int32_t b : blocksOf(g)) {
                const auto own = motionsOf(arm[at(b)], free[at(b)], turns[at(g)] != 0);
                for (auto e = matrix.rowStart[at(b)]; e < matrix.rowStart[at(b) + 1]; ++e) {
                    const std::int32_t c = matrix.columns[at(e)];
                    const std::int32_t h = groupOf[at(c)];
                    if (h < 0) {
                        continue;
                    }
                    const Eigen::Map<const Eigen::Matrix3d> a(matrix.values.data() + (e * kValues));
                    const auto other = motionsOf(arm[at(c)], free[at(c)], turns[at(h)] != 0);
                    to.middleRows<kMotions>(std::int64_t{h} * kMotions).noalias() +=
                        other.transpose() * (a.transpose() * own);
                }
            }
        }
    });
    for (std::int64_t i = 0; i < n; ++i) {
        // A motion that nothing resists or that the group does not have.
        if (!(front(i, i) > 0.0)) {
            front(i, i) = 1.0;
        }
        front(n + i, i) = 1.0;
    }
    if (control.cancelled()) {
        *this = CoarseSpace{};
        return;
    }
    std::vector<double> pivots(at(n));
    CancelWatch watch(control);
    const Eigen::VectorXd diagonal = front.diagonal();
    inverse = Eigen::MatrixXd::Zero(n, n);
    factorizeFront({.columns = n, .rows = n, .factor = front.data(), .rest = inverse.data()},
                   pivots, bestKernel(), &watch);
    if (control.cancelled()) {
        *this = CoarseSpace{};
        return;
    }
    for (std::int64_t i = 0; i < n; ++i) {
        if (!(pivots[at(i)] > 1e-10 * diagonal[i])) {
            *this = CoarseSpace{}; // nearly singular: better without
            return;
        }
    }
    for (std::int64_t j = 0; j < n; ++j) {
        for (std::int64_t i = j; i < n; ++i) {
            inverse(i, j) = -inverse(i, j);
            inverse(j, i) = inverse(i, j);
        }
    }
}

template <int Lanes>
void CoarseSpace::add(const double* r, double* z) const
{
    using Motions = Eigen::Matrix<double, Lanes, kMotions, Lanes == 1 ? Eigen::RowMajor : 0>;
    using Values = Eigen::Matrix<double, Lanes, 3, Lanes == 1 ? Eigen::RowMajor : 0>;
    using All = Eigen::Matrix<double, Lanes, Eigen::Dynamic, Lanes == 1 ? Eigen::RowMajor : 0>;
    const std::int64_t n = std::int64_t{groups} * kMotions;
    All sums = All::Zero(Lanes, n);
    const auto forGroups = [&](auto&& run) {
        overBlocks(groups, 1, [&](std::int64_t begin, std::int64_t end) {
            for (std::int64_t g = begin; g < end; ++g) {
                run(g);
            }
        });
    };
    forGroups([&](std::int64_t g) {
        Motions sum = Motions::Zero();
        for (std::int32_t m = groupStart[at(g)]; m < groupStart[at(g) + 1]; ++m) {
            const std::int32_t b = members[at(m)];
            sum.noalias() += Eigen::Map<const Values>(r + (std::int64_t{b} * kSize * Lanes)) *
                             motionsOf(arm[at(b)], free[at(b)], turns[at(g)] != 0);
        }
        sums.template middleCols<kMotions>(g * kMotions) = sum;
    });
    All moves(Lanes, n);
    forGroups([&](std::int64_t g) {
        moves.template middleCols<kMotions>(g * kMotions).noalias() =
            sums * inverse.middleCols<kMotions>(g * kMotions);
    });
    forGroups([&](std::int64_t g) {
        const Motions move = moves.template middleCols<kMotions>(g * kMotions);
        for (std::int32_t m = groupStart[at(g)]; m < groupStart[at(g) + 1]; ++m) {
            const std::int32_t b = members[at(m)];
            Eigen::Map<Values>(z + (std::int64_t{b} * kSize * Lanes)).noalias() +=
                move * motionsOf(arm[at(b)], free[at(b)], turns[at(g)] != 0).transpose();
        }
    });
}

template void BlockMatrix::times<1>(const double*, double*, std::int64_t, std::int64_t) const;
template void BlockMatrix::times<4>(const double*, double*, std::int64_t, std::int64_t) const;
template void BlockMatrix::precondition<1>(const double*, double*, std::int64_t,
                                           std::int64_t) const;
template void BlockMatrix::precondition<4>(const double*, double*, std::int64_t,
                                           std::int64_t) const;
template void CoarseSpace::add<1>(const double*, double*) const;
template void CoarseSpace::add<4>(const double*, double*) const;

} // namespace fem::core::detail
