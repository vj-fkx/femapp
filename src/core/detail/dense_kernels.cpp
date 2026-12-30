#include "detail/dense_kernels.hpp"

#include <fem/platform/cpu_features.hpp>

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace fem::core::detail {

namespace {

// Columns eliminated together.
constexpr std::int64_t kBlock = 96;
// The columns inside a block solved together.
constexpr std::int64_t kInner = 16;
// A tile of the update: its packed rows fit in the L2 cache.
constexpr std::int64_t kTileRows = 20 * kKernelRows;
constexpr std::int64_t kTileColumns = 24 * kKernelColumns;
// Fronts up to this size go column by column: packing costs more there.
constexpr std::int64_t kSmall = 32;
// Fewer operations than this are not worth other threads.
constexpr double kParallelWork = 4e5;

std::int64_t roundUp(std::int64_t value, std::int64_t step)
{
    return (value + step - 1) / step * step;
}

std::size_t size(std::int64_t value)
{
    return static_cast<std::size_t>(value);
}

// Runs run(i) for i in [0, count), in parallel when it pays. Isolated: a thread
// that waits here does not start another front, whose work space it shares.
template <typename Run>
void forEach(std::int64_t count, bool parallel, const Run& run)
{
    if (!parallel || count < 2) {
        for (std::int64_t i = 0; i < count; ++i) {
            run(i);
        }
        return;
    }
    tbb::this_task_arena::isolate([&] {
        tbb::parallel_for(tbb::blocked_range<std::int64_t>(0, count, 1),
                          [&](const tbb::blocked_range<std::int64_t>& range) {
                              for (std::int64_t i = range.begin(); i != range.end(); ++i) {
                                  run(i);
                              }
                          });
    });
}

// `rows` x `depth` values by columns into groups of `width` rows; the last
// group is filled up with zeros.
void pack(const double* from, std::int64_t stride, std::int64_t rows, std::int64_t depth,
          std::int64_t width, double* to)
{
    for (std::int64_t r = 0; r < rows; r += width) {
        const std::int64_t some = std::min(width, rows - r);
        for (std::int64_t k = 0; k < depth; ++k) {
            const double* column = from + r + (k * stride);
            for (std::int64_t i = 0; i < some; ++i) {
                to[i] = column[i];
            }
            for (std::int64_t i = some; i < width; ++i) {
                to[i] = 0.0;
            }
            to += width;
        }
    }
}

// L D L^T of a small square, column by column; the rows below it in `total`.
void factorizeColumns(double* a, std::int64_t stride, std::int64_t columns, std::int64_t total,
                      double* pivots)
{
    for (std::int64_t j = 0; j < columns; ++j) {
        double* cj = a + (j * stride);
        const double d = cj[j];
        if (d == 0.0 || !std::isfinite(d)) {
            pivots[j] = 0.0;
            std::fill(cj + j + 1, cj + total, 0.0);
            cj[j] = 1.0;
            continue;
        }
        pivots[j] = d;
        for (std::int64_t c = j + 1; c < columns; ++c) {
            const double factor = cj[c] / d;
            if (factor == 0.0) {
                continue;
            }
            double* cc = a + (c * stride);
            for (std::int64_t i = c; i < total; ++i) {
                cc[i] -= factor * cj[i];
            }
        }
        const double inverse = 1.0 / d;
        for (std::int64_t i = j + 1; i < total; ++i) {
            cj[i] *= inverse;
        }
        cj[j] = 1.0;
    }
}

// The column c of the whole front, from its row 0 (only rows >= c exist).
double* columnOf(const Front& f, std::int64_t c)
{
    return c < f.columns ? f.factor + (c * (f.columns + f.rows))
                         : f.rest + ((c - f.columns) * f.rows) - f.columns;
}

void factorizeSmall(const Front& f, std::span<double> pivots)
{
    const std::int64_t total = f.columns + f.rows;
    factorizeColumns(f.factor, total, f.columns, total, pivots.data());
    for (std::int64_t c = f.columns; c < total; ++c) {
        double* to = columnOf(f, c);
        for (std::int64_t j = 0; j < f.columns; ++j) {
            const double* cj = f.factor + (j * total);
            const double factor = cj[c] * pivots[size(j)];
            if (factor == 0.0) {
                continue;
            }
            for (std::int64_t i = c; i < total; ++i) {
                to[i] -= factor * cj[i];
            }
        }
    }
}

// The update of the front by one block of columns: rows and columns from
// `from` on lose L W^T, both packed.
struct Update
{
    const Front& front;
    std::int64_t from = 0;
    std::int64_t depth = 0;
    const double* left = nullptr;  // L, in groups of kKernelRows
    const double* right = nullptr; // W = L D, in groups of kKernelColumns
    Kernel kernel = nullptr;

    void tile(std::int64_t rowBegin, std::int64_t rowEnd, std::int64_t columnBegin,
              std::int64_t columnEnd) const
    {
        const std::int64_t total = front.columns + front.rows;
        std::array<double, std::size_t{kKernelRows * kKernelColumns}> scratch{};
        for (std::int64_t c = columnBegin; c < columnEnd; c += kKernelColumns) {
            const std::int64_t column = from + c;
            const std::int64_t lastColumn = std::min(column + kKernelColumns, total);
            const bool together = lastColumn == column + kKernelColumns &&
                                  (lastColumn <= front.columns || column >= front.columns);
            const double* b = right + (c * depth);
            // The first group of rows that reaches the diagonal.
            const std::int64_t firstRow = std::max(rowBegin, c / kKernelRows * kKernelRows);
            for (std::int64_t r = firstRow; r < rowEnd; r += kKernelRows) {
                const std::int64_t row = from + r;
                const double* a = left + (r * depth);
                if (together && row >= lastColumn - 1 && row + kKernelRows <= total) {
                    const std::int64_t stride = column < front.columns ? total : front.rows;
                    kernel(depth, a, b, columnOf(front, column) + row, stride);
                    continue;
                }
                scratch.fill(0.0);
                kernel(depth, a, b, scratch.data(), kKernelRows);
                const std::int64_t lastRow = std::min(row + kKernelRows, total);
                for (std::int64_t j = column; j < lastColumn; ++j) {
                    double* to = columnOf(front, j);
                    const double* change = scratch.data() + ((j - column) * kKernelRows) - row;
                    for (std::int64_t i = std::max(row, j); i < lastRow; ++i) {
                        to[i] += change[i];
                    }
                }
            }
        }
    }
};

// X L^T = A for the rows [begin, end) of the panel, in place: X = L_below D.
// Blocks of kInner columns, so that most of it is matrix products.
struct PanelWork
{
    std::array<double, std::size_t{kTileRows * kInner}> rows{};
    std::array<double, std::size_t{kBlock * kInner}> columns{};
};
void solvePanel(const double* triangle, double* panel, std::int64_t stride, std::int64_t begin,
                std::int64_t end, std::int64_t columns, Kernel kernel)
{
    PanelWork work;
    for (std::int64_t j0 = 0; j0 < columns; j0 += kInner) {
        const std::int64_t j1 = std::min(columns, j0 + kInner);
        for (std::int64_t j = j0; j < j1; ++j) {
            double* cj = panel + (j * stride);
            for (std::int64_t k = j0; k < j; ++k) {
                const double factor = triangle[j + (k * stride)];
                const double* ck = panel + (k * stride);
                for (std::int64_t i = begin; i < end; ++i) {
                    cj[i] -= factor * ck[i];
                }
            }
        }
        // The columns after this group lose its part, through the kernel.
        const std::int64_t rest = columns - j1;
        if (rest == 0) {
            break;
        }
        const std::int64_t depth = j1 - j0;
        pack(panel + begin + (j0 * stride), stride, end - begin, depth, kKernelRows,
             work.rows.data());
        pack(triangle + j1 + (j0 * stride), stride, rest, depth, kKernelColumns,
             work.columns.data());
        for (std::int64_t c = 0; c < rest; c += kKernelColumns) {
            const double* b = work.columns.data() + (c * depth);
            const std::int64_t lastColumn = std::min(rest, c + kKernelColumns);
            for (std::int64_t r = begin; r < end; r += kKernelRows) {
                const double* a = work.rows.data() + ((r - begin) * depth);
                double* to = panel + r + ((j1 + c) * stride);
                if (lastColumn == c + kKernelColumns && r + kKernelRows <= end) {
                    kernel(depth, a, b, to, stride);
                    continue;
                }
                std::array<double, std::size_t{kKernelRows * kKernelColumns}> scratch{};
                kernel(depth, a, b, scratch.data(), kKernelRows);
                const std::int64_t some = std::min(kKernelRows, end - r);
                for (std::int64_t j = c; j < lastColumn; ++j) {
                    const double* change = scratch.data() + ((j - c) * kKernelRows);
                    for (std::int64_t i = 0; i < some; ++i) {
                        to[i] += change[i];
                    }
                    to += stride;
                }
            }
        }
    }
}

} // namespace

void kernelPlain(std::int64_t depth, const double* a, const double* b, double* c,
                 std::int64_t stride)
{
    std::array<double, std::size_t{kKernelRows * kKernelColumns}> sum{};
    for (std::int64_t k = 0; k < depth; ++k) {
        double* s = sum.data();
        for (std::int64_t j = 0; j < kKernelColumns; ++j) {
            const double x = b[j];
            for (std::int64_t i = 0; i < kKernelRows; ++i) {
                s[i] += a[i] * x;
            }
            s += kKernelRows;
        }
        a += kKernelRows;
        b += kKernelColumns;
    }
    const double* s = sum.data();
    for (std::int64_t j = 0; j < kKernelColumns; ++j) {
        for (std::int64_t i = 0; i < kKernelRows; ++i) {
            c[i] -= s[i];
        }
        s += kKernelRows;
        c += stride;
    }
}

Kernel bestKernel()
{
#if defined(FEM_CORE_AVX2)
    if (platform::hasAvx2Fma()) {
        return &kernelAvx2;
    }
#endif
    return &kernelPlain;
}

double frontOperations(std::int64_t columns, std::int64_t rows)
{
    // The sum of h (h + 1) / 2 over the heights h under each pivot.
    const auto upTo = [](double h) { return h * (h + 1.0) * (h + 2.0) / 6.0; };
    const auto r = static_cast<double>(rows);
    const auto t = static_cast<double>(columns) + r;
    return upTo(t - 1.0) - (rows > 0 ? upTo(r - 1.0) : 0.0);
}

void factorizeFront(const Front& front, std::span<double> pivots, Kernel kernel, Watch* watch)
{
    const std::int64_t total = front.columns + front.rows;
    if (total <= kSmall) {
        factorizeSmall(front, pivots);
        return;
    }
    std::vector<double> left;
    std::vector<double> right;
    for (std::int64_t k = 0; k < front.columns; k += kBlock) {
        if (watch != nullptr && watch->stopped()) {
            return;
        }
        const std::int64_t b = std::min(kBlock, front.columns - k);
        double* block = front.factor + k + (k * total);
        factorizeColumns(block, total, b, b, pivots.data() + k);
        const std::int64_t below = total - k - b;
        if (below == 0) {
            return;
        }
        const double work =
            static_cast<double>(below) * static_cast<double>(below) * static_cast<double>(b) / 2.0;
        const bool parallel = work > kParallelWork;
        const std::int64_t packedLeft = roundUp(below, kKernelRows);
        const std::int64_t packedRight = roundUp(below, kKernelColumns);
        left.resize(size(packedLeft * b));
        right.resize(size(packedRight * b));
        const std::int64_t rowTiles = (below + kTileRows - 1) / kTileRows;
        forEach(rowTiles, parallel, [&](std::int64_t t) {
            // Whole groups of both packings: kTileRows is a multiple of both.
            const std::int64_t begin = t * kTileRows;
            const std::int64_t end = std::min(below, begin + kTileRows);
            double* panel = block + b;
            solvePanel(block, panel, total, begin, end, b, kernel);
            pack(panel + begin, total, end - begin, b, kKernelColumns, right.data() + (begin * b));
            for (std::int64_t j = 0; j < b; ++j) {
                const double d = pivots[size(k + j)];
                const double inverse = d == 0.0 ? 0.0 : 1.0 / d;
                double* column = panel + (j * total);
                for (std::int64_t i = begin; i < end; ++i) {
                    column[i] *= inverse;
                }
            }
            pack(panel + begin, total, end - begin, b, kKernelRows, left.data() + (begin * b));
        });
        const Update update{.front = front,
                            .from = k + b,
                            .depth = b,
                            .left = left.data(),
                            .right = right.data(),
                            .kernel = kernel};
        // The tiles on and under the diagonal; each writes its own values.
        struct Tile
        {
            std::int64_t row = 0;
            std::int64_t column = 0;
        };
        std::vector<Tile> tiles;
        for (std::int64_t c = 0; c < below; c += kTileColumns) {
            for (std::int64_t r = c / kTileRows * kTileRows; r < below; r += kTileRows) {
                tiles.push_back({.row = r, .column = c});
            }
        }
        forEach(static_cast<std::int64_t>(tiles.size()), parallel, [&](std::int64_t t) {
            const Tile& tile = tiles[size(t)];
            update.tile(tile.row, std::min(below, tile.row + kTileRows), tile.column,
                        std::min(below, tile.column + kTileColumns));
        });
    }
}

} // namespace fem::core::detail
