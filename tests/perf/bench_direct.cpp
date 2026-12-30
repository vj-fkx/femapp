// Feature 038: the parts of the direct solver on the pattern of a block of
// Hex8 (or of a plate, a frame): the order, the factor, the speed. Not part of
// ctest: run it on a Release build.
//
// Usage: bench_direct [nx ny nz dofs] [threads]
//   Without arguments: a cube of 29^3 nodes, a plate of 128^2 with 6 dofs and
//   a chain of 20 000 nodes. Compares nested dissection with minimum degree.

#include "detail/multifrontal.hpp"
#include "detail/ordering.hpp"

#include <tbb/task_arena.h>

#include <Eigen/Core>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <vector>

namespace {

using fem::core::SparseMatrix;
namespace detail = fem::core::detail;
using Clock = std::chrono::steady_clock;

double since(Clock::time_point start)
{
    return std::chrono::duration<double>(Clock::now() - start).count();
}

SparseMatrix grid(int nx, int ny, int nz, int dofs)
{
    const int n = nx * ny * nz * dofs;
    std::vector<Eigen::Triplet<double, std::int32_t>> entries;
    for (int k = 0; k < nz; ++k) {
        for (int j = 0; j < ny; ++j) {
            for (int i = 0; i < nx; ++i) {
                const int own = i + (nx * (j + (ny * k)));
                for (int q = 0; q < 27; ++q) {
                    const int a = i + (q % 3) - 1;
                    const int b = j + (q / 3 % 3) - 1;
                    const int c = k + (q / 9) - 1;
                    if (a < 0 || b < 0 || c < 0 || a >= nx || b >= ny || c >= nz) {
                        continue;
                    }
                    const int other = a + (nx * (b + (ny * c)));
                    for (int d = 0; d < dofs * dofs; ++d) {
                        const int row = (other * dofs) + (d / dofs);
                        const int column = (own * dofs) + (d % dofs);
                        if (row >= column) {
                            entries.emplace_back(row, column, row == column ? 27.0 * dofs : -0.9);
                        }
                    }
                }
            }
        }
    }
    SparseMatrix m(n, n);
    m.setFromTriplets(entries.begin(), entries.end());
    return m;
}

void measure(int nx, int ny, int nz, int dofs, int threads)
{
    const SparseMatrix m = grid(nx, ny, nz, dofs);
    std::printf("%d x %d x %d x %d: %d equations, %d entries\n", nx, ny, nz, dofs,
                static_cast<int>(m.rows()), static_cast<int>(m.nonZeros()));
    tbb::task_arena arena(threads > 0 ? threads : tbb::task_arena::automatic);
    arena.execute([&] {
        auto start = Clock::now();
        const auto compressed = detail::compress(m);
        const double compressing = since(start);
        start = Clock::now();
        const auto order = detail::eliminationOrder(compressed.graph);
        const double ordering = since(start);
        detail::Multifrontal factor;
        start = Clock::now();
        factor.analyze(m);
        const double analysis = since(start);
        start = Clock::now();
        const bool done = factor.factorize(m, {});
        const double numeric = since(start);
        start = Clock::now();
        const Eigen::MatrixXd x = factor.solve(Eigen::MatrixXd::Ones(m.rows(), 1));
        const double solving = since(start);
        std::printf("  compress %.3f s, order %.3f s, analysis (all) %.3f s, factor %.3f s, solve "
                    "%.4f s%s\n",
                    compressing, ordering, analysis, numeric, solving, done ? "" : " STOPPED");
        std::printf("  factor %.1f million, %.3g operations, %.1f GFLOP/s, %.2f GB\n",
                    static_cast<double>(factor.factorEntries()) / 1e6, factor.operations(),
                    2e-9 * factor.operations() / numeric,
                    static_cast<double>(factor.bytes()) / 1e9);
    });
}

} // namespace

int main(int argc, char** argv)
{
    try {
        const auto number = [&](int i) { return argc > i ? std::atoi(argv[i]) : 0; };
        if (argc >= 5) {
            measure(number(1), number(2), number(3), number(4), number(5));
            return 0;
        }
        measure(29, 29, 28, 3, 0);
        measure(128, 128, 1, 6, 0);
        measure(20000, 1, 1, 6, 0);
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "error: %s\n", error.what());
        return EXIT_FAILURE;
    }
}
