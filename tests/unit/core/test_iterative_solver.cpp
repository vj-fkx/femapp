// REQ-025-16, 18, 19, NFR-025-03 (ADR 0024): the preconditioned conjugate
// gradients with a nodal block Jacobi preconditioner.

#include <fem/core/iterative_solver.hpp>
#include <fem/core/run_control.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <Eigen/Core>
#include <Eigen/SparseCholesky>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace {

using fem::core::IterativeOptions;
using fem::core::IterativeSolver;
using fem::core::RunProgress;
using fem::core::RunStage;
using fem::core::SparseMatrix;
using Triplet = Eigen::Triplet<double, std::int32_t>;

// The lower triangle of a 3D vector Laplacian on an m x m x m grid of
// nodes with `dofs` coupled dofs per node: the 7-point stencil (Dirichlet
// outside the grid, so positive definite; `floating`: the graph Laplacian,
// singular) times a symmetric positive definite coupling of the node dofs,
// like the stiffness of a 3D solid.
SparseMatrix vectorLaplacian(int m, int dofs, bool floating = false)
{
    const Eigen::Matrix3d coupling{{2.0, 0.5, 0.0}, {0.5, 2.0, 0.5}, {0.0, 0.5, 2.0}};
    const int nodes = m * m * m;
    const auto node = [m](int i, int j, int k) { return (k * m + j) * m + i; };
    std::vector<Triplet> entries;
    const auto add = [&](int a, int b, double w) {
        for (int p = 0; p < dofs; ++p) {
            for (int q = 0; q < dofs; ++q) {
                const int row = a * dofs + p;
                const int col = b * dofs + q;
                const double c = dofs == 1 ? 1.0 : coupling(p, q);
                if (row >= col && c != 0.0) {
                    entries.emplace_back(row, col, w * c);
                }
            }
        }
    };
    for (int k = 0; k < m; ++k) {
        for (int j = 0; j < m; ++j) {
            for (int i = 0; i < m; ++i) {
                const int a = node(i, j, k);
                int degree = 0;
                const std::array<int, 3> ijk = {i, j, k};
                for (int axis = 0; axis < 3; ++axis) {
                    for (const int step : {-1, 1}) {
                        std::array<int, 3> c = {i, j, k};
                        const auto at = static_cast<std::size_t>(axis);
                        c.at(at) = ijk.at(at) + step;
                        if (c.at(at) < 0 || c.at(at) >= m) {
                            continue;
                        }
                        ++degree;
                        add(a, node(c[0], c[1], c[2]), -1.0);
                    }
                }
                add(a, a, floating ? degree : 6.0);
            }
        }
    }
    const Eigen::Index size = Eigen::Index{nodes} * dofs;
    SparseMatrix lower(size, size);
    lower.setFromTriplets(entries.begin(), entries.end());
    return lower;
}

Eigen::VectorXd loads(Eigen::Index n)
{
    Eigen::VectorXd b(n);
    for (Eigen::Index i = 0; i < n; ++i) {
        b[i] = 1.0 + static_cast<double>((i * 7) % 13) / 13.0;
    }
    return b;
}

Eigen::VectorXd direct(const SparseMatrix& lower, const Eigen::VectorXd& b)
{
    const Eigen::SimplicialLDLT<SparseMatrix, Eigen::Lower> ldlt(lower);
    REQUIRE(ldlt.info() == Eigen::Success);
    return ldlt.solve(b);
}

} // namespace

TEST_CASE("The iterative solver matches the direct solver", "[iterative]")
{
    // REQ-025-16, NFR-025-03: 12^3 nodes with 3 dofs (5184 equations).
    for (const int blockSize : {3, 1}) {
        const SparseMatrix lower = vectorLaplacian(12, 3);
        const Eigen::VectorXd b = loads(lower.rows());
        IterativeSolver solver({.tolerance = 1e-10}, blockSize);
        REQUIRE(solver.factorize(lower));
        const auto x = solver.solve(b);
        REQUIRE(x);
        const Eigen::VectorXd expected = direct(lower, b);
        CHECK((*x - expected).norm() <= 1e-6 * expected.norm());
        CHECK(solver.report().converged);
        CHECK(solver.report().iterations > 0);
        CHECK(solver.report().residual <= 1e-10);
        CHECK_FALSE(solver.cancelled());
    }
}

TEST_CASE("The iterative solver handles a trailing partial block", "[iterative]")
{
    // 125 nodes with 1 dof in blocks of 3: the last block has 2 equations.
    const SparseMatrix lower = vectorLaplacian(5, 1);
    const Eigen::VectorXd b = loads(lower.rows());
    IterativeSolver solver({.tolerance = 1e-12}, 3);
    REQUIRE(solver.factorize(lower));
    const auto x = solver.solve(b);
    REQUIRE(x);
    const Eigen::VectorXd expected = direct(lower, b);
    CHECK((*x - expected).norm() <= 1e-8 * expected.norm());
}

TEST_CASE("The iterative solver gives the same result for any number of threads", "[iterative]")
{
    // ADR 0024: the products are summed in fixed chunks, in order.
    const SparseMatrix lower = vectorLaplacian(14, 3);
    const Eigen::VectorXd b = loads(lower.rows());
    IterativeSolver one({.threads = 1});
    IterativeSolver four({.threads = 4});
    REQUIRE(one.factorize(lower));
    REQUIRE(four.factorize(lower));
    const auto x1 = one.solve(b);
    const auto x4 = four.solve(b);
    REQUIRE(x1);
    REQUIRE(x4);
    CHECK(one.report().iterations == four.report().iterations);
    CHECK(one.report().residual == four.report().residual);
    CHECK(*x1 == *x4);
}

TEST_CASE("The iterative solver of a zero load gives zero", "[iterative]")
{
    const SparseMatrix lower = vectorLaplacian(4, 3);
    IterativeSolver solver;
    REQUIRE(solver.factorize(lower));
    const auto x = solver.solve(Eigen::VectorXd::Zero(lower.rows()));
    REQUIRE(x);
    CHECK(x->isZero(0.0));
    CHECK(solver.report().converged);
    CHECK(solver.report().iterations == 0);
}

TEST_CASE("The iterative solver reports its iterations and residual", "[iterative]")
{
    // REQ-025-18
    const SparseMatrix lower = vectorLaplacian(12, 3);
    std::vector<RunProgress> reports;
    IterativeOptions options;
    options.control.progress = [&](const RunProgress& p) { reports.push_back(p); };
    IterativeSolver solver(options);
    REQUIRE(solver.factorize(lower));
    REQUIRE(solver.solve(loads(lower.rows())));
    REQUIRE_FALSE(reports.empty());
    CHECK(reports.front().iteration == 1);
    for (std::size_t i = 0; i < reports.size(); ++i) {
        CHECK(reports[i].stage == RunStage::Solution);
        CHECK(reports[i].residual >= 0.0);
        CHECK(reports[i].fraction >= 0.0);
        CHECK(reports[i].fraction <= 1.0);
        if (i > 0) {
            CHECK(reports[i].iteration > reports[i - 1].iteration);
        }
    }
    CHECK(reports.back().iteration == solver.report().iterations);
    CHECK(reports.back().residual == solver.report().residual);
    CHECK(reports.back().fraction == 1.0);
}

TEST_CASE("The iterative solver stops when cancelled", "[iterative]")
{
    // REQ-025-18
    const SparseMatrix lower = vectorLaplacian(12, 3);
    std::atomic<bool> cancel{false};
    IterativeOptions options;
    options.control.cancel = &cancel;
    options.control.progress = [&](const RunProgress&) { cancel = true; };
    IterativeSolver solver(options);
    REQUIRE(solver.factorize(lower));
    const auto x = solver.solve(loads(lower.rows()));
    REQUIRE_FALSE(x);
    CHECK(x.error().cancelled);
    CHECK(solver.cancelled());
    CHECK(solver.report().iterations == 1);
    CHECK_FALSE(solver.report().converged);
}

TEST_CASE("The iterative solver detects an indefinite matrix", "[iterative]")
{
    // REQ-025-19: tridiag(-1, 1, -1) has eigenvalues 1 - 2 cos(k pi / (n + 1)),
    // some negative, with a positive diagonal.
    const int n = 50;
    std::vector<Triplet> entries;
    for (int i = 0; i < n; ++i) {
        entries.emplace_back(i, i, 1.0);
        if (i + 1 < n) {
            entries.emplace_back(i + 1, i, -1.0);
        }
    }
    SparseMatrix lower(n, n);
    lower.setFromTriplets(entries.begin(), entries.end());
    IterativeSolver solver({}, 1);
    REQUIRE(solver.factorize(lower));
    const auto x = solver.solve(loads(n));
    REQUIRE_FALSE(x);
    CHECK_FALSE(x.error().cancelled);
    CHECK_THAT(x.error().message, Catch::Matchers::ContainsSubstring("mechanism"));
    REQUIRE(solver.suspectEquation());
    // NOLINTBEGIN(bugprone-unchecked-optional-access): checked by a REQUIRE.
    CHECK(*solver.suspectEquation() >= 0);
    CHECK(*solver.suspectEquation() < n);
    // NOLINTEND(bugprone-unchecked-optional-access)
    CHECK_FALSE(solver.report().converged);
}

TEST_CASE("The iterative solver fails on a floating structure", "[iterative]")
{
    // REQ-025-19: the graph Laplacian is singular (a rigid translation).
    const SparseMatrix lower = vectorLaplacian(6, 3, true);
    IterativeSolver solver;
    REQUIRE(solver.factorize(lower));
    const auto x = solver.solve(loads(lower.rows()));
    REQUIRE_FALSE(x);
    CHECK_FALSE(x.error().cancelled);
    CHECK(solver.suspectEquation());
    CHECK_FALSE(solver.report().converged);
}

TEST_CASE("The iterative solver rejects a non-positive diagonal", "[iterative]")
{
    // REQ-025-19: a free equation without stiffness, as the direct solver.
    std::vector<Triplet> entries{{0, 0, 2.0}, {1, 1, 0.0}, {2, 2, 3.0}};
    SparseMatrix lower(3, 3);
    lower.setFromTriplets(entries.begin(), entries.end());
    IterativeSolver solver({}, 1);
    const auto factorized = solver.factorize(lower);
    REQUIRE_FALSE(factorized);
    CHECK_THAT(factorized.error().message, Catch::Matchers::ContainsSubstring("singular"));
    REQUIRE(solver.suspectEquation());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    CHECK(*solver.suspectEquation() == 1);
    CHECK_FALSE(solver.solve(Eigen::VectorXd::Ones(3)));
}

TEST_CASE("The iterative solver fails without convergence", "[iterative]")
{
    // REQ-025-19
    const SparseMatrix lower = vectorLaplacian(10, 3);
    IterativeSolver solver({.maxIterations = 3});
    REQUIRE(solver.factorize(lower));
    const auto x = solver.solve(loads(lower.rows()));
    REQUIRE_FALSE(x);
    CHECK_FALSE(x.error().cancelled);
    CHECK_THAT(x.error().message,
               Catch::Matchers::ContainsSubstring("did not converge in 3 iterations (residual "));
    CHECK(solver.report().iterations == 3);
    CHECK(solver.report().residual > 0.0);
    CHECK_FALSE(solver.report().converged);
}

TEST_CASE("The iterative solver on 300 thousand equations", "[.][iterative-perf]")
{
    // NFR-025-03: a measurement, not run by default.
    const SparseMatrix lower = vectorLaplacian(47, 3);
    IterativeSolver solver;
    REQUIRE(solver.factorize(lower));
    const auto start = std::chrono::steady_clock::now();
    REQUIRE(solver.solve(loads(lower.rows())));
    const double seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    WARN("equations " << lower.rows() << ", iterations " << solver.report().iterations
                      << ", seconds " << seconds);
}
