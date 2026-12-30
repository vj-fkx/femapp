// Feature 038: the ordering, the dense kernels and the multifrontal
// factorization behind SparseCholesky.

#include "detail/dense_kernels.hpp"
#include "detail/multifrontal.hpp"
#include "detail/ordering.hpp"

#include <fem/core/linear_solver.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <tbb/task_arena.h>

#include <Eigen/Dense>
#include <Eigen/SparseCholesky>
#include <algorithm>
#include <atomic>
#include <cstdint>
#include <random>
#include <vector>

namespace {

using fem::core::SparseCholesky;
using fem::core::SparseMatrix;
namespace detail = fem::core::detail;

// The lower triangle of a grid of nx x ny x nz nodes with `dofs` equations
// each, all coupled with the 26 nodes around; positive definite when `shift`
// is positive.
SparseMatrix grid(int nx, int ny, int nz, int dofs, double shift = 0.1, unsigned seed = 7)
{
    std::mt19937 random(seed);
    std::uniform_real_distribution<double> value(-1.0, 1.0);
    const int n = nx * ny * nz * dofs;
    std::vector<Eigen::Triplet<double, std::int32_t>> entries;
    Eigen::VectorXd sum = Eigen::VectorXd::Zero(n);
    const auto node = [&](int i, int j, int k) { return i + (nx * (j + (ny * k))); };
    for (int k = 0; k < nz; ++k) {
        for (int j = 0; j < ny; ++j) {
            for (int i = 0; i < nx; ++i) {
                for (int q = 0; q < 27; ++q) {
                    const int a = i + (q % 3) - 1;
                    const int b = j + (q / 3 % 3) - 1;
                    const int c = k + (q / 9) - 1;
                    if (a < 0 || b < 0 || c < 0 || a >= nx || b >= ny || c >= nz) {
                        continue;
                    }
                    for (int d = 0; d < dofs; ++d) {
                        for (int e = 0; e < dofs; ++e) {
                            const int row = (node(a, b, c) * dofs) + d;
                            const int column = (node(i, j, k) * dofs) + e;
                            if (row > column) {
                                const double v = value(random);
                                entries.emplace_back(row, column, v);
                                sum[row] += std::abs(v);
                                sum[column] += std::abs(v);
                            }
                        }
                    }
                }
            }
        }
    }
    for (int i = 0; i < n; ++i) {
        entries.emplace_back(i, i, sum[i] + shift);
    }
    SparseMatrix m(n, n);
    m.setFromTriplets(entries.begin(), entries.end());
    return m;
}

double residual(const SparseMatrix& m, const Eigen::MatrixXd& x, const Eigen::MatrixXd& b)
{
    return (b - m.selfadjointView<Eigen::Lower>() * x).norm() / b.norm();
}

Eigen::MatrixXd randomMatrix(Eigen::Index rows, Eigen::Index columns)
{
    std::mt19937 random(3);
    std::uniform_real_distribution<double> value(-1.0, 1.0);
    return Eigen::MatrixXd::NullaryExpr(rows, columns, [&] { return value(random); });
}

} // namespace

TEST_CASE("REQ-038-01: the equations of a node are ordered as one", "[ordering]")
{
    const auto compressed = detail::compress(grid(4, 4, 4, 3));
    CHECK(compressed.graph.size() == 64);
    CHECK(std::ranges::all_of(compressed.graph.weight, [](int w) { return w == 3; }));
    CHECK(compressed.members.size() == 192);
}

TEST_CASE("REQ-038-01: a separator leaves two parts without a common edge", "[ordering]")
{
    const auto graph = detail::compress(grid(20, 16, 12, 1)).graph;
    const auto side = detail::separate(graph);
    REQUIRE(side.size() == 3840);
    std::array<int, 3> count{};
    for (std::int32_t v = 0; v < graph.size(); ++v) {
        const auto own = side[static_cast<std::size_t>(v)];
        ++count.at(own);
        for (const std::int32_t u : graph.neighbours(v)) {
            const auto other = side[static_cast<std::size_t>(u)];
            REQUIRE((own == 2 || other == 2 || own == other));
        }
    }
    // The best plane has 16 x 12 = 192 nodes.
    CHECK(count[2] <= 250);
    CHECK(std::max(count[0], count[1]) <= 2200);
}

TEST_CASE("REQ-038-01: the elimination order is a permutation and always the same", "[ordering]")
{
    const auto graph = detail::compress(grid(18, 18, 18, 1)).graph;
    const auto order = detail::eliminationOrder(graph);
    auto sorted = order;
    std::ranges::sort(sorted);
    for (std::size_t k = 0; k < sorted.size(); ++k) {
        REQUIRE(sorted[k] == static_cast<std::int32_t>(k));
    }
    tbb::task_arena one(1);
    CHECK(one.execute([&] { return detail::eliminationOrder(graph); }) == order);
}

TEST_CASE("REQ-038-03: both kernels give the same product", "[kernels]")
{
    const Eigen::MatrixXd a = randomMatrix(12, 37);
    const Eigen::MatrixXd b = randomMatrix(4, 37);
    const Eigen::MatrixXd c = randomMatrix(15, 4);
    const Eigen::MatrixXd expected = c.topRows(12) - a * b.transpose();
    for (const detail::Kernel kernel : {&detail::kernelPlain, detail::bestKernel()}) {
        Eigen::MatrixXd got = c;
        kernel(37, a.data(), b.data(), got.data(), 15);
        CHECK((got.topRows(12) - expected).norm() < 1e-13 * expected.norm());
        CHECK(got.bottomRows(3) == c.bottomRows(3));
    }
}

TEST_CASE("REQ-038-01: a front is eliminated as the dense formula says", "[kernels]")
{
    const auto [columns, rows] =
        GENERATE(std::pair{1, 0}, std::pair{5, 9}, std::pair{31, 1}, std::pair{40, 0},
                 std::pair{37, 50}, std::pair{96, 13}, std::pair{97, 301}, std::pair{250, 611});
    const bool plain = GENERATE(true, false);
    const Eigen::Index total = columns + rows;
    const Eigen::MatrixXd half = randomMatrix(total, total);
    Eigen::MatrixXd full = half + half.transpose();
    for (Eigen::Index i = 0; i < total; ++i) {
        // Pivots of both signs.
        full(i, i) = (i % 3 == 0 ? -2.0 : 2.0) * static_cast<double>(total);
    }
    Eigen::MatrixXd factor = full.leftCols(columns);
    Eigen::MatrixXd rest = full.bottomRightCorner(rows, rows);
    std::vector<double> pivots(static_cast<std::size_t>(columns));
    detail::factorizeFront(
        {.columns = columns, .rows = rows, .factor = factor.data(), .rest = rest.data()}, pivots,
        plain ? &detail::kernelPlain : detail::bestKernel());
    Eigen::MatrixXd l = factor;
    l.topRows(columns) = factor.topRows(columns).triangularView<Eigen::UnitLower>();
    const Eigen::VectorXd d = Eigen::Map<Eigen::VectorXd>(pivots.data(), columns);
    Eigen::MatrixXd back = l * d.asDiagonal() * l.transpose();
    back.bottomRightCorner(rows, rows) += rest;
    const Eigen::MatrixXd error = (back - full).triangularView<Eigen::Lower>();
    CHECK(error.norm() < 1e-12 * full.norm());
}

TEST_CASE("REQ-038-01: the factorization solves systems of any shape", "[multifrontal]")
{
    const auto [nx, ny, nz, dofs] =
        GENERATE(std::tuple{1, 1, 1, 1}, std::tuple{1, 1, 1, 6}, std::tuple{2000, 1, 1, 1},
                 std::tuple{300, 1, 1, 6}, std::tuple{50, 50, 1, 3}, std::tuple{12, 11, 10, 3},
                 std::tuple{17, 17, 17, 3});
    const SparseMatrix m = grid(nx, ny, nz, dofs);
    SparseCholesky solver;
    REQUIRE(solver.factorize(m).has_value());
    const Eigen::MatrixXd b = randomMatrix(m.rows(), 3);
    const auto many = solver.solveMany(b);
    REQUIRE(many.has_value());
    CHECK(residual(m, *many, b) < 1e-12);
    const auto one = solver.solve(b.col(1));
    REQUIRE(one.has_value());
    CHECK((*one - many->col(1)).norm() < 1e-12 * one->norm());
}

TEST_CASE("REQ-038-03: the factorization works without AVX2", "[multifrontal]")
{
    const SparseMatrix m = grid(13, 12, 11, 3);
    detail::Multifrontal factor;
    factor.analyze(m);
    REQUIRE(factor.factorize(m, {}, &detail::kernelPlain));
    const Eigen::MatrixXd b = randomMatrix(m.rows(), 1);
    CHECK(residual(m, factor.solve(b), b) < 1e-12);
}

TEST_CASE("REQ-038-01: parts of a model without a link are solved together", "[multifrontal]")
{
    const SparseMatrix a = grid(7, 7, 7, 3);
    std::vector<Eigen::Triplet<double, std::int32_t>> entries;
    for (std::int32_t copy = 0; copy < 3; ++copy) {
        const auto offset = copy * static_cast<std::int32_t>(a.rows());
        for (Eigen::Index j = 0; j < a.outerSize(); ++j) {
            for (SparseMatrix::InnerIterator it(a, j); it; ++it) {
                entries.emplace_back(offset + static_cast<std::int32_t>(it.row()),
                                     offset + static_cast<std::int32_t>(it.col()), it.value());
            }
        }
    }
    SparseMatrix m(3 * a.rows(), 3 * a.rows());
    m.setFromTriplets(entries.begin(), entries.end());
    SparseCholesky solver;
    REQUIRE(solver.factorize(m).has_value());
    const Eigen::VectorXd b = randomMatrix(m.rows(), 1);
    CHECK(residual(m, *solver.solve(b), b) < 1e-12);
}

TEST_CASE("NFR-038-07: the solution is the same bit by bit with any number of threads",
          "[multifrontal]")
{
    const SparseMatrix m = grid(16, 15, 14, 3);
    const Eigen::VectorXd b = randomMatrix(m.rows(), 1);
    SparseCholesky one({.threads = 1});
    REQUIRE(one.factorize(m).has_value());
    const auto expected = one.solve(b);
    for (const int threads : {2, 5, 0}) {
        SparseCholesky many({.threads = threads});
        REQUIRE(many.factorize(m).has_value());
        CHECK(*many.solve(b) == *expected);
    }
}

TEST_CASE("REQ-038-02: the negative pivots count the negative eigenvalues", "[multifrontal]")
{
    const SparseMatrix m = grid(6, 5, 4, 3);
    const Eigen::VectorXd values =
        Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd>(Eigen::MatrixXd(m)).eigenvalues();
    for (const Eigen::Index below : {0, 1, 40, 200, 359}) {
        const double shift = below == 0 ? 0.0 : (values[below - 1] + values[below]) / 2.0;
        SparseMatrix shifted = m;
        for (Eigen::Index i = 0; i < m.rows(); ++i) {
            shifted.coeffRef(i, i) -= shift;
        }
        SparseCholesky solver;
        REQUIRE(solver.factorizeIndefinite(shifted).has_value());
        CHECK(solver.negativePivots() == below);
        CHECK(solver.firstNegativeEquation().has_value() == (below > 0));
    }
}

TEST_CASE("REQ-038-02: a part without support is found", "[multifrontal]")
{
    // Springs between the neighbours of a grid, and none to the ground.
    SparseMatrix m = grid(9, 9, 9, 1);
    Eigen::VectorXd sum = Eigen::VectorXd::Zero(m.rows());
    for (Eigen::Index j = 0; j < m.outerSize(); ++j) {
        for (SparseMatrix::InnerIterator it(m, j); it; ++it) {
            if (it.row() != it.col()) {
                it.valueRef() = -1.0;
                sum[it.row()] += 1.0;
                sum[it.col()] += 1.0;
            }
        }
    }
    for (Eigen::Index i = 0; i < m.rows(); ++i) {
        m.coeffRef(i, i) = sum[i];
    }
    SparseCholesky solver;
    CHECK_FALSE(solver.factorize(m).has_value());
    CHECK(solver.singularEquation().has_value());
    CHECK_FALSE(solver.solve(Eigen::VectorXd::Ones(m.rows())).has_value());
}

TEST_CASE("REQ-038-12: the factorization reports its progress and stops", "[multifrontal]")
{
    const SparseMatrix m = grid(24, 24, 24, 3);
    std::atomic<bool> cancel{false};
    SparseCholesky solver(
        {.threads = 0,
         .control = {.cancel = &cancel, .progress = [&](const fem::core::RunProgress& p) {
                         CHECK(p.fraction <= 1.0);
                     }}});
    REQUIRE(solver.factorize(m).has_value());
    cancel = true;
    const auto stopped = solver.factorize(m);
    REQUIRE_FALSE(stopped.has_value());
    CHECK(stopped.error().cancelled);
}

TEST_CASE("REQ-038-08: the estimate tells the size of the factor", "[multifrontal]")
{
    const SparseMatrix m = grid(17, 17, 17, 3);
    SparseCholesky solver;
    const auto estimate = solver.analyze(m);
    const Eigen::SimplicialLDLT<SparseMatrix, Eigen::Lower, Eigen::AMDOrdering<std::int32_t>>
        reference(m);
    const auto amd = reference.matrixL().nestedExpression().nonZeros();
    INFO("factor " << estimate.entries << ", minimum degree " << amd);
    // The upper part of the squares on the diagonal and some zeros are kept.
    CHECK(static_cast<double>(estimate.entries) < 1.2 * static_cast<double>(amd));
    CHECK(estimate.bytes > 8 * estimate.entries);
    CHECK(estimate.operations > 0.0);
}
