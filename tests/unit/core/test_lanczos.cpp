// Feature 033, T02 (design 033 §4.2, ADR 0031): the shift-invert block
// Lanczos against the dense eigenvalues.

#include "beam_models.hpp"
#include "detail/lanczos.hpp"
#include "detail/static_stages.hpp"

#include <fem/core/iterative_solver.hpp>
#include <fem/core/linear_solver.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/SparseCore>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

using fem::core::SparseCholesky;
using fem::core::SparseMatrix;
using fem::core::detail::BlockLanczos;
using fem::core::detail::EigenPairs;
using fem::core::detail::LanczosOptions;

namespace {

SparseMatrix lower(const Eigen::MatrixXd& full)
{
    SparseMatrix sparse = full.triangularView<Eigen::Lower>().toDenseMatrix().sparseView();
    sparse.makeCompressed();
    return sparse;
}

Eigen::MatrixXd full(const SparseMatrix& matrix)
{
    const SparseMatrix both = matrix.selfadjointView<Eigen::Lower>();
    return Eigen::MatrixXd(both);
}

SparseMatrix diagonal(const std::vector<double>& values)
{
    Eigen::MatrixXd m = Eigen::MatrixXd::Zero(static_cast<Eigen::Index>(values.size()),
                                              static_cast<Eigen::Index>(values.size()));
    for (std::size_t i = 0; i < values.size(); ++i) {
        m(static_cast<Eigen::Index>(i), static_cast<Eigen::Index>(i)) = values[i];
    }
    SparseMatrix sparse = lower(m);
    return sparse;
}

// B^T B + I: symmetric positive definite, of eigenvalues spread over orders.
Eigen::MatrixXd randomPositive(int n, std::uint32_t seed)
{
    std::mt19937 random(seed);
    Eigen::MatrixXd b(n, n);
    for (double& value : b.reshaped()) {
        value = (static_cast<double>(random() % 2001U) / 1000.0) - 1.0;
    }
    return (b.transpose() * b) + (0.1 * Eigen::MatrixXd::Identity(n, n));
}

// The finite eigenvalues of K x = lambda M x, ascending: M x = theta K x.
Eigen::VectorXd dense(const Eigen::MatrixXd& k, const Eigen::MatrixXd& m)
{
    const Eigen::GeneralizedSelfAdjointEigenSolver<Eigen::MatrixXd> eigen(m, k);
    const Eigen::VectorXd theta = eigen.eigenvalues().reverse();
    const auto finite = (theta.array() > 1e-13 * theta[0]).count();
    return theta.head(finite).cwiseInverse();
}

EigenPairs lowest(const SparseMatrix& k, const SparseMatrix& m, LanczosOptions options)
{
    SparseCholesky solver;
    REQUIRE(solver.factorize(k));
    BlockLanczos lanczos(m, solver, 0.0, std::move(options));
    const auto ran = lanczos.run();
    REQUIRE(ran);
    return lanczos.pairs();
}

// NFR-033-02: the residuals and the orthogonality in M.
void checkPairs(const SparseMatrix& k, const SparseMatrix& m, const EigenPairs& pairs)
{
    const Eigen::MatrixXd stiffness = full(k);
    const Eigen::MatrixXd mass = full(m);
    const Eigen::Index n = pairs.values.size();
    for (Eigen::Index i = 0; i < n; ++i) {
        const Eigen::VectorXd force = pairs.values[i] * (mass * pairs.vectors.col(i));
        const double residual = (stiffness * pairs.vectors.col(i) - force).norm() / force.norm();
        INFO("pair " << i << ", residual " << residual);
        CHECK(residual <= 1e-6);
    }
    const Eigen::MatrixXd gram = pairs.vectors.transpose() * mass * pairs.vectors;
    CHECK((gram - Eigen::MatrixXd::Identity(n, n)).cwiseAbs().maxCoeff() <= 1e-8);
}

void checkValues(const Eigen::VectorXd& values, const Eigen::VectorXd& reference, double tolerance)
{
    REQUIRE(values.size() <= reference.size());
    for (Eigen::Index i = 0; i < values.size(); ++i) {
        INFO("eigenvalue " << i << ": " << values[i] << ", dense " << reference[i]);
        CHECK(std::abs(values[i] - reference[i]) <= tolerance * reference[i]);
    }
}

} // namespace

TEST_CASE("REQ-033-01: the Lanczos finds the smallest eigenvalues of random matrices",
          "[core][lanczos]")
{
    const int n = GENERATE(40, 150, 400);
    const int block = GENERATE(1, 3, 4);
    const SparseMatrix k = lower(randomPositive(n, 1U + static_cast<std::uint32_t>(n)));
    const SparseMatrix m = lower(randomPositive(n, 7U) + 5.0 * Eigen::MatrixXd::Identity(n, n));
    const EigenPairs pairs = lowest(k, m, {.count = 12, .block = block});
    REQUIRE(pairs.values.size() == 12);
    checkValues(pairs.values, dense(full(k), full(m)), 1e-10);
    checkPairs(k, m, pairs);
}

TEST_CASE("REQ-033-01: the Lanczos restarts and keeps what it found", "[core][lanczos]")
{
    // Eigenvalues with a small gap after the wanted ones: one sequence is
    // not enough.
    const int n = 3000;
    std::vector<double> values(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) {
        values[static_cast<std::size_t>(i)] = 1.0 + (2e-3 * i);
    }
    SparseMatrix k(n, n);
    SparseMatrix m(n, n);
    k.setIdentity();
    m.setIdentity();
    for (int i = 0; i < n; ++i) {
        k.coeffRef(i, i) = values[static_cast<std::size_t>(i)];
    }
    SparseCholesky solver;
    REQUIRE(solver.factorize(k));
    BlockLanczos lanczos(m, solver, 0.0, {.count = 8});
    REQUIRE(lanczos.run());
    CHECK(lanczos.restarts() > 0);
    const EigenPairs pairs = lanczos.pairs();
    REQUIRE(pairs.values.size() == 8);
    for (Eigen::Index i = 0; i < 8; ++i) {
        CHECK(std::abs(pairs.values[i] - values[static_cast<std::size_t>(i)]) <= 1e-10);
    }
}

TEST_CASE("REQ-033-08: a semidefinite mass gives only its finite eigenvalues", "[core][lanczos]")
{
    const int n = 60;
    const int massive = GENERATE(3, 9, 25);
    const SparseMatrix k = lower(randomPositive(n, 3U));
    Eigen::MatrixXd mass = Eigen::MatrixXd::Zero(n, n);
    mass.topLeftCorner(massive, massive) = randomPositive(massive, 5U);
    const SparseMatrix m = lower(mass);
    const EigenPairs pairs = lowest(k, m, {.count = 30});
    REQUIRE(pairs.values.size() == massive);
    checkValues(pairs.values, dense(full(k), mass), 1e-9);
    checkPairs(k, m, pairs);
}

TEST_CASE("REQ-033-04: repeated eigenvalues are found, more than the block has vectors",
          "[core][lanczos]")
{
    std::vector<double> values;
    const int copies = GENERATE(2, 4, 9);
    values.reserve((2 * static_cast<std::size_t>(copies)) + 100);
    for (int i = 0; i < copies; ++i) {
        values.push_back(1.0);
    }
    for (int i = 0; i < copies; ++i) {
        values.push_back(2.0);
    }
    for (int i = 0; i < 100; ++i) {
        values.push_back(3.0 + i);
    }
    const SparseMatrix k = diagonal(values);
    const SparseMatrix m = diagonal(std::vector<double>(values.size(), 1.0));
    SparseCholesky solver;
    REQUIRE(solver.factorize(k));
    BlockLanczos lanczos(m, solver, 0.0, {.count = 2 * copies});
    REQUIRE(lanczos.run());
    // The search from new vectors brings those the first one missed.
    for (int again = 0; again < 3; ++again) {
        lanczos.deflate();
        REQUIRE(lanczos.run());
    }
    const EigenPairs pairs = lanczos.pairs();
    REQUIRE(pairs.values.size() == Eigen::Index{2} * copies);
    std::ranges::sort(values);
    for (Eigen::Index i = 0; i < pairs.values.size(); ++i) {
        CHECK(std::abs(pairs.values[i] - values[static_cast<std::size_t>(i)]) <= 1e-9);
    }
    checkPairs(k, m, pairs);
}

TEST_CASE("REQ-033-01: tiny problems, down to one unknown and none", "[core][lanczos]")
{
    const int n = GENERATE(1, 2, 3, 5);
    const SparseMatrix k = lower(randomPositive(n, 11U));
    const SparseMatrix m = lower(randomPositive(n, 13U));
    const EigenPairs pairs = lowest(k, m, {.count = 10});
    REQUIRE(pairs.values.size() == n);
    checkValues(pairs.values, dense(full(k), full(m)), 1e-9);
    checkPairs(k, m, pairs);

    const SparseMatrix none(0, 0);
    CHECK(lowest(none, none, {.count = 10}).values.size() == 0);
}

TEST_CASE("REQ-033-01: the Lanczos on the matrices of a frame", "[core][lanczos]")
{
    // A portal of 3D beams: all the frequencies, and a few.
    fem::core::test::TrussSpec spec;
    constexpr int kParts = 5;
    for (int i = 0; i <= kParts; ++i) {
        spec.nodes.emplace_back(0.0, 0.0, 0.6 * i);
    }
    for (int i = 1; i <= kParts; ++i) {
        spec.nodes.emplace_back(0.8 * i, 0.0, 3.0);
    }
    for (int i = 1; i <= kParts; ++i) {
        spec.nodes.emplace_back(4.0, 0.0, 3.0 - (0.6 * i));
    }
    for (int i = 0; i < 3 * kParts; ++i) {
        spec.bars.push_back({i, i + 1});
    }
    fem::core::Model model = fem::core::test::beamModel(spec, fem::core::ElementKind::Beam3D);
    fem::core::test::fixAll(model, {1, (3 * kParts) + 1}, fem::core::ElementKind::Beam3D);
    const auto problem = fem::core::detail::StaticProblem::prepare(model, {}, false);
    REQUIRE(problem);
    const auto system = (*problem)->assemble();
    REQUIRE(system);
    const auto kind = GENERATE(fem::core::MassKind::Consistent, fem::core::MassKind::Lumped);
    const auto mass = (*problem)->assembleMass(kind);
    REQUIRE(mass);
    const Eigen::VectorXd reference = dense(full(system->matrix), full(*mass));
    const int count = GENERATE(6, 1000);
    const EigenPairs pairs = lowest(system->matrix, *mass, {.count = count});
    CHECK(pairs.values.size() == std::min<Eigen::Index>(count, reference.size()));
    checkValues(pairs.values, reference, 1e-7);
    checkPairs(system->matrix, *mass, pairs);

    // With the conjugate gradients inside.
    fem::core::IterativeSolver iterative({.tolerance = 1e-11}, 6);
    REQUIRE(iterative.factorize(system->matrix));
    BlockLanczos lanczos(*mass, iterative, 0.0, {.count = 6});
    REQUIRE(lanczos.run());
    checkValues(lanczos.pairs().values, reference, 1e-7);
}

TEST_CASE("REQ-033-10: the Lanczos stops at a cancellation and reports its progress",
          "[core][lanczos]")
{
    const SparseMatrix k = lower(randomPositive(200, 17U));
    const SparseMatrix m = diagonal(std::vector<double>(200, 1.0));
    SparseCholesky solver;
    REQUIRE(solver.factorize(k));
    std::atomic<bool> cancel{false};
    int reports = 0;
    double last = 0.0;
    const fem::core::RunControl control{.cancel = &cancel, .progress = [&](const auto& p) {
                                            CHECK(p.stage == fem::core::RunStage::Solution);
                                            CHECK(p.fraction >= last);
                                            CHECK(p.fraction <= 1.0);
                                            last = p.fraction;
                                            cancel = ++reports == 9;
                                        }};
    BlockLanczos lanczos(m, solver, 0.0, {.count = 10, .control = control});
    const auto ran = lanczos.run();
    REQUIRE_FALSE(ran);
    CHECK(ran.error().cancelled);
    CHECK(reports == 9);
}
