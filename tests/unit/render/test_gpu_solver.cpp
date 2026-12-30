// REQ-038-04, 05, 12 (ADR 0037): the solver on the graphics card, against the
// direct one. Without a card with compute shaders the cases are skipped.

#include <fem/core/iterative_solver.hpp>
#include <fem/core/linear_solver.hpp>
#include <fem/render/gpu_solver.hpp>

#include <QGuiApplication>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <array>
#include <atomic>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using fem::core::BlockLayout;
using fem::core::IterativeOptions;
using fem::core::IterativeSolver;
using fem::core::SparseMatrix;
using fem::render::Backend;
using fem::render::GpuSolver;

namespace {

// The one of the process: another test may have made it, off screen.
void application()
{
    static int argc = 1;
    static std::array<char, 5> name = {'t', 'e', 's', 't', '\0'};
    static std::array<char*, 2> argv = {name.data(), nullptr};
    static const std::unique_ptr<QGuiApplication> app =
        QCoreApplication::instance() == nullptr
            ? std::make_unique<QGuiApplication>(argc, argv.data())
            : nullptr;
}

struct System
{
    SparseMatrix lower;
    BlockLayout layout;
};

// Springs between the nodes of a grid, stiffer along the line that joins them,
// held at the bottom; some nodes move only in some directions. With `hole`, no
// nodes in the middle third, all the way through.
System grid(int nx, int ny, int nz, bool hole = false)
{
    System s;
    std::vector<std::array<std::int32_t, 3>> equation;
    std::int32_t count = 0;
    const auto node = [&](int i, int j, int k) {
        const std::int32_t index = i + (nx * (j + (ny * k)));
        return static_cast<std::size_t>(index);
    };
    const auto missing = [&](int i, int k) {
        return hole && 3 * i >= nx && 3 * i < 2 * nx && 3 * k >= nz && 3 * k < 2 * nz;
    };
    for (int k = 0; k < nz; ++k) {
        for (int j = 0; j < ny; ++j) {
            for (int i = 0; i < nx; ++i) {
                std::array<std::int32_t, 3> own = {-1, -1, -1};
                const bool moves = k > 0 && !missing(i, k);
                for (std::size_t c = 0; c < 3 && moves; ++c) {
                    if (i != 0 || j != 0 || c != 1) {
                        own.at(c) = count++;
                        s.layout.place.push_back((3 * s.layout.blocks) +
                                                 static_cast<std::int32_t>(c));
                    }
                }
                if (moves) {
                    ++s.layout.blocks;
                    s.layout.points.emplace_back(i, j, k);
                }
                equation.push_back(own);
            }
        }
    }
    std::vector<Eigen::Triplet<double, std::int32_t>> entries;
    const auto spring = [&](std::size_t a, std::size_t b, const Eigen::Vector3d& along) {
        const Eigen::Vector3d d = along.normalized();
        const Eigen::Matrix3d k = (1e6 * d * d.transpose()) + (2e5 * Eigen::Matrix3d::Identity());
        const std::array<std::size_t, 2> ends = {a, b};
        for (std::size_t p = 0; p < 2; ++p) {
            for (std::size_t q = 0; q < 2; ++q) {
                for (std::size_t c = 0; c < 9; ++c) {
                    const std::int32_t row = equation[ends.at(p)].at(c % 3);
                    const std::int32_t column = equation[ends.at(q)].at(c / 3);
                    if (column >= 0 && row >= column) {
                        entries.emplace_back(row, column,
                                             (p == q ? 1.0 : -1.0) *
                                                 k(static_cast<Eigen::Index>(c % 3),
                                                   static_cast<Eigen::Index>(c / 3)));
                    }
                }
            }
        }
    };
    for (int k = 0; k < nz; ++k) {
        for (int j = 0; j < ny; ++j) {
            for (int i = 0; i < nx; ++i) {
                for (const auto& [di, dj, dk] : std::vector<std::array<int, 3>>{
                         {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {1, 1, 0}, {0, 1, 1}, {1, 0, 1}}) {
                    if (i + di < nx && j + dj < ny && k + dk < nz && !missing(i, k) &&
                        !missing(i + di, k + dk)) {
                        spring(node(i, j, k), node(i + di, j + dj, k + dk),
                               Eigen::Vector3d(di, dj, dk));
                    }
                }
            }
        }
    }
    s.lower.resize(count, count);
    s.lower.setFromTriplets(entries.begin(), entries.end());
    return s;
}

// The solver for a backend, or null without the card.
std::shared_ptr<GpuSolver> open(Backend backend)
{
    application();
    auto solver = std::make_shared<GpuSolver>(backend);
    fem::core::SlicedMatrix one;
    one.rows = fem::core::SlicedMatrix::kSliceRows;
    one.sliceStart = {0, one.rows};
    one.columns.assign(one.rows, fem::core::SlicedMatrix::kNone);
    one.values.assign(9 * std::size_t{one.rows}, 0.0F);
    one.inverse.assign(9 * std::size_t{one.rows}, 0.0F);
    if (const auto loaded = solver->load(one, {}); !loaded) {
        WARN(loaded.error().message);
        return nullptr;
    }
    return solver;
}

} // namespace

TEST_CASE("REQ-038-04: the graphics card solves as the direct solver", "[gpu_solver]")
{
    const Backend backend = GENERATE(Backend::Direct3D11, Backend::Direct3D12, Backend::Vulkan,
                                     Backend::Metal, Backend::OpenGL);
    if (!isBackendSupported(backend, fem::render::currentPlatform())) {
        return;
    }
    INFO(backendDisplayName(backend));
    const auto gpu = open(backend);
    if (!gpu) {
        SKIP("no card for " << backendDisplayName(backend));
    }
    CHECK_FALSE(gpu->name().empty());
    // The larger one has the coarse space of the preconditioner.
    const int shape = GENERATE(0, 1, 2);
    const System s = shape == 0 ? grid(9, 5, 7) : grid(24, 16, 16, shape == 2);
    const Eigen::Index n = s.lower.rows();
    fem::core::SparseCholesky direct;
    REQUIRE(direct.factorize(s.lower));
    IterativeSolver solver({.tolerance = 1e-9, .layout = s.layout, .accelerator = gpu});
    REQUIRE(solver.factorize(s.lower));
    for (const Eigen::Index columns : {1, 4, 6}) {
        Eigen::MatrixXd b(n, columns);
        for (Eigen::Index j = 0; j < columns; ++j) {
            for (Eigen::Index i = 0; i < n; ++i) {
                b(i, j) = 1e3 * (static_cast<double>((i * (j + 7)) % 13) - 5.0);
            }
        }
        if (columns == 6) {
            b.col(5).setZero(); // a lane with nothing to do
        }
        const auto x = solver.solveMany(b);
        REQUIRE(x);
        INFO(solver.report().fallback);
        CHECK(solver.report().device == gpu->name());
        CHECK(solver.report().residual <= 1e-9);
        const Eigen::MatrixXd expected = *direct.solveMany(b);
        CHECK((*x - expected).norm() < 1e-6 * expected.norm());
        for (Eigen::Index j = 0; j < columns; ++j) {
            const Eigen::VectorXd r =
                b.col(j) - (s.lower.selfadjointView<Eigen::Lower>() * x->col(j));
            CHECK(r.norm() <= 1.01e-9 * b.col(j).norm());
        }
    }
}

TEST_CASE("REQ-038-12: the graphics card works from another thread and stops", "[gpu_solver]")
{
    const auto gpu =
        open(fem::render::planBackends(fem::render::currentPlatform(), {}).attempts.front());
    if (!gpu) {
        SKIP("no card");
    }
    const System s = grid(24, 16, 16);
    std::atomic<bool> cancel{false};
    std::string device;
    bool cancelled = false;
    int reports = 0;
    std::jthread([&] {
        IterativeOptions options{.tolerance = 1e-9, .layout = s.layout, .accelerator = gpu};
        options.control.cancel = &cancel;
        options.control.progress = [&](const fem::core::RunProgress&) { ++reports; };
        const IterativeSolver* used = nullptr;
        IterativeSolver solver(options);
        used = &solver;
        if (solver.factorize(s.lower) && solver.solve(Eigen::VectorXd::Ones(s.lower.rows()))) {
            device = used->report().device;
        }
        cancel = true;
        const auto stopped = solver.solve(Eigen::VectorXd::Ones(s.lower.rows()));
        cancelled = !stopped && stopped.error().cancelled;
    }).join();
    CHECK(device == gpu->name());
    CHECK(cancelled);
    CHECK(reports > 0);
}
