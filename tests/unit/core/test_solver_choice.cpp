// REQ-038-04 to 09, 11: the accelerator of the iterative solver and what
// happens when it fails, the direct solver after an iterative one that does
// not converge, and the choice of Auto.

// GCC 13 at -O2 warns that the std::vector of the inactive NodeIds or
// ElementIds alternative "may be used uninitialized" when a temporary holding
// a GroupRef is moved into the model: a false positive of its variant
// analysis.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif

#include "detail/block_matrix.hpp"
#include "simulated_accelerator.hpp"
#include "solid_models.hpp"

#include <fem/core/iterative_solver.hpp>
#include <fem/core/linear_solver.hpp>
#include <fem/core/modal_analysis.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/core/transient_analysis.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <atomic>
#include <cmath>
#include <memory>
#include <numeric>
#include <string>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using fem::core::BlockLayout;
using fem::core::DofType;
using fem::core::FaceLoad;
using fem::core::IterativeSolver;
using fem::core::Model;
using fem::core::SolverKind;
using fem::core::SparseMatrix;
using fem::core::StaticOptions;
using fem::core::StaticResult;
using fem::core::test::Box;
using fem::core::test::brick;
using fem::core::test::checked;
using fem::core::test::DeviceFaults;
using fem::core::test::restrain;
using fem::core::test::SimulatedAccelerator;
using fem::core::test::solidModel;

namespace {

// A bar of steel held at one end and pulled aside at the other, with a node
// of another part held in one direction only: blocks with missing places.
Model cantilever(int nx, int ny, int nz)
{
    const Box box = brick(nx, ny, nz, 4.0, 1.0, 1.0);
    Model model = solidModel(fem::core::test::buildMesh(box.mesh), 2e11, 0.3);
    model.materials.front().density = 7850.0;
    for (const DofType type : {DofType::U, DofType::V, DofType::W}) {
        restrain(model, box.sideNodes(5), type);
    }
    restrain(model, {box.sideNodes(3).front()}, DofType::V);
    model.faceLoads.push_back(
        {.faces = box.side(3), .kind = FaceLoad::Kind::Traction, .value = {0.0, 0.0, 1e5}});
    return model;
}

double difference(const StaticResult& a, const StaticResult& b)
{
    double most = 0.0;
    double size = 0.0;
    for (std::size_t i = 0; i < a.displacements.size(); ++i) {
        most = std::max(most, (a.displacements[i] - b.displacements[i]).norm());
        size = std::max(size, b.displacements[i].norm());
    }
    return most / size;
}

StaticOptions on(DeviceFaults faults)
{
    return {.solver = SolverKind::Iterative,
            .accelerator = std::make_shared<SimulatedAccelerator>(std::move(faults))};
}

} // namespace

TEST_CASE("REQ-038-05: the solution of a device is corrected to the tolerance", "[solver_choice]")
{
    // More than 2000 nodes: with the coarse space.
    const Model model = cantilever(24, 9, 9);
    const StaticResult direct =
        checked(fem::core::runLinearStatic(model, {.solver = SolverKind::Direct}));
    const StaticResult result = checked(fem::core::runLinearStatic(model, on({})));
    CHECK(result.solver.device == "Simulated");
    CHECK(result.solver.fallback.empty());
    CHECK(result.solver.residual <= 1e-8);
    CHECK(difference(result, direct) < 1e-6);
    CHECK(direct.solver.device.empty());
    CHECK(direct.solver.factorBytes > 0);
    CHECK(direct.solver.threads > 0);

    // The same preconditioner on the processor.
    const StaticResult here =
        checked(fem::core::runLinearStatic(model, {.solver = SolverKind::Iterative}));
    CHECK(difference(here, direct) < 1e-6);
    CHECK(result.solver.iterations < 3 * here.solver.iterations);
}

TEST_CASE("REQ-038-06: without the device the processor goes on", "[solver_choice]")
{
    const Model model = cantilever(16, 4, 4);
    const StaticResult direct =
        checked(fem::core::runLinearStatic(model, {.solver = SolverKind::Direct}));
    struct Case
    {
        DeviceFaults faults;
        std::string why;
    };
    const std::vector<Case> cases = {
        {.faults = {.noDevice = true}, .why = "No GPU was found."},
        {.faults = {.lostAfter = 0}, .why = "The GPU was lost."},
        {.faults = {.lostAfter = 2}, .why = "The GPU was lost."},
        {.faults = {.wrong = true}, .why = "."},
        {.faults = {.notNumbers = true}, .why = "not numbers"},
    };
    for (const Case& c : cases) {
        INFO(c.why);
        const StaticResult result = checked(fem::core::runLinearStatic(model, on(c.faults)));
        CHECK(result.solver.device.empty());
        CHECK_THAT(result.solver.fallback, ContainsSubstring(c.why));
        CHECK(result.solver.residual <= 1e-8);
        CHECK(difference(result, direct) < 1e-6);
    }
}

TEST_CASE("REQ-038-12: a device stops when cancelled", "[solver_choice]")
{
    const Model model = cantilever(16, 4, 4);
    std::atomic<bool> cancel{false};
    StaticOptions options = on({.batch = 1, .onIterate = [&] { cancel = true; }});
    options.control.cancel = &cancel;
    const auto result = fem::core::runLinearStatic(model, options);
    REQUIRE_FALSE(result);
    CHECK(result.error().cancelled);
}

TEST_CASE("REQ-038-05: several systems at once on a device", "[solver_choice]")
{
    const Model model = cantilever(16, 4, 4);
    const fem::core::ModalOptions plain{.base = {.solver = SolverKind::Direct}, .count = 6};
    const auto expected = checked(fem::core::runModal(model, plain));
    const fem::core::ModalOptions options{.base = on({}), .count = 6};
    const auto result = checked(fem::core::runModal(model, options));
    REQUIRE(result.modes.size() == expected.modes.size());
    for (std::size_t i = 0; i < result.modes.size(); ++i) {
        CHECK(result.modes[i].frequency ==
              Catch::Approx(expected.modes[i].frequency).epsilon(1e-6));
    }
}

TEST_CASE("REQ-038-07: modal and transient end by the direct solver", "[solver_choice]")
{
    // Two iterations are never enough: Auto changes, Iterative says so.
    const Model model = cantilever(40, 6, 6); // above kIterativeThreshold
    const StaticOptions limited{.maxIterations = 2, .directOperations = 0.0};
    StaticOptions asked = limited;
    asked.solver = SolverKind::Iterative;

    const auto expected =
        checked(fem::core::runModal(model, {.base = {.solver = SolverKind::Direct}, .count = 4}));
    const auto modal = checked(fem::core::runModal(model, {.base = limited, .count = 4}));
    REQUIRE(modal.modes.size() == 4);
    for (std::size_t i = 0; i < 4; ++i) {
        CHECK(modal.modes[i].frequency == Catch::Approx(expected.modes[i].frequency).epsilon(1e-6));
    }
    CHECK_FALSE(fem::core::runModal(model, {.base = asked, .count = 4}));

    Model bare = model;
    bare.faceLoads.clear();
    const std::vector<fem::core::LoadPart> parts = {{.loads = model, .function = {}}};
    fem::core::TransientOptions options{.base = limited, .duration = 0.002, .step = 0.001};
    const auto moved = checked(fem::core::runTransient(bare, parts, options));
    CHECK_FALSE(moved.frames.back().state.solver.iterative);
    CHECK(moved.frames.back().state.solver.factorBytes > 0);
    options.base = {.solver = SolverKind::Direct};
    const auto same = checked(fem::core::runTransient(bare, parts, options));
    CHECK(difference(moved.frames.back().state, same.frames.back().state) < 1e-9);
    options.base = asked;
    CHECK_FALSE(fem::core::runTransient(bare, parts, options));
}

TEST_CASE("REQ-038-08: Auto prefers the direct solver while it is cheap", "[solver_choice]")
{
    const Model model = cantilever(40, 6, 6);
    const auto solvedBy = [&](const StaticOptions& options) {
        return checked(fem::core::runLinearStatic(model, options)).solver.iterative;
    };
    CHECK_FALSE(solvedBy({}));
    CHECK(solvedBy({.directOperations = 1e6}));
    CHECK_FALSE(solvedBy({.directOperations = 1e12}));
    // Below the threshold no cost is asked for.
    const Model small = cantilever(8, 2, 2);
    CHECK_FALSE(
        checked(fem::core::runLinearStatic(small, {.directOperations = 0.0})).solver.iterative);
}

TEST_CASE("REQ-038-09: a factor that does not fit is refused before the work", "[solver_choice]")
{
    const std::int32_t n = 2000;
    std::vector<Eigen::Triplet<double, std::int32_t>> entries;
    for (std::int32_t j = 0; j < n; ++j) {
        for (std::int32_t i = j; i < n; i += 1 + (j % 7)) {
            entries.emplace_back(i, j, i == j ? 2.0 * n : -1.0);
        }
    }
    SparseMatrix lower(n, n);
    lower.setFromTriplets(entries.begin(), entries.end());
    int reports = 0;
    fem::core::DirectOptions options{.memory = std::int64_t{1} << 20U};
    options.control.progress = [&](const fem::core::RunProgress&) { ++reports; };
    fem::core::SparseCholesky solver(options);
    const auto done = solver.factorize(lower);
    REQUIRE_FALSE(done);
    CHECK_THAT(done.error().message, ContainsSubstring("The direct solver needs about"));
    CHECK_THAT(done.error().message, ContainsSubstring("are free"));
    CHECK_FALSE(solver.singularEquation());
    CHECK(reports == 0);
    CHECK(fem::core::SparseCholesky().factorize(lower));
}

TEST_CASE("REQ-038-07: the matrix of the iterative solver comes back whole", "[solver_choice]")
{
    // Equations of nodes with one to three places, in another order.
    std::vector<Eigen::Triplet<double, std::int32_t>> entries;
    const std::int32_t n = 50;
    for (std::int32_t j = 0; j < n; ++j) {
        entries.emplace_back(j, j, 10.0 + j);
        for (std::int32_t i = j + 1; i < std::min(n, j + 7); i += 2) {
            entries.emplace_back(i, j, -1.0 / (1.0 + i + (2.0 * j)));
        }
    }
    SparseMatrix lower(n, n);
    lower.setFromTriplets(entries.begin(), entries.end());
    BlockLayout layout;
    for (std::int32_t e = 0; e < n; ++e) {
        layout.place.push_back(2 * e); // a hole after each equation
    }
    layout.blocks = (2 * n + 2) / 3;
    IterativeSolver solver({.tolerance = 1e-12, .layout = layout});
    REQUIRE(solver.factorize(lower));
    const Eigen::MatrixXd back = solver.matrix();
    const Eigen::MatrixXd full = lower;
    // Zeros inside the blocks may be there, but nothing else.
    CHECK((back - full).cwiseAbs().maxCoeff() == 0.0);
    const Eigen::VectorXd b = Eigen::VectorXd::LinSpaced(n, 1.0, 2.0);
    const auto x = solver.solve(b);
    REQUIRE(x);
    const Eigen::VectorXd product = lower.selfadjointView<Eigen::Lower>() * *x;
    CHECK((product - b).norm() < 1e-10 * b.norm());
}
