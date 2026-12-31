// Feature 033, T06 (NFR-033-01): the natural frequencies of the NAFEMS free
// vibration benchmarks ("Selected Benchmarks for Natural Frequency Analysis",
// 1987) and of two exact solutions. Each model is first solved here, apart
// from runModal, with the matrices of StaticProblem: with Eigen's dense
// solver, or, above kDenseSize equations, by the subspace iteration.
//
// All in SI: steel of the benchmarks, E = 200 GPa, nu = 0.3, 8000 kg/m3.

#include "beam_models.hpp"
#include "detail/static_stages.hpp"
#include "solid_models.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/modal_analysis.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/SparseCholesky>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <functional>
#include <iomanip>
#include <map>
#include <memory>
#include <numbers>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

using fem::core::BeamTheory;
using fem::core::DofType;
using fem::core::ElementHandle;
using fem::core::ElementIds;
using fem::core::ElementKind;
using fem::core::ElementType;
using fem::core::ExternalId;
using fem::core::MassKind;
using fem::core::Model;
using fem::core::NodeIds;
using fem::core::Section;
using fem::core::SparseMatrix;
using fem::core::detail::StaticProblem;
using fem::core::test::checked;
using fem::core::test::TrussSpec;
using Matrix = Eigen::MatrixXd;
using Vec = Eigen::Vector3d;

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kYoung = 200.0e9;
constexpr double kPoisson = 0.3;
constexpr double kDensity = 8000.0;
constexpr Eigen::Index kDenseSize = 600;
constexpr double kShift = 1.0e4;    // s, rad^2 / s^2: that of 16 Hz
constexpr double kTolerance = 0.02; // NFR-033-01

fem::core::Material benchmarkSteel()
{
    auto steel = fem::core::test::elastic("Steel", kYoung, kPoisson);
    steel.density = kDensity;
    return steel;
}

// --- The cross-check --------------------------------------------------------------

// The `count` smallest omega^2 of K x = omega^2 M x, from the largest mu of
// M x = mu (K + s M) x, mu = 1 / (omega^2 + s): K + s M is definite also
// without supports, and M may be singular (rotations without inertia).
Eigen::VectorXd denseValues(const SparseMatrix& k, const SparseMatrix& m, Eigen::Index count)
{
    const auto full = [](const SparseMatrix& lower) {
        return Matrix(Matrix(lower).selfadjointView<Eigen::Lower>());
    };
    const Matrix mass = full(m);
    const Eigen::GeneralizedSelfAdjointEigenSolver<Matrix> solver(mass, full(k) + kShift * mass,
                                                                  Eigen::EigenvaluesOnly);
    REQUIRE(solver.info() == Eigen::Success);
    return (solver.eigenvalues().tail(count).reverse().cwiseInverse().array() - kShift).matrix();
}

// The same by the subspace iteration of Bathe, with the shift of -s.
Eigen::VectorXd subspaceValues(const SparseMatrix& k, const SparseMatrix& m, Eigen::Index count)
{
    const Eigen::Index n = k.rows();
    const Eigen::Index size = std::min(n, 2 * count + 8);
    const SparseMatrix shifted = k + kShift * m;
    const Eigen::SimplicialLDLT<SparseMatrix, Eigen::Lower> factor(shifted);
    REQUIRE(factor.info() == Eigen::Success);
    std::srand(1); // Eigen's Random
    Matrix x = Matrix::Random(n, size);
    Eigen::VectorXd values = Eigen::VectorXd::Zero(count);
    for (int iteration = 0; iteration < 100; ++iteration) {
        const Matrix right = m.selfadjointView<Eigen::Lower>() * x;
        const Matrix y = factor.solve(right);
        const Matrix massY = m.selfadjointView<Eigen::Lower>() * y;
        const Matrix kr = y.transpose() * right; // y^T (K + s M) y
        const Matrix mr = y.transpose() * massY;
        const Eigen::GeneralizedSelfAdjointEigenSolver<Matrix> small(0.5 * (kr + kr.transpose()),
                                                                     0.5 * (mr + mr.transpose()));
        REQUIRE(small.info() == Eigen::Success);
        x = y * small.eigenvectors();
        const Eigen::VectorXd now = small.eigenvalues().head(count);
        const double change = ((now - values).array() / now.array()).abs().maxCoeff();
        values = now;
        if (change <= 1e-9) {
            return (values.array() - kShift).matrix();
        }
    }
    FAIL_CHECK("the subspace iteration did not converge");
    return values;
}

struct Cross
{
    std::vector<double> frequencies; // Hz, 0 for the rigid motions
    Eigen::Index equations = 0;
};

Cross crossCheck(const Model& model, std::size_t count, MassKind kind)
{
    const auto problem = StaticProblem::prepare(model, {}, false);
    INFO((problem ? std::string() : problem.error().message));
    REQUIRE(problem.has_value());
    const auto system = checked((*problem)->assemble());
    const SparseMatrix mass = checked((*problem)->assembleMass(kind));
    const auto wanted = static_cast<Eigen::Index>(count);
    REQUIRE(mass.rows() >= wanted);
    const Eigen::VectorXd values = mass.rows() <= kDenseSize
                                       ? denseValues(system.matrix, mass, wanted)
                                       : subspaceValues(system.matrix, mass, wanted);
    Cross cross;
    cross.equations = mass.rows();
    for (const double value : values) {
        // Below 1e-2 Hz: a rigid motion with its rounding.
        const double f = std::sqrt(std::max(value, 0.0)) / (2.0 * kPi);
        cross.frequencies.push_back(f < 1e-2 ? 0.0 : f);
    }
    return cross;
}

// --- The comparison ---------------------------------------------------------------

struct Benchmark
{
    std::string name;               // with the mesh
    std::vector<double> references; // Hz, in order, after the rigid motions
    std::size_t rigid = 0;
    double mass = 0.0; // kg, of the model
    double tolerance = kTolerance;
    // The references (from 0) that are not of the same problem: only shown.
    std::vector<std::size_t> apart = {}; // NOLINT(readability-redundant-member-init)
};

std::string tableOf(const Benchmark& benchmark, const Cross& cross)
{
    std::ostringstream out;
    out << benchmark.name << ", " << cross.equations << " equations\n" << std::fixed;
    for (std::size_t i = 0; i < benchmark.references.size(); ++i) {
        const double f = cross.frequencies[benchmark.rigid + i];
        const double reference = benchmark.references[i];
        out << std::setw(4) << i + 1 << std::setprecision(3) << std::setw(10) << reference
            << std::setw(10) << f << std::setprecision(2) << std::setw(8)
            << 100.0 * (f / reference - 1.0) << "%\n";
    }
    return out.str();
}

void check(const Model& model, const Benchmark& benchmark, MassKind kind = MassKind::Consistent)
{
    const std::size_t count = benchmark.rigid + benchmark.references.size();
    const Cross cross = crossCheck(model, count, kind);
    INFO(tableOf(benchmark, cross));
    for (std::size_t i = 0; i < count; ++i) {
        INFO("mode " << i + 1);
        if (i < benchmark.rigid) {
            CHECK(cross.frequencies[i] == 0.0);
        } else if (std::ranges::find(benchmark.apart, i - benchmark.rigid) ==
                   benchmark.apart.end()) {
            const double reference = benchmark.references[i - benchmark.rigid];
            CHECK(std::abs(cross.frequencies[i] / reference - 1.0) <= benchmark.tolerance);
        }
    }

    fem::core::ModalOptions options;
    options.count = static_cast<int>(count);
    options.mass = kind;
    // On these thin plates far faster than the iterative one, and it counts
    // the modes; test_modal_analysis.cpp compares the two.
    options.base.solver = fem::core::SolverKind::Direct;
    const auto result = fem::core::runModal(model, options);
    INFO((result ? std::string() : result.error().message));
    REQUIRE(result.has_value());
    CHECK(result->rigidModes == static_cast<int>(benchmark.rigid));
    CHECK(std::abs(result->mass / benchmark.mass - 1.0) <= 1e-9);
    REQUIRE(result->modes.size() == count);
    for (std::size_t i = 0; i < count; ++i) {
        INFO("mode " << i + 1 << ": " << result->modes[i].frequency << " Hz");
        CHECK(std::abs(result->modes[i].frequency - cross.frequencies[i]) <=
              1e-6 * std::max(cross.frequencies[i], 1.0));
    }
}

// --- The models -------------------------------------------------------------------

Section squareSection(double side)
{
    Section section{.name = "S", .area = side * side};
    section.inertiaY = std::pow(side, 4) / 12.0;
    section.inertiaZ = section.inertiaY;
    section.torsionConstant = std::pow(side, 4) / 6.0; // the polar moment: see FV5
    section.shearAreaY = 5.0 / 6.0 * side * side;
    section.shearAreaZ = section.shearAreaY;
    return section;
}

Model barsOf(const TrussSpec& spec, ElementKind kind, BeamTheory theory, const Section& section)
{
    Model model = fem::core::test::beamModel(spec, kind, theory);
    model.materials = {benchmarkSteel()};
    model.sections = {section};
    return model;
}

// A straight beam along x of `n` elements.
TrussSpec lineOf(int n, double length)
{
    TrussSpec spec;
    for (int i = 0; i <= n; ++i) {
        spec.nodes.emplace_back(length * i / n, 0.0, 0.0);
    }
    for (int i = 0; i < n; ++i) {
        spec.bars.push_back({i, i + 1});
    }
    return spec;
}

// A block of cells of `type` (Quad4, Quad8, Hex8, Hex20) mapped from the
// unit square or cube by `map`, and the ids of its nodes by their position
// in it.
struct Block
{
    std::shared_ptr<const fem::core::Mesh> mesh;
    std::vector<std::pair<Vec, ExternalId>> nodes;

    [[nodiscard]] std::vector<ExternalId> where(const std::function<bool(const Vec&)>& in) const
    {
        std::vector<ExternalId> ids;
        for (const auto& [s, id] : nodes) {
            if (in(s)) {
                ids.push_back(id);
            }
        }
        return ids;
    }
};

Block blockOf(ElementType type, const std::array<int, 3>& cells,
              const std::function<Vec(const Vec&)>& map)
{
    const bool plane = fem::core::elementTypeInfo(type).dimension == 2;
    std::map<std::array<long, 3>, ExternalId> ids; // by the half cells from the corner
    std::vector<std::vector<ExternalId>> connectivity;
    fem::core::MeshBuilder builder;
    Block block;
    for (int k = 0; k < cells[2]; ++k) {
        for (int j = 0; j < cells[1]; ++j) {
            for (int i = 0; i < cells[0]; ++i) {
                std::vector<ExternalId> nodes;
                for (const auto& xi : fem::core::referenceNodeCoordinates(type)) {
                    const std::array<long, 3> key{2L * i + std::lround(xi[0] + 1.0),
                                                  2L * j + std::lround(xi[1] + 1.0),
                                                  plane ? 0 : 2L * k + std::lround(xi[2] + 1.0)};
                    const auto [at, isNew] =
                        ids.try_emplace(key, static_cast<ExternalId>(ids.size()) + 1);
                    if (isNew) {
                        const Vec s(static_cast<double>(key[0]) / (2.0 * cells[0]),
                                    static_cast<double>(key[1]) / (2.0 * cells[1]),
                                    static_cast<double>(key[2]) / (2.0 * cells[2]));
                        (void)checked(builder.addNode(at->second, map(s)));
                        block.nodes.emplace_back(s, at->second);
                    }
                    nodes.push_back(at->second);
                }
                connectivity.push_back(std::move(nodes));
            }
        }
    }
    std::vector<ElementHandle> elements;
    for (const auto& nodes : connectivity) {
        const auto id = static_cast<ExternalId>(elements.size()) + 1;
        elements.push_back(checked(builder.addElement(type, id, nodes)));
    }
    REQUIRE(builder.addGroup(plane ? "plate" : "solid", plane ? 2 : 3, elements));
    block.mesh = std::make_shared<const fem::core::Mesh>(checked(builder.build()));
    return block;
}

} // namespace

TEST_CASE("NFR-033-01: NAFEMS FV2, the pin-ended double cross in its plane",
          "[core][modal][benchmark]")
{
    // Eight arms of 5 m at 45 degrees from a rigid joint, their ends pinned;
    // square section of 0.125 m.
    constexpr double kArm = 5.0;
    constexpr double kSide = 0.125;
    constexpr int kPerArm = 8;
    TrussSpec spec;
    spec.nodes.emplace_back(0.0, 0.0, 0.0);
    std::vector<ExternalId> ends;
    for (int arm = 0; arm < 8; ++arm) {
        const Vec direction(std::cos(arm * kPi / 4.0), std::sin(arm * kPi / 4.0), 0.0);
        int previous = 0;
        for (int i = 1; i <= kPerArm; ++i) {
            spec.nodes.emplace_back(direction * kArm * i / kPerArm);
            const int node = static_cast<int>(spec.nodes.size()) - 1;
            spec.bars.push_back({previous, node});
            previous = node;
        }
        ends.push_back(previous + 1);
    }
    Model model =
        barsOf(spec, ElementKind::Beam2D, BeamTheory::EulerBernoulli, squareSection(kSide));
    for (const DofType dof : {DofType::U, DofType::V}) {
        model.restraints.push_back({.nodes = NodeIds{ends}, .dof = dof, .value = 0.0});
    }
    // The pinned-clamped arm has (7.0686 / 5)^2 sqrt(E I / (rho A)) / 2 pi =
    // 57.39 Hz in its second mode, also where the reference is 57.683. In the
    // first pair of each family the joint moves, and the arms stretch.
    check(model, {.name = "FV2, 8 elements per arm",
                  .references = {11.336, 17.709, 17.709, 17.709, 17.709, 17.709, 17.709, 17.709,
                                 45.345, 57.390, 57.390, 57.683, 57.683, 57.683, 57.683, 57.683},
                  .mass = 8.0 * kArm * kSide * kSide * kDensity});
}

TEST_CASE("NFR-033-01: NAFEMS FV4, the cantilever with off-centre point masses",
          "[core][modal][benchmark]")
{
    // 10 m long, a circle of 0.5 m of diameter; at the tip 10 000 kg at
    // y = 2 m and 1000 kg at y = -2 m, on rigid arms: beams without mass,
    // 1e4 times as stiff.
    constexpr double kLength = 10.0;
    constexpr double kDiameter = 0.5;
    constexpr double kOffset = 2.0;
    constexpr int kElements = 5;
    TrussSpec spec = lineOf(kElements, kLength);
    spec.nodes.emplace_back(kLength, kOffset, 0.0);
    spec.nodes.emplace_back(kLength, -kOffset, 0.0);
    spec.bars.push_back({kElements, kElements + 1});
    spec.bars.push_back({kElements, kElements + 2});
    const double area = kPi * kDiameter * kDiameter / 4.0;
    const double inertia = kPi * std::pow(kDiameter, 4) / 64.0;
    Section circle{.name = "S", .area = area};
    circle.inertiaY = inertia;
    circle.inertiaZ = inertia;
    circle.torsionConstant = 2.0 * inertia;
    circle.shearAreaY = 0.9 * area;
    circle.shearAreaZ = 0.9 * area;
    Model model = barsOf(spec, ElementKind::Beam3D, BeamTheory::Timoshenko, circle);
    auto rigid = fem::core::test::elastic("Rigid", 1.0e4 * kYoung, kPoisson);
    rigid.density = 0.0;
    model.materials.push_back(rigid);
    ElementIds beam;
    for (int i = 1; i <= kElements; ++i) {
        beam.ids.push_back(i);
    }
    auto arms = model.assignments.front();
    model.assignments.front().elements = beam;
    arms.elements = ElementIds{{kElements + 1, kElements + 2}};
    arms.material = "Rigid";
    model.assignments.push_back(arms);
    model.nodalMasses.push_back(
        {.nodes = NodeIds{{kElements + 2}}, .mass = 10000.0, .inertia = Vec::Zero()});
    model.nodalMasses.push_back(
        {.nodes = NodeIds{{kElements + 3}}, .mass = 1000.0, .inertia = Vec::Zero()});
    fem::core::test::fixAll(model, {1}, ElementKind::Beam3D);
    check(model, {.name = "FV4, 5 elements",
                  .references = {1.723, 1.727, 7.413, 9.972, 18.155, 26.957},
                  .mass = area * kLength * kDensity + 11000.0});
}

TEST_CASE("NFR-033-01: NAFEMS FV5, the deep simply supported beam", "[core][modal][benchmark]")
{
    // 10 m long, a square of 2 m; u, v, w and rx held at one end, v and w at
    // the other. The torsional references (77.542 and 233.10 Hz) are those
    // of a section with the torsion constant equal to the polar moment.
    constexpr double kLength = 10.0;
    constexpr double kSide = 2.0;
    constexpr int kElements = 10;
    Model model = barsOf(lineOf(kElements, kLength), ElementKind::Beam3D, BeamTheory::Timoshenko,
                         squareSection(kSide));
    fem::core::test::restrain(model, {1}, {DofType::U, DofType::V, DofType::W, DofType::RX});
    fem::core::test::restrain(model, {kElements + 1}, {DofType::V, DofType::W});
    check(model,
          {.name = "FV5, 10 elements",
           .references = {42.649, 42.649, 77.542, 125.00, 148.31, 148.31, 233.10, 284.55, 284.55},
           .mass = kLength * kSide * kSide * kDensity});
}

TEST_CASE("NFR-033-01: NAFEMS FV32, the cantilevered tapered membrane", "[core][modal][benchmark]")
{
    // 10 m long, 5 m high at the fixed end and 1 m at the tip, 0.05 m thick,
    // plane stress; u = v = 0 on the fixed end.
    constexpr double kLength = 10.0;
    constexpr double kThickness = 0.05;
    const auto [type, nx, ny] =
        GENERATE(std::tuple{ElementType::Quad8, 8, 4}, std::tuple{ElementType::Quad4, 32, 16});
    const Block block = blockOf(type, {nx, ny, 1}, [](const Vec& s) {
        return Vec(kLength * s.x(), (s.y() - 0.5) * (5.0 - 4.0 * s.x()), 0.0);
    });
    Model model = fem::core::test::planeModel(block.mesh, fem::core::PlaneState::PlaneStress,
                                              kYoung, kPoisson, kThickness);
    model.materials = {benchmarkSteel()};
    const auto root = block.where([](const Vec& s) { return s.x() == 0.0; });
    for (const DofType dof : {DofType::U, DofType::V}) {
        fem::core::test::restrain(model, root, dof);
    }
    check(model, {.name = "FV32, " + std::string(fem::core::elementTypeInfo(type).name) + " " +
                          std::to_string(nx) + " x " + std::to_string(ny),
                  .references = {44.623, 130.03, 162.70, 246.05, 379.90, 391.44},
                  .mass = 30.0 * kThickness * kDensity});
}

namespace {

constexpr double kPlateSide = 10.0; // m, of FV52; 1 m thick

Block plateOf(ElementType type, int n, int nz)
{
    return blockOf(type, {n, n, nz},
                   [](const Vec& s) { return Vec(kPlateSide * s.x(), kPlateSide * s.y(), s.z()); });
}

std::string plateName(ElementType type, int n, int nz)
{
    return std::string(fem::core::elementTypeInfo(type).name) + " " + std::to_string(n) + " x " +
           std::to_string(n) + " x " + std::to_string(nz);
}

} // namespace

TEST_CASE("NFR-033-01: NAFEMS FV52, the simply supported solid square plate",
          "[core][modal][benchmark]")
{
    // As stated: 10 x 10 x 1 m, w = 0 on the four edges of the bottom face.
    // The bending references (45.897, 109.44 and 167.89 Hz) are those of a
    // thick plate with the hard support of the next test, the whole side
    // held in w and along itself. This support is softer, and on a line,
    // where the solid has no limit: Hex20 gives 44.05, 43.72 and 43.46 Hz for
    // the first mode with 8 x 8 x 1, 8 x 8 x 2 and 12 x 12 x 2 (-4.0, -4.8 and
    // -5.3%), and -1.9 to -6.9% in the others, also in the pair of 206.19 Hz,
    // which the eccentric support bends. Only the mode of 193.59 Hz, in the
    // plane, does not see it. The solver is checked in all of them.
    const auto [type, n, nz] =
        GENERATE(std::tuple{ElementType::Hex20, 8, 2}, std::tuple{ElementType::Hex8, 12, 2});
    const Block block = plateOf(type, n, nz);
    Model model = fem::core::test::solidModel(block.mesh, kYoung, kPoisson);
    model.materials = {benchmarkSteel()};
    fem::core::test::restrain(model, block.where([](const Vec& s) {
        return s.z() == 0.0 && (s.x() == 0.0 || s.x() == 1.0 || s.y() == 0.0 || s.y() == 1.0);
    }),
                              DofType::W);
    check(model, {.name = "FV52, " + plateName(type, n, nz),
                  .references = {45.897, 109.44, 109.44, 167.89, 193.59, 206.19, 206.19},
                  .rigid = 3,
                  .mass = kPlateSide * kPlateSide * kDensity,
                  .apart = {0, 1, 2, 3, 5, 6}});
}

TEST_CASE("NFR-033-01: the plate of NAFEMS FV52 with the hard support of its references",
          "[core][modal][benchmark]")
{
    // w = 0 and no motion along the side, on the whole of the four sides:
    // the bending references of FV52, and between them the pair u = sin(pi y
    // / a), v = sin(pi x / a), exact at sqrt(G / rho) / (2 a). Nothing rigid. One
    // layer does not have the shear across the thickness: 1.6% above.
    const auto [type, n, nz] =
        GENERATE(std::tuple{ElementType::Hex20, 8, 2}, std::tuple{ElementType::Hex8, 20, 4});
    const Block block = plateOf(type, n, nz);
    Model model = fem::core::test::solidModel(block.mesh, kYoung, kPoisson);
    model.materials = {benchmarkSteel()};
    const auto alongY = block.where([](const Vec& s) { return s.x() == 0.0 || s.x() == 1.0; });
    const auto alongX = block.where([](const Vec& s) { return s.y() == 0.0 || s.y() == 1.0; });
    fem::core::test::restrain(model, alongY, DofType::V);
    fem::core::test::restrain(model, alongX, DofType::U);
    fem::core::test::restrain(model, alongY, DofType::W);
    fem::core::test::restrain(model, alongX, DofType::W);
    const double shear =
        std::sqrt(kYoung / (2.0 * (1.0 + kPoisson) * kDensity)) / (2.0 * kPlateSide);
    check(model, {.name = "FV52 with the hard support, " + plateName(type, n, nz),
                  .references = {45.897, 109.44, 109.44, shear, shear, 167.89},
                  .mass = kPlateSide * kPlateSide * kDensity});
}

TEST_CASE("NFR-033-01: the exact frequencies of a simply supported beam",
          "[core][modal][benchmark]")
{
    // Euler-Bernoulli in the plane: f = (n pi / L)^2 sqrt(E I / (rho A)) / 2 pi.
    constexpr double kLength = 10.0;
    constexpr double kSide = 0.1;
    constexpr int kElements = 16;
    Model model = barsOf(lineOf(kElements, kLength), ElementKind::Beam2D,
                         BeamTheory::EulerBernoulli, squareSection(kSide));
    fem::core::test::restrain(model, {1}, {DofType::U, DofType::V});
    fem::core::test::restrain(model, {kElements + 1}, {DofType::V});
    std::vector<double> exact;
    for (int n = 1; n <= 4; ++n) {
        exact.push_back(std::pow(n * kPi / kLength, 2) * kSide *
                        std::sqrt(kYoung / (12.0 * kDensity)) / (2.0 * kPi));
    }
    const MassKind kind = GENERATE(MassKind::Consistent, MassKind::Lumped);
    check(model,
          {.name = "supported beam, 16 elements",
           .references = exact,
           .mass = kLength * kSide * kSide * kDensity,
           .tolerance = kind == MassKind::Consistent ? 1e-3 : 1e-2},
          kind);
}

TEST_CASE("NFR-033-01: the exact frequencies of a free ring", "[core][modal][benchmark]")
{
    // In its plane, without stretching: omega^2 = E I n^2 (n^2 - 1)^2 /
    // (rho A R^4 (n^2 + 1)), in pairs, after the three rigid motions.
    constexpr double kRadius = 1.0;
    constexpr double kSide = 0.01;
    constexpr int kElements = 24;
    fem::core::MeshBuilder builder;
    for (int i = 0; i < 2 * kElements; ++i) { // the ends, then the middles
        const double angle = 2.0 * kPi * (i < kElements ? i : i - kElements + 0.5) / kElements;
        (void)checked(
            builder.addNode(i + 1, Vec(kRadius * std::cos(angle), kRadius * std::sin(angle), 0.0)));
    }
    ElementIds all;
    for (int i = 0; i < kElements; ++i) {
        const std::array<ExternalId, 3> line = {i + 1, (i + 1) % kElements + 1, kElements + i + 1};
        (void)checked(builder.addElement(ElementType::Line3, i + 1, line));
        all.ids.push_back(i + 1);
    }
    Model model;
    model.mesh = std::make_shared<const fem::core::Mesh>(checked(builder.build()));
    model.materials = {benchmarkSteel()};
    model.sections = {squareSection(kSide)};
    model.assignments.push_back({.elements = all,
                                 .kind = ElementKind::Beam2D,
                                 .material = "Steel",
                                 .section = "S",
                                 .theory = BeamTheory::EulerBernoulli});
    std::vector<double> exact;
    for (const int n : {2, 2, 3, 3}) {
        const double n2 = n * n;
        exact.push_back(kSide * std::sqrt(kYoung / (12.0 * kDensity)) * n * (n2 - 1.0) /
                        (kRadius * kRadius * std::sqrt(n2 + 1.0)) / (2.0 * kPi));
    }
    check(model, {.name = "free ring, 24 arcs",
                  .references = exact,
                  .rigid = 3,
                  .mass = 2.0 * kPi * kRadius * kSide * kSide * kDensity,
                  .tolerance = 5e-3});
}
