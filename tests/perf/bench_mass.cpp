// Measures the assembly of the mass matrix (NFR-032-03). Not part of ctest:
// run it on a Release build.
//
// Usage: bench_mass [cells per side (default 68: ~1 million dofs)]
//                   [threads (default 0: all cores)]
//   - a unit cube of n^3 Hex8 (the default formulation), held on its bottom
//     face; the stiffness, the consistent and the lumped mass on its free
//     dofs, by the public assemble() and assembleMass(), best of three;
//   - PASS when each mass takes no longer than the stiffness.

#include <fem/core/assembler.hpp>
#include <fem/core/dof_map.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/solid_element.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <limits>
#include <numeric>
#include <string>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
constexpr int kRuns = 3;

int fail(const std::string& message)
{
    std::fprintf(stderr, "%s\n", message.c_str());
    return EXIT_FAILURE;
}

// The best time of kRuns calls, whose result is checked and dropped before
// the next one; false after an error, already printed.
template <class Assemble>
bool measure(const char* name, Assemble&& assemble, double& best)
{
    best = std::numeric_limits<double>::max();
    for (int run = 0; run < kRuns; ++run) {
        const auto start = Clock::now();
        const auto result = assemble();
        const double time = std::chrono::duration<double>(Clock::now() - start).count();
        if (!result) {
            std::fprintf(stderr, "%s: %s\n", name, result.error().message.c_str());
            return false;
        }
        best = std::min(best, time);
    }
    std::printf("%-16s %.3f s\n", name, best);
    return true;
}

int run(int argc, char** argv)
{
    using namespace fem::core;
    const int n = argc > 1 ? std::atoi(argv[1]) : 68;
    const int threads = argc > 2 ? std::atoi(argv[2]) : 0;
    if (n < 1 || threads < 0) {
        return fail("usage: bench_mass [cells per side] [threads]");
    }
    const int side = n + 1;
    const auto id = [side](int i, int j, int k) {
        return ExternalId{i} + (ExternalId{j} * side) + (ExternalId{k} * side * side) + 1;
    };
    MeshBuilder builder;
    for (int k = 0; k < side; ++k) {
        for (int j = 0; j < side; ++j) {
            for (int i = 0; i < side; ++i) {
                if (!builder.addNode(id(i, j, k), Eigen::Vector3d(i, j, k) / n)) {
                    return fail("node");
                }
            }
        }
    }
    ExternalId element = 1;
    for (int k = 0; k < n; ++k) {
        for (int j = 0; j < n; ++j) {
            for (int i = 0; i < n; ++i) {
                const std::array<ExternalId, 8> nodes = {id(i, j, k),
                                                         id(i + 1, j, k),
                                                         id(i + 1, j + 1, k),
                                                         id(i, j + 1, k),
                                                         id(i, j, k + 1),
                                                         id(i + 1, j, k + 1),
                                                         id(i + 1, j + 1, k + 1),
                                                         id(i, j + 1, k + 1)};
                if (!builder.addElement(ElementType::Hex8, element++, nodes)) {
                    return fail("element");
                }
            }
        }
    }
    const auto mesh = builder.build();
    if (!mesh) {
        return fail(mesh.error().message);
    }
    SolidData steel;
    steel.youngsModulus = 210e3;
    steel.poissonsRatio = 0.3;
    steel.density = 7.85e-9;
    const std::vector<SolidData> data(static_cast<std::size_t>(mesh->elementCount()), steel);
    const SolidElement formulation(data);
    std::vector<ElementIndex> elements(data.size());
    std::iota(elements.begin(), elements.end(), ElementIndex{0});
    const std::array<ElementSet, 1> sets = {
        ElementSet{.elements = elements, .formulation = &formulation}};
    DofMap dofs = DofMap::build(*mesh, sets);
    for (NodeIndex node = 0; node < static_cast<NodeIndex>(side * side); ++node) {
        for (const DofType dof : {DofType::U, DofType::V, DofType::W}) {
            if (!dofs.prescribe(node, dof, 0.0)) {
                return fail("support");
            }
        }
    }
    std::printf("%d^3 Hex8, %d dofs (%d free), %s threads, best of %d\n", n, dofs.size(),
                dofs.freeCount(), threads == 0 ? "all" : std::to_string(threads).c_str(), kRuns);

    double stiffness = 0.0;
    double consistent = 0.0;
    double lumped = 0.0;
    if (!measure(
            "K", [&] { return assemble(*mesh, dofs, sets, {}, threads); }, stiffness) ||
        !measure(
            "consistent M",
            [&] { return assembleMass(*mesh, dofs, sets, MassKind::Consistent, threads); },
            consistent) ||
        !measure(
            "lumped M", [&] { return assembleMass(*mesh, dofs, sets, MassKind::Lumped, threads); },
            lumped)) {
        return EXIT_FAILURE;
    }
    const bool pass = consistent <= stiffness && lumped <= stiffness;
    std::printf("NFR-032-03 (M <= K): %s (consistent %.2f K, lumped %.2f K)\n",
                pass ? "PASS" : "FAIL", consistent / stiffness, lumped / stiffness);
    return pass ? EXIT_SUCCESS : EXIT_FAILURE;
}

} // namespace

int main(int argc, char** argv)
{
    try {
        return run(argc, argv);
    } catch (const std::exception& error) {
        return fail(error.what());
    }
}
