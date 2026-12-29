// NFR-036-05: a block of Hex8 with a shell wall and a grid of columns on it,
// about 100 thousand dofs, joined by a connection of everything; linear static
// with both solvers. Limits, of the solver Auto takes: 150 s and 6 GB, in
// Release.
//
// Usage: bench_mixed [divisions] [thickness of the wall]

#include <fem/core/mesh_builder.hpp>
#include <fem/core/model.hpp>
#include <fem/core/static_analysis.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <memory>
#include <utility>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
//
#include <psapi.h>
#else
#include <sys/resource.h>
#endif

namespace {

using fem::core::ElementHandle;
using fem::core::ElementType;
using fem::core::ExternalId;

double peakGigabytes()
{
#ifdef _WIN32
    PROCESS_MEMORY_COUNTERS counters{};
    GetProcessMemoryInfo(GetCurrentProcess(), &counters, sizeof(counters));
    return static_cast<double>(counters.PeakWorkingSetSize) / 1e9;
#else
    rusage usage{};
    getrusage(RUSAGE_SELF, &usage);
#ifdef __APPLE__
    return static_cast<double>(usage.ru_maxrss) / 1e9;
#else
    return static_cast<double>(usage.ru_maxrss) / 1e6;
#endif
#endif
}

class Builder
{
public:
    ExternalId node(const Eigen::Vector3d& x)
    {
        (void)m_builder.addNode(++m_nodes, x);
        return m_nodes;
    }
    // The elements after the nodes: MeshBuilder wants them so.
    void element(ElementType type, std::vector<ExternalId> nodes)
    {
        m_pending.push_back({.type = type, .nodes = std::move(nodes)});
    }
    fem::core::Mesh build()
    {
        std::vector<ElementHandle> solids;
        std::vector<ElementHandle> shells;
        std::vector<ElementHandle> bars;
        ExternalId next = 0;
        for (const Pending& p : m_pending) {
            if (const auto handle = m_builder.addElement(p.type, ++next, p.nodes)) {
                (p.type == ElementType::Hex8    ? solids
                 : p.type == ElementType::Quad4 ? shells
                                                : bars)
                    .push_back(*handle);
            }
        }
        (void)m_builder.addGroup("block", 3, solids);
        (void)m_builder.addGroup("wall", 2, shells);
        (void)m_builder.addGroup("columns", 1, bars);
        auto mesh = m_builder.build();
        if (!mesh) {
            std::printf("no mesh: %s\n", mesh.error().message.c_str());
            std::exit(1); // NOLINT(concurrency-mt-unsafe)
        }
        return *std::move(mesh);
    }

private:
    struct Pending
    {
        ElementType type;
        std::vector<ExternalId> nodes;
    };
    fem::core::MeshBuilder m_builder;
    std::vector<Pending> m_pending;
    ExternalId m_nodes = 0;
};

// The block 10 x 10 x 2.5 of n x n x n/4 hexahedra; on it a wall 10 x 10 of
// other divisions and 81 columns 5 high.
fem::core::Model model(int n, double thickness)
{
    Builder mesh;
    const int nz = std::max(1, n / 4);
    std::vector<ExternalId> grid;
    std::vector<ExternalId> base;
    for (int k = 0; k <= nz; ++k) {
        for (int j = 0; j <= n; ++j) {
            for (int i = 0; i <= n; ++i) {
                grid.push_back(mesh.node({10.0 * i / n, 10.0 * j / n, 2.5 * k / nz}));
                if (k == 0) {
                    base.push_back(grid.back());
                }
            }
        }
    }
    const auto at = [&](int i, int j, int k) {
        const int index = i + ((n + 1) * (j + ((n + 1) * k)));
        return grid[static_cast<std::size_t>(index)];
    };
    for (int k = 0; k < nz; ++k) {
        for (int j = 0; j < n; ++j) {
            for (int i = 0; i < n; ++i) {
                mesh.element(ElementType::Hex8,
                             {at(i, j, k), at(i + 1, j, k), at(i + 1, j + 1, k), at(i, j + 1, k),
                              at(i, j, k + 1), at(i + 1, j, k + 1), at(i + 1, j + 1, k + 1),
                              at(i, j + 1, k + 1)});
            }
        }
    }
    const int m = n + (n / 2) + 1;
    std::vector<ExternalId> wall;
    for (int j = 0; j <= m; ++j) {
        for (int i = 0; i <= m; ++i) {
            wall.push_back(mesh.node({10.0 * i / m, 4.7, 2.5 + (10.0 * j / m)}));
        }
    }
    const auto w = [&](int i, int j) {
        return wall[static_cast<std::size_t>(i) +
                    (static_cast<std::size_t>(m + 1) * static_cast<std::size_t>(j))];
    };
    for (int j = 0; j < m; ++j) {
        for (int i = 0; i < m; ++i) {
            mesh.element(ElementType::Quad4, {w(i, j), w(i + 1, j), w(i + 1, j + 1), w(i, j + 1)});
        }
    }
    std::vector<ExternalId> tops{w(m / 2, m)};
    for (int j = 0; j < 9; ++j) {
        for (int i = 0; i < 9; ++i) {
            ExternalId last = mesh.node({0.93 + i, 0.51 + (1.1 * j), 2.5});
            for (int k = 1; k <= 5; ++k) {
                const ExternalId next = mesh.node({0.93 + i, 0.51 + (1.1 * j), 2.5 + k});
                mesh.element(ElementType::Line2, {last, next});
                last = next;
            }
            tops.push_back(last);
        }
    }
    fem::core::Model model;
    model.mesh = std::make_shared<const fem::core::Mesh>(mesh.build());
    model.materials.push_back(
        {.name = "concrete", .youngsModulus = 3.0e7, .poissonsRatio = 0.2, .density = 2.5});
    fem::core::Section square{.name = "square", .area = 0.09};
    square.inertiaY = square.inertiaZ = 6.75e-4;
    square.torsionConstant = 1.14e-3;
    model.sections.push_back(square);
    model.solidAssignments.push_back(
        {.elements = fem::core::GroupRef{"block"}, .material = "concrete"});
    model.shellAssignments.push_back(
        {.elements = fem::core::GroupRef{"wall"}, .material = "concrete", .thickness = thickness});
    model.assignments.push_back({.elements = fem::core::GroupRef{"columns"},
                                 .kind = fem::core::ElementKind::Beam3D,
                                 .material = "concrete",
                                 .section = "square"});
    model.solidConnections.push_back({.nodes = {}, .all = true});
    model.gravity = Eigen::Vector3d(0.0, 0.0, -9.81);
    model.nodalForces.push_back(
        {.nodes = fem::core::NodeIds{tops}, .force = Eigen::Vector3d(10.0, 5.0, 0.0)});
    for (const auto dof : {fem::core::DofType::U, fem::core::DofType::V, fem::core::DofType::W}) {
        model.restraints.push_back({.nodes = fem::core::NodeIds{base}, .dof = dof, .value = 0.0});
    }
    return model;
}

int run(int argc, char** argv)
{
    const int n = argc > 1 ? std::atoi(argv[1]) : 44; // NOLINT(cert-err34-c)
    if (n < 4) {
        std::printf("usage: bench_mixed [divisions >= 4] [thickness]\n");
        return 1;
    }
    const fem::core::Model mixed =
        model(n, argc > 2 ? std::atof(argv[2]) : 0.2); // NOLINT(cert-err34-c)
    auto start = std::chrono::steady_clock::now();
    const auto seconds = [&start] {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    };
    const auto joined = fem::core::connectedNodes(mixed);
    std::printf("%d x %d: %zu nodes joined, found and checked in %.2f s\n", n, n, joined.size(),
                seconds());
    bool met = !joined.empty();
    for (const auto kind : {fem::core::SolverKind::Auto, fem::core::SolverKind::Direct,
                            fem::core::SolverKind::Iterative}) {
        start = std::chrono::steady_clock::now();
        const auto result = fem::core::runLinearStatic(mixed, {.solver = kind});
        const double time = seconds();
        const char* name = kind == fem::core::SolverKind::Auto     ? "auto"
                           : kind == fem::core::SolverKind::Direct ? "direct"
                                                                   : "iterative";
        if (!result) {
            std::printf("%s failed after %.2f s: %s\n", name, time, result.error().message.c_str());
            met = met && kind == fem::core::SolverKind::Iterative;
            continue;
        }
        double largest = 0.0;
        for (const Eigen::Vector3d& u : result->displacements) {
            largest = std::max(largest, u.norm());
        }
        const auto& r = result->solver;
        std::printf("%s (%s), %lld dofs: %.2f s (assembly %.2f, factorization %.2f, solution "
                    "%.2f, recovery %.2f), %d iterations, peak %.2f GB; |u| = %.6g\n",
                    name, r.iterative ? "iterative" : "direct", static_cast<long long>(r.dofs),
                    time, r.assembly, r.factorization, r.solution, r.recovery, r.iterations,
                    peakGigabytes(), largest);
        if (kind == fem::core::SolverKind::Auto) {
            met = met && time <= 150.0 && peakGigabytes() < 6.0;
        }
    }
    std::printf(met ? "within the limits\n" : "BEYOND THE LIMITS (150 s, 6 GB)\n");
    return met ? 0 : 1;
}

} // namespace

int main(int argc, char** argv)
{
    try {
        return run(argc, argv);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return EXIT_FAILURE;
    }
}
