// NFR-035-05: a cylindrical shell roof of about 100 thousand dofs, Quad4 and
// Tri3, linear static with the direct solver: the time, by stage, and the
// peak memory. Limits: 15 s and 4 GB, in Release.
//
// Usage: bench_shell [divisions]

#include <fem/core/mesh_builder.hpp>
#include <fem/core/model.hpp>
#include <fem/core/static_analysis.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <memory>
#include <numbers>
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

// The Scordelis-Lo roof, whole: radius 25, length 50, 80 degrees, held by
// diaphragms at its ends, under its weight.
fem::core::Model roof(int n, bool triangles)
{
    fem::core::MeshBuilder builder;
    const auto id = [n](int i, int j) { return 1 + i + (ExternalId{j} * (n + 1)); };
    std::vector<ExternalId> ends;
    for (int j = 0; j <= n; ++j) {
        for (int i = 0; i <= n; ++i) {
            const double angle = (-40.0 + (80.0 * i / n)) * std::numbers::pi / 180.0;
            (void)builder.addNode(id(i, j), Eigen::Vector3d(25.0 * std::sin(angle), 50.0 * j / n,
                                                            25.0 * std::cos(angle)));
            if (j == 0 || j == n) {
                ends.push_back(id(i, j));
            }
        }
    }
    std::vector<fem::core::ElementHandle> elements;
    ExternalId next = 1;
    const auto add = [&](fem::core::ElementType type, const std::vector<ExternalId>& nodes) {
        if (const auto handle = builder.addElement(type, next++, nodes)) {
            elements.push_back(*handle);
        }
    };
    for (int j = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            const ExternalId a = id(i, j);
            const ExternalId b = id(i + 1, j);
            const ExternalId c = id(i + 1, j + 1);
            const ExternalId d = id(i, j + 1);
            if (triangles) {
                add(fem::core::ElementType::Tri3, {a, b, c});
                add(fem::core::ElementType::Tri3, {a, c, d});
            } else {
                add(fem::core::ElementType::Quad4, {a, b, c, d});
            }
        }
    }
    (void)builder.addGroup("roof", 2, elements);
    auto mesh = builder.build();
    if (!mesh) {
        std::printf("no mesh: %s\n", mesh.error().message.c_str());
        std::exit(1); // NOLINT(concurrency-mt-unsafe)
    }
    fem::core::Model model;
    model.mesh = std::make_shared<const fem::core::Mesh>(*std::move(mesh));
    model.materials.push_back(
        {.name = "concrete", .youngsModulus = 4.32e8, .poissonsRatio = 0.0, .density = 360.0});
    model.shellAssignments.push_back(
        {.elements = fem::core::GroupRef{"roof"}, .material = "concrete", .thickness = 0.25});
    model.gravity = Eigen::Vector3d(0.0, 0.0, -1.0);
    for (const auto dof : {fem::core::DofType::U, fem::core::DofType::W}) {
        model.restraints.push_back({.nodes = fem::core::NodeIds{ends}, .dof = dof, .value = 0.0});
    }
    model.restraints.push_back(
        {.nodes = fem::core::NodeIds{{id(n / 2, 0)}}, .dof = fem::core::DofType::V, .value = 0.0});
    return model;
}

int run(int argc, char** argv)
{
    const int n = argc > 1 ? std::atoi(argv[1]) : 128; // NOLINT(cert-err34-c)
    if (n < 2) {
        std::printf("usage: bench_shell [divisions >= 2]\n");
        return 1;
    }
    bool met = true;
    for (const bool triangles : {false, true}) {
        const fem::core::Model model = roof(n, triangles);
        const auto start = std::chrono::steady_clock::now();
        const auto result = fem::core::runLinearStatic(model);
        const double time =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        if (!result) {
            std::printf("failed: %s\n", result.error().message.c_str());
            return 1;
        }
        double lowest = 0.0;
        for (const Eigen::Vector3d& u : result->displacements) {
            lowest = std::min(lowest, u.z());
        }
        std::printf("%s %d x %d, %lld dofs: %.2f s (assembly %.2f, factorization %.2f, solution "
                    "%.2f, recovery %.2f), peak %.2f GB; w = %.4f (reference -0.3024)\n",
                    triangles ? "Tri3" : "Quad4", n, n, static_cast<long long>(result->solver.dofs),
                    time, result->solver.assembly, result->solver.factorization,
                    result->solver.solution, result->solver.recovery, peakGigabytes(), lowest);
        met = met && time <= 15.0 && peakGigabytes() < 4.0;
    }
    std::printf(met ? "within the limits\n" : "BEYOND THE LIMITS (15 s, 4 GB)\n");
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
