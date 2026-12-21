// Measures the 3D elasticity analysis (NFR-025-01). Not part of ctest: run it
// on a Release build.
//
// Usage: bench_elasticity_3d [cells per side (default 68: ~1 million dofs)]
//                            [auto | direct | iterative | both (default auto)]
//   - a cube of Hex8 (incompatible modes), held on its bottom face and loaded
//     by a pressure on its top face; runLinearStatic with all threads and the
//     solver asked for (both: the direct and then the iterative solver, to
//     find where the iterative one becomes faster, kIterativeThreshold);
//   - the time of each stage from the solver report, and the peak memory of
//     the process (Windows).

#include <fem/core/mesh_builder.hpp>
#include <fem/core/model.hpp>
#include <fem/core/solid_fields.hpp>
#include <fem/core/static_analysis.hpp>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <memory>
#include <string>
#include <vector>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
// windows.h must come before psapi.h.
#include <psapi.h>
#endif

namespace {

using Clock = std::chrono::steady_clock;

double secondsSince(Clock::time_point start)
{
    return std::chrono::duration<double>(Clock::now() - start).count();
}

int fail(const std::string& message)
{
    std::fprintf(stderr, "%s\n", message.c_str());
    return EXIT_FAILURE;
}

double peakMemoryGb()
{
#ifdef _WIN32
    PROCESS_MEMORY_COUNTERS counters{};
    if (GetProcessMemoryInfo(GetCurrentProcess(), &counters, sizeof(counters)) != 0) {
        return static_cast<double>(counters.PeakWorkingSetSize) / (1024.0 * 1024.0 * 1024.0);
    }
#endif
    return -1.0;
}

void printReport(const char* name, const fem::core::StaticResult::SolverReport& report,
                 double total)
{
    std::printf("%s: %s, %lld dofs, %d iterations, residual %.2e\n", name,
                report.iterative ? "iterative" : "direct", static_cast<long long>(report.dofs),
                report.iterations, report.residual);
    std::printf("  assembly %.2f s, factorization %.2f s, solution %.2f s, recovery %.2f s, "
                "total %.2f s\n",
                report.assembly, report.factorization, report.solution, report.recovery, total);
}

int run(int argc, char** argv)
{
    using namespace fem::core;
    const int n = argc > 1 ? std::atoi(argv[1]) : 68;
    if (n < 1) {
        return fail("cells per side must be positive");
    }
    const char* mode = argc > 2 ? argv[2] : "auto";
    const auto start = Clock::now();
    MeshBuilder builder;
    const auto nodeId = [n](int i, int j, int k) {
        return ExternalId{i} + (ExternalId{j} * (n + 1)) + (ExternalId{k} * (n + 1) * (n + 1)) + 1;
    };
    for (int k = 0; k <= n; ++k) {
        for (int j = 0; j <= n; ++j) {
            for (int i = 0; i <= n; ++i) {
                if (!builder.addNode(nodeId(i, j, k),
                                     Eigen::Vector3d(1.0 * i / n, 1.0 * j / n, 1.0 * k / n))) {
                    return fail("node");
                }
            }
        }
    }
    const auto cells = static_cast<std::size_t>(n) * static_cast<std::size_t>(n);
    std::vector<ElementHandle> body;
    body.reserve(cells * static_cast<std::size_t>(n));
    std::vector<ElementFace> top;
    top.reserve(cells);
    ExternalId id = 1;
    for (int k = 0; k < n; ++k) {
        for (int j = 0; j < n; ++j) {
            for (int i = 0; i < n; ++i) {
                const std::vector<ExternalId> nodes = {nodeId(i, j, k),
                                                       nodeId(i + 1, j, k),
                                                       nodeId(i + 1, j + 1, k),
                                                       nodeId(i, j + 1, k),
                                                       nodeId(i, j, k + 1),
                                                       nodeId(i + 1, j, k + 1),
                                                       nodeId(i + 1, j + 1, k + 1),
                                                       nodeId(i, j + 1, k + 1)};
                auto handle = builder.addElement(ElementType::Hex8, id, nodes);
                if (!handle) {
                    return fail(handle.error().message);
                }
                body.push_back(*handle);
                if (k == n - 1) {
                    top.push_back({.element = id, .face = 1});
                }
                ++id;
            }
        }
    }
    if (!builder.addGroup("body", 3, body)) {
        return fail("group");
    }
    auto mesh = builder.build();
    if (!mesh) {
        return fail(mesh.error().message);
    }
    Model model;
    model.mesh = std::make_shared<const Mesh>(std::move(*mesh));
    model.materials.push_back({.name = "Steel",
                               .youngsModulus = 210e3,
                               .poissonsRatio = 0.3,
                               .density = {},
                               .thermalExpansion = {},
                               .conductivity = {},
                               .specificHeat = {}});
    model.solidAssignments.push_back({.elements = GroupRef{"body"},
                                      .material = "Steel",
                                      .hex = HexFormulation::IncompatibleModes});
    std::vector<ExternalId> bottom;
    bottom.reserve(static_cast<std::size_t>(n + 1) * static_cast<std::size_t>(n + 1));
    for (int j = 0; j <= n; ++j) {
        for (int i = 0; i <= n; ++i) {
            bottom.push_back(nodeId(i, j, 0));
        }
    }
    for (const DofType dof : {DofType::U, DofType::V, DofType::W}) {
        model.restraints.push_back({.nodes = NodeIds{bottom}, .dof = dof, .value = 0.0});
    }
    FaceLoad load;
    load.faces = std::move(top);
    load.kind = FaceLoad::Kind::Pressure;
    load.value = Eigen::Vector3d(10.0, 0.0, 0.0);
    model.faceLoads.push_back(std::move(load));
    std::printf("model: %d^3 Hex8 (%zu elements), built in %.2f s\n", n, body.size(),
                secondsSince(start));

    const auto analyse = [&](const char* name, SolverKind kind) -> int {
        StaticOptions options;
        options.solver = kind;
        const auto analysis = Clock::now();
        auto result = runLinearStatic(model, options);
        const double total = secondsSince(analysis);
        if (!result) {
            return fail(result.error().message);
        }
        printReport(name, result->solver, total);
        const auto fields = Clock::now();
        const SolidCorners corners = solidCorners(*result);
        const SolidField field =
            solidField(*result, corners, ResultQuantity::VonMises, Averaging::Nodal);
        std::printf("  von Mises (nodal) %.2f s, range %.4g to %.4g\n", secondsSince(fields),
                    field.min.value, field.max.value);
        return EXIT_SUCCESS;
    };
    int status = EXIT_SUCCESS;
    if (std::strcmp(mode, "both") == 0) {
        status = analyse("direct", SolverKind::Direct);
        if (status == EXIT_SUCCESS) {
            status = analyse("iterative", SolverKind::Iterative);
        }
    } else if (std::strcmp(mode, "direct") == 0) {
        status = analyse("direct", SolverKind::Direct);
    } else if (std::strcmp(mode, "iterative") == 0) {
        status = analyse("iterative", SolverKind::Iterative);
    } else {
        status = analyse("auto", SolverKind::Auto);
    }
    std::printf("peak memory: %.2f GB\n", peakMemoryGb());
    return status;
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
