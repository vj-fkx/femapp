// Measures the modal analysis (NFR-033-03). Not part of ctest: run it on a
// Release build.
//
// Usage: bench_modal [frame | hex [cells per side (default 32)]]
//                    [--count n] [--free] [--direct | --iterative]
//                    [--threads n] [--lumped]
//   Without arguments: the frame (100 columns, 17 storeys: about 10 000
//   free dofs) and the Hex8 cube of 32^3 cells (about 100 000), 10 modes
//   each, against the limits of 5 s and 5 min.
//   hex 68: about 1 million dofs, whose peak memory must be below 8 GB (the
//   time is only recorded).
//   --free: without the supports.
//   Prints the time, the solver, the solutions and the iterations of the
//   conjugate gradients, the frequencies and the peak memory of the process
//   (Windows).

#include "frame_building.hpp"
#include "gpu_option.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/modal_analysis.hpp>
#include <fem/core/model.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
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

using fem::core::ExternalId;
using fem::perf::Clock;
using fem::perf::secondsSince;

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

// A steel cube of side 1 m of n^3 Hex8 with incompatible modes, held on its
// bottom face.
fem::core::Model cube(int n)
{
    using namespace fem::core;
    const int side = n + 1;
    const auto id = [side](int i, int j, int k) {
        return 1 + i + (ExternalId{side} * (j + (ExternalId{side} * k)));
    };
    MeshBuilder builder;
    NodeIds bottom;
    for (int k = 0; k < side; ++k) {
        for (int j = 0; j < side; ++j) {
            for (int i = 0; i < side; ++i) {
                (void)builder.addNode(id(i, j, k), Eigen::Vector3d(i, j, k) / n);
                if (k == 0) {
                    bottom.ids.push_back(id(i, j, k));
                }
            }
        }
    }
    std::vector<ElementHandle> body;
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
                auto handle = builder.addElement(ElementType::Hex8, element++, nodes);
                if (!handle) {
                    throw std::runtime_error(handle.error().message);
                }
                body.push_back(*handle);
            }
        }
    }
    if (!builder.addGroup("body", 3, body)) {
        throw std::runtime_error("group");
    }
    auto mesh = builder.build();
    if (!mesh) {
        throw std::runtime_error(mesh.error().message);
    }
    Model model;
    model.mesh = std::make_shared<const Mesh>(std::move(*mesh));
    model.materials.push_back({.name = "Steel",
                               .youngsModulus = 2.1e11,
                               .poissonsRatio = 0.3,
                               .density = 7850.0,
                               .thermalExpansion = {},
                               .conductivity = {},
                               .specificHeat = {}});
    model.solidAssignments.push_back({.elements = GroupRef{"body"}, .material = "Steel"});
    for (const DofType dof : {DofType::U, DofType::V, DofType::W}) {
        model.restraints.push_back({.nodes = bottom, .dof = dof, .value = 0.0});
    }
    return model;
}

struct Settings
{
    fem::core::ModalOptions options;
    bool free = false;
};

bool measure(const std::string& name, fem::core::Model model, const Settings& settings,
             double seconds, double memory)
{
    if (settings.free) {
        model.restraints.clear();
    }
    fem::core::ModalOptions options = settings.options;
    std::atomic<int> steps{0};
    const auto start = Clock::now();
    options.base.control.progress = [&steps, start](const fem::core::RunProgress& p) {
        if (p.stage == fem::core::RunStage::Solution && p.iteration > steps) {
            // To stderr, to estimate the time of a long run.
            std::fprintf(stderr, "\r  step %d at %.0f s, %.0f%%   ", p.iteration,
                         secondsSince(start), 100.0 * p.fraction);
            steps = p.iteration;
        }
    };
    const auto result = runModal(model, options);
    const double time = secondsSince(start);
    std::fprintf(stderr, "\n");
    if (!result) {
        std::printf("%s: %s\nFAIL\n", name.c_str(), result.error().message.c_str());
        return false;
    }
    const double peak = peakMemoryGb();
    std::printf("%s: %d nodes, %zu modes (%d rigid) in %.2f s, %d steps, peak memory %.2f GB\n",
                name.c_str(), model.mesh->nodeCount(), result->modes.size(), result->rigidModes,
                time, steps.load(), peak);
    std::printf("  Hz:");
    for (const auto& mode : result->modes) {
        std::printf(" %.6g", mode.frequency);
    }
    std::printf("\n");
    if (!result->note.empty()) {
        std::printf("  note: %s\n", result->note.c_str());
    }
    const bool pass = (seconds <= 0.0 || time <= seconds) && (memory <= 0.0 || peak < memory);
    std::printf("  %s", pass ? "PASS" : "FAIL");
    if (seconds > 0.0) {
        std::printf(" (limit %.0f s)", seconds);
    }
    if (memory > 0.0) {
        std::printf(" (limit %.0f GB)", memory);
    }
    std::printf("\n");
    std::fflush(stdout);
    return pass;
}

int run(int argc, char** argv)
{
    using namespace fem::core;
    Settings settings;
    std::string what;
    int cells = 32;
    fem::perf::takeGpu(argc, argv, settings.options.base);
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const bool more = i + 1 < argc;
        if (arg == "--count" && more) {
            settings.options.count = std::atoi(argv[++i]);
        } else if (arg == "--threads" && more) {
            settings.options.base.threads = std::atoi(argv[++i]);
        } else if (arg == "--free") {
            settings.free = true;
        } else if (arg == "--direct") {
            settings.options.base.solver = SolverKind::Direct;
        } else if (arg == "--iterative") {
            settings.options.base.solver = SolverKind::Iterative;
        } else if (arg == "--lumped") {
            settings.options.mass = MassKind::Lumped;
        } else if (what.empty() && (arg == "frame" || arg == "hex")) {
            what = arg;
        } else if (what == "hex" && std::atoi(argv[i]) > 0) {
            cells = std::atoi(argv[i]);
        } else {
            std::fprintf(stderr, "unknown argument %s\n", argv[i]);
            return EXIT_FAILURE;
        }
    }
    bool pass = true;
    if (what != "hex") {
        pass = measure("frame", fem::perf::building(9, 17, false), settings, 5.0, 0.0) && pass;
    }
    if (what != "frame") {
        const bool large = cells > 40;
        pass = measure("hex " + std::to_string(cells) + "^3", cube(cells), settings,
                       large ? 0.0 : 300.0, large ? 8.0 : 0.0) &&
               pass;
    }
    return pass ? EXIT_SUCCESS : EXIT_FAILURE;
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
