// Measures the transient analysis (NFR-034-03). Not part of ctest: run it on
// a Release build.
//
// Usage: bench_transient [frame | hex [cells per side (default 32)]]
//                        [--steps n] [--every n] [--modal modes]
//                        [--direct | --iterative] [--threads n]
//   Without arguments: the frame (100 columns, 17 storeys: about 10 000 free
//   dofs), 1000 steps keeping one instant in 10, against 15 s; and the Hex8
//   cube of 32^3 cells (about 100 000), 100 steps keeping one in 25, against
//   5 min and 8 GB.
//   Prints the time, that of the stages, the memory of the instants and the
//   peak memory of the process (Windows).

#include "frame_building.hpp"
#include "gpu_option.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/model.hpp>
#include <fem/core/transient_analysis.hpp>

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
    fem::core::TransientOptions options;
    int steps = 0; // 0: those of the requirement
    int every = 0;
};

// The loads of the model come up in a tenth of the time, with a shaken base.
bool measure(const std::string& name, const fem::core::Model& model, Settings settings, int steps,
             int every, double seconds)
{
    using namespace fem::core;
    TransientOptions& options = settings.options;
    steps = settings.steps > 0 ? settings.steps : steps;
    options.outputEvery = settings.every > 0 ? settings.every : every;
    options.duration = options.step * steps;
    options.damping = {.alpha = 0.3, .beta = 1e-4};
    if (options.method == TimeIntegration::Modal) {
        options.damping = {.ratio = 0.02};
    }
    options.ground =
        GroundMotion{.acceleration = Eigen::Vector3d(2.0, 1.0, 0.0),
                     .function = {.kind = TimeFunction::Kind::Harmonic, .frequency = 1.5}};
    const std::vector<LoadPart> parts = {
        {.loads = model,
         .function = {.kind = TimeFunction::Kind::Ramp, .duration = options.duration / 10.0}}};
    const auto start = Clock::now();
    std::atomic<int> tenth{-1};
    options.base.control.progress = [&tenth, start](const RunProgress& p) {
        const int now = static_cast<int>(10.0 * p.fraction);
        if (p.stage == RunStage::Solution && now > tenth) {
            // To stderr, to estimate the time of a long run.
            std::fprintf(stderr, "\r  step %d at %.0f s   ", p.iteration, secondsSince(start));
            tenth = now;
        }
    };
    const auto result = runTransient(model, parts, options);
    const double time = secondsSince(start);
    std::fprintf(stderr, "\n");
    if (!result) {
        std::printf("%s: %s\nFAIL\n", name.c_str(), result.error().message.c_str());
        return false;
    }
    const double peak = peakMemoryGb();
    const auto& last = result->frames.back().state.solver;
    double recovery = 0.0;
    for (const auto& frame : result->frames) {
        recovery += frame.state.solver.recovery;
    }
    std::printf("%s: %lld dofs, %lld steps, %zu instants in %.2f s, peak memory %.2f GB\n",
                name.c_str(), static_cast<long long>(last.dofs),
                static_cast<long long>(result->steps), result->frames.size(), time, peak);
    std::printf("  assembly %.2f s, factorization and modes %.2f s, steps %.2f s (with the "
                "instants, %.2f s), %s, %d iterations in the last step\n",
                last.assembly, last.factorization, last.solution, recovery,
                last.iterative ? "iterative" : "direct", last.iterations);
    std::printf("  largest displacement %.6g at node %d, %.4g s\n", result->peak.value,
                result->peak.node, result->peak.time);
    if (!result->note.empty()) {
        std::printf("  note: %s\n", result->note.c_str());
    }
    const bool limited = settings.steps == 0;
    const bool pass = !limited || (time <= seconds && peak < 8.0);
    std::printf("  %s", pass ? "PASS" : "FAIL");
    if (limited) {
        std::printf(" (limits %.0f s, 8 GB)", seconds);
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
        if (arg == "--steps" && more) {
            settings.steps = std::atoi(argv[++i]);
        } else if (arg == "--every" && more) {
            settings.every = std::atoi(argv[++i]);
        } else if (arg == "--modal" && more) {
            settings.options.method = TimeIntegration::Modal;
            settings.options.modes = std::atoi(argv[++i]);
        } else if (arg == "--threads" && more) {
            settings.options.base.threads = std::atoi(argv[++i]);
        } else if (arg == "--direct") {
            settings.options.base.solver = SolverKind::Direct;
        } else if (arg == "--iterative") {
            settings.options.base.solver = SolverKind::Iterative;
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
        settings.options.step = 0.01;
        pass =
            measure("frame", fem::perf::building(9, 17, false), settings, 1000, 10, 15.0) && pass;
    }
    if (what != "frame") {
        settings.options.step = 1e-4;
        Model model = cube(cells);
        model.gravity = Eigen::Vector3d(0.0, 0.0, -9.81);
        pass =
            measure("hex " + std::to_string(cells) + "^3", model, settings, 100, 25, 300.0) && pass;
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
