#pragma once

// Feature 038: "gpu" among the arguments of a bench: the graphics card for the
// iterative solver. Taken out of the arguments.

#include <fem/core/static_analysis.hpp>
#include <fem/render/gpu_solver.hpp>

#include <algorithm>
#include <memory>
#include <string_view>

namespace fem::perf {

inline void takeGpu(int& argc, char** argv, core::StaticOptions& options)
{
    char** const last = std::remove_if(
        argv + 1, argv + argc, [](const char* arg) { return std::string_view(arg) == "gpu"; });
    if (last != argv + argc) {
        options.accelerator = std::make_shared<render::GpuSolver>();
        argc = static_cast<int>(last - argv);
    }
}

} // namespace fem::perf
