// NFR-037-04: a box and a ball filled with about one million Tet4 through
// meshDrawing (the skins, the tetrahedra, the map), with the time and the
// peak memory of the process: at most 90 s per million and 4 GB. Release,
// run by hand: bench_tetra [box|ball] [size].

#include <fem/core/mesh.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/solid.hpp>
#include <fem/mesher/drawing_mesher.hpp>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <string_view>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
// After windows.h.
#include <psapi.h>
#else
#include <sys/resource.h>
#endif

namespace {

// In MB: on Windows, the most memory the process was given (what it keeps in
// RAM may be less).
double peakMemory()
{
#ifdef _WIN32
    PROCESS_MEMORY_COUNTERS counters{};
    if (GetProcessMemoryInfo(GetCurrentProcess(), &counters, sizeof counters) == 0) {
        return 0.0;
    }
    return static_cast<double>(counters.PeakPagefileUsage) / (1024.0 * 1024.0);
#else
    rusage usage{};
    getrusage(RUSAGE_SELF, &usage);
#ifdef __APPLE__
    return static_cast<double>(usage.ru_maxrss) / (1024.0 * 1024.0);
#else
    return static_cast<double>(usage.ru_maxrss) / 1024.0;
#endif
#endif
}

int run(std::string_view shape, double size)
{
    using fem::geom::Vec3;
    auto solid =
        shape == "ball"
            ? fem::geom::makeSphere(fem::geom::WorkPlane{}, Vec3::Zero(), 1.0, 1e-9)
            : fem::geom::makeBox(fem::geom::WorkPlane{}, Vec3::Zero(), Vec3(2.0, 1.0, 1.0), 1e-9);
    if (!solid) {
        std::puts("the solid could not be made");
        return EXIT_FAILURE;
    }
    solid->mesh.kind = fem::geom::SolidMeshKind::Tetrahedra;
    fem::geom::Drawing drawing;
    drawing.apply({.removed = {}, .added = {{.id = fem::geom::EntityId{1}, .shape = *solid}}});
    fem::mesher::DrawingMeshOptions options;
    options.lines.defaults.length = size;
    const double before = peakMemory();
    const auto start = std::chrono::steady_clock::now();
    const auto result = fem::mesher::meshDrawing(drawing, options);
    const double seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    if (!result || result->report.sweeps.tetrahedra.empty()) {
        std::puts("no mesh");
        return EXIT_FAILURE;
    }
    const double millions = result->mesh.elementCount(fem::core::ElementType::Tet4) / 1e6;
    std::printf("%.*s size %.4f: %.3f million Tet4, %.1f s (%.1f s per million, limit 90), "
                "worst quality %.3f, peak %.0f MB (%.0f before, limit 4096)\n",
                static_cast<int>(shape.size()), shape.data(), size, millions, seconds,
                seconds / millions, result->report.sweeps.tetrahedra.front().minQuality,
                peakMemory(), before);
    return seconds <= 90.0 * millions && peakMemory() < 4096.0 ? EXIT_SUCCESS : EXIT_FAILURE;
}

} // namespace

int main(int argc, char** argv)
{
    try {
        const std::string_view shape = argc > 1 ? argv[1] : "box";
        return run(shape, argc > 2 ? std::atof(argv[2]) : 0.022);
    } catch (const std::exception& e) {
        std::printf("failed: %s\n", e.what());
        return EXIT_FAILURE;
    }
}
