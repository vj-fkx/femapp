// Feature 019b, T32 (NFR-019b-03, 04): the solids in a large drawing. Not
// part of ctest: run it on a Release build.
//
// Usage: bench_solids [solids]   (default 1000)
// Measured, the best of three:
//   - SUBTRACT of 100 cylinders from a block (NFR-019b-03: at most 2 s);
//   - FILLETEDGE of the 12 edges of a block (NFR-019b-03: at most 0.5 s);
//   - saving and opening a project of `solids` cylinders with a hole, in
//     both formats (NFR-019b-03: opening at most 2 s);
//   - the screen geometry of those solids: the shaded faces and the edges
//     with the default 4 isolines (NFR-019b-04: at most 1 s);
// and the memory each solid takes once its caches are filled.

// GCC 13 at -O2 warns that the members of the inactive alternatives of an
// entity's shape "may be used uninitialized" when the entities of the edit
// are moved: a false positive of its variant analysis.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif

#include "drawing_detail.hpp"

#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/io/project.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <functional>
#include <limits>
#include <span>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
// windows.h first.
#include <psapi.h>
#elif defined(__linux__)
#include <unistd.h>

#include <fstream>
#endif

namespace {

using Clock = std::chrono::steady_clock;
using fem::geom::Vec3;
namespace geom = fem::geom;
namespace io = fem::io;

double millisSince(Clock::time_point start)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

// The best of three runs of `once`, which gives the time it measured.
double bestOfThree(const std::function<double()>& once)
{
    double best = std::numeric_limits<double>::infinity();
    for (int i = 0; i < 3; ++i) {
        best = std::min(best, once());
    }
    return best;
}

// The memory the process holds now, in MB (0 where it is not known).
double residentMegabytes()
{
#if defined(_WIN32)
    PROCESS_MEMORY_COUNTERS counters{};
    if (GetProcessMemoryInfo(GetCurrentProcess(), &counters, sizeof(counters)) == 0) {
        return 0.0;
    }
    return static_cast<double>(counters.WorkingSetSize) / 1e6;
#elif defined(__linux__)
    std::ifstream statm("/proc/self/statm");
    long pages = 0;
    long resident = 0;
    statm >> pages >> resident;
    return static_cast<double>(resident) * static_cast<double>(sysconf(_SC_PAGESIZE)) / 1e6;
#else
    return 0.0;
#endif
}

template <class T>
T valueOf(geom::SolidResult<T> result, const char* what)
{
    if (!result) {
        throw std::runtime_error(std::string("could not make ") + what);
    }
    return std::move(*result);
}

constexpr double kTol = 1e-9;

geom::SolidEntity block(const Vec3& corner, const Vec3& size)
{
    return valueOf(geom::makeBox(geom::WorkPlane{}, corner, size, kTol), "a block");
}

geom::SolidEntity cylinder(const Vec3& base, double height, double radius)
{
    return valueOf(geom::makeCylinder(base, base + Vec3(0, 0, height), radius, Vec3::UnitX(), kTol),
                   "a cylinder");
}

// A cylinder of radius 1 and height 2 at `base`, with a hole of radius 0.5
// along its axis.
geom::SolidEntity cylinderWithHole(const Vec3& base)
{
    const std::array outer{cylinder(base, 2.0, 1.0)};
    const std::array hole{cylinder(base - Vec3(0, 0, 0.5), 3.0, 0.5)};
    auto parts = valueOf(geom::solidBoolean(geom::RegionBoolean::Subtract, outer, hole, kTol),
                         "a cylinder with a hole");
    if (parts.size() != 1) {
        throw std::runtime_error("the cylinder with a hole is not one solid");
    }
    return std::move(parts.front());
}

// The base of the `index`-th solid, on a grid of 40 a row, 3 apart.
Vec3 gridBase(int index)
{
    constexpr int kPerRow = 40;
    const int row = index / kPerRow; // whole rows
    return {3.0 * (index % kPerRow), 3.0 * row, 0.0};
}

int run(int argc, char** argv)
{
    const std::span<char* const> args(argv, static_cast<std::size_t>(argc));
    const int count = args.size() > 1 ? std::stoi(args[1]) : 1000;

    // NFR-019b-03: SUBTRACT of 100 cylinders (10 by 10) from a block.
    const geom::SolidEntity plate = block(Vec3(0, 0, 0), Vec3(50, 50, 5));
    std::vector<geom::SolidEntity> holes;
    holes.reserve(100);
    for (int i = 0; i < 100; ++i) {
        const int row = i / 10; // whole rows
        holes.push_back(cylinder(Vec3(2.5 + 5.0 * (i % 10), 2.5 + 5.0 * row, -1), 7.0, 1.0));
    }
    int plateFaces = 0;
    const double subtract = bestOfThree([&] {
        const auto start = Clock::now();
        const std::array first{plate};
        auto result = geom::solidBoolean(geom::RegionBoolean::Subtract, first, holes, kTol);
        const double time = millisSince(start);
        if (!result || result->size() != 1) {
            throw std::runtime_error("the SUBTRACT failed");
        }
        plateFaces = geom::solidSummary(result->front()).faces;
        return time;
    });
    std::printf("SUBTRACT of 100 cylinders from a block: %.1f ms (%d faces; NFR: 2000 ms)\n",
                subtract, plateFaces);

    // NFR-019b-03: FILLETEDGE of the 12 edges of a block.
    const geom::SolidEntity cube = block(Vec3(0, 0, 0), Vec3(4, 3, 2));
    std::vector<int> edges(geom::solidEdges(cube).size());
    for (std::size_t k = 0; k < edges.size(); ++k) {
        edges[k] = static_cast<int>(k);
    }
    const double fillet = bestOfThree([&] {
        const auto start = Clock::now();
        auto result = geom::filletEdges(cube, edges, 0.25);
        const double time = millisSince(start);
        if (!result) {
            throw std::runtime_error("the FILLETEDGE failed");
        }
        return time;
    });
    std::printf("FILLETEDGE of the %zu edges of a block: %.1f ms (NFR: 500 ms)\n", edges.size(),
                fillet);

    // The cylinders with a hole: the first made, the others copies moved
    // (as COPY or ARRAY would make them), each with its own geometry.
    const double before = residentMegabytes();
    const auto made = Clock::now();
    const geom::SolidEntity first = cylinderWithHole(Vec3::Zero());
    io::Project project;
    geom::DrawingEdit edit;
    for (int i = 0; i < count; ++i) {
        Eigen::Affine3d move = Eigen::Affine3d::Identity();
        move.translate(gridBase(i));
        edit.added.push_back(
            {.id = project.drawing.nextId(), .shape = geom::transformed(first, move)});
    }
    project.drawing.apply(edit);
    const double making = millisSince(made);
    std::printf("%d cylinders with a hole made: %.1f ms\n", count, making);

    // NFR-019b-04: their screen geometry, the faces and the edges with the
    // isolines; the first run fills the caches, the best of three is the
    // rebuild of a frame.
    // The chords of the curves as the viewport draws them with all the
    // solids in view: at its coarsest level, kRelativeSag of the diagonal
    // of each solid's box.
    const auto sagOf = [](const geom::Entity& entity) {
        const geom::Box box = fem::render::detail::edgesBox(entity).value_or(geom::Box{});
        return fem::render::detail::kRelativeSag * (box.max - box.min).norm();
    };
    std::size_t triangles = 0;
    std::size_t segments = 0;
    double facesTime = 0.0;
    const auto geometry = [&] {
        const auto start = Clock::now();
        fem::render::detail::FaceBatch faces;
        for (const geom::Entity& entity : project.drawing.entities()) {
            faces.add(entity, Vec3::Zero(), 0xff808080U, geom::VisualStyle::ShadedWithEdges);
        }
        facesTime = millisSince(start);
        segments = 0;
        for (const geom::Entity& entity : project.drawing.entities()) {
            segments += fem::render::detail::drawnSegments(entity, sagOf(entity), 4).size();
        }
        triangles = faces.indices.size() / 3;
        return millisSince(start);
    };
    const double firstGeometry = geometry();
    std::printf("  the first time: faces (the meshes made) %.1f ms, edges and isolines %.1f ms\n",
                facesTime, firstGeometry - facesTime);
    const double after = residentMegabytes();
    const double rebuild = bestOfThree(geometry);
    std::printf("screen geometry of %d solids: first %.1f ms, again %.1f ms (%zu triangles, %zu "
                "segments; NFR: 1000 ms)\n",
                count, firstGeometry, rebuild, triangles, segments);
    // The parts of a rebuild: the faces, the edges, the isolines.
    const auto part = [&](int which) {
        return bestOfThree([&] {
            const auto start = Clock::now();
            fem::render::detail::FaceBatch faces;
            for (const geom::Entity& entity : project.drawing.entities()) {
                if (which == 0) {
                    faces.add(entity, Vec3::Zero(), 0xff808080U,
                              geom::VisualStyle::ShadedWithEdges);
                } else {
                    static_cast<void>(fem::render::detail::drawnSegments(entity, sagOf(entity),
                                                                         which == 1 ? 0 : 4));
                }
            }
            return millisSince(start);
        });
    };
    std::printf("  of which: faces %.1f ms, edges %.1f ms, edges and isolines %.1f ms\n", part(0),
                part(1), part(2));
    if (after > 0.0) {
        std::printf("memory per solid, with its caches: %.1f kB\n",
                    (after - before) * 1e3 / static_cast<double>(count));
    }

    // The meshes of fresh copies made on all the cores, one solid at a
    // time per thread: what a parallel first build would take.
    {
        std::vector<geom::SolidEntity> fresh;
        fresh.reserve(static_cast<std::size_t>(count));
        for (int i = 0; i < count; ++i) {
            Eigen::Affine3d move = Eigen::Affine3d::Identity();
            move.translate(gridBase(i) + Vec3(0, 0, 10));
            fresh.push_back(geom::transformed(first, move));
        }
        const unsigned threads = std::max(1U, std::thread::hardware_concurrency());
        std::atomic<std::size_t> next{0};
        const auto start = Clock::now();
        std::vector<std::thread> pool;
        pool.reserve(threads);
        for (unsigned t = 0; t < threads; ++t) {
            pool.emplace_back([&] {
                for (std::size_t k = next++; k < fresh.size(); k = next++) {
                    static_cast<void>(geom::solidMesh(fresh[k]));
                }
            });
        }
        for (std::thread& thread : pool) {
            thread.join();
        }
        std::printf("  the meshes of %d fresh solids on %u threads: %.1f ms\n", count, threads,
                    millisSince(start));
    }

    // NFR-019b-03: saving and opening the project, in both formats.
    for (const io::ProjectFormat format : {io::ProjectFormat::Binary, io::ProjectFormat::Text}) {
        const char* name = format == io::ProjectFormat::Binary ? "binary" : "text";
        std::string file;
        const double save = bestOfThree([&] {
            const auto start = Clock::now();
            file = io::writeProject(project, "0.5.0", format);
            return millisSince(start);
        });
        const double open = bestOfThree([&] {
            const auto start = Clock::now();
            const auto read = io::readProject(file);
            const double time = millisSince(start);
            if (!read || read->drawing.size() != project.drawing.size()) {
                throw std::runtime_error("the project did not open");
            }
            return time;
        });
        std::printf("%s project of %d solids (%.1f MB): saved %.1f ms, opened %.1f ms (NFR: "
                    "2000 ms)\n",
                    name, count, static_cast<double>(file.size()) / 1e6, save, open);
    }
    return 0;
}

} // namespace

int main(int argc, char** argv)
{
    try {
        return run(argc, argv);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "bench_solids: %s\n", error.what());
        return EXIT_FAILURE;
    }
}
