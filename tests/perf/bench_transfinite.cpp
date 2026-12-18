// Feature 021, T07 (NFR-021-01): the structured mesh of the regions. Not
// part of ctest: run it on a Release build.
//
// Usage: bench_transfinite
// Measured, the best of three, by meshDrawing (the planning, the grids, the
// merge and the map):
//   - one square region of 1000 x 1000 elements;
//   - 1000 square regions of 32 x 32 elements, in a 40 x 25 tiling, each
//     side shared with its neighbours.
// NFR-021-01: at most 2 s for each, a million Quad4.

#include <fem/core/mesh.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/mesher/drawing_mesher.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <functional>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
namespace geom = fem::geom;
using geom::Vec3;

double millisSince(Clock::time_point start)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

double bestOfThree(const std::function<double()>& once)
{
    double best = std::numeric_limits<double>::infinity();
    for (int run = 0; run < 3; ++run) {
        best = std::min(best, once());
    }
    return best;
}

geom::RegionEdge side(const Vec3& a, const Vec3& b)
{
    return geom::RegionEdge{.shape = geom::LineEntity{.start = a, .end = b}, .reversed = false};
}

// The square [x, x + size] x [y, y + size].
geom::Entity square(geom::EntityId id, double x, double y, double size)
{
    const Vec3 a(x, y, 0);
    const Vec3 b(x + size, y, 0);
    const Vec3 c(x + size, y + size, 0);
    const Vec3 d(x, y + size, 0);
    return {.id = id,
            .shape = geom::RegionEntity{.normal = Vec3::UnitZ(),
                                        .loops = {{side(a, b), side(b, c), side(c, d), side(d, a)}},
                                        // 022: the grid of 021 (the default is free).
                                        .mesh = {.method = geom::RegionMethod::Structured}}};
}

// meshDrawing of `drawing` with elements of length 1: the time and the
// number of elements.
double meshOnce(const geom::Drawing& drawing, int& elements)
{
    fem::mesher::DrawingMeshOptions options;
    options.lines.defaults.length = 1.0;
    const auto start = Clock::now();
    const auto meshed = fem::mesher::meshDrawing(drawing, options);
    const double ms = millisSince(start);
    if (!meshed) {
        throw std::runtime_error("meshDrawing failed");
    }
    elements = meshed->mesh.elementCount();
    return ms;
}

} // namespace

int main()
{
    try {
        int elements = 0;
        {
            geom::Drawing drawing;
            geom::DrawingEdit edit;
            edit.added.push_back(square(drawing.nextId(), 0, 0, 1000));
            drawing.apply(edit);
            const double ms = bestOfThree([&] { return meshOnce(drawing, elements); });
            std::printf("1 region of 1000 x 1000: %d elements, %.0f ms (limit 2000)\n", elements,
                        ms);
        }
        {
            geom::Drawing drawing;
            geom::DrawingEdit edit;
            for (int j = 0; j < 25; ++j) {
                for (int i = 0; i < 40; ++i) {
                    edit.added.push_back(
                        square(geom::EntityId{static_cast<std::uint64_t>(drawing.nextId()) +
                                              static_cast<std::uint64_t>(j * 40 + i)},
                               32.0 * i, 32.0 * j, 32.0));
                }
            }
            drawing.apply(edit);
            const double ms = bestOfThree([&] { return meshOnce(drawing, elements); });
            std::printf(
                "1000 regions of 32 x 32, shared sides: %d elements, %.0f ms (limit 2000)\n",
                elements, ms);
        }
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "bench_transfinite: %s\n", error.what());
        return 1;
    }
}
