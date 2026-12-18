// Feature 022, T09 (NFR-022-01): the free (Delaunay) mesh of the regions.
// Not part of ctest: run it on a Release build.
//
// Usage: bench_delaunay
// Measured, the best of three, by meshDrawing:
//   - one square region of about 1 million Tri3 (limit 5 s);
//   - the same, all Quad4, about 1 million (limit 6 s);
//   - 1000 square regions in a 40 x 25 tiling, sharing their sides, about
//     1 million Tri3 in all (limit 4 s).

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

geom::Entity square(geom::EntityId id, double x, double y, double size, geom::RegionElement element)
{
    const Vec3 a(x, y, 0);
    const Vec3 b(x + size, y, 0);
    const Vec3 c(x + size, y + size, 0);
    const Vec3 d(x, y + size, 0);
    geom::RegionEntity region{.normal = Vec3::UnitZ(),
                              .loops = {{side(a, b), side(b, c), side(c, d), side(d, a)}}};
    region.mesh.element = element;
    return {.id = id, .shape = std::move(region)};
}

double meshOnce(const geom::Drawing& drawing, double size, int& elements)
{
    fem::mesher::DrawingMeshOptions options;
    options.lines.defaults.length = size;
    const auto start = Clock::now();
    const auto meshed = fem::mesher::meshDrawing(drawing, options);
    const double ms = millisSince(start);
    if (!meshed) {
        throw std::runtime_error("meshDrawing failed");
    }
    elements = meshed->mesh.elementCount();
    return ms;
}

void one(double length, geom::RegionElement element, const char* what, double limit)
{
    geom::Drawing drawing;
    geom::DrawingEdit edit;
    edit.added.push_back(square(drawing.nextId(), 0, 0, length, element));
    drawing.apply(edit);
    int elements = 0;
    const double ms = bestOfThree([&] { return meshOnce(drawing, 1.0, elements); });
    std::printf("1 region, %s: %d elements, %.0f ms (limit %.0f)\n", what, elements, ms, limit);
}

} // namespace

int main()
{
    try {
        // About 3.1 (L/h)^2 triangles; all quads, about 1.67 (L/h)^2 (measured).
        one(568.0, geom::RegionElement::Tri, "Tri3", 5000.0);
        one(774.0, geom::RegionElement::Quad, "Quad4", 6000.0);
        {
            geom::Drawing drawing;
            geom::DrawingEdit edit;
            const auto first = static_cast<std::uint64_t>(drawing.nextId());
            for (int j = 0; j < 25; ++j) {
                for (int i = 0; i < 40; ++i) {
                    edit.added.push_back(
                        square(geom::EntityId{first + static_cast<std::uint64_t>(j * 40 + i)},
                               32.0 * i, 32.0 * j, 32.0, geom::RegionElement::Tri));
                }
            }
            drawing.apply(edit);
            int elements = 0;
            const double ms = bestOfThree([&] { return meshOnce(drawing, 1.75, elements); });
            std::printf("1000 regions, shared sides, Tri3: %d elements, %.0f ms (limit 4000)\n",
                        elements, ms);
        }
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "bench_delaunay: %s\n", error.what());
        return 1;
    }
}
