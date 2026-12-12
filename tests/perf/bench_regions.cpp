// Feature 019, T35 (NFR-019-03, 04): the regions in a large drawing. Not
// part of ctest: run it on a Release build.
//
// Usage: bench_regions [loops] [sides]   (default 1000 10)
// Measured, the best of three:
//   - REGION of `loops` polygons of `sides` lines each (NFR-019-03: at most
//     1 s for 10 thousand lines in 1 thousand loops);
//   - UNION, SUBTRACT and INTERSECT of two overlapping polygons of 1
//     thousand lines each (NFR-019-03: at most 1 s each);
//   - the geometry of 1 thousand regions of 100 lines each, 100 thousand
//     lines in all: the fill triangles at the viewport's sag and the curves
//     of the edges (NFR-019-04: the part of a frame that the CPU redoes when
//     the drawing changes).

// GCC 13 at -O2 warns that the members of the inactive alternatives of an
// entity's shape "may be used uninitialized" when the entities of the edit
// are moved: a false positive of its variant analysis.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif

#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <functional>
#include <limits>
#include <numbers>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
using fem::geom::Vec3;
namespace geom = fem::geom;

// The sag of the viewport's fill, relative to the region's box (render's
// detail::kRelativeSag).
constexpr double kRelativeSag = 1e-3;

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

// The corners of a regular polygon of `sides` about `centre`.
std::vector<Vec3> polygon(const Vec3& centre, double radius, int sides)
{
    std::vector<Vec3> corners;
    corners.reserve(static_cast<std::size_t>(sides));
    for (int i = 0; i < sides; ++i) {
        const double angle = 2.0 * std::numbers::pi * i / sides;
        corners.emplace_back(centre + radius * Vec3(std::cos(angle), std::sin(angle), 0.0));
    }
    return corners;
}

// The centre of the `index`-th polygon, on a grid of 40 a row, 10 apart.
Vec3 gridCentre(int index)
{
    constexpr int kPerRow = 40;
    const int row = index / kPerRow;
    const int column = index % kPerRow;
    return {10.0 * column, 10.0 * row, 0.0};
}

// `loops` polygons of `sides` lines each, on the grid.
geom::Drawing polygons(int loops, int sides)
{
    geom::Drawing drawing;
    geom::DrawingEdit edit;
    for (int i = 0; i < loops; ++i) {
        const std::vector<Vec3> corners = polygon(gridCentre(i), 4.0, sides);
        for (std::size_t k = 0; k < corners.size(); ++k) {
            edit.added.push_back(
                {.id = drawing.nextId(),
                 .shape = geom::LineEntity{.start = corners[k],
                                           .end = corners[(k + 1) % corners.size()]}});
        }
    }
    drawing.apply(edit);
    return drawing;
}

std::vector<geom::EntityId> idsOf(const geom::Drawing& drawing)
{
    std::vector<geom::EntityId> ids;
    ids.reserve(drawing.size());
    for (const geom::Entity& entity : drawing.entities()) {
        ids.push_back(entity.id);
    }
    return ids;
}

// A region whose one loop is the polygon of `sides` lines about `centre`.
geom::RegionEntity polygonRegion(const Vec3& centre, double radius, int sides)
{
    const std::vector<Vec3> corners = polygon(centre, radius, sides);
    geom::RegionLoop loop;
    loop.reserve(corners.size());
    for (std::size_t k = 0; k < corners.size(); ++k) {
        loop.push_back({.shape = geom::LineEntity{.start = corners[k],
                                                  .end = corners[(k + 1) % corners.size()]}});
    }
    return geom::RegionEntity{.normal = Vec3::UnitZ(), .loops = {std::move(loop)}};
}

double booleanTime(geom::RegionBoolean op, const geom::RegionEntity& a, const geom::RegionEntity& b,
                   double tol, std::size_t* parts)
{
    const auto start = Clock::now();
    const auto result = geom::regionBoolean(op, std::span(&a, 1), std::span(&b, 1), tol);
    const double time = millisSince(start);
    if (!result) {
        throw std::runtime_error("the boolean failed");
    }
    *parts = result->size();
    return time;
}

int run(int argc, char** argv)
{
    const std::span<char* const> args(argv, static_cast<std::size_t>(argc));
    const int loops = args.size() > 1 ? std::stoi(args[1]) : 1000;
    const int sides = args.size() > 2 ? std::stoi(args[2]) : 10;

    // NFR-019-03: REGION.
    const geom::Drawing lines = polygons(loops, sides);
    const std::vector<geom::EntityId> ids = idsOf(lines);
    std::size_t built = 0;
    const double region = bestOfThree([&] {
        const auto start = Clock::now();
        const geom::RegionBuild build = geom::buildRegions(lines, ids);
        const double time = millisSince(start);
        built = build.regions.size();
        return time;
    });
    std::printf("REGION of %zu lines in %d loops: %.1f ms (%zu regions)\n", ids.size(), loops,
                region, built);

    // NFR-019-03: the booleans of two regions of 1 thousand lines.
    const geom::RegionEntity a = polygonRegion(Vec3::Zero(), 10.0, 1000);
    const geom::RegionEntity b = polygonRegion(Vec3(7.0, 3.0, 0.0), 10.0, 1000);
    const double tol = lines.tolerance();
    struct Op
    {
        geom::RegionBoolean op;
        const char* name;
    };
    const std::array ops{Op{.op = geom::RegionBoolean::Union, .name = "UNION"},
                         Op{.op = geom::RegionBoolean::Subtract, .name = "SUBTRACT"},
                         Op{.op = geom::RegionBoolean::Intersect, .name = "INTERSECT"}};
    for (const auto& op : ops) {
        std::size_t parts = 0;
        const double time = bestOfThree([&] { return booleanTime(op.op, a, b, tol, &parts); });
        std::printf("%s of two regions of 1000 lines: %.1f ms (%zu parts)\n", op.name, time, parts);
    }

    // NFR-019-04: the geometry of 1 thousand regions of 100 lines.
    std::vector<geom::RegionEntity> many;
    many.reserve(1000);
    for (int i = 0; i < 1000; ++i) {
        many.push_back(polygonRegion(gridCentre(i), 4.0, 100));
    }
    const double sag = kRelativeSag * 8.0 * std::numbers::sqrt2; // the box of one region
    std::size_t triangles = 0;
    const double fill = bestOfThree([&] {
        triangles = 0;
        const auto start = Clock::now();
        for (const geom::RegionEntity& r : many) {
            triangles += geom::regionTriangles(r, sag).size();
        }
        return millisSince(start);
    });
    std::size_t curves = 0;
    const double edges = bestOfThree([&] {
        curves = 0;
        const auto start = Clock::now();
        for (const geom::RegionEntity& r : many) {
            curves += geom::regionCurves(r).size();
        }
        return millisSince(start);
    });
    std::printf("1000 regions of 100 lines: fill %.1f ms (%zu triangles), edge curves %.1f ms "
                "(%zu curves)\n",
                fill, triangles, edges, curves);
    return 0;
}

} // namespace

int main(int argc, char** argv)
{
    try {
        return run(argc, argv);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "bench_regions: %s\n", e.what());
        return EXIT_FAILURE;
    }
}
