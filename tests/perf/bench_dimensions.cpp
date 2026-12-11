// Feature 018, T29 (NFR-018-02, 03): the dimensions in a large drawing. Not
// part of ctest: run it on a Release build.
//
// Usage: bench_dimensions [segments] [dimensions]   (default 100000 10000)
// A grid of `segments` lines; the first `dimensions` of them have an
// aligned dimension associated with both of their ends. Measured, the best
// of three:
//   - the edit of one dimensioned line (followDimensions and its apply),
//     with and without the dimensions (NFR-018-02: at most +10 ms);
//   - a MOVE of every line, the same (NFR-018-02: at most +500 ms);
//   - the geometry of every dimension (NFR-018-03: at most 200 ms).

#include <fem/geom/associate.hpp>
#include <fem/geom/dim_style.hpp>
#include <fem/geom/dimension.hpp>
#include <fem/geom/drawing.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <functional>
#include <limits>
#include <span>
#include <string>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
using fem::geom::Vec3;
namespace geom = fem::geom;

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

// A grid of `segments` horizontal lines of length 4, 5 apart, 10 apart in y;
// with an aligned dimension on each of the first `dimensions`.
geom::Drawing build(int segments, int dimensions)
{
    geom::Drawing drawing;
    geom::DrawingEdit lines;
    constexpr int kPerRow = 300;
    for (int i = 0; i < segments; ++i) {
        const int row = i / kPerRow;
        const int column = i % kPerRow;
        const Vec3 a(5.0 * column, 10.0 * row, 0.0);
        lines.added.push_back({.id = drawing.nextId(),
                               .shape = geom::LineEntity{.start = a, .end = a + Vec3(4, 0, 0)}});
    }
    drawing.apply(lines);
    geom::DrawingEdit dims;
    const geom::DimStyle style;
    for (int i = 0; i < dimensions; ++i) {
        const geom::Entity& line = drawing.entities()[static_cast<std::size_t>(i)];
        const auto& l = std::get<geom::LineEntity>(line.shape);
        const auto end = [&](std::size_t index) {
            return geom::Anchor{.kind = geom::Anchor::Kind::Grip,
                                .entity = line.id,
                                .grip = geom::Grip::Kind::End,
                                .index = index};
        };
        geom::DimensionEntity d{.kind = geom::DimensionKind::Aligned,
                                .origins = {l.start, l.end},
                                .line = l.start + Vec3(2, 2, 0),
                                .anchors = {end(0), end(1)}};
        geom::refreshGraphics(d, style);
        dims.added.push_back({.id = drawing.nextId(), .shape = std::move(d)});
    }
    drawing.apply(dims);
    return drawing;
}

// Applies `edit` and what the dimensions do after it, as the session; the
// time of the whole, then both undone.
double editTime(geom::Drawing& drawing, const geom::DrawingEdit& edit, std::size_t* changed)
{
    const auto start = Clock::now();
    drawing.apply(edit);
    const geom::Followed followed = geom::followDimensions(drawing, edit);
    if (!followed.edit.empty()) {
        drawing.apply(followed.edit);
    }
    const double time = millisSince(start);
    *changed = followed.edit.added.size();
    if (!followed.edit.empty()) {
        drawing.revert(followed.edit);
    }
    drawing.revert(edit);
    return time;
}

// The edit of moving the lines among the first `count` entities by (1, 1).
geom::DrawingEdit moveLines(const geom::Drawing& drawing, std::size_t count)
{
    geom::DrawingEdit edit;
    for (const geom::Entity& entity : drawing.entities().first(count)) {
        if (!geom::isDimension(entity)) {
            edit.removed.push_back(entity);
            edit.added.push_back(geom::translated(entity, Vec3(1, 1, 0), entity.id));
        }
    }
    return edit;
}

int run(int argc, char** argv)
{
    const std::span<char* const> args(argv, static_cast<std::size_t>(argc));
    const int segments = args.size() > 1 ? std::stoi(args[1]) : 100000;
    const int dimensions = args.size() > 2 ? std::stoi(args[2]) : 10000;
    std::printf("%d lines, %d associated dimensions\n", segments, dimensions);

    geom::Drawing with = build(segments, dimensions);
    geom::Drawing without = build(segments, 0);

    std::size_t changed = 0;
    // NFR-018-02: one line with a dimension.
    const geom::DrawingEdit one = moveLines(with, 1);
    const double oneWith = bestOfThree([&] { return editTime(with, one, &changed); });
    const std::size_t oneChanged = changed;
    const double oneWithout = bestOfThree([&] { return editTime(without, one, &changed); });
    std::printf("  edit of one line: %.3f ms with the dimensions (%zu followed), %.3f ms "
                "without: +%.3f ms\n",
                oneWith, oneChanged, oneWithout, oneWith - oneWithout);

    // NFR-018-02: MOVE of every line.
    const geom::DrawingEdit all = moveLines(with, with.size());
    const double allWith = bestOfThree([&] { return editTime(with, all, &changed); });
    const std::size_t allChanged = changed;
    const double allWithout = bestOfThree([&] { return editTime(without, all, &changed); });
    std::printf("  MOVE of every line: %.1f ms with the dimensions (%zu followed), %.1f ms "
                "without: +%.1f ms\n",
                allWith, allChanged, allWithout, allWith - allWithout);

    // NFR-018-03: the geometry of every dimension.
    std::vector<geom::Entity> dims;
    for (const geom::Entity& entity : with.entities()) {
        if (geom::isDimension(entity)) {
            dims.push_back(entity);
        }
    }
    const double graphics = bestOfThree([&] {
        const auto start = Clock::now();
        for (geom::Entity& entity : dims) {
            geom::refreshGraphics(entity, with);
        }
        return millisSince(start);
    });
    std::printf("  geometry of %zu dimensions: %.1f ms\n", dims.size(), graphics);
    return 0;
}

} // namespace

int main(int argc, char** argv)
{
    try {
        return run(argc, argv);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "bench_dimensions: %s\n", e.what());
        return EXIT_FAILURE;
    }
}
