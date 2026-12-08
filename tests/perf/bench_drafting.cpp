// Measures the object snap search with a large drawing (NFR-005-01). Not part
// of ctest: run it on a Release build.
//
// Usage: bench_drafting [segments] [--mixed]   (default 100000)
//   --mixed: a quarter of the entities are circles and arcs (NFR-016-01).
// The moves are measured twice: with the default snaps and no previous
// point (NFR-005-01, as before), and with every snap on and a previous point,
// so that perpendicular and tangent are searched too (NFR-016-01).

#include "mixed_drawing.hpp"

#include <fem/geom/drawing.hpp>
#include <fem/geom/point_resolver.hpp>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>

namespace {

using Clock = std::chrono::steady_clock;
using fem::geom::Vec3;

constexpr double kSize = fem::geom::bench::kDrawingSize;
constexpr double kWidth = 1920.0;
constexpr double kHeight = 1080.0;
constexpr int kMoves = 200;

fem::geom::ScreenView topView(double x, double y)
{
    // Orthographic view from above framing the whole drawing.
    const double halfHeight = 0.55 * kSize;
    const double halfWidth = halfHeight * kWidth / kHeight;
    const double cx = 0.5 * kSize;
    const double cy = 0.5 * kSize;
    fem::geom::ScreenView view;
    view.viewProjection << 1.0 / halfWidth, 0, 0, -cx / halfWidth, //
        0, 1.0 / halfHeight, 0, -cy / halfHeight,                  //
        0, 0, -1e-4, 0,                                            //
        0, 0, 0, 1;
    view.width = kWidth;
    view.height = kHeight;
    view.orthographic = true;
    view.rayOrigin = Vec3(x, y, 100.0);
    view.rayDirection = -Vec3::UnitZ();
    view.cursor = {((x - cx) / halfWidth + 1.0) * 0.5 * kWidth,
                   (1.0 - (y - cy) / halfHeight) * 0.5 * kHeight};
    return view;
}

int run(int argc, char** argv)
{
    const std::span<char* const> args(argv, static_cast<std::size_t>(argc));
    int segments = 100000;
    bool mixed = false;
    for (std::size_t i = 1; i < args.size(); ++i) {
        if (std::string_view(args[i]) == "--mixed") {
            mixed = true;
        } else {
            segments = std::stoi(args[i]);
        }
    }

    // Random short lines over the square: many crossings, as in a dense
    // frame; with --mixed, a quarter of them circles and arcs (NFR-016-01).
    fem::geom::Drawing drawing;
    if (mixed) {
        fem::geom::bench::mixedDrawing(drawing, segments);
    } else {
        fem::geom::bench::randomLines(drawing, segments);
    }

    const fem::geom::PointResolver resolver;
    const fem::geom::DraftingSettings settings;

    auto start = Clock::now();
    (void)resolver.resolve(drawing, topView(500.0, 500.0), settings, std::nullopt);
    const double first = std::chrono::duration<double>(Clock::now() - start).count();

    // The time per move along a diagonal of the drawing, and how many moves
    // snapped.
    const auto moves = [&](const fem::geom::DraftingSettings& with,
                           const std::optional<Vec3>& last) {
        int snapped = 0;
        const auto begin = Clock::now();
        for (int i = 0; i < kMoves; ++i) {
            const double t = static_cast<double>(i) / kMoves;
            const auto point = resolver.resolve(
                drawing, topView(200.0 + 600.0 * t, 300.0 + 400.0 * t), with, last);
            snapped += point && point->snap ? 1 : 0;
        }
        return std::pair{std::chrono::duration<double>(Clock::now() - begin).count() / kMoves,
                         snapped};
    };
    const auto [each, snapped] = moves(settings, std::nullopt);
    fem::geom::DraftingSettings everything;
    everything.modes.fill(true);
    const auto [eachAll, snappedAll] = moves(everything, Vec3(0.5 * kSize, 0.4 * kSize, 0.0));

    std::printf("%d %s\n  first resolve (builds the cache) %.2f ms\n"
                "  resolve per mouse move %.2f ms (%d of %d moves snapped)\n"
                "  every snap, from a previous point: %.2f ms (%d of %d moves snapped)\n",
                segments, mixed ? "entities (mixed)" : "segments", first * 1e3, each * 1e3, snapped,
                kMoves, eachAll * 1e3, snappedAll, kMoves);
    return EXIT_SUCCESS;
}

} // namespace

int main(int argc, char* argv[])
{
    try {
        return run(argc, argv);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "error: %s\n", error.what());
        return EXIT_FAILURE;
    }
}
