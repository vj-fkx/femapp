// Measures the object snap search with a large drawing (NFR-005-01). Not part
// of ctest: run it on a Release build.
//
// Usage: bench_drafting [segments] [--mixed]   (default 100000)
//   --mixed: a quarter of the entities are circles and arcs (NFR-016-01).
// The moves are measured twice: with the default snaps and no previous
// point (NFR-005-01, as before), and with every snap on and a previous point,
// so that perpendicular and tangent are searched too (NFR-016-01).
// Feature 017 (NFR-017-03, 04), on the lines only: the clicks of TRIM and
// EXTEND with every edge, through trimAt and extendAt with the EdgeSet built
// before (and timed apart), and through the session, where Enter builds
// it; then a 100 x 100 array of a bay of 10 entities, with its apply
// and its undo.

#include "mixed_drawing.hpp"

#include <fem/geom/commands.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/point_resolver.hpp>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <optional>
#include <ranges>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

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

double millisSince(Clock::time_point start)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

constexpr int kClicks = 200;

// The ray of a click on the middle of a line, from above.
fem::geom::Ray clickOn(const fem::geom::Entity& entity)
{
    const auto& line = std::get<fem::geom::LineEntity>(entity.shape);
    return {.origin = 0.5 * (line.start + line.end) + Vec3(0, 0, 100), .direction = -Vec3::UnitZ()};
}

// NFR-017-03: the clicks on kClicks lines spread over the drawing, with
// the EdgeSet built before.
void trimExtend(const fem::geom::Drawing& drawing)
{
    const double tol = 1e-9 * kSize;
    auto start = Clock::now();
    const fem::geom::EdgeSet edges(drawing.entities());
    const double build = millisSince(start);
    const std::size_t step = drawing.entities().size() / kClicks;
    double trimTime = 0.0;
    double extendTime = 0.0;
    int trimmed = 0;
    int extended = 0;
    for (int i = 0; i < kClicks; ++i) {
        const fem::geom::Entity& entity = drawing.entities()[static_cast<std::size_t>(i) * step];
        start = Clock::now();
        const auto curve = fem::geom::curveOf(entity);
        const double t = fem::geom::pickParameter(*curve, clickOn(entity), tol);
        trimmed += fem::geom::trimAt(entity, t, edges, tol).has_value() ? 1 : 0;
        trimTime += millisSince(start);
        start = Clock::now();
        const auto curve2 = fem::geom::curveOf(entity);
        const double t2 = fem::geom::pickParameter(*curve2, clickOn(entity), tol);
        extended += fem::geom::extendAt(entity, t2, edges, tol).has_value() ? 1 : 0;
        extendTime += millisSince(start);
    }
    std::printf("  EdgeSet of every edge: %.2f ms\n"
                "  TRIM click (trimAt): %.3f ms (%d of %d cut)\n"
                "  EXTEND click (extendAt): %.3f ms (%d of %d extended)\n",
                build, trimTime / kClicks, trimmed, kClicks, extendTime / kClicks, extended,
                kClicks);
}

// NFR-017-03: TRIM or EXTEND through the session, Enter for every edge,
// which builds the EdgeSet; each click is applied.
void session(fem::geom::Drawing drawing, fem::geom::CommandName name, const char* label)
{
    std::vector<fem::geom::Entity> picked;
    picked.reserve(kClicks);
    const std::size_t step = drawing.entities().size() / kClicks;
    for (int i = 0; i < kClicks; ++i) {
        picked.push_back(drawing.entities()[static_cast<std::size_t>(i) * step]);
    }
    fem::geom::CommandSession commands(drawing);
    commands.start(name);
    // Enter: every edge, which builds the EdgeSet.
    auto start = Clock::now();
    commands.feedText("");
    commands.feedPick(picked.front().id, clickOn(picked.front()));
    const double first = millisSince(start);
    start = Clock::now();
    for (std::size_t i = 1; i < picked.size(); ++i) {
        commands.feedPick(picked[i].id, clickOn(picked[i]));
    }
    const double each = millisSince(start) / static_cast<double>(picked.size() - 1);
    commands.feedText("");
    std::printf(
        "  %s through the session: Enter (builds the EdgeSet) and first click %.2f ms, then "
        "%.3f ms per click\n",
        label, first, each);
}

// NFR-017-04: a 100 x 100 array of a bay of 10 entities: two columns, a
// beam and seven bars between them.
void array()
{
    fem::geom::Drawing drawing;
    fem::geom::DrawingEdit bay;
    const auto line = [&](const Vec3& a, const Vec3& b) {
        bay.added.push_back(
            {.id = drawing.nextId(), .shape = fem::geom::LineEntity{.start = a, .end = b}});
    };
    line(Vec3(0, 0, 0), Vec3(0, 3, 0));
    line(Vec3(5, 0, 0), Vec3(5, 3, 0));
    line(Vec3(0, 3, 0), Vec3(5, 3, 0));
    for (int i = 0; i < 7; ++i) {
        const double x = 5.0 * (i + 1) / 8.0;
        line(Vec3(x, 0, 0), Vec3(x, 3, 0));
    }
    drawing.apply(bay);
    std::vector<fem::geom::EntityId> ids;
    for (const fem::geom::Entity& entity : drawing.entities()) {
        ids.push_back(entity.id);
    }
    fem::geom::CommandSession commands(drawing);
    const auto start = Clock::now();
    commands.start(fem::geom::CommandName::ArrayRect, ids);
    for (const char* value : {"100", "6", "100", "4", "1"}) {
        commands.feedText(value);
    }
    for (int i = 0; i < 4 && commands.isActive(); ++i) {
        commands.feedText("");
    }
    const double made = millisSince(start);
    std::vector<fem::geom::DrawingEdit> edits = commands.takeFinishedEdits();
    const std::size_t count = drawing.entities().size();
    auto undo = Clock::now();
    for (const fem::geom::DrawingEdit& edit : std::views::reverse(edits)) {
        drawing.revert(edit);
    }
    const double undone = millisSince(undo);
    undo = Clock::now();
    for (const fem::geom::DrawingEdit& edit : edits) {
        drawing.apply(edit);
    }
    const double redone = millisSince(undo);
    std::printf("  ARRAYRECT 100 x 100 of 10 entities: %zu entities, made and applied in %.1f ms, "
                "undone in %.1f ms, redone in %.1f ms\n",
                count, made, undone, redone);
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
    if (!mixed) {
        trimExtend(drawing);
        session(drawing, fem::geom::CommandName::Trim, "TRIM");
        session(drawing, fem::geom::CommandName::Extend, "EXTEND");
        array();
    }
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
