#pragma once

// The drawings of the benchmarks of feature 016 (NFR-016-01, 02): random
// short lines over a square, as in a dense frame, and the mixed drawing,
// where a quarter of the entities are circles and arcs.

#include <fem/geom/drawing.hpp>

#include <cstddef>
#include <numbers>
#include <random>

namespace fem::geom::bench {

inline constexpr double kDrawingSize = 1000.0; // extent of the square, world units

// `count` random lines up to 5 units long in each direction, seed 42.
inline void randomLines(Drawing& drawing, int count)
{
    std::mt19937 random(42);
    std::uniform_real_distribution<double> position(0.0, kDrawingSize);
    std::uniform_real_distribution<double> offset(-5.0, 5.0);
    DrawingEdit edit;
    edit.added.reserve(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i) {
        const Vec3 a(position(random), position(random), 0.0);
        const Vec3 b = a + Vec3(offset(random), offset(random), 0.0);
        edit.added.push_back({.id = drawing.nextId(), .shape = LineEntity{.start = a, .end = b}});
    }
    drawing.apply(edit);
}

// NFR-016-01: `count` entities, seed 42: the first three quarters lines as
// randomLines, then circles and arcs (alternating) of radius 0.5 to 5 over
// the same square, the arcs of 30 to 300 degrees.
inline void mixedDrawing(Drawing& drawing, int count)
{
    const int lines = count - count / 4;
    randomLines(drawing, lines);
    std::mt19937 random(42);
    std::uniform_real_distribution<double> position(0.0, kDrawingSize);
    std::uniform_real_distribution<double> radius(0.5, 5.0);
    std::uniform_real_distribution<double> angle(0.0, 2.0 * std::numbers::pi);
    std::uniform_real_distribution<double> sweep(std::numbers::pi / 6.0,
                                                 5.0 * std::numbers::pi / 3.0);
    DrawingEdit edit;
    edit.added.reserve(static_cast<std::size_t>(count - lines));
    for (int i = lines; i < count; ++i) {
        const Vec3 center(position(random), position(random), 0.0);
        const double r = radius(random);
        if (i % 2 == 0) {
            edit.added.push_back(
                {.id = drawing.nextId(), .shape = CircleEntity{.center = center, .radius = r}});
        } else {
            const double start = angle(random);
            edit.added.push_back({.id = drawing.nextId(),
                                  .shape = ArcEntity{.center = center,
                                                     .radius = r,
                                                     .normal = Vec3::UnitZ(),
                                                     .startAngle = start,
                                                     .endAngle = start + sweep(random)}});
        }
    }
    drawing.apply(edit);
}

} // namespace fem::geom::bench
