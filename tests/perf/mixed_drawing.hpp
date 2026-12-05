#pragma once

// The drawings of the benchmarks of feature 016 (NFR-016-01, 02): random
// short lines over a square, as in a dense frame, and the mixed drawing,
// where a quarter of the entities are circles and arcs.

#include <fem/geom/drawing.hpp>

#include <random>
#include <stdexcept>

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

// NFR-016-01: `count` entities, three quarters lines and a quarter circles
// and arcs. Circles and arcs arrive with task T07 of feature 016.
inline void mixedDrawing(Drawing& /*drawing*/, int /*count*/)
{
    throw std::runtime_error("the mixed drawing needs circles and arcs (feature 016, task T07)");
}

} // namespace fem::geom::bench
