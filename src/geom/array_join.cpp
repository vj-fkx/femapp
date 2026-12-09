#include <fem/geom/modify.hpp>

#include <Eigen/Geometry>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <stdexcept>
#include <vector>

// Feature 017 (design §5.6): the placements of the arrays.

namespace fem::geom {

std::vector<Similarity> placements(const RectArray& a)
{
    if (a.columns < 1 || a.rows < 1 || a.levels < 1) {
        throw std::invalid_argument("placements: an array needs at least one of each");
    }
    std::vector<Similarity> out;
    out.reserve(static_cast<std::size_t>(a.columns) * static_cast<std::size_t>(a.rows) *
                static_cast<std::size_t>(a.levels));
    for (int k = 0; k < a.levels; ++k) {
        for (int j = 0; j < a.rows; ++j) {
            for (int i = 0; i < a.columns; ++i) {
                Similarity s;
                s.shift = Vec3(i * a.dx, j * a.dy, k * a.dz);
                out.push_back(s);
            }
        }
    }
    return out;
}

std::vector<Similarity> placements(const PolarArray& a, const Vec3& reference)
{
    if (a.items < 1 || !std::isfinite(a.fillRadians)) {
        throw std::invalid_argument("placements: a polar array needs an item and a finite angle");
    }
    constexpr double kTwoPi = 2.0 * std::numbers::pi;
    const bool whole = std::abs(std::abs(a.fillRadians) - kTwoPi) <= 1e-12;
    const double delta = whole         ? a.fillRadians / a.items
                         : a.items > 1 ? a.fillRadians / (a.items - 1)
                                       : 0.0;
    std::vector<Similarity> out;
    out.reserve(static_cast<std::size_t>(a.items));
    out.emplace_back();
    for (int k = 1; k < a.items; ++k) {
        // Each angle from k, not by adding up delta.
        const Similarity turn = Similarity::rotationZ(a.center, k * delta);
        if (a.rotate) {
            out.push_back(turn);
        } else {
            Similarity move;
            move.shift = turn.apply(reference) - reference;
            out.push_back(move);
        }
    }
    return out;
}

} // namespace fem::geom
