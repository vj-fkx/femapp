#pragma once

// Feature 021 (design §4, §5.1, §5.2): the corners and the sides of a region
// for its structured mesh. In geom: the MESHREGION command shows them and
// the mesher uses them.

#include <fem/geom/drawing.hpp>

#include <cstddef>
#include <cstdint>
#include <numbers>
#include <vector>

namespace fem::geom {

// REQ-021-02: a vertex whose boundary turns by this much or more is a corner.
inline constexpr double kCornerAngle = std::numbers::pi / 6.0;

// A place on the outer loop: the edge (index in loops[0]), the parameter of
// its curve (in the sense of the curve, not of the walk) and the point.
struct LoopPlace
{
    std::size_t edge = 0;
    double t = 0.0;
    Vec3 point = Vec3::Zero();
};

struct RegionCorners
{
    enum class Source : std::uint8_t { Automatic, Picked };
    enum class Problem : std::uint8_t { None, Holes, TooFew, TooMany };
    Source source = Source::Automatic;
    Problem problem = Problem::None;
    // REQ-021-23: picked corners that were off the outer loop; the
    // automatic ones were taken instead.
    bool pickedOffLoop = false;
    // 3 or 4 when problem is None, in the order of the walk of the loop.
    // With 3, corners[0] is the apex (design §5.1), where the sides 0 and 2
    // meet: the sharpest automatic one, or the first picked.
    std::vector<LoopPlace> corners{}; // NOLINT(readability-redundant-member-init)
    std::size_t automaticCount = 0;   // the vertices turning by kCornerAngle or more
};

// REQ-021-02, 03, 04, 23 (design §5.1): the picked corners of `region.mesh`
// projected on the outer loop (each within 10 * `tol`), ordered along the
// walk from the first picked; else the automatic ones. Holes: Problem::Holes.
[[nodiscard]] RegionCorners regionCorners(const RegionEntity& region, double tol);

// REQ-021-01, 05 (design §5.2): a side, from a corner to the next along
// the walk of the outer loop: the pieces of the edges it runs over, an edge
// split where a corner falls inside it.
struct RegionSide
{
    struct Piece
    {
        EdgeShape shape;
        double from = 0.0; // parameters on the curve of `shape`; walked from -> to
        double to = 0.0;   // (from > to when the edge is walked backwards)
    };
    std::vector<Piece> pieces{}; // NOLINT(readability-redundant-member-init)
    double length = 0.0;
    Vec3 start = Vec3::Zero();
    Vec3 end = Vec3::Zero();
};

// The sides of `region` between `corners` (problem None): side k runs from
// corners[k] to corners[(k + 1) % n]. Empty when corners has a problem.
[[nodiscard]] std::vector<RegionSide> regionSides(const RegionEntity& region,
                                                  const RegionCorners& corners);

// The point of `side` at the arc length `s` (0 <= s <= side.length) from
// its start.
[[nodiscard]] Vec3 sidePoint(const RegionSide& side, double s);

} // namespace fem::geom
