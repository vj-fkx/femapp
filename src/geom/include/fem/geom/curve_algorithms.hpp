#pragma once

// Feature 015 (design §4, §5.3): the algorithms on the curves of a drawing.

#include <cstdint>
#include <vector>

namespace fem::geom {

// REQ-015-05 (REQ-009-06): where a geometric grading makes the divisions
// grow.
enum class Grading : std::uint8_t {
    TowardEnd, // the last division is `ratio` times the first, from start to end
    TowardBoth // symmetric: the largest (middle) division is `ratio` times the end ones
};

// REQ-015-05: the fractions 0 = f0 < f1 < ... < fn = 1 of n divisions
// graded by `ratio` (1 is uniform); the fractions of 009 (design 009 §5.5).
// Throws std::invalid_argument for n < 1 or a ratio that is not finite and
// positive.
[[nodiscard]] std::vector<double> gradedFractions(int n, double ratio, Grading grading);

} // namespace fem::geom
