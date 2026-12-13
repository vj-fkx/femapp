#pragma once

// Feature 019b, T07 (design §5.8): the tables of geometry tested kind by
// kind. This header has no OpenCASCADE type, so that the tests can reach
// it; the sample geometries live in solid_record.cpp.

#include <fem/geom/solid_record.hpp>

#include <cstdint>

namespace fem::geom::detail {

// A sample geometry of a kind (`surface` false: a 3D curve if `planar` is
// false, a 2D one if true) written to a record, read back and written
// again.
struct RoundTrip
{
    bool known = false;      // the kind was written and read
    bool sameLayout = false; // the second record has the kinds and integers of the first
    double drift = 0.0;      // the largest difference of a number, relative (at least 1)
    double deviation = 0.0;  // the largest distance at sampled parameters
};
[[nodiscard]] RoundTrip curveRoundTrip(CurveRecordKind kind, bool planar);
[[nodiscard]] RoundTrip surfaceRoundTrip(SurfaceRecordKind kind);

} // namespace fem::geom::detail
