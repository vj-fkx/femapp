#pragma once

// Feature 026 (design §5.1): the measures of a flat section that the sweeps
// of regions and of solids share. No OpenCASCADE.

#include <fem/geom/drawing.hpp>
#include <fem/geom/plane_frame.hpp>

#include <utility>

namespace fem::geom::detail {

// The angle under which two directions are the same, or a turn is none, or
// is a whole one (as revolve of solid.hpp).
inline constexpr double kSweepAngle = 1e-9;

// The least and the largest of (p - from) . along over the edges of the
// section (0, 0 without any): exact on the curves, not on their boxes.
[[nodiscard]] std::pair<double, double> sectionExtent(const RegionEntity& section, const Vec3& from,
                                                      const Vec3& along);

// The area and the centroid, by Green's formula about `axes.z` at `origin`.
// The loops count with the sense they are walked in.
struct SectionMoments
{
    double area = 0.0;
    double x = 0.0; // of the centroid, in the axes from the origin
    double y = 0.0;
};
[[nodiscard]] SectionMoments sectionMoments(const RegionEntity& section, const Vec3& origin,
                                            const PlaneFrame& axes);

} // namespace fem::geom::detail
