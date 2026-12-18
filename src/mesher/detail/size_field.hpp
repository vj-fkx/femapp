#pragma once

// Feature 022 (design §5.3; REQ-022-02, 06): the graded size field of a
// region, h(x) = min(h_r, min_s (h_s + grade * |x - s|)).

#include <fem/geom/drawing.hpp>

#include <memory>
#include <span>
#include <vector>

namespace fem::mesher::detail {

struct SizeSample
{
    geom::Vec3 point = geom::Vec3::Zero();
    double size = 0.0; // h_s <= h_r
};

class SizeField
{
public:
    // Uniform `regionSize` (> 0) with no samples.
    explicit SizeField(double regionSize = 1.0);
    SizeField(double regionSize, const std::vector<SizeSample>& samples, double grade = 0.3);

    [[nodiscard]] double regionSize() const noexcept;
    [[nodiscard]] double minSize() const noexcept; // the least h_s, or h_r
    // Thread-safe.
    [[nodiscard]] double at(const geom::Vec3& x) const;
    // The same field with every size times `factor` (> 0): 2 for the coarse
    // triangulation of a Quad region (design §5.7).
    [[nodiscard]] SizeField scaled(double factor) const;

private:
    struct Impl;
    std::shared_ptr<const Impl> m_impl;
};

// REQ-022-02: 1/20 of the diagonal of the box of the region.
[[nodiscard]] double defaultRegionSize(const geom::RegionEntity& region);

// Design §5.3: the field of `region` with the size `regionSize`, sampled on
// its loops and on the polylines `inside` (bars and points inside it), at
// most regionSize / 4 apart and at every vertex: curvature (R * pi / 8 on
// arcs and curves) and proximity (half the distance to the nearest
// non-neighbouring border, ignoring the same loop within twice that
// distance along it, and only inward).
[[nodiscard]] SizeField regionSizeField(const geom::RegionEntity& region, double regionSize,
                                        std::span<const std::vector<geom::Vec3>> inside,
                                        double tolerance);

} // namespace fem::mesher::detail
