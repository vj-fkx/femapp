#pragma once

// Feature 026 (design §5.3, §5.7): a sweep as an exact volume: where a point
// is, and its faces as point sets. No mesh is involved.

#include <fem/geom/curve.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/sweep.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace fem::mesher::detail {

enum class PointPlace : std::uint8_t { Outside, On, Inside };

// The faces of a sweep, for the planner: its caps, and one wall per edge of
// the section (whatever faces of the solid it has).
struct FaceId
{
    enum class Kind : std::uint8_t { Start, End, Wall };
    Kind kind = Kind::Start;
    int loop = 0; // Wall
    int edge = 0; // Wall

    friend bool operator==(const FaceId&, const FaceId&) = default;
};

class SweepVolume
{
public:
    // Keeps a copy of what it needs.
    SweepVolume(const geom::SweepShape& shape, double tolerance);

    [[nodiscard]] const geom::SweepShape& shape() const noexcept;
    [[nodiscard]] double tolerance() const noexcept;
    [[nodiscard]] const geom::Box& box() const noexcept; // grown by the tolerance
    // The faces with area: no caps in a full turn, no wall for an edge on
    // the axis.
    [[nodiscard]] const std::vector<FaceId>& faces() const noexcept;
    [[nodiscard]] geom::Box faceBox(const FaceId& face) const; // grown by the tolerance

    // On: within the tolerance of the surface.
    [[nodiscard]] PointPlace place(const geom::Vec3& p) const;
    // p is on `face`, its border included, within the tolerance.
    [[nodiscard]] bool onFace(const FaceId& face, const geom::Vec3& p) const;
    // p is on the border of `face`, within the tolerance. The seam of a
    // closed edge or of a full turn is no border.
    [[nodiscard]] bool onBorder(const FaceId& face, const geom::Vec3& p) const;
    // 0 when p is not Outside; else a distance no greater than the one from p
    // to the volume, that falls to 0 with it.
    [[nodiscard]] double clearance(const geom::Vec3& p) const;
    // Points of `face`: the vertices and three points of each border curve
    // (the first `borderCount`), then some inside.
    struct Samples
    {
        std::vector<geom::Vec3> points{}; // NOLINT(readability-redundant-member-init)
        std::size_t borderCount = 0;
    };
    [[nodiscard]] Samples samples(const FaceId& face) const;

    // The curve of an edge of the section as it is walked, by arc length:
    // the point at the fraction s of its length, and that length.
    [[nodiscard]] geom::Vec3 edgePoint(int loop, int edge, double s) const;
    [[nodiscard]] double edgeLength(int loop, int edge) const;
    [[nodiscard]] bool edgeOnAxis(int loop, int edge) const;
    // The other way: the fraction of the point of the edge nearest to p (a
    // point of the plane of the section) and its distance.
    struct OnEdge
    {
        double fraction = 0.0;
        double distance = 0.0;
    };
    [[nodiscard]] OnEdge nearestOnEdge(int loop, int edge, const geom::Vec3& p) const;
    // p moved back to the plane of the section: the point there and the
    // fraction of the sweep (outside [0, 1] when p is past the caps; for a
    // revolution the angle nearest to the range). On the axis the fraction
    // is 0.
    struct Pulled
    {
        geom::Vec3 point = geom::Vec3::Zero();
        double fraction = 0.0;
    };
    [[nodiscard]] Pulled pullBack(const geom::Vec3& p) const;

private:
    struct Impl;
    std::shared_ptr<const Impl> m_impl;
};

// The two faces are the same point set (design §5.3).
[[nodiscard]] bool sameFace(const SweepVolume& a, const FaceId& fa, const SweepVolume& b,
                            const FaceId& fb);

} // namespace fem::mesher::detail
