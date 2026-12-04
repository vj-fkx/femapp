#pragma once

#include <fem/geom/curve.hpp>
#include <fem/geom/drawing.hpp>

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace fem::geom {

// REQ-005-19
enum class SnapMode : std::uint8_t { Endpoint, Midpoint, Intersection };

// REQ-005-19, 21, 22, 23
struct DraftingSettings
{
    bool objectSnap = true;                         // F3
    std::array<bool, 3> modes = {true, true, true}; // per SnapMode
    bool gridSnap = false;                          // F9
    double gridStep = 1.0;
    bool ortho = false; // F8
    double aperturePx = 10.0;

    [[nodiscard]] bool isOn(SnapMode mode) const noexcept
    {
        return objectSnap && modes[static_cast<std::size_t>(mode)];
    }
};

// What the resolver needs from the screen, without depending on render.
struct ScreenView
{
    Eigen::Matrix4d viewProjection = Eigen::Matrix4d::Identity(); // world -> clip, y up
    double width = 1.0;                                           // pixels
    double height = 1.0;
    bool orthographic = false;     // the plane may then lie behind the eye
    Vec3 rayOrigin = Vec3::Zero(); // the ray under the cursor
    Vec3 rayDirection = -Vec3::UnitZ();
    Eigen::Vector2d cursor = Eigen::Vector2d::Zero(); // pixels, y down
};

struct ResolvedPoint
{
    Vec3 point = Vec3::Zero();
    std::optional<SnapMode> snap; // set when an object snap was taken
};

// REQ-005-14, 19, 22, 23: the point a click would give.
class PointResolver
{
public:
    // Object snap first; else the cursor on the plane z = 0 (z of `last` with
    // ortho on), rounded to the grid, constrained by ortho. std::nullopt when
    // there is neither a snap nor a plane point.
    [[nodiscard]] std::optional<ResolvedPoint> resolve(const Drawing& drawing,
                                                       const ScreenView& view,
                                                       const DraftingSettings& settings,
                                                       const std::optional<Vec3>& last) const;

private:
    void refresh(const Drawing& drawing) const;
    // Adds a curve whose approximation has these pieces, its first point at
    // `base` in m_points.
    void addCurve(const Curve& curve, const std::vector<Segment>& segments,
                  std::uint32_t base) const;

    // The midpoint of a piece of a curve between two breaks, and the pieces
    // of the approximation along it: [first, end) in m_segments.
    struct Midpoint
    {
        Vec3 point = Vec3::Zero();
        std::uint32_t first = 0;
        std::uint32_t end = 0;
    };

    // Cached per drawing revision (REQ-015-12): the points of the
    // approximations of the curves, their pieces as pairs of point indices,
    // the extremities (indices of the points at the breaks), the midpoints
    // and the tolerance. Each point is projected once per call
    // (NFR-005-01).
    mutable const Drawing* m_drawing = nullptr;
    mutable std::uint64_t m_revision = 0;
    mutable std::vector<Vec3> m_points;
    mutable std::vector<std::array<std::uint32_t, 2>> m_segments;
    mutable std::vector<std::uint32_t> m_endpoints;
    mutable std::vector<Midpoint> m_midpoints;
    mutable double m_tolerance = 0.0;
    mutable std::vector<Eigen::Vector2d> m_screen; // per call, reused
    mutable std::vector<std::uint8_t> m_visible;
    mutable std::vector<std::uint8_t> m_near; // per piece, under the cursor
};

} // namespace fem::geom
