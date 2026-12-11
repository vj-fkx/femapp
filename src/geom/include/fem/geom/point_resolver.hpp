#pragma once

#include <fem/geom/curve.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/ucs.hpp>

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

namespace fem::geom {

// REQ-005-19, REQ-016-16
enum class SnapMode : std::uint8_t {
    Endpoint,
    Midpoint,
    Intersection,
    Center,
    Perpendicular,
    Tangent,
    Nearest,
};
inline constexpr std::size_t kSnapModes = 7;

// REQ-005-19, 21, 22, 23
struct DraftingSettings
{
    bool objectSnap = true; // F3
    // Per SnapMode; REQ-016-17: endpoint, midpoint, intersection and center
    // on by default.
    std::array<bool, kSnapModes> modes = {true, true, true, true, false, false, false};
    bool gridSnap = false; // F9
    double gridStep = 1.0;
    bool ortho = false; // F8
    // REQ-016-18: polar tracking (F10), at the multiples of the increment.
    bool polar = false;
    double polarIncrementDeg = 90.0;
    double aperturePx = 10.0;

    // REQ-016-19: ortho and polar tracking exclude each other; turning one
    // on turns the other off.
    void setOrtho(bool on) noexcept
    {
        ortho = on;
        polar = polar && !on;
    }
    void setPolar(bool on) noexcept
    {
        polar = on;
        ortho = ortho && !on;
    }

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

// REQ-016-18: where polar tracking caught the cursor, from the last point:
// the angle in degrees in [0, 360), counterclockwise from the x of the work
// plane about its normal (REQ-019-06), and the distance along it.
struct PolarTrack
{
    double angleDeg = 0.0;
    double distance = 0.0;
};

// REQ-018-19 (design 018 §4.3): where an object snap came from: its mode,
// the entity, and the other one of an intersection.
struct SnapSource
{
    SnapMode mode = SnapMode::Endpoint;
    EntityId entity{};
    std::optional<EntityId> other = std::nullopt;

    friend bool operator==(const SnapSource&, const SnapSource&) = default;
};

struct ResolvedPoint
{
    Vec3 point = Vec3::Zero();
    std::optional<SnapMode> snap;                    // set when an object snap was taken
    std::optional<PolarTrack> polar;                 // set when polar tracking caught it
    std::optional<SnapSource> source = std::nullopt; // with the snap
};

// REQ-005-14, 19, 22, 23: the point a click would give.
class PointResolver
{
public:
    // Object snap first, on the entities of visible layers (REQ-016-25);
    // else the cursor on the work plane `plane` (REQ-019-07), or on its
    // parallel through `last` with ortho or polar tracking on; caught by
    // polar tracking (REQ-016-18, 19, without the grid), or else rounded to
    // the grid and constrained by ortho, both in the axes of the plane.
    // std::nullopt when there is neither a snap nor a plane point. The
    // default plane is the XY of the WCS.
    [[nodiscard]] std::optional<ResolvedPoint>
    resolve(const Drawing& drawing, const ScreenView& view, const DraftingSettings& settings,
            const std::optional<Vec3>& last, const WorkPlane& plane = WorkPlane{}) const;

private:
    void refresh(const Drawing& drawing) const;
    // Adds a curve whose approximation has these pieces, its first point at
    // `base` in m_points.
    void addCurve(std::unique_ptr<Curve> curve, const std::vector<Segment>& segments,
                  std::uint32_t base, const std::vector<Vec3>& centers, EntityId entity) const;
    // Projects the points [from, to) of m_points.
    void projectRange(const ScreenView& view, std::size_t from, std::size_t to) const;
    // The parameters of the ends of the piece k of the approximation on its
    // curve, in order, and the parameter of `near` on the piece.
    struct PieceParameters
    {
        double low = 0.0;
        double high = 0.0;
        double start = 0.0;
    };
    [[nodiscard]] PieceParameters parametersOf(std::uint32_t k, const Vec3& near) const;

    // A curve of the drawing, with the points of its approximation:
    // [first, end) in m_points, and its pieces: [firstPiece, endPiece) in
    // m_segments. The box of a curve that is not straight lets its points go
    // unprojected, and its pieces unsearched, when the cursor is far
    // (NFR-016-01).
    struct CachedCurve
    {
        std::unique_ptr<Curve> curve;
        bool straight = true; // a line, or a polyline without arcs
        std::uint32_t first = 0;
        std::uint32_t end = 0;
        std::uint32_t firstPiece = 0;
        std::uint32_t endPiece = 0;
        Box box;
        EntityId entity{};
    };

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
    mutable std::vector<EntityId> m_pointEntity; // per point, its entity (018)
    mutable std::vector<std::array<std::uint32_t, 2>> m_segments;
    mutable std::vector<std::uint32_t> m_endpoints;
    mutable std::vector<Midpoint> m_midpoints;
    // REQ-016-16: the center of each circle, arc and ellipse, and of each arc
    // piece of a polyline, with the pieces of the approximation it is the
    // center of: [first, end) in m_segments; the curve in m_curves, and for
    // a polyline the index of the arc piece.
    struct Center
    {
        Vec3 point = Vec3::Zero();
        std::uint32_t first = 0;
        std::uint32_t end = 0;
        std::uint32_t curve = 0;
        std::uint32_t piece = 0;
    };
    mutable std::vector<Center> m_centers;
    mutable std::vector<CachedCurve> m_curves;
    mutable std::vector<std::uint32_t> m_segmentCurve; // per piece, in m_curves
    mutable double m_tolerance = 0.0;
    mutable std::vector<Eigen::Vector2d> m_screen; // per call, reused
    mutable std::vector<std::uint8_t> m_visible;
    // Per piece: the midpoint and the center it belongs to, if any (indices
    // in m_midpoints and m_centers), so that those of the pieces under the
    // cursor are found without going through all (NFR-016-01).
    mutable std::vector<std::uint32_t> m_pieceMidpoint;
    mutable std::vector<std::uint32_t> m_pieceCenter;
    mutable std::vector<std::uint8_t> m_near;        // per piece, under the cursor
    mutable std::vector<std::uint32_t> m_lastNear;   // the pieces flagged in m_near
    mutable std::vector<std::uint8_t> m_centerUnder; // per center, within a call
    // Per call: the ranges of m_segments left after the curves far from the
    // cursor (NFR-016-01).
    mutable std::vector<std::array<std::uint32_t, 2>> m_search;
    mutable std::vector<std::pair<std::uint32_t, std::uint32_t>> m_pairs; // curves to intersect
};

} // namespace fem::geom
