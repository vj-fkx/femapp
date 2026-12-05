#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/point_resolver.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>

namespace fem::geom {

namespace {

using Vec2 = Eigen::Vector2d;

constexpr double kTiny = 1e-12;

// Pixel of a world point, or std::nullopt behind a perspective camera.
std::optional<Vec2> project(const ScreenView& view, const Vec3& p)
{
    const Eigen::Vector4d clip = view.viewProjection * Eigen::Vector4d(p.x(), p.y(), p.z(), 1.0);
    if (!(clip.w() > kTiny)) {
        return std::nullopt;
    }
    const double x = clip.x() / clip.w();
    const double y = clip.y() / clip.w();
    return Vec2((x + 1.0) * 0.5 * view.width, (1.0 - y) * 0.5 * view.height);
}

double distanceToSegment(const Vec2& p, const Vec2& a, const Vec2& b)
{
    const Vec2 ab = b - a;
    const double length2 = ab.squaredNorm();
    const double t = length2 > 0.0 ? std::clamp((p - a).dot(ab) / length2, 0.0, 1.0) : 0.0;
    return (p - (a + t * ab)).norm();
}

// Ranking of candidates: the closest to the cursor; on a tie, endpoint, then
// intersection, then midpoint.
int rank(SnapMode mode)
{
    switch (mode) {
    case SnapMode::Endpoint:
        return 0;
    case SnapMode::Intersection:
        return 1;
    case SnapMode::Midpoint:
        return 2;
    }
    return 3;
}

struct Best
{
    double distancePx = std::numeric_limits<double>::infinity();
    std::optional<ResolvedPoint> point;

    void offer(const ScreenView& view, const Vec3& p, SnapMode mode, double aperturePx)
    {
        const auto pixel = project(view, p);
        if (!pixel) {
            return;
        }
        const double d = (*pixel - view.cursor).norm();
        if (d > aperturePx) {
            return;
        }
        constexpr double kTiePx = 1e-6;
        const bool better =
            !point || d < distancePx - kTiePx ||
            (d <= distancePx + kTiePx && point->snap && rank(mode) < rank(*point->snap));
        if (better) {
            distancePx = d;
            point = ResolvedPoint{.point = p, .snap = mode};
        }
    }
};

} // namespace

void PointResolver::refresh(const Drawing& drawing) const
{
    if (m_drawing == &drawing && m_revision == drawing.revision()) {
        return;
    }
    m_drawing = &drawing;
    m_revision = drawing.revision();
    m_points.clear();
    m_segments.clear();
    m_endpoints.clear();
    m_midpoints.clear();
    for (const Entity& entity : drawing.entities()) {
        const auto base = static_cast<std::uint32_t>(m_points.size());
        const std::vector<Segment> segments = segmentsOf(entity);
        if (segments.empty()) {
            // A point, or a polyline of fewer than two vertices.
            for (const Vec3& p : verticesOf(entity)) {
                m_endpoints.push_back(static_cast<std::uint32_t>(m_points.size()));
                m_points.push_back(p);
            }
            continue;
        }
        const std::unique_ptr<Curve> curve = curveOf(entity);
        addCurve(*curve, segments, base);
    }
    m_tolerance = drawing.tolerance();
}

void PointResolver::addCurve(const Curve& curve, const std::vector<Segment>& segments,
                             std::uint32_t base) const
{
    // The breaks of a straight curve are points of its approximation.
    const bool straight =
        curve.kind() == CurveKind::Line || (curve.kind() == CurveKind::Polyline &&
                                            !static_cast<const PolylineCurve&>(curve).hasArcs());
    // The points of the approximation; a closed curve does not repeat its
    // start, and its last piece goes back to it.
    std::vector<Vec3> points{segments.front().a};
    for (const Segment& s : segments) {
        points.push_back(s.b);
    }
    if (curve.closed()) {
        points.pop_back();
    }
    const auto count = static_cast<std::uint32_t>(points.size());
    m_points.insert(m_points.end(), points.begin(), points.end());
    const auto firstSegment = static_cast<std::uint32_t>(m_segments.size());
    for (std::uint32_t k = 0; k < segments.size(); ++k) {
        m_segments.push_back({base + k, base + (k + 1) % count});
    }

    // The breaks are among the points of the approximation, in order: the
    // point at each one, found from the previous one on. The end of a closed
    // curve is its start.
    const std::vector<double> breaks = curve.breaks();
    std::vector<std::uint32_t> at;
    at.reserve(breaks.size());
    std::uint32_t j = 0;
    for (std::size_t k = 0; k < breaks.size(); ++k) {
        if (curve.closed() && k + 1 == breaks.size()) {
            at.push_back(count);
            break;
        }
        const Vec3 p = straight ? points[j] : curve.point(breaks[k]);
        std::uint32_t found = j;
        while (found < count && points[found] != p) {
            ++found;
        }
        j = found < count ? found : j;
        at.push_back(j);
        m_endpoints.push_back(base + j);
        j = std::min(j + 1, count - 1);
    }

    // The midpoint of each piece between breaks, by length (design §5.5); on
    // a straight piece, the middle of its ends, as before.
    for (std::size_t k = 0; k + 1 < at.size(); ++k) {
        Midpoint mid{.first = firstSegment + at[k], .end = firstSegment + at[k + 1]};
        if (!straight) {
            const double half = 0.5 * length(curve, breaks[k], breaks[k + 1]);
            mid.point = curve.point(parameterAtLength(curve, breaks[k], half));
        } else {
            mid.point = 0.5 * (points[at[k]] + points[at[k + 1] % count]);
        }
        m_midpoints.push_back(mid);
    }
}

std::optional<ResolvedPoint> PointResolver::resolve(const Drawing& drawing, const ScreenView& view,
                                                    const DraftingSettings& settings,
                                                    const std::optional<Vec3>& last) const
{
    // 1. Object snap (REQ-005-19).
    if (settings.objectSnap) {
        refresh(drawing);
        const double aperture = settings.aperturePx;

        // Every vertex projected once.
        m_screen.resize(m_points.size());
        m_visible.resize(m_points.size());
        for (std::size_t k = 0; k < m_points.size(); ++k) {
            const auto pixel = project(view, m_points[k]);
            m_visible[k] = pixel ? 1 : 0;
            m_screen[k] = pixel.value_or(Vec2::Zero());
        }

        Best best;
        if (settings.isOn(SnapMode::Endpoint)) {
            for (const std::uint32_t k : m_endpoints) {
                if (m_visible[k] != 0 && (m_screen[k] - view.cursor).norm() <= aperture) {
                    best.offer(view, m_points[k], SnapMode::Endpoint, aperture);
                }
            }
        }

        // Only the pieces passing under the cursor can have their midpoint or
        // an intersection there.
        std::vector<const std::array<std::uint32_t, 2>*> near;
        m_near.assign(m_segments.size(), 0);
        for (std::size_t k = 0; k < m_segments.size(); ++k) {
            const auto a = m_segments[k][0];
            const auto b = m_segments[k][1];
            if (m_visible[a] != 0 && m_visible[b] != 0 &&
                distanceToSegment(view.cursor, m_screen[a], m_screen[b]) <= aperture) {
                near.push_back(&m_segments[k]);
                m_near[k] = 1;
            }
        }
        if (settings.isOn(SnapMode::Midpoint)) {
            for (const Midpoint& mid : m_midpoints) {
                const auto first = m_near.begin() + mid.first;
                if (std::find(first, m_near.begin() + mid.end, std::uint8_t{1}) !=
                    m_near.begin() + mid.end) {
                    best.offer(view, mid.point, SnapMode::Midpoint, aperture);
                }
            }
        }
        if (settings.isOn(SnapMode::Intersection)) {
            // REQ-015-12, 15: the closest points relative to the first piece.
            for (std::size_t i = 0; i < near.size(); ++i) {
                for (std::size_t j = i + 1; j < near.size(); ++j) {
                    const auto& s = *near[i];
                    const auto& t = *near[j];
                    const SegmentClosest closest = closestPoints(m_points[s[0]], m_points[s[1]],
                                                                 m_points[t[0]], m_points[t[1]]);
                    if (closest.distance <= m_tolerance) {
                        best.offer(view, 0.5 * (closest.first + closest.second),
                                   SnapMode::Intersection, aperture);
                    }
                }
            }
        }
        if (best.point) {
            return best.point;
        }
    }

    // 2. The plane z = 0, or the height of the last point with ortho on.
    const double z = settings.ortho && last ? last->z() : 0.0;
    if (std::abs(view.rayDirection.z()) < kTiny) {
        return std::nullopt;
    }
    const double t = (z - view.rayOrigin.z()) / view.rayDirection.z();
    if (!view.orthographic && !(t > 0.0)) {
        return std::nullopt;
    }
    Vec3 p = view.rayOrigin + t * view.rayDirection;
    p.z() = z;

    // 3. Grid (REQ-005-22).
    if (settings.gridSnap && settings.gridStep > 0.0) {
        p.x() = std::round(p.x() / settings.gridStep) * settings.gridStep;
        p.y() = std::round(p.y() / settings.gridStep) * settings.gridStep;
    }

    // 4. Ortho (REQ-005-23): along X or Y from the last point.
    if (settings.ortho && last) {
        const Vec3 delta = p - *last;
        p = std::abs(delta.x()) >= std::abs(delta.y()) ? Vec3(*last + Vec3(delta.x(), 0.0, 0.0))
                                                       : Vec3(*last + Vec3(0.0, delta.y(), 0.0));
    }
    return ResolvedPoint{.point = p, .snap = std::nullopt};
}

} // namespace fem::geom
