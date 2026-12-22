#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/point_resolver.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <numbers>
#include <utility>
#include <variant>

namespace fem::geom {

namespace {

using Vec2 = Eigen::Vector2d;

constexpr double kTiny = 1e-12;
// No midpoint or center for a piece.
constexpr std::uint32_t kNoIndex = std::numeric_limits<std::uint32_t>::max();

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
// intersection, then midpoint, then the modes of 016 in their order.
int rank(SnapMode mode)
{
    switch (mode) {
    case SnapMode::Endpoint:
        return 0;
    case SnapMode::Intersection:
        return 1;
    case SnapMode::Midpoint:
        return 2;
    case SnapMode::Center:
        return 3;
    case SnapMode::Perpendicular:
        return 4;
    case SnapMode::Tangent:
        return 5;
    case SnapMode::Nearest:
        return 6;
    }
    return 7;
}

// Newton's method on a function of t, kept in [low, high]: the t where
// |value| <= `accuracy`, or std::nullopt without convergence. `step` gives
// the value and its slope.
template <typename Step>
std::optional<double> newton(const Step& step, double t, double low, double high, double accuracy)
{
    constexpr int kSteps = 40;
    for (int k = 0; k < kSteps; ++k) {
        const auto [value, slope] = step(t);
        if (std::abs(value) <= accuracy) {
            return t;
        }
        if (!(std::abs(slope) > 0.0) || !std::isfinite(value)) {
            return std::nullopt;
        }
        t = std::clamp(t - value / slope, low, high);
    }
    return std::nullopt;
}

// REQ-016-16 (design §5.6): the points where the lines from `from` touch the
// circle of an arc, `from` taken to the plane of the arc; none from inside
// the circle. Not checked to be on the arc.
std::vector<Vec3> tangentPoints(const ArcCurve& arc, const Vec3& from, double tolerance)
{
    const Vec3& n = arc.frame().z;
    const Vec3 inPlane = from - (from - arc.center()).dot(n) * n;
    const Vec3 away = inPlane - arc.center();
    const double d = away.norm();
    const double r = arc.radius();
    if (!(d > r + tolerance)) {
        return {};
    }
    const Vec3 u = away / d;
    const Vec3 v = n.cross(u);
    const double c = r / d;
    const double s = std::sqrt(std::max(0.0, 1.0 - c * c));
    return {arc.center() + r * (c * u + s * v), arc.center() + r * (c * u - s * v)};
}

// NFR-016-01: whether a box can come within `aperture` pixels of the cursor.
// The projections of its corners bound its own, when they are all in front
// of the eye; otherwise there is no bound, and the answer is yes. An affine
// projection gives the same bound in one step.
bool mayReach(const ScreenView& view, const Box& box, double aperture)
{
    const Eigen::Matrix4d& m = view.viewProjection;
    const double w = m(3, 3);
    if (m.row(3).head<3>().isZero(0.0) && w > kTiny) {
        // An affine projection (orthographic): the box on the screen is the
        // projection of its center, give or take the projection of its
        // half-size through the absolute values of the matrix, in one step
        // instead of eight corners (NFR-016-01).
        const Vec3 center = 0.5 * (box.min + box.max);
        const Vec3 half = 0.5 * (box.max - box.min);
        const Eigen::Matrix<double, 2, 3> linear = m.topLeftCorner<2, 3>();
        const Vec2 mid = (linear * center + m.topRightCorner<2, 1>()) / w;
        const Vec2 reach = (linear.cwiseAbs() * half) / w;
        const Vec2 pixel((mid.x() + 1.0) * 0.5 * view.width, (1.0 - mid.y()) * 0.5 * view.height);
        const Vec2 extent(reach.x() * 0.5 * view.width + aperture,
                          reach.y() * 0.5 * view.height + aperture);
        return std::abs(view.cursor.x() - pixel.x()) <= extent.x() &&
               std::abs(view.cursor.y() - pixel.y()) <= extent.y();
    }
    Vec2 low = Vec2::Constant(std::numeric_limits<double>::infinity());
    Vec2 high = -low;
    for (int k = 0; k < 8; ++k) {
        const Vec3 corner((k & 1) != 0 ? box.max.x() : box.min.x(),
                          (k & 2) != 0 ? box.max.y() : box.min.y(),
                          (k & 4) != 0 ? box.max.z() : box.min.z());
        const auto pixel = project(view, corner);
        if (!pixel) {
            return true;
        }
        low = low.cwiseMin(*pixel);
        high = high.cwiseMax(*pixel);
    }
    const Vec2& c = view.cursor;
    return c.x() >= low.x() - aperture && c.x() <= high.x() + aperture &&
           c.y() >= low.y() - aperture && c.y() <= high.y() + aperture;
}

struct Best
{
    double distancePx = std::numeric_limits<double>::infinity();
    std::optional<ResolvedPoint> point;

    void offer(const ScreenView& view, const Vec3& p, SnapMode mode, double aperturePx,
               EntityId entity, std::optional<EntityId> other = std::nullopt)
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
            point =
                ResolvedPoint{.point = p,
                              .snap = mode,
                              .polar = std::nullopt,
                              .source = SnapSource{.mode = mode, .entity = entity, .other = other}};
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
    m_pointEntity.clear();
    m_endpoints.clear();
    m_midpoints.clear();
    m_centers.clear();
    m_curves.clear();
    m_segmentCurve.clear();
    m_pieceMidpoint.clear();
    m_pieceCenter.clear();
    for (const Entity& entity : drawing.entities()) {
        // REQ-016-25: no snaps on a hidden layer (a locked one keeps them);
        // REQ-018-18: none on a dimension.
        if (!drawing.visible(entity) || isDimension(entity)) {
            continue;
        }
        // REQ-019-23: the edges of a region snap as curves, each one its
        // own, under the id of the region; REQ-019b-20: so do the visible
        // edges of a solid.
        const auto addPiece = [&](EntityShape shape) {
            const Entity piece{.id = entity.id, .shape = std::move(shape)};
            const std::vector<Segment> segments = segmentsOf(piece);
            if (!segments.empty()) {
                addCurve(curveOf(piece), segments, static_cast<std::uint32_t>(m_points.size()),
                         centersOf(piece), entity.id);
            }
        };
        if (const auto* region = std::get_if<RegionEntity>(&entity.shape)) {
            for (const RegionLoop& loop : region->loops) {
                for (const RegionEdge& edge : loop) {
                    addPiece(edgeShape(edge));
                }
            }
            continue;
        }
        // REQ-027-09: and those of a surface.
        if (const SolidShape* body = bodyOf(entity.shape)) {
            for (const EdgeShape& edge : solidEdges(*body)) {
                addPiece(std::visit([](const auto& curve) { return EntityShape(curve); }, edge));
            }
            continue;
        }
        const auto base = static_cast<std::uint32_t>(m_points.size());
        const std::vector<Segment> segments = segmentsOf(entity);
        if (segments.empty()) {
            // A point, or a polyline of fewer than two vertices.
            for (const Vec3& p : verticesOf(entity)) {
                m_endpoints.push_back(static_cast<std::uint32_t>(m_points.size()));
                m_points.push_back(p);
                m_pointEntity.push_back(entity.id);
            }
            continue;
        }
        addCurve(curveOf(entity), segments, base, centersOf(entity), entity.id);
    }
    m_tolerance = drawing.tolerance();
    m_near.assign(m_segments.size(), 0);
    m_lastNear.clear();
    m_centerUnder.assign(m_centers.size(), 0);
}

void PointResolver::addCurve(std::unique_ptr<Curve> owned, const std::vector<Segment>& segments,
                             std::uint32_t base, const std::vector<Vec3>& centers,
                             EntityId entity) const
{
    const Curve& curve = *owned;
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
    m_pointEntity.insert(m_pointEntity.end(), points.size(), entity);
    const auto firstSegment = static_cast<std::uint32_t>(m_segments.size());
    const auto index = static_cast<std::uint32_t>(m_curves.size());
    for (std::uint32_t k = 0; k < segments.size(); ++k) {
        m_segments.push_back({base + k, base + (k + 1) % count});
        m_segmentCurve.push_back(index);
    }
    m_pieceMidpoint.resize(m_segments.size(), kNoIndex);
    m_pieceCenter.resize(m_segments.size(), kNoIndex);
    // The pieces [first, end) belong to the midpoint or center `i`.
    const auto mark = [](std::vector<std::uint32_t>& of, std::uint32_t first, std::uint32_t end,
                         std::size_t i) {
        std::fill(of.begin() + first, of.begin() + end, static_cast<std::uint32_t>(i));
    };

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
        mark(m_pieceMidpoint, mid.first, mid.end, m_midpoints.size());
        m_midpoints.push_back(mid);
    }

    // The centers: of the whole curve, or of each arc piece of a polyline
    // (the pieces of a polyline are the stretches between its breaks).
    if (curve.kind() == CurveKind::Polyline) {
        const auto& polyline = static_cast<const PolylineCurve&>(curve);
        std::size_t next = 0;
        for (std::size_t k = 0; k + 1 < at.size() && next < centers.size(); ++k) {
            if (!polyline.straight(k)) {
                mark(m_pieceCenter, firstSegment + at[k], firstSegment + at[k + 1],
                     m_centers.size());
                m_centers.push_back({.point = centers[next++],
                                     .first = firstSegment + at[k],
                                     .end = firstSegment + at[k + 1],
                                     .curve = index,
                                     .piece = static_cast<std::uint32_t>(k)});
            }
        }
    } else if (!centers.empty()) {
        mark(m_pieceCenter, firstSegment, static_cast<std::uint32_t>(m_segments.size()),
             m_centers.size());
        m_centers.push_back({.point = centers.front(),
                             .first = firstSegment,
                             .end = firstSegment + static_cast<std::uint32_t>(segments.size()),
                             .curve = index,
                             .piece = 0});
    }
    const Box box = straight ? Box{} : curve.box();
    m_curves.push_back({.curve = std::move(owned),
                        .straight = straight,
                        .first = base,
                        .end = base + count,
                        .firstPiece = firstSegment,
                        .endPiece = firstSegment + static_cast<std::uint32_t>(segments.size()),
                        .box = box,
                        .entity = entity});
}

PointResolver::PieceParameters PointResolver::parametersOf(std::uint32_t k, const Vec3& near) const
{
    const Curve& curve = *m_curves[m_segmentCurve[k]].curve;
    double low = closestPoint(curve, m_points[m_segments[k][0]], m_tolerance).t;
    double high = closestPoint(curve, m_points[m_segments[k][1]], m_tolerance).t;
    if (high < low) {
        // The last piece of a closed curve ends at its seam.
        if (curve.closed()) {
            high = curve.domain().t1;
        } else {
            std::swap(low, high);
        }
    }
    const double start = std::clamp(closestPoint(curve, near, m_tolerance).t, low, high);
    return {.low = low, .high = high, .start = start};
}

void PointResolver::projectRange(const ScreenView& view, std::size_t from, std::size_t to) const
{
    for (std::size_t k = from; k < to; ++k) {
        const auto pixel = project(view, m_points[k]);
        m_visible[k] = pixel ? 1 : 0;
        m_screen[k] = pixel.value_or(Vec2::Zero());
    }
}

std::optional<ResolvedPoint> PointResolver::resolve(const Drawing& drawing, const ScreenView& view,
                                                    const DraftingSettings& settings,
                                                    const std::optional<Vec3>& last,
                                                    const WorkPlane& plane) const
{
    // 1. Object snap (REQ-005-19).
    if (settings.objectSnap) {
        refresh(drawing);
        const double aperture = settings.aperturePx;

        // Every vertex projected once (NFR-005-01), but those of a curve
        // that is not straight only when its box comes near the cursor
        // (NFR-016-01); the others are left out as if behind the eye, and
        // their pieces are not searched.
        m_screen.resize(m_points.size());
        m_visible.resize(m_points.size());
        m_search.clear();
        std::size_t next = 0;
        std::uint32_t nextPiece = 0;
        for (const CachedCurve& c : m_curves) {
            if (c.straight) {
                continue;
            }
            projectRange(view, next, c.first);
            if (mayReach(view, c.box, aperture)) {
                projectRange(view, c.first, c.end);
            } else {
                std::fill(m_visible.begin() + c.first, m_visible.begin() + c.end, std::uint8_t{0});
                if (nextPiece < c.firstPiece) {
                    m_search.push_back({nextPiece, c.firstPiece});
                }
                nextPiece = c.endPiece;
            }
            next = c.end;
        }
        projectRange(view, next, m_points.size());
        m_search.push_back({nextPiece, static_cast<std::uint32_t>(m_segments.size())});

        Best best;
        if (settings.isOn(SnapMode::Endpoint)) {
            for (const std::uint32_t k : m_endpoints) {
                if (m_visible[k] != 0 && (m_screen[k] - view.cursor).norm() <= aperture) {
                    best.offer(view, m_points[k], SnapMode::Endpoint, aperture, m_pointEntity[k]);
                }
            }
        }

        // Only the pieces passing under the cursor can have their midpoint or
        // an intersection there.
        // The flags of the last call cleared through its list, not all of
        // them (NFR-016-01).
        for (const std::uint32_t k : m_lastNear) {
            m_near[k] = 0;
        }
        std::vector<std::uint32_t> near;
        for (const auto& [from, to] : m_search) {
            for (std::uint32_t k = from; k < to; ++k) {
                const auto a = m_segments[k][0];
                const auto b = m_segments[k][1];
                if (m_visible[a] != 0 && m_visible[b] != 0 &&
                    distanceToSegment(view.cursor, m_screen[a], m_screen[b]) <= aperture) {
                    near.push_back(k);
                    m_near[k] = 1;
                }
            }
        }
        m_lastNear = near;
        // The midpoints and the centers of the pieces under the cursor, each
        // once and in their order.
        std::vector<std::uint32_t> midpoints;
        std::vector<std::uint32_t> centers;
        for (const std::uint32_t k : near) {
            if (m_pieceMidpoint[k] != kNoIndex) {
                midpoints.push_back(m_pieceMidpoint[k]);
            }
            if (m_pieceCenter[k] != kNoIndex) {
                centers.push_back(m_pieceCenter[k]);
            }
        }
        for (std::vector<std::uint32_t>* list : {&midpoints, &centers}) {
            std::ranges::sort(*list);
            const auto repeated = std::ranges::unique(*list);
            list->erase(repeated.begin(), repeated.end());
        }
        if (settings.isOn(SnapMode::Midpoint)) {
            for (const std::uint32_t i : midpoints) {
                best.offer(view, m_midpoints[i].point, SnapMode::Midpoint, aperture,
                           m_curves[m_segmentCurve[m_midpoints[i].first]].entity);
            }
        }
        if (settings.isOn(SnapMode::Center)) {
            // REQ-016-16: with the cursor on the curve, its center wherever
            // it is (the closest point still wins); or a center within the
            // aperture.
            constexpr double kAnywhere = std::numeric_limits<double>::infinity();
            for (const std::uint32_t i : centers) {
                m_centerUnder[i] = 1;
            }
            for (std::size_t i = 0; i < m_centers.size(); ++i) {
                best.offer(view, m_centers[i].point, SnapMode::Center,
                           m_centerUnder[i] != 0 ? kAnywhere : aperture,
                           m_curves[m_centers[i].curve].entity);
            }
            for (const std::uint32_t i : centers) {
                m_centerUnder[i] = 0;
            }
        }
        // REQ-016-16 (design §5.6): perpendicular and tangent, from the
        // previous point only.
        if (last && settings.isOn(SnapMode::Perpendicular)) {
            for (const std::uint32_t k : near) {
                const Vec3& a = m_points[m_segments[k][0]];
                const Vec3 ab = m_points[m_segments[k][1]] - a;
                const CachedCurve& cached = m_curves[m_segmentCurve[k]];
                if (cached.straight) {
                    // The foot on the piece itself, exactly.
                    const double length2 = ab.squaredNorm();
                    const double s = length2 > 0.0 ? (*last - a).dot(ab) / length2 : -1.0;
                    if (s >= 0.0 && s <= 1.0) {
                        best.offer(view, a + s * ab, SnapMode::Perpendicular, aperture,
                                   cached.entity);
                    }
                    continue;
                }
                // C'(t) . (C(t) - last) = 0 by Newton, from the point of the
                // piece under the cursor, within the piece.
                const Curve& curve = *cached.curve;
                const PieceParameters piece = parametersOf(k, a + 0.5 * ab);
                const auto step = [&](double t) {
                    const CurveDerivatives d = curve.derivatives(t);
                    const double speed = std::max(d.first.norm(), kTiny);
                    const Vec3 away = d.point - *last;
                    return std::pair{d.first.dot(away) / speed,
                                     (d.second.dot(away) + d.first.squaredNorm()) / speed};
                };
                if (const auto t = newton(step, piece.start, piece.low, piece.high, m_tolerance)) {
                    best.offer(view, curve.point(*t), SnapMode::Perpendicular, aperture,
                               cached.entity);
                }
            }
        }
        if (last && settings.isOn(SnapMode::Tangent)) {
            for (const std::uint32_t i : centers) {
                const Center& center = m_centers[i];
                const Curve& curve = *m_curves[center.curve].curve;
                if (curve.kind() == CurveKind::Ellipse) {
                    // ((C(t) - last) x C'(t)) . n = 0 by Newton, on each
                    // piece under the cursor.
                    const Vec3& n = static_cast<const EllipseCurve&>(curve).frame().z;
                    const auto step = [&](double t) {
                        const CurveDerivatives d = curve.derivatives(t);
                        const double speed = std::max(d.first.norm(), kTiny);
                        const Vec3 away = d.point - *last;
                        return std::pair{away.cross(d.first).dot(n) / speed,
                                         away.cross(d.second).dot(n) / speed};
                    };
                    for (std::uint32_t k = center.first; k < center.end; ++k) {
                        if (m_near[k] == 0) {
                            continue;
                        }
                        const Vec3& a = m_points[m_segments[k][0]];
                        const PieceParameters piece =
                            parametersOf(k, 0.5 * (a + m_points[m_segments[k][1]]));
                        if (const auto t =
                                newton(step, piece.start, piece.low, piece.high, m_tolerance)) {
                            best.offer(view, curve.point(*t), SnapMode::Tangent, aperture,
                                       m_curves[center.curve].entity);
                        }
                    }
                    continue;
                }
                // A circle, an arc or an arc piece: exactly, the points on
                // the arc itself.
                const ArcCurve& arc =
                    curve.kind() == CurveKind::Arc
                        ? static_cast<const ArcCurve&>(curve)
                        : static_cast<const PolylineCurve&>(curve).arcAt(center.piece);
                for (const Vec3& p : tangentPoints(arc, *last, m_tolerance)) {
                    if (closestPoint(arc, p, m_tolerance).distance <= m_tolerance) {
                        best.offer(view, p, SnapMode::Tangent, aperture,
                                   m_curves[center.curve].entity);
                    }
                }
            }
        }
        if (settings.isOn(SnapMode::Intersection)) {
            m_pairs.clear();
            for (std::size_t i = 0; i < near.size(); ++i) {
                for (std::size_t j = i + 1; j < near.size(); ++j) {
                    const std::uint32_t ci = m_segmentCurve[near[i]];
                    const std::uint32_t cj = m_segmentCurve[near[j]];
                    if (!m_curves[ci].straight || !m_curves[cj].straight) {
                        // REQ-016-15: the curves themselves, below, each
                        // pair once.
                        m_pairs.emplace_back(std::min(ci, cj), std::max(ci, cj));
                        continue;
                    }
                    // REQ-015-12, 15: the closest points relative to the
                    // first piece.
                    const auto& s = m_segments[near[i]];
                    const auto& t = m_segments[near[j]];
                    const SegmentClosest closest = closestPoints(m_points[s[0]], m_points[s[1]],
                                                                 m_points[t[0]], m_points[t[1]]);
                    if (closest.distance <= m_tolerance) {
                        best.offer(view, 0.5 * (closest.first + closest.second),
                                   SnapMode::Intersection, aperture, m_curves[ci].entity,
                                   m_curves[cj].entity);
                    }
                }
            }
            // REQ-015-04, 016-15: where the curves under the cursor meet, not
            // where their approximations do; a curve with itself, where it
            // crosses itself. Sorted, so that each pair is intersected once
            // without a search per pair (NFR-016-01).
            std::ranges::sort(m_pairs);
            const auto repeated = std::ranges::unique(m_pairs);
            m_pairs.erase(repeated.begin(), repeated.end());
            for (const auto& [ci, cj] : m_pairs) {
                const Curve& a = *m_curves[ci].curve;
                const CurveIntersection found =
                    ci == cj ? selfIntersections(a, m_tolerance)
                             : intersect(a, *m_curves[cj].curve, m_tolerance);
                for (const CurveCrossing& crossing : found.crossings) {
                    best.offer(view, crossing.point, SnapMode::Intersection, aperture,
                               m_curves[ci].entity, m_curves[cj].entity);
                }
            }
        }
        // REQ-016-16 (design §5.6): the nearest point only when no other
        // mode found one, or it would always win. On the piece under the
        // cursor that comes closest on the screen: the point there, on the
        // curve itself when the curve is not straight.
        if (!best.point && settings.isOn(SnapMode::Nearest) && !near.empty()) {
            std::uint32_t closest = near.front();
            double t = 0.0;
            double distance = std::numeric_limits<double>::infinity();
            for (const std::uint32_t k : near) {
                const Vec2& a = m_screen[m_segments[k][0]];
                const Vec2 ab = m_screen[m_segments[k][1]] - a;
                const double length2 = ab.squaredNorm();
                const double s =
                    length2 > 0.0 ? std::clamp((view.cursor - a).dot(ab) / length2, 0.0, 1.0) : 0.0;
                const double d = (view.cursor - (a + s * ab)).norm();
                if (d < distance) {
                    distance = d;
                    closest = k;
                    t = s;
                }
            }
            const Vec3& a = m_points[m_segments[closest][0]];
            const Vec3 onChord = a + t * (m_points[m_segments[closest][1]] - a);
            const CachedCurve& curve = m_curves[m_segmentCurve[closest]];
            const Vec3 p =
                curve.straight ? onChord : closestPoint(*curve.curve, onChord, m_tolerance).point;
            best.offer(view, p, SnapMode::Nearest, std::numeric_limits<double>::infinity(),
                       curve.entity);
        }
        if (best.point) {
            return best.point;
        }
    }

    // 2. The work plane (REQ-019-07, design §5.2), or its parallel through
    // the last point with ortho or polar tracking on. The rest is worked in
    // the axes of the plane, from its origin: in the XY of the WCS, the
    // coordinates of the WCS themselves, exactly.
    const PlaneFrame& axes = plane.axes;
    const auto localDirection = [&axes](const Vec3& v) {
        return Vec3(axes.x.dot(v), axes.y.dot(v), axes.z.dot(v));
    };
    const auto local = [&](const Vec3& w) { return localDirection(Vec3(w - plane.origin)); };
    const auto world = [&](const Vec3& l) {
        return Vec3(plane.origin + l.x() * axes.x + l.y() * axes.y + l.z() * axes.z);
    };
    const std::optional<Vec3> from = last ? std::optional(local(*last)) : std::nullopt;
    const double z = (settings.ortho || settings.polar) && from ? from->z() : 0.0;
    const Vec3 rayOrigin = local(view.rayOrigin);
    const Vec3 rayDirection = localDirection(view.rayDirection);
    if (std::abs(rayDirection.z()) < kTiny) {
        return std::nullopt;
    }
    const double t = (z - rayOrigin.z()) / rayDirection.z();
    if (!view.orthographic && !(t > 0.0)) {
        return std::nullopt;
    }
    Vec3 p = rayOrigin + t * rayDirection;
    p.z() = z;

    // REQ-016-18, 19 (design §5.6): polar tracking, after the object snap
    // and instead of the grid. The multiple of the increment closest to the
    // direction of the cursor; caught when the cursor, on the screen, is
    // within the aperture of its foot on that ray.
    if (settings.polar && from && settings.polarIncrementDeg > 0.0 &&
        std::isfinite(settings.polarIncrementDeg)) {
        const Vec3 delta = p - *from;
        if (delta.x() != 0.0 || delta.y() != 0.0) {
            const double step = settings.polarIncrementDeg * std::numbers::pi / 180.0;
            const double angle = std::round(std::atan2(delta.y(), delta.x()) / step) * step;
            const Vec3 direction(std::cos(angle), std::sin(angle), 0.0);
            const double distance = delta.dot(direction);
            const Vec3 foot = world(*from + distance * direction);
            const auto pixel = project(view, foot);
            if (distance > 0.0 && pixel && (*pixel - view.cursor).norm() <= settings.aperturePx) {
                double degrees = std::fmod(angle * 180.0 / std::numbers::pi, 360.0);
                if (degrees < 0.0) {
                    degrees += 360.0;
                }
                return ResolvedPoint{.point = foot,
                                     .snap = std::nullopt,
                                     .polar =
                                         PolarTrack{.angleDeg = degrees, .distance = distance}};
            }
        }
    }

    // 3. Grid (REQ-005-22).
    if (settings.gridSnap && settings.gridStep > 0.0) {
        p.x() = std::round(p.x() / settings.gridStep) * settings.gridStep;
        p.y() = std::round(p.y() / settings.gridStep) * settings.gridStep;
    }

    // 4. Ortho (REQ-005-23): along x or y of the plane from the last point.
    if (settings.ortho && from) {
        const Vec3 delta = p - *from;
        p = std::abs(delta.x()) >= std::abs(delta.y()) ? Vec3(*from + Vec3(delta.x(), 0.0, 0.0))
                                                       : Vec3(*from + Vec3(0.0, delta.y(), 0.0));
    }
    return ResolvedPoint{.point = world(p), .snap = std::nullopt, .polar = std::nullopt};
}

} // namespace fem::geom
