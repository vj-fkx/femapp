#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/plane_frame.hpp>

#include <tl/expected.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

// Feature 017 (design §5.4; REQ-017-14 to 18): the parameter of a click, the
// cuts, TRIM, EXTEND and the fence.

namespace fem::geom {

namespace {

constexpr double kRelativeSag = 1e-3;
constexpr int kMaxNewtonSteps = 50;
// Newton has converged when its last step moves the point by less than
// this fraction of the tolerance.
constexpr double kConvergedMove = 1e-2;

// The line of a click: its points o + s d, d of unit length.
struct ClickLine
{
    Vec3 origin;
    Vec3 direction;

    // The part of x - origin across the line.
    [[nodiscard]] Vec3 across(const Vec3& x) const
    {
        const Vec3 r = x - origin;
        return r - r.dot(direction) * direction;
    }
    [[nodiscard]] double distance(const Vec3& x) const { return across(x).norm(); }
};

// The best parameter seen: the least distance, and among those within the
// tolerance of it, the smallest t.
class Best
{
public:
    void add(double t, double distance) { m_seen.push_back({.t = t, .distance = distance}); }
    [[nodiscard]] double pick(double tol) const
    {
        double least = std::numeric_limits<double>::infinity();
        for (const auto& [t, distance] : m_seen) {
            least = std::min(least, distance);
        }
        double best = std::numeric_limits<double>::infinity();
        for (const auto& [t, distance] : m_seen) {
            if (distance <= least + tol) {
                best = std::min(best, t);
            }
        }
        return best;
    }

private:
    struct Seen
    {
        double t = 0.0;
        double distance = 0.0;
    };
    std::vector<Seen> m_seen;
};

// Newton on g'(t) = P(C - o) . C', P the projection across the line, kept
// in [ta, tb]; g''(t) = |P C'|^2 + P(C - o) . C''.
void newtonInStep(const Curve& curve, const ClickLine& line, double ta, double tb, double start,
                  double tol, Best& best)
{
    double t = start;
    for (int step = 0; step < kMaxNewtonSteps; ++step) {
        const CurveDerivatives d = curve.derivatives(t);
        const Vec3 r = line.across(d.point);
        const Vec3 tangent = d.first - d.first.dot(line.direction) * line.direction;
        best.add(t, r.norm());
        const double f = r.dot(d.first);
        const double slope = tangent.squaredNorm() + r.dot(d.second);
        if (f == 0.0 || slope <= 0.0) {
            return;
        }
        const double next = std::clamp(t - f / slope, ta, tb);
        const double move = std::abs(next - t) * d.first.norm();
        t = next;
        if (move <= kConvergedMove * tol) {
            best.add(t, line.distance(curve.point(t)));
            return;
        }
    }
}

} // namespace

double pickParameter(const Curve& curve, const Ray& ray, double tol)
{
    const ClickLine line{.origin = ray.origin, .direction = ray.direction.normalized()};
    Best best;
    // The ends and the breaks, where the tangent may jump.
    for (const double t : curve.breaks()) {
        best.add(t, line.distance(curve.point(t)));
    }
    const Box box = curve.box();
    const double diagonal = (box.max - box.min).norm();
    const double sag = kRelativeSag * diagonal;
    if (!(sag > 0.0) || !std::isfinite(sag)) {
        return best.pick(tol);
    }
    // The line as a segment long enough to pass the whole box.
    const Vec3 middle = 0.5 * (box.min + box.max);
    const double reach = (middle - line.origin).norm() + diagonal;
    const Vec3 lineA = line.origin - reach * line.direction;
    const Vec3 lineB = line.origin + reach * line.direction;

    const std::vector<double> t = tessellate(curve, sag);
    std::vector<Vec3> points;
    points.reserve(t.size());
    for (const double tk : t) {
        points.push_back(curve.point(tk));
    }
    std::vector<SegmentClosest> chords;
    chords.reserve(t.size() - 1);
    double bound = std::numeric_limits<double>::infinity();
    for (std::size_t k = 0; k + 1 < t.size(); ++k) {
        chords.push_back(closestPoints(points[k], points[k + 1], lineA, lineB));
        bound = std::min(bound, chords.back().distance);
    }
    for (std::size_t k = 0; k + 1 < t.size(); ++k) {
        if (chords[k].distance <= bound + 2.0 * sag) {
            const double start = t[k] + chords[k].s * (t[k + 1] - t[k]);
            best.add(start, line.distance(curve.point(start)));
            newtonInStep(curve, line, t[k], t[k + 1], start, tol, best);
        }
    }
    return best.pick(tol);
}

// --- The edges --------------------------------------------------------------

EdgeSet::EdgeSet(std::span<const Entity> edges)
{
    for (const Entity& entity : edges) {
        add(entity);
    }
    rebuild();
}

void EdgeSet::add(const Entity& entity)
{
    std::unique_ptr<Curve> curve = curveOf(entity);
    if (curve == nullptr) {
        return;
    }
    const Box box = curve->box();
    m_edges.push_back({.id = entity.id, .curve = std::move(curve), .box = box, .live = true});
}

void EdgeSet::rebuild()
{
    std::erase_if(m_edges, [](const Edge& edge) { return !edge.live; });
    std::vector<Box> boxes;
    boxes.reserve(m_edges.size());
    m_indexed.clear();
    for (std::size_t i = 0; i < m_edges.size(); ++i) {
        boxes.push_back(m_edges[i].box);
        m_indexed.push_back(i);
    }
    m_tree = BoxTree(boxes);
    m_beside.clear();
}

void EdgeSet::update(std::span<const EntityId> removed, std::span<const Entity> added)
{
    for (Edge& edge : m_edges) {
        if (std::ranges::find(removed, edge.id) != removed.end()) {
            edge.live = false;
        }
    }
    for (const Entity& entity : added) {
        const std::size_t before = m_edges.size();
        add(entity);
        if (m_edges.size() > before) {
            m_beside.push_back(before);
        }
    }
    if (m_beside.size() > kRebuildAbove) {
        rebuild();
    }
}

std::size_t EdgeSet::size() const noexcept
{
    return static_cast<std::size_t>(
        std::ranges::count_if(m_edges, [](const Edge& edge) { return edge.live; }));
}

std::size_t EdgeSet::pending() const noexcept
{
    return m_beside.size();
}

std::optional<Box> EdgeSet::box() const
{
    std::optional<Box> out;
    for (const Edge& edge : m_edges) {
        if (!edge.live) {
            continue;
        }
        out = out ? Box{.min = out->min.cwiseMin(edge.box.min),
                        .max = out->max.cwiseMax(edge.box.max)}
                  : edge.box;
    }
    return out;
}

std::vector<double> EdgeSet::cutsOf(EntityId self, const Curve& curve, double tol) const
{
    struct Cut
    {
        double t = 0.0;
        Vec3 point = Vec3::Zero();
    };
    std::vector<Cut> cuts;
    const auto meet = [&](const Edge& edge) {
        if (!edge.live || edge.id == self) {
            return;
        }
        const CurveIntersection found = intersect(curve, *edge.curve, tol);
        for (const CurveCrossing& crossing : found.crossings) {
            cuts.push_back({.t = crossing.first, .point = crossing.point});
        }
        for (const CurveOverlap& overlap : found.overlaps) {
            cuts.push_back({.t = overlap.first.t0, .point = curve.point(overlap.first.t0)});
            cuts.push_back({.t = overlap.first.t1, .point = curve.point(overlap.first.t1)});
        }
    };
    const Box box = grown(curve.box(), tol);
    std::vector<std::int32_t> near;
    m_tree.query(box, near);
    for (const std::int32_t k : near) {
        meet(m_edges[m_indexed[static_cast<std::size_t>(k)]]);
    }
    for (const std::size_t k : m_beside) {
        if (overlaps(box, grown(m_edges[k].box, tol))) {
            meet(m_edges[k]);
        }
    }

    std::ranges::sort(cuts, {}, &Cut::t);
    std::vector<double> out;
    std::optional<Vec3> last;
    for (const Cut& cut : cuts) {
        if (last && (cut.point - *last).norm() <= tol) {
            continue;
        }
        out.push_back(cut.t);
        last = cut.point;
    }
    // On a closed curve the last cut may be the first one, across the seam.
    if (curve.closed() && out.size() > 1 &&
        (curve.point(out.back()) - curve.point(out.front())).norm() <= tol) {
        out.pop_back();
    }
    return out;
}

// --- TRIM ---------------------------------------------------------------------

tl::expected<TrimResult, TrimError> trimAt(const Entity& entity, double pick, const EdgeSet& edges,
                                           double tol)
{
    const std::unique_ptr<Curve> curve = curveOf(entity);
    if (curve == nullptr) {
        return tl::unexpected(TrimError::NoCut);
    }
    const Interval domain = curve->domain();
    std::vector<double> cuts = edges.cutsOf(entity.id, *curve, tol);

    if (!curve->closed()) {
        // A cut at an end splits nothing.
        const Vec3 start = curve->point(domain.t0);
        const Vec3 end = curve->point(domain.t1);
        std::erase_if(cuts, [&](double t) {
            const Vec3 p = curve->point(t);
            return (p - start).norm() <= tol || (p - end).norm() <= tol;
        });
        if (cuts.empty()) {
            return tl::unexpected(TrimError::NoCut);
        }
        TrimResult result;
        const auto right = std::ranges::upper_bound(cuts, pick);
        if (right != cuts.begin()) {
            result.kept.push_back(pieceOf(entity, domain.t0, *std::prev(right)));
        }
        if (right != cuts.end()) {
            result.kept.push_back(pieceOf(entity, *right, domain.t1));
        }
        return result;
    }

    if (cuts.empty()) {
        return tl::unexpected(TrimError::NoCut);
    }
    if (cuts.size() < 2) {
        return tl::unexpected(TrimError::OneCutOnClosed);
    }
    // The cuts next to the pick, around the seam when needed; the part kept
    // goes from the one after it to the one before it.
    const auto right = std::ranges::upper_bound(cuts, pick);
    const double before = right == cuts.begin() ? cuts.back() : *std::prev(right);
    const double after = right == cuts.end() ? cuts.front() : *right;
    return TrimResult{.kept = {pieceOf(entity, after, before)}};
}

// --- EXTEND -------------------------------------------------------------------

namespace {

constexpr double kTwoPi = 2.0 * std::numbers::pi;

// An angle in [0, 2 pi).
double normalizedAngle(double angle)
{
    const double r = std::fmod(angle, kTwoPi);
    return r < 0.0 ? r + kTwoPi : r;
}

// What an end needs to go on: the entity, the edges and how far the straight
// way reaches.
struct Way
{
    EntityId self{};
    const EdgeSet& edges;
    double reach = 0.0;
    double tol = 0.0;
};

// The arc from `from` about `center`, counterclockwise about `normal`.
std::unique_ptr<Curve> arcFrom(const Vec3& center, const Vec3& normal, const Vec3& from,
                               double sweep)
{
    const PlaneFrame frame = planeFrame(normal);
    const Vec3 r = from - center;
    return std::make_unique<ArcCurve>(center, r.norm(), normal,
                                      std::atan2(r.dot(frame.y), r.dot(frame.x)), sweep);
}

// The parameter of the first edge met on `way` (a curve that starts at the
// end and goes outward), more than tol past its start. `wraps`: the way ends
// where the entity starts again (the rest of a circle or an ellipse), and
// reaching that would close it.
std::optional<double> firstBoundary(const Curve& way, bool wraps, const Way& w)
{
    const Interval domain = way.domain();
    const Vec3 from = way.point(domain.t0);
    const Vec3 far = way.point(domain.t1);
    for (const double t : w.edges.cutsOf(w.self, way, w.tol)) {
        const Vec3 p = way.point(t);
        if ((p - from).norm() <= w.tol || (wraps && (p - far).norm() <= w.tol)) {
            continue;
        }
        return t;
    }
    return std::nullopt;
}

// The end `from` straight on, away from `behind`: the new end.
tl::expected<Vec3, TrimError> straightOn(const Vec3& from, const Vec3& behind, const Way& w)
{
    const Vec3 along = from - behind;
    if (along.norm() <= w.tol) {
        return tl::unexpected(TrimError::NotExtendable);
    }
    const LineCurve way(from, from + w.reach * along.normalized());
    const std::optional<double> t = firstBoundary(way, false, w);
    if (!t) {
        return tl::unexpected(TrimError::NoBoundary);
    }
    return way.point(*t);
}

tl::expected<EntityShape, TrimError> extendLine(const LineEntity& line, bool atEnd, const Way& w)
{
    return straightOn(atEnd ? line.end : line.start, atEnd ? line.start : line.end, w)
        .map([&](const Vec3& point) -> EntityShape {
            LineEntity out = line;
            (atEnd ? out.end : out.start) = point;
            return out;
        });
}

tl::expected<EntityShape, TrimError> extendArc(const ArcEntity& arc, const Curve& curve, bool atEnd,
                                               const Way& w)
{
    const Interval domain = curve.domain();
    // Past the start the arc goes on clockwise: counterclockwise about -n.
    const std::unique_ptr<Curve> way =
        arcFrom(arc.center, atEnd ? arc.normal : Vec3(-arc.normal),
                curve.point(atEnd ? domain.t1 : domain.t0), kTwoPi - (domain.t1 - domain.t0));
    const std::optional<double> t = firstBoundary(*way, true, w);
    if (!t) {
        return tl::unexpected(TrimError::NoBoundary);
    }
    const double gained = *t - way->domain().t0;
    ArcEntity out = arc;
    if (atEnd) {
        out.endAngle = normalizedAngle(domain.t1 + gained);
    } else {
        out.startAngle = normalizedAngle(domain.t0 - gained);
    }
    return out;
}

tl::expected<EntityShape, TrimError> extendEllipse(const EllipseEntity& ellipse, const Curve& curve,
                                                   bool atEnd, const Way& w)
{
    const Interval domain = curve.domain();
    const double rest = kTwoPi - (domain.t1 - domain.t0);
    // With the normal turned over the ellipse is the same, with t -> -t:
    // past the start, its parameter goes up.
    const EllipseCurve way = atEnd ? EllipseCurve(ellipse.center, ellipse.majorAxis, ellipse.ratio,
                                                  ellipse.normal, domain.t1, rest)
                                   : EllipseCurve(ellipse.center, ellipse.majorAxis, ellipse.ratio,
                                                  -ellipse.normal, -domain.t0, rest);
    const std::optional<double> t = firstBoundary(way, true, w);
    if (!t) {
        return tl::unexpected(TrimError::NoBoundary);
    }
    const double gained = *t - way.domain().t0;
    EllipseEntity out = ellipse;
    if (atEnd) {
        out.endParameter = normalizedAngle(domain.t1 + gained);
    } else {
        out.startParameter = normalizedAngle(domain.t0 - gained);
    }
    return out;
}

tl::expected<EntityShape, TrimError> extendPolyline(const PolylineEntity& polyline, bool atEnd,
                                                    const Way& w)
{
    const std::size_t n = polyline.vertices.size();
    const std::size_t piece = atEnd ? n - 2 : 0;
    const std::size_t endIndex = atEnd ? n - 1 : 0;
    const Vec3& end = polyline.vertices[endIndex];
    const Vec3& other = polyline.vertices[atEnd ? n - 2 : 1];
    const double stored = piece < polyline.bulges.size() ? polyline.bulges[piece] : 0.0;
    // The bulge of the piece from the other vertex to the end.
    const double bulge = atEnd ? stored : -stored;

    PolylineEntity out = polyline;
    if (bulge == 0.0) {
        return straightOn(end, other, w).map([&](const Vec3& point) -> EntityShape {
            out.vertices[endIndex] = point;
            return out;
        });
    }
    const Vec3 chord = end - other;
    const double length = chord.norm();
    if (length <= w.tol) {
        return tl::unexpected(TrimError::NotExtendable);
    }
    // The circle of the piece: the center to the left of the chord when it
    // turns counterclockwise about the normal (sweep in (0, pi)).
    const double sweep = 4.0 * std::atan(bulge);
    const Vec3 normal = polyline.normal.normalized();
    const Vec3 center = 0.5 * (other + end) +
                        (length / (2.0 * std::tan(0.5 * sweep))) * normal.cross(chord) / length;
    const std::unique_ptr<Curve> way =
        arcFrom(center, sweep > 0.0 ? normal : Vec3(-normal), end, kTwoPi - std::abs(sweep));
    const std::optional<double> t = firstBoundary(*way, true, w);
    if (!t) {
        return tl::unexpected(TrimError::NoBoundary);
    }
    const double grown = std::abs(sweep) + (*t - way->domain().t0);
    const double newBulge = std::copysign(std::tan(0.25 * grown), sweep);
    out.vertices[endIndex] = way->point(*t);
    out.bulges[piece] = atEnd ? newBulge : -newBulge;
    return out;
}

} // namespace

tl::expected<EntityShape, TrimError> extendAt(const Entity& entity, double pick,
                                              const EdgeSet& edges, double tol)
{
    const std::unique_ptr<Curve> curve = curveOf(entity);
    if (curve == nullptr || curve->closed() || std::holds_alternative<SplineEntity>(entity.shape)) {
        return tl::unexpected(TrimError::NotExtendable);
    }
    const std::optional<Box> around = edges.box();
    if (!around) {
        return tl::unexpected(TrimError::NoBoundary);
    }
    const Interval domain = curve->domain();
    const bool atEnd = length(*curve, domain.t0, pick) >= length(*curve, pick, domain.t1);
    const Box own = curve->box();
    const Vec3 low = around->min.cwiseMin(own.min);
    const Vec3 high = around->max.cwiseMax(own.max);
    const Way way{
        .self = entity.id, .edges = edges, .reach = (high - low).norm() + 2.0 * tol, .tol = tol};
    return std::visit(
        [&](const auto& shape) -> tl::expected<EntityShape, TrimError> {
            using Shape = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<Shape, LineEntity>) {
                return extendLine(shape, atEnd, way);
            } else if constexpr (std::is_same_v<Shape, ArcEntity>) {
                return extendArc(shape, *curve, atEnd, way);
            } else if constexpr (std::is_same_v<Shape, EllipseEntity>) {
                return extendEllipse(shape, *curve, atEnd, way);
            } else if constexpr (std::is_same_v<Shape, PolylineEntity>) {
                return extendPolyline(shape, atEnd, way);
            } else {
                return tl::unexpected(TrimError::NotExtendable);
            }
        },
        entity.shape);
}

// --- The fence ----------------------------------------------------------------

namespace {

// Rays closer than this to parallel (the sine of their angle) are those of
// an orthographic view.
constexpr double kParallel = 1e-9;
constexpr int kMaxBisections = 200;

// The surface between two click rays, in the plane they span: the strip
// between them (orthographic) or the wedge from the eye (perspective).
class Fence
{
public:
    [[nodiscard]] static std::optional<Fence> between(const Ray& a, const Ray& b)
    {
        const Vec3 da = a.direction.normalized();
        const Vec3 db = b.direction.normalized();
        const Vec3 normal = da.cross(db);
        if (normal.norm() > kParallel) {
            return Fence(a.origin, da, db, normal.normalized(), false);
        }
        // Orthographic: across the rays, from a to b.
        const Vec3 w = b.origin - a.origin;
        const Vec3 across = w - w.dot(da) * da;
        if (!(across.norm() > 0.0)) {
            return std::nullopt;
        }
        return Fence(a.origin, da, across, da.cross(across).normalized(), true);
    }

    // The signed distance from the plane.
    [[nodiscard]] double height(const Vec3& x) const { return m_normal.dot(x - m_origin); }

    // Where a point of the plane lies along the fence, from 0 (on a) to 1
    // (on b); std::nullopt outside it by more than tol.
    [[nodiscard]] std::optional<double> along(const Vec3& x, double tol) const
    {
        const Vec3 r = x - m_origin;
        if (m_parallel) {
            const double size = m_second.norm();
            const double s = r.dot(m_second) / (size * size);
            if (s * size < -tol || (s - 1.0) * size > tol) {
                return std::nullopt;
            }
            return std::clamp(s, 0.0, 1.0);
        }
        // r = alpha da + beta db, with alpha and beta >= 0 in the wedge.
        const double c = m_first.dot(m_second);
        const double p = r.dot(m_first);
        const double q = r.dot(m_second);
        const double det = 1.0 - c * c;
        const double alpha = (p - c * q) / det;
        const double beta = (q - c * p) / det;
        if (alpha < -tol || beta < -tol || !(alpha + beta > tol)) {
            return std::nullopt;
        }
        return std::clamp(beta / (alpha + beta), 0.0, 1.0);
    }

private:
    Fence(Vec3 origin, Vec3 first, Vec3 second, Vec3 normal, bool parallel)
        : m_origin(std::move(origin))
        , m_first(std::move(first))
        , m_second(std::move(second))
        , m_normal(std::move(normal))
        , m_parallel(parallel)
    {}

    Vec3 m_origin;
    Vec3 m_first;  // the direction of a
    Vec3 m_second; // the direction of b, or from a to b across them (orthographic)
    Vec3 m_normal;
    bool m_parallel = false;
};

// The root of the height in [lo, hi], where it changes sign, by bisection.
double rootIn(const Curve& curve, const Fence& fence, double lo, double hi, double atLo)
{
    for (int step = 0; step < kMaxBisections; ++step) {
        const double mid = 0.5 * (lo + hi);
        if (mid <= lo || mid >= hi) {
            break;
        }
        const double h = fence.height(curve.point(mid));
        if (h == 0.0) {
            return mid;
        }
        if ((h < 0.0) == (atLo < 0.0)) {
            lo = mid;
            atLo = h;
        } else {
            hi = mid;
        }
    }
    return 0.5 * (lo + hi);
}

// The parameter of the first crossing of the curve along the fence.
std::optional<double> firstCrossing(const Curve& curve, const Fence& fence, double tol)
{
    const Box box = curve.box();
    bool below = false;
    bool above = false;
    for (unsigned corner = 0; corner < 8; ++corner) {
        const Vec3 x((corner & 1U) != 0 ? box.max.x() : box.min.x(),
                     (corner & 2U) != 0 ? box.max.y() : box.min.y(),
                     (corner & 4U) != 0 ? box.max.z() : box.min.z());
        const double h = fence.height(x);
        below = below || h <= tol;
        above = above || h >= -tol;
    }
    const double sag = kRelativeSag * (box.max - box.min).norm();
    if (!below || !above || !(sag > 0.0) || !std::isfinite(sag)) {
        return std::nullopt;
    }
    const std::vector<double> t = tessellate(curve, sag);
    std::vector<double> h;
    h.reserve(t.size());
    for (const double tk : t) {
        h.push_back(fence.height(curve.point(tk)));
    }
    std::optional<double> best;
    double bestAlong = std::numeric_limits<double>::infinity();
    const auto consider = [&](double root) {
        const std::optional<double> place = fence.along(curve.point(root), tol);
        if (place && *place < bestAlong) {
            bestAlong = *place;
            best = root;
        }
    };
    for (std::size_t k = 0; k < t.size(); ++k) {
        // On the plane at a point of the approximation: a crossing only if
        // the curve goes from one side to the other there.
        if (h[k] == 0.0) {
            if (k > 0 && k + 1 < t.size() && h[k - 1] * h[k + 1] < 0.0) {
                consider(t[k]);
            }
        } else if (k + 1 < t.size() && h[k] * h[k + 1] < 0.0) {
            consider(rootIn(curve, fence, t[k], t[k + 1], h[k]));
        }
    }
    return best;
}

} // namespace

std::vector<std::pair<EntityId, double>> fenceCrossings(const Drawing& drawing, const Ray& a,
                                                        const Ray& b)
{
    std::vector<std::pair<EntityId, double>> out;
    const std::optional<Fence> fence = Fence::between(a, b);
    if (!fence) {
        return out;
    }
    const double tol = drawing.tolerance();
    for (const Entity& entity : drawing.entities()) {
        if (!drawing.editable(entity)) {
            continue;
        }
        const std::unique_ptr<Curve> curve = curveOf(entity);
        if (curve == nullptr) {
            continue;
        }
        if (const std::optional<double> t = firstCrossing(*curve, *fence, tol)) {
            out.emplace_back(entity.id, *t);
        }
    }
    return out;
}

} // namespace fem::geom
