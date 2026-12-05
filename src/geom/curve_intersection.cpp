#include "detail/segment_contact.hpp"

#include <fem/geom/box_tree.hpp>
#include <fem/geom/curve_algorithms.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <utility>
#include <vector>

// Feature 015 (design §5.2, §5.3): where two curves meet, and where a curve
// meets itself (REQ-015-04).

namespace fem::geom {

namespace {

// A straight piece of a curve, with the parameters of the curve at its ends.
struct Piece
{
    Vec3 a;
    Vec3 b;
    double t0 = 0.0;
    double t1 = 1.0;

    // The parameter of the curve at u in [0, 1] along the piece, the ends
    // exact.
    [[nodiscard]] double at(double u) const { return u == 1.0 ? t1 : t0 + u * (t1 - t0); }
    // Where p projects on the piece, relative to a: u in [0, 1].
    [[nodiscard]] double project(const Vec3& p) const
    {
        const Vec3 d = b - a;
        const double squared = d.squaredNorm();
        return squared > 0.0 ? std::clamp((p - a).dot(d) / squared, 0.0, 1.0) : 0.0;
    }
    [[nodiscard]] Vec3 point(double u) const { return u == 1.0 ? b : a + u * (b - a); }
};

Piece pieceOfLine(const LineCurve& line)
{
    const Interval d = line.domain();
    return {.a = line.start(), .b = line.end(), .t0 = d.t0, .t1 = d.t1};
}

std::vector<Piece> piecesOf(const Curve& curve)
{
    if (curve.kind() == CurveKind::Line) {
        return {pieceOfLine(static_cast<const LineCurve&>(curve))};
    }
    const auto& polyline = static_cast<const PolylineCurve&>(curve);
    const std::span<const double> p = polyline.parameters();
    std::vector<Piece> pieces;
    pieces.reserve(polyline.pieceCount());
    for (std::size_t k = 0; k < polyline.pieceCount(); ++k) {
        const LineCurve line = polyline.pieceAt(k);
        pieces.push_back({.a = line.start(), .b = line.end(), .t0 = p[k], .t1 = p[k + 1]});
    }
    return pieces;
}

Box boxOf(const Piece& piece, double tolerance)
{
    return grown({.min = piece.a.cwiseMin(piece.b), .max = piece.a.cwiseMax(piece.b)}, tolerance);
}

CurveCrossing crossingAt(double first, double second, const Vec3& point)
{
    return {.first = first, .second = second, .point = point};
}

// A piece no longer than the tolerance is a point (design §7).
std::optional<CurveCrossing> intersectPoint(const Piece& point, const Piece& other, bool pointFirst,
                                            double tolerance)
{
    const double u = other.project(point.a);
    const Vec3 on = other.point(u);
    if ((on - point.a).norm() > tolerance) {
        return std::nullopt;
    }
    const Vec3 middle = 0.5 * (point.a + on);
    return pointFirst ? crossingAt(point.t0, other.at(u), middle)
                      : crossingAt(other.at(u), point.t0, middle);
}

// The parameter (0 or 1) of the end of the piece nearer to p.
double nearerEnd(const Piece& piece, const Vec3& p)
{
    return (p - piece.a).squaredNorm() <= (p - piece.b).squaredNorm() ? 0.0 : 1.0;
}

// Design §5.2: the contact of 009 as a crossing or an overlap, the ends not
// yet marked.
LineIntersection intersectPieces(const Piece& p, const Piece& q, double tolerance)
{
    const bool pShort = (p.b - p.a).norm() <= tolerance;
    const bool qShort = (q.b - q.a).norm() <= tolerance;
    if (pShort) {
        return {.crossing = intersectPoint(p, q, true, tolerance), .overlap = std::nullopt};
    }
    if (qShort) {
        return {.crossing = intersectPoint(q, p, false, tolerance), .overlap = std::nullopt};
    }
    const detail::Contact contact = detail::classify(p.a, p.b, q.a, q.b, tolerance);
    switch (contact.kind) {
    case detail::ContactKind::None:
        return {};
    case detail::ContactKind::Crossing:
        // classify sets both splits of a crossing, and one of a T joint.
        return {.crossing = crossingAt(p.at(contact.splitFirst.value_or(0.5)),
                                       q.at(contact.splitSecond.value_or(0.5)), contact.position),
                .overlap = std::nullopt};
    case detail::ContactKind::TJoint:
        if (const std::optional<double> split = contact.splitFirst) {
            return {.crossing = crossingAt(p.at(*split), q.at(nearerEnd(q, contact.position)),
                                           contact.position),
                    .overlap = std::nullopt};
        }
        return {.crossing = crossingAt(p.at(nearerEnd(p, contact.position)),
                                       q.at(contact.splitSecond.value_or(0.5)), contact.position),
                .overlap = std::nullopt};
    case detail::ContactKind::Ends: {
        // The pair of ends that touch: the nearest, the first pair in the
        // order a-a, a-b, b-a, b-b on a tie. Straight on the ends, for the
        // mesher's many joints (design §14).
        const std::array<const Vec3*, 2> pEnds{&p.a, &p.b};
        const std::array<const Vec3*, 2> qEnds{&q.a, &q.b};
        std::size_t bu = 0;
        std::size_t bv = 0;
        double least = (p.a - q.a).squaredNorm();
        for (std::size_t u = 0; u < 2; ++u) {
            for (std::size_t v = 0; v < 2; ++v) {
                const double distance = (*pEnds[u] - *qEnds[v]).squaredNorm();
                if (distance < least) {
                    least = distance;
                    bu = u;
                    bv = v;
                }
            }
        }
        return {.crossing = crossingAt(bu == 0 ? p.t0 : p.t1, bv == 0 ? q.t0 : q.t1,
                                       0.5 * (*pEnds[bu] + *qEnds[bv])),
                .overlap = std::nullopt};
    }
    case detail::ContactKind::Overlap: {
        const double pFrom = p.project(contact.from);
        const double pTo = p.project(contact.to);
        const double qFrom = q.project(contact.from);
        const double qTo = q.project(contact.to);
        return {
            .crossing = std::nullopt,
            .overlap = CurveOverlap{
                .first = {.t0 = p.at(std::min(pFrom, pTo)), .t1 = p.at(std::max(pFrom, pTo))},
                .second = {.t0 = q.at(std::min(qFrom, qTo)), .t1 = q.at(std::max(qFrom, qTo))}}};
    }
    }
    return {};
}

// Appends what intersectPieces found.
void collect(const LineIntersection& found, std::vector<CurveCrossing>& crossings,
             std::vector<CurveOverlap>& overlaps)
{
    if (found.crossing) {
        crossings.push_back(*found.crossing);
    }
    if (found.overlap) {
        overlaps.push_back(*found.overlap);
    }
}

// Overlaps of neighbour pieces that continue each other become one.
std::vector<CurveOverlap> joinOverlaps(const Curve& a, const Curve& b,
                                       std::vector<CurveOverlap> overlaps, double tolerance)
{
    std::ranges::sort(overlaps, {}, [](const CurveOverlap& o) { return o.first.t0; });
    std::vector<CurveOverlap> joined;
    for (const CurveOverlap& o : overlaps) {
        if (!joined.empty()) {
            CurveOverlap& last = joined.back();
            const bool firstTouches =
                (a.point(last.first.t1) - a.point(o.first.t0)).norm() <= tolerance;
            bool secondTouches = false;
            for (const double s : {last.second.t0, last.second.t1}) {
                for (const double t : {o.second.t0, o.second.t1}) {
                    secondTouches = secondTouches || (b.point(s) - b.point(t)).norm() <= tolerance;
                }
            }
            if (firstTouches && secondTouches) {
                last.first.t1 = std::max(last.first.t1, o.first.t1);
                last.second.t0 = std::min(last.second.t0, o.second.t0);
                last.second.t1 = std::max(last.second.t1, o.second.t1);
                continue;
            }
        }
        joined.push_back(o);
    }
    return joined;
}

// Design §5.3, step 5: a point on a shared stretch, its ends included,
// leaves the list of points.
bool onOverlap(const Curve& a, const CurveCrossing& c, const CurveOverlap& o, double tolerance)
{
    return (o.first.t0 <= c.first && c.first <= o.first.t1) ||
           (a.point(o.first.t0) - c.point).norm() <= tolerance ||
           (a.point(o.first.t1) - c.point).norm() <= tolerance;
}

bool atEnd(const Curve& curve, double t, double tolerance)
{
    const Interval d = curve.domain();
    // An end itself needs no length (it would be 0).
    if (t <= d.t0 || d.t1 <= t) {
        return true;
    }
    return length(curve, d.t0, t) <= tolerance || length(curve, t, d.t1) <= tolerance;
}

// Design §5.3, step 6, for every path: the overlaps joined, the points on
// them left out, one point for the points within the tolerance (the smallest
// parameter on a), and the ends marked.
CurveIntersection finish(const Curve& a, const Curve& b, std::vector<CurveCrossing> crossings,
                         std::vector<CurveOverlap> shared, double tolerance)
{
    CurveIntersection out;
    out.overlaps = joinOverlaps(a, b, std::move(shared), tolerance);
    std::ranges::stable_sort(crossings, {}, &CurveCrossing::first);
    for (CurveCrossing& c : crossings) {
        const bool onShared = std::ranges::any_of(
            out.overlaps, [&](const CurveOverlap& o) { return onOverlap(a, c, o, tolerance); });
        const bool repeated = std::ranges::any_of(out.crossings, [&](const CurveCrossing& kept) {
            return (kept.point - c.point).norm() <= tolerance;
        });
        if (onShared || repeated) {
            continue;
        }
        c.firstAtEnd = atEnd(a, c.first, tolerance);
        c.secondAtEnd = atEnd(b, c.second, tolerance);
        out.crossings.push_back(c);
    }
    return out;
}

bool straight(const Curve& curve)
{
    return curve.kind() == CurveKind::Line || curve.kind() == CurveKind::Polyline;
}

// Whether the pieces (or steps) i < j of a curve of n of them share an end.
bool neighbours(std::size_t i, std::size_t j, std::size_t n, bool closed)
{
    return j == i + 1 || (closed && n > 2 && i == 0 && j == n - 1);
}

// ---- The general path (design §5.3) ----

// Design §5.3: the sag of the approximation, a part of the largest side of
// the boxes.
constexpr double kRelativeSag = 1e-3;
constexpr int kMaxGaussNewtonSteps = 60;
// Gauss-Newton has converged when its step moves the points by less than
// this part of the tolerance.
constexpr double kConvergedMove = 1e-2;
// The damping of the normal equations, against the parallel tangents of a
// tangency or an overlap.
constexpr double kDamping = 1e-12;
// Design §5.3, step 5: the points that check an overlap, and the halvings
// that find where it ends inside a step.
constexpr int kOverlapChecks = 8;
constexpr int kOverlapHalvings = 60;

// The polygonal approximation of a curve: the parameters and the points.
struct Steps
{
    std::vector<double> t;
    std::vector<Vec3> points;

    [[nodiscard]] std::size_t count() const { return t.size() - 1; }
};

Steps stepsOf(const Curve& curve, double sag)
{
    Steps steps;
    steps.t = tessellate(curve, sag);
    steps.points.reserve(steps.t.size());
    for (const double t : steps.t) {
        steps.points.push_back(curve.point(t));
    }
    return steps;
}

// The boxes of the steps, grown by `margin`: the curve stays within the sag
// of each chord.
std::vector<Box> boxesOf(const Steps& steps, double margin)
{
    std::vector<Box> boxes;
    boxes.reserve(steps.count());
    for (std::size_t k = 0; k < steps.count(); ++k) {
        const Vec3& a = steps.points[k];
        const Vec3& b = steps.points[k + 1];
        boxes.push_back(grown({.min = a.cwiseMin(b), .max = a.cwiseMax(b)}, margin));
    }
    return boxes;
}

double largestSide(const Box& box)
{
    return (box.max - box.min).maxCoeff();
}

// Design §5.3, step 3: Gauss-Newton on min |A(s) - B(t)|^2 over the steps
// [s0, s1] x [t0, t1], from the closest points of their chords. Gives the
// pair of the least distance seen.
CurveCrossing gaussNewton(const Curve& a, const Steps& as, std::size_t i, const Curve& b,
                          const Steps& bs, std::size_t j, double tolerance, double& distance)
{
    const double s0 = as.t[i];
    const double s1 = as.t[i + 1];
    const double t0 = bs.t[j];
    const double t1 = bs.t[j + 1];
    const detail::ClosestPoints chords =
        detail::closestPoints(as.points[i], as.points[i + 1], bs.points[j], bs.points[j + 1]);
    double s = s0 + chords.s * (s1 - s0);
    double t = t0 + chords.t * (t1 - t0);
    distance = std::numeric_limits<double>::infinity();
    CurveCrossing best;
    bool converged = false;
    for (int step = 0; step < kMaxGaussNewtonSteps; ++step) {
        const CurveDerivatives da = a.derivatives(s);
        const CurveDerivatives db = b.derivatives(t);
        const Vec3 r = da.point - db.point;
        const double d = r.norm();
        if (d < distance) {
            distance = d;
            best = {.first = s, .second = t, .point = 0.5 * (da.point + db.point)};
        }
        if (converged || d == 0.0) {
            break;
        }
        const Vec3& u = da.first;
        const Vec3 v = -db.first;
        const double a11 = u.squaredNorm();
        const double a12 = u.dot(v);
        const double a22 = v.squaredNorm();
        const double mu = kDamping * (a11 + a22);
        const double det = (a11 + mu) * (a22 + mu) - a12 * a12;
        if (!(det > 0.0)) {
            break;
        }
        const double g1 = u.dot(r);
        const double g2 = v.dot(r);
        const double ns = std::clamp(s - ((a22 + mu) * g1 - a12 * g2) / det, s0, s1);
        const double nt = std::clamp(t - ((a11 + mu) * g2 - a12 * g1) / det, t0, t1);
        const double move = std::abs(ns - s) * u.norm() + std::abs(nt - t) * v.norm();
        s = ns;
        t = nt;
        converged = move <= kConvergedMove * tolerance;
    }
    return best;
}

// Design §5.3, step 5: the stretches of a that lie on b.
class OverlapFinder
{
public:
    OverlapFinder(const Curve& a, const Steps& as, const Curve& b, double tolerance)
        : m_a(a)
        , m_as(as)
        , m_b(b)
        , m_tolerance(tolerance)
        , m_vertexOn(as.t.size(), -1)
    {}

    // Whether both ends of the step k of a lie on b.
    [[nodiscard]] bool stepOn(std::size_t k) { return vertexOn(k) && vertexOn(k + 1); }

    // The overlaps of the runs of steps on b, among the steps `marked`.
    [[nodiscard]] std::vector<CurveOverlap> overlaps(const std::vector<bool>& marked)
    {
        std::vector<CurveOverlap> out;
        const std::size_t n = m_as.count();
        std::size_t k = 0;
        while (k < n) {
            if (!marked[k]) {
                ++k;
                continue;
            }
            std::size_t last = k;
            while (last + 1 < n && marked[last + 1]) {
                ++last;
            }
            // Where the overlap ends inside the steps before and after.
            const double s0 = k > 0 ? edge(m_as.t[k], m_as.t[k - 1]) : m_as.t[k];
            const double s1 =
                last + 1 < n ? edge(m_as.t[last + 1], m_as.t[last + 2]) : m_as.t[last + 1];
            if (const auto overlap = check(s0, s1)) {
                out.push_back(*overlap);
            }
            k = last + 1;
        }
        return out;
    }

private:
    [[nodiscard]] bool on(double t) const
    {
        return closestPoint(m_b, m_a.point(t), m_tolerance).distance <= m_tolerance;
    }

    bool vertexOn(std::size_t k)
    {
        if (m_vertexOn[k] < 0) {
            m_vertexOn[k] = on(m_as.t[k]) ? 1 : 0;
        }
        return m_vertexOn[k] == 1;
    }

    // The last t from `inside` (on b) toward `outside` still on b.
    [[nodiscard]] double edge(double inside, double outside) const
    {
        for (int k = 0; k < kOverlapHalvings; ++k) {
            const double mid = 0.5 * (inside + outside);
            if (mid == inside || mid == outside) {
                break;
            }
            (on(mid) ? inside : outside) = mid;
        }
        return inside;
    }

    [[nodiscard]] std::optional<CurveOverlap> check(double s0, double s1) const
    {
        if (!(s0 < s1) || length(m_a, s0, s1) <= m_tolerance) {
            return std::nullopt;
        }
        for (int k = 0; k <= kOverlapChecks; ++k) {
            if (!on(s0 + (s1 - s0) * k / kOverlapChecks)) {
                return std::nullopt;
            }
        }
        double t0 = closestPoint(m_b, m_a.point(s0), m_tolerance).t;
        double t1 = closestPoint(m_b, m_a.point(s1), m_tolerance).t;
        if (t1 < t0) {
            std::swap(t0, t1);
        }
        // A stretch of a closed b that comes back to where it started is
        // all of b.
        if (m_b.closed() && length(m_b, t0, t1) <= m_tolerance) {
            const Interval d = m_b.domain();
            t0 = d.t0;
            t1 = d.t1;
        }
        return CurveOverlap{.first = {.t0 = s0, .t1 = s1}, .second = {.t0 = t0, .t1 = t1}};
    }

    const Curve& m_a;
    const Steps& m_as;
    const Curve& m_b;
    double m_tolerance;
    std::vector<std::int8_t> m_vertexOn; // -1 unknown, 0 off b, 1 on b
};

CurveIntersection generalIntersect(const Curve& a, const Curve& b, double tolerance)
{
    // Steps 1 and 2: the approximations and the pairs of steps that may
    // touch.
    const double sag = kRelativeSag * std::max(largestSide(a.box()), largestSide(b.box()));
    if (!(sag > 0.0)) {
        // Two curves of no extent: a point each.
        std::vector<CurveCrossing> crossings;
        const Vec3 pa = a.point(a.domain().t0);
        const Vec3 pb = b.point(b.domain().t0);
        if ((pa - pb).norm() <= tolerance) {
            crossings.push_back(
                {.first = a.domain().t0, .second = b.domain().t0, .point = 0.5 * (pa + pb)});
        }
        return finish(a, b, std::move(crossings), {}, tolerance);
    }
    const Steps as = stepsOf(a, sag);
    const Steps bs = stepsOf(b, sag);
    const BoxTree tree(boxesOf(bs, sag + tolerance));
    const std::vector<Box> boxes = boxesOf(as, sag + tolerance);

    std::vector<CurveCrossing> crossings;
    OverlapFinder finder(a, as, b, tolerance);
    std::vector<bool> marked(as.count(), false);
    std::vector<std::int32_t> near;
    for (std::size_t i = 0; i < as.count(); ++i) {
        tree.query(boxes[i], near);
        if (!near.empty() && finder.stepOn(i)) {
            marked[i] = true;
        }
        for (const std::int32_t j : near) {
            double distance = 0.0;
            const CurveCrossing c =
                gaussNewton(a, as, i, b, bs, static_cast<std::size_t>(j), tolerance, distance);
            if (distance <= tolerance) {
                crossings.push_back(c);
            }
        }
    }
    return finish(a, b, std::move(crossings), finder.overlaps(marked), tolerance);
}

// ---- The self-intersections ----

// A crossing of two parts of one curve, with the smaller parameter first.
CurveCrossing ordered(CurveCrossing c)
{
    if (c.second < c.first) {
        std::swap(c.first, c.second);
    }
    return c;
}

CurveIntersection straightSelfIntersections(const Curve& curve, double tolerance)
{
    const std::vector<Piece> pieces = piecesOf(curve);
    const std::size_t n = pieces.size();
    std::vector<CurveCrossing> crossings;
    std::vector<CurveOverlap> shared;
    for (std::size_t i = 0; i < n; ++i) {
        const Box box = boxOf(pieces[i], tolerance);
        for (std::size_t j = i + 1; j < n; ++j) {
            if (!overlaps(box, boxOf(pieces[j], 0.0))) {
                continue;
            }
            std::vector<CurveCrossing> found;
            collect(intersectPieces(pieces[i], pieces[j], tolerance), found, shared);
            const bool next = neighbours(i, j, n, curve.closed());
            // The end that neighbours share is no crossing (design §5.3).
            const Vec3& common = j == i + 1 ? pieces[i].b : pieces[i].a;
            for (const CurveCrossing& c : found) {
                if (!next || (c.point - common).norm() > tolerance) {
                    crossings.push_back(ordered(c));
                }
            }
        }
    }
    return finish(curve, curve, std::move(crossings), std::move(shared), tolerance);
}

// Design §5.3: the same process on the steps of the curve itself, without
// overlaps (every step lies on the curve).
CurveIntersection generalSelfIntersections(const Curve& curve, double tolerance)
{
    const double sag = kRelativeSag * largestSide(curve.box());
    if (!(sag > 0.0)) {
        return {};
    }
    const Steps steps = stepsOf(curve, sag);
    const std::size_t n = steps.count();
    const BoxTree tree(boxesOf(steps, sag + tolerance));
    std::vector<CurveCrossing> crossings;
    for (const auto& [pi, pj] : tree.pairs(1)) {
        const auto i = static_cast<std::size_t>(pi);
        const auto j = static_cast<std::size_t>(pj);
        double distance = 0.0;
        const CurveCrossing c = gaussNewton(curve, steps, i, curve, steps, j, tolerance, distance);
        if (distance > tolerance) {
            continue;
        }
        if (neighbours(i, j, n, curve.closed())) {
            // Only a point away from the vertex the steps share.
            const Vec3& common = j == i + 1 ? steps.points[j] : steps.points[0];
            if ((c.point - common).norm() <= tolerance) {
                continue;
            }
        }
        // The same point of the curve twice is no crossing.
        if (length(curve, c.first, c.second) <= tolerance) {
            continue;
        }
        crossings.push_back(ordered(c));
    }
    return finish(curve, curve, std::move(crossings), {}, tolerance);
}

} // namespace

CurveIntersection intersect(const Curve& a, const Curve& b, double tolerance)
{
    if (!straight(a) || !straight(b)) {
        return generalIntersect(a, b, tolerance);
    }
    const std::vector<Piece> first = piecesOf(a);
    const std::vector<Piece> second = piecesOf(b);
    std::vector<CurveCrossing> crossings;
    std::vector<CurveOverlap> shared;
    for (const Piece& p : first) {
        const Box box = boxOf(p, tolerance);
        for (const Piece& q : second) {
            if (overlaps(box, boxOf(q, 0.0))) {
                collect(intersectPieces(p, q, tolerance), crossings, shared);
            }
        }
    }
    return finish(a, b, std::move(crossings), std::move(shared), tolerance);
}

// Design §14: what intersect gives for two lines (finish with one crossing
// or one overlap), without allocating.
LineIntersection intersectLines(const LineCurve& a, const LineCurve& b, double tolerance)
{
    // No test of the boxes, unlike intersect: pieces whose boxes are apart
    // are farther apart than the tolerance, which the contact finds anyway,
    // and the mesher only asks for pairs whose boxes meet.
    const Piece p = pieceOfLine(a);
    const Piece q = pieceOfLine(b);
    LineIntersection found = intersectPieces(p, q, tolerance);
    if (found.crossing) {
        // atEnd, the ends themselves (most of the mesher's contacts) without
        // its virtual calls.
        CurveCrossing& c = *found.crossing;
        c.firstAtEnd = c.first == p.t0 || c.first == p.t1 || atEnd(a, c.first, tolerance);
        c.secondAtEnd = c.second == q.t0 || c.second == q.t1 || atEnd(b, c.second, tolerance);
    }
    return found;
}

CurveIntersection selfIntersections(const Curve& curve, double tolerance)
{
    if (straight(curve)) {
        return straightSelfIntersections(curve, tolerance);
    }
    return generalSelfIntersections(curve, tolerance);
}

} // namespace fem::geom
