#include "detail/segment_contact.hpp"

#include <fem/geom/box_tree.hpp>
#include <fem/geom/curve_algorithms.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <utility>
#include <vector>

// Feature 015 (design §5.2, §5.3): where two curves meet, and where a curve
// meets itself (REQ-015-04). Feature 016 (design §5.3): exact for the arcs
// with the lines, the polylines and other arcs.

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

// A piece of a line, a polyline or an arc: straight, or an arc whose angle
// maps linearly on [t0, t1] of the curve (design 016 §5.2). `piece` has the
// ends and their parameters in both cases.
struct Element
{
    Piece piece;
    const ArcCurve* arc = nullptr;
    bool identity = false; // the arc is the curve itself: t is the angle

    // The parameter of the curve at an angle of the arc, the ends exact.
    [[nodiscard]] double at(double angle) const
    {
        if (identity) {
            return angle;
        }
        const Interval d = arc->domain();
        if (angle <= d.t0) {
            return piece.t0;
        }
        if (angle >= d.t1) {
            return piece.t1;
        }
        return std::min(piece.t0 + (angle - d.t0) / arc->sweep() * (piece.t1 - piece.t0), piece.t1);
    }
};

// The elements of a line, a polyline or an arc, in order.
std::vector<Element> elementsOf(const Curve& curve)
{
    if (curve.kind() == CurveKind::Line) {
        return {{.piece = pieceOfLine(static_cast<const LineCurve&>(curve))}};
    }
    if (curve.kind() == CurveKind::Arc) {
        const auto& arc = static_cast<const ArcCurve&>(curve);
        const Interval d = arc.domain();
        return {{.piece = {.a = arc.point(d.t0), .b = arc.point(d.t1), .t0 = d.t0, .t1 = d.t1},
                 .arc = &arc,
                 .identity = true}};
    }
    const auto& polyline = static_cast<const PolylineCurve&>(curve);
    const std::span<const double> p = polyline.parameters();
    std::vector<Element> elements;
    elements.reserve(polyline.pieceCount());
    for (std::size_t k = 0; k < polyline.pieceCount(); ++k) {
        const LineCurve line = polyline.pieceAt(k);
        elements.push_back(
            {.piece = {.a = line.start(), .b = line.end(), .t0 = p[k], .t1 = p[k + 1]},
             .arc = polyline.straight(k) ? nullptr : &polyline.arcAt(k)});
    }
    return elements;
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
            // On b by the parameters: the two stretches of an overlap across
            // the seam of a closed b meet there in space, but are not one
            // interval of b (feature 016, design §5.3).
            bool secondTouches = false;
            for (const double s : {last.second.t0, last.second.t1}) {
                for (const double t : {o.second.t0, o.second.t1}) {
                    secondTouches =
                        secondTouches || length(b, std::min(s, t), std::max(s, t)) <= tolerance;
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

// The curves of the exact paths: lines, polylines (with arcs or not) and
// arcs.
bool exact(const Curve& curve)
{
    const CurveKind kind = curve.kind();
    return kind == CurveKind::Line || kind == CurveKind::Polyline || kind == CurveKind::Arc;
}

// Whether a curve of the exact paths has an arc.
bool hasArc(const Curve& curve)
{
    return curve.kind() == CurveKind::Arc || (curve.kind() == CurveKind::Polyline &&
                                              static_cast<const PolylineCurve&>(curve).hasArcs());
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

// A stretch [t0, t1] of a curve and its chord.
struct Stretch
{
    double t0 = 0.0;
    double t1 = 0.0;
    Vec3 p0 = Vec3::Zero();
    Vec3 p1 = Vec3::Zero();
};

Stretch stepOf(const Steps& steps, std::size_t i)
{
    return {
        .t0 = steps.t[i], .t1 = steps.t[i + 1], .p0 = steps.points[i], .p1 = steps.points[i + 1]};
}

// Design §5.3, step 3: Gauss-Newton on min |A(s) - B(t)|^2 over the
// stretches [s0, s1] x [t0, t1], from the closest points of their chords.
// Gives the pair of the least distance seen.
CurveCrossing gaussNewton(const Curve& a, const Stretch& sa, const Curve& b, const Stretch& sb,
                          double tolerance, double& distance)
{
    const double s0 = sa.t0;
    const double s1 = sa.t1;
    const double t0 = sb.t0;
    const double t1 = sb.t1;
    const detail::ClosestPoints chords = detail::closestPoints(sa.p0, sa.p1, sb.p0, sb.p1);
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

// The parts a step is split into when it has a crossing.
constexpr int kGrazingParts = 8;

// Whether the crossings c and d are two: the curves part by more than the
// tolerance between them (not one touch, as along a tangent).
bool apart(const Curve& a, const Curve& b, const CurveCrossing& c, const CurveCrossing& d,
           double tolerance)
{
    const Vec3 pa = a.point(0.5 * (c.first + d.first));
    const Vec3 pb = b.point(0.5 * (c.second + d.second));
    return (pa - pb).norm() > tolerance;
}

// The stretch `whole` of `curve` cut into kGrazingParts, the part k.
Stretch partOf(const Curve& curve, const Stretch& whole, int k)
{
    const double dt = (whole.t1 - whole.t0) / kGrazingParts;
    const bool first = k == 0;
    const bool last = k + 1 == kGrazingParts;
    const double t0 = first ? whole.t0 : whole.t0 + k * dt;
    const double t1 = last ? whole.t1 : whole.t0 + (k + 1) * dt;
    return {.t0 = t0,
            .t1 = t1,
            .p0 = first ? whole.p0 : curve.point(t0),
            .p1 = last ? whole.p1 : curve.point(t1)};
}

// Design §5.3, step 3: the crossings of the steps i of a and j of b. A
// curve that grazes the other may cross it twice within one pair of steps,
// the two within the sag of each other, where the chords cannot tell them
// apart and Gauss-Newton may stop at either crossing or at the least
// distance between them. So when the pair comes within the sag, the shorter
// of the two steps (both hold the crossings) is cut into kGrazingParts and
// each part is searched; a crossing counts when the curves part between it
// and the others of the pair.
void stepCrossings(const Curve& a, const Steps& as, std::size_t i, const Curve& b, const Steps& bs,
                   std::size_t j, double sag, double tolerance, std::vector<CurveCrossing>& out)
{
    const Stretch sa = stepOf(as, i);
    const Stretch sb = stepOf(bs, j);
    double distance = 0.0;
    const CurveCrossing first = gaussNewton(a, sa, b, sb, tolerance, distance);
    if (distance > sag + tolerance) {
        return;
    }
    const std::size_t begin = out.size();
    if (distance <= tolerance) {
        out.push_back(first);
    }
    const bool cutA = (sa.p1 - sa.p0).squaredNorm() <= (sb.p1 - sb.p0).squaredNorm();
    for (int k = 0; k < kGrazingParts; ++k) {
        const CurveCrossing c = cutA ? gaussNewton(a, partOf(a, sa, k), b, sb, tolerance, distance)
                                     : gaussNewton(a, sa, b, partOf(b, sb, k), tolerance, distance);
        if (distance > tolerance) {
            continue;
        }
        const bool another =
            std::all_of(out.begin() + static_cast<std::ptrdiff_t>(begin), out.end(),
                        [&](const CurveCrossing& kept) { return apart(a, b, kept, c, tolerance); });
        if (another) {
            out.push_back(c);
        }
    }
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
            stepCrossings(a, as, i, b, bs, static_cast<std::size_t>(j), sag, tolerance, crossings);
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
    std::vector<CurveCrossing> found;
    for (const auto& [pi, pj] : tree.pairs(1)) {
        const auto i = static_cast<std::size_t>(pi);
        const auto j = static_cast<std::size_t>(pj);
        found.clear();
        stepCrossings(curve, steps, i, curve, steps, j, sag, tolerance, found);
        for (const CurveCrossing& c : found) {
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
    }
    return finish(curve, curve, std::move(crossings), {}, tolerance);
}

// ---- The exact paths of the arcs (feature 016, design §5.3) ----

constexpr double kTwoPi = 2.0 * std::numbers::pi;

// The angle in [0, 2 pi) from `from` to `angle`, counterclockwise.
double turn(double angle, double from)
{
    const double u = std::fmod(angle - from, kTwoPi);
    return u < 0.0 ? u + kTwoPi : u;
}

// The parameter of the arc at the angle `angle` of its circle; an angle
// within `tolerance` (along the circle) before the start or past the end
// gives that end, the start first (so the seam of a circle is its start);
// nullopt off the arc.
std::optional<double> arcParameter(const ArcCurve& arc, double angle, double tolerance)
{
    const Interval d = arc.domain();
    const double u = turn(angle, d.t0);
    const double slack = tolerance / arc.radius();
    if (kTwoPi - u <= slack) {
        return d.t0;
    }
    if (u <= arc.sweep()) {
        return std::min(d.t0 + u, d.t1);
    }
    if (u - arc.sweep() <= slack) {
        return d.t1;
    }
    return std::nullopt;
}

// The angle of v (relative to the center) in the axes of the arc.
double angleOf(const ArcCurve& arc, const Vec3& v)
{
    return std::atan2(v.dot(arc.frame().y), v.dot(arc.frame().x));
}

// The point of the circle of an arc at t, relative to its center, and the
// tangent there.
struct Local
{
    Vec3 point;
    Vec3 tangent;
};

Local arcLocal(const ArcCurve& arc, double t)
{
    const PlaneFrame& f = arc.frame();
    const double c = std::cos(t);
    const double s = std::sin(t);
    return {.point = arc.radius() * (c * f.x + s * f.y),
            .tangent = arc.radius() * (-s * f.x + c * f.y)};
}

// The polish of a point found by a formula: Gauss-Newton on |A(s) - B(t)|^2
// over the domains, from (s, t), with the curves given relative to one
// origin. Rounding far from the origin moves the point of the formula, by
// more than the tolerance where the curves meet at a shallow angle; this
// brings it back. It stops at the first pair within the tolerance (the
// formula's own, when it is): near a tangency the curves stay that close
// along a stretch, and the steps would drift along it. Otherwise keeps the
// pair of the least distance.
constexpr int kPolishSteps = 8;

struct Polished
{
    double s = 0.0;
    double t = 0.0;
    double distance = 0.0;
};

template <typename CurveA, typename CurveB>
Polished polish(const CurveA& a, Interval da, const CurveB& b, Interval db, double s, double t,
                double tolerance)
{
    Polished best{.s = s, .t = t, .distance = std::numeric_limits<double>::infinity()};
    for (int step = 0; step <= kPolishSteps; ++step) {
        const Local la = a(s);
        const Local lb = b(t);
        const Vec3 r = la.point - lb.point;
        const double d = r.norm();
        if (d < best.distance) {
            best = {.s = s, .t = t, .distance = d};
        }
        if (d <= tolerance || step == kPolishSteps) {
            break;
        }
        const Vec3& u = la.tangent;
        const Vec3 v = -lb.tangent;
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
        s = std::clamp(s - ((a22 + mu) * g1 - a12 * g2) / det, da.t0, da.t1);
        t = std::clamp(t - ((a11 + mu) * g2 - a12 * g1) / det, db.t0, db.t1);
    }
    return best;
}

// The crossing near the piece at u and the arc at the angle, polished, when
// the two points are within the tolerance.
void addPieceArc(const Piece& piece, double u, const ArcCurve& arc, double angle, double tolerance,
                 std::vector<CurveCrossing>& out)
{
    const std::optional<double> t = arcParameter(arc, angle, tolerance);
    if (!t) {
        return;
    }
    const Vec3 a = piece.a - arc.center();
    const Vec3 d = piece.b - piece.a;
    const auto onPiece = [&](double w) { return Local{.point = a + w * d, .tangent = d}; };
    const auto onArc = [&](double w) { return arcLocal(arc, w); };
    const Polished p = polish(onPiece, Interval{.t0 = 0.0, .t1 = 1.0}, onArc, arc.domain(),
                              std::clamp(u, 0.0, 1.0), *t, tolerance);
    if (p.distance <= tolerance) {
        out.push_back(crossingAt(piece.at(p.s), p.t, 0.5 * (piece.point(p.s) + arc.point(p.t))));
    }
}

// Design 016 §5.3: a straight piece and an arc, relative to the center. In
// the plane, |a + s d - c|^2 = r^2 (one point, the foot of the
// perpendicular, when the line is within the tolerance of tangent); across
// it, the point where the piece meets the plane. A piece close to the plane
// at a shallow angle may come within the tolerance of the circle at the
// roots of the plane as well, so they are tried in both cases. Each point
// is polished and kept when on the piece and on the arc, within the
// tolerance.
void intersectPieceArc(const Piece& piece, const ArcCurve& arc, double tolerance,
                       std::vector<CurveCrossing>& out)
{
    const PlaneFrame& f = arc.frame();
    const Vec3 a = piece.a - arc.center();
    const Vec3 d = piece.b - piece.a;
    if (d.norm() <= tolerance) {
        // A piece no longer than the tolerance is a point (design 015 §7).
        const CurveProjection c = closestPoint(arc, piece.a, tolerance);
        if (c.distance <= tolerance) {
            out.push_back(crossingAt(piece.t0, c.t, 0.5 * (piece.a + c.point)));
        }
        return;
    }
    const double an = a.dot(f.z);
    const double bn = (a + d).dot(f.z);
    const bool inPlane = std::abs(an) <= tolerance && std::abs(bn) <= tolerance;
    if (!inPlane && an != bn) {
        const double s = an / (an - bn);
        addPieceArc(piece, s, arc, angleOf(arc, a + std::clamp(s, 0.0, 1.0) * d), tolerance, out);
    }
    const Eigen::Vector2d ap(a.dot(f.x), a.dot(f.y));
    const Eigen::Vector2d dp(d.dot(f.x), d.dot(f.y));
    const double squared = dp.squaredNorm();
    if (!(squared > 0.0)) {
        return;
    }
    // The foot of the perpendicular from the center, in the plane, and its
    // distance.
    const double foot = -ap.dot(dp) / squared;
    const Eigen::Vector2d near = ap + foot * dp;
    const double distance = near.norm();
    const double r = arc.radius();
    if (distance > r + tolerance) {
        return;
    }
    if (distance >= r - tolerance) {
        addPieceArc(piece, foot, arc, std::atan2(near.y(), near.x()), tolerance, out);
        return;
    }
    const double half = std::sqrt((r - distance) * (r + distance) / squared);
    for (const double s : {foot - half, foot + half}) {
        const Eigen::Vector2d q = ap + s * dp;
        addPieceArc(piece, s, arc, std::atan2(q.y(), q.x()), tolerance, out);
    }
}

// The crossing near the arcs at the angles of their circles, polished, when
// the two points are within the tolerance.
void addArcArc(const ArcCurve& a, double angleA, const ArcCurve& b, double angleB, double tolerance,
               std::vector<CurveCrossing>& out)
{
    const std::optional<double> s = arcParameter(a, angleA, tolerance);
    const std::optional<double> t = arcParameter(b, angleB, tolerance);
    if (!s || !t) {
        return;
    }
    const Vec3 delta = b.center() - a.center();
    const auto onA = [&](double w) { return arcLocal(a, w); };
    const auto onB = [&](double w) {
        const Local l = arcLocal(b, w);
        return Local{.point = delta + l.point, .tangent = l.tangent};
    };
    const Polished p = polish(onA, a.domain(), onB, b.domain(), *s, *t, tolerance);
    if (p.distance <= tolerance) {
        out.push_back(crossingAt(p.s, p.t, 0.5 * (a.point(p.s) + b.point(p.t))));
    }
}

// The point of a's circle at `offset` (in a's plane, from its center) as a
// crossing with b.
void addArcPoint(const ArcCurve& a, const Eigen::Vector2d& offset, const ArcCurve& b,
                 double tolerance, std::vector<CurveCrossing>& out)
{
    const PlaneFrame& f = a.frame();
    const Vec3 fromB = offset.x() * f.x + offset.y() * f.y - (b.center() - a.center());
    addArcArc(a, std::atan2(offset.y(), offset.x()), b, angleOf(b, fromB), tolerance, out);
}

// Design 016 §5.3: the stretches of one circle that two arcs share, as
// overlaps, and the ends where they only touch, as crossings. The angles of
// b are turned into those of a: alpha = phi + sigma theta, sigma the sign of
// the normals.
void sameCircle(const ArcCurve& a, const ArcCurve& b, double tolerance,
                std::vector<CurveCrossing>& crossings, std::vector<CurveOverlap>& overlaps)
{
    const PlaneFrame& fa = a.frame();
    const PlaneFrame& fb = b.frame();
    const double sigma = fa.z.dot(fb.z) > 0.0 ? 1.0 : -1.0;
    const double phi = std::atan2(fb.x.dot(fa.y), fb.x.dot(fa.x));
    const Interval da = a.domain();
    const Interval db = b.domain();
    const double r = a.radius();
    const double slack = tolerance / r;
    // b on a's circle, counterclockwise about a's normal, from a's start.
    const double low = sigma > 0.0 ? phi + db.t0 : phi - db.t1;
    const double u = turn(low, da.t0);
    // The parameter of b at the angle alpha of a (an angle just short of a
    // whole turn from b's start is its start).
    const auto onB = [&](double alpha) {
        const double m = turn(sigma * (alpha - phi), db.t0);
        return db.t0 + (m > kTwoPi - slack ? 0.0 : m);
    };
    for (const double shift : {0.0, -kTwoPi}) {
        const double from = std::max(0.0, u + shift);
        const double to = std::min(a.sweep(), u + shift + b.sweep());
        if ((to - from) * r < -tolerance) {
            continue;
        }
        if ((to - from) * r <= tolerance) {
            const double alpha = da.t0 + std::clamp(0.5 * (from + to), 0.0, a.sweep());
            addArcArc(a, alpha, b, sigma * (alpha - phi), tolerance, crossings);
            continue;
        }
        const double s0 = da.t0 + from;
        const double s1 = std::min(da.t0 + to, da.t1);
        const double length = s1 - s0;
        // The start on b of the stretch: at s0, or at s1 when b runs the
        // other way.
        const double t0 = onB(sigma > 0.0 ? s0 : s1);
        const double past = t0 + length - db.t1;
        if (past <= slack) {
            overlaps.push_back({.first = {.t0 = s0, .t1 = s1},
                                .second = {.t0 = t0, .t1 = std::min(t0 + length, db.t1)}});
            continue;
        }
        // Across the seam of a closed b: two stretches, [t0, end] and
        // [start, start + past] on b.
        const double split = sigma > 0.0 ? s1 - past : s0 + past;
        const Interval nearSeam =
            sigma > 0.0 ? Interval{.t0 = s0, .t1 = split} : Interval{.t0 = split, .t1 = s1};
        const Interval afterSeam =
            sigma > 0.0 ? Interval{.t0 = split, .t1 = s1} : Interval{.t0 = s0, .t1 = split};
        overlaps.push_back({.first = nearSeam, .second = {.t0 = t0, .t1 = db.t1}});
        overlaps.push_back({.first = afterSeam, .second = {.t0 = db.t0, .t1 = db.t0 + past}});
    }
}

// Design 016 §5.3: two arcs. In one plane (the normals parallel within the
// tolerance over the radius, the centers within the tolerance of it): the
// common chord of the circles, or the shared stretches of one circle.
// Otherwise the points where a's circle meets b's plane, kept when on b.
void intersectArcs(const ArcCurve& a, const ArcCurve& b, double tolerance,
                   std::vector<CurveCrossing>& crossings, std::vector<CurveOverlap>& overlaps)
{
    const PlaneFrame& fa = a.frame();
    const PlaneFrame& fb = b.frame();
    const Vec3 delta = b.center() - a.center();
    const double r1 = a.radius();
    const double r2 = b.radius();
    if (fa.z.cross(fb.z).norm() * std::max(r1, r2) <= tolerance) {
        if (std::abs(delta.dot(fa.z)) > tolerance) {
            return; // parallel planes
        }
        const Eigen::Vector2d c(delta.dot(fa.x), delta.dot(fa.y));
        const double distance = c.norm();
        if (distance <= tolerance) {
            if (std::abs(r1 - r2) <= tolerance) {
                sameCircle(a, b, tolerance, crossings, overlaps);
            }
            return; // concentric, of other radii
        }
        if (distance > r1 + r2 + tolerance || distance < std::abs(r1 - r2) - tolerance) {
            return;
        }
        const Eigen::Vector2d e = c / distance;
        const Eigen::Vector2d normal(-e.y(), e.x());
        if (std::abs(distance - (r1 + r2)) <= tolerance) {
            addArcPoint(a, r1 * e, b, tolerance, crossings);
            return;
        }
        if (std::abs(distance - std::abs(r1 - r2)) <= tolerance) {
            addArcPoint(a, (r1 > r2 ? r1 : -r1) * e, b, tolerance, crossings);
            return;
        }
        const double x = (distance * distance + (r1 - r2) * (r1 + r2)) / (2.0 * distance);
        const double h = std::sqrt(std::max(0.0, (r1 - x) * (r1 + x)));
        addArcPoint(a, x * e - h * normal, b, tolerance, crossings);
        addArcPoint(a, x * e + h * normal, b, tolerance, crossings);
        return;
    }
    // a's circle at theta is e + R cos(theta - psi) from b's plane.
    const double e = -delta.dot(fb.z);
    const double x = fa.x.dot(fb.z);
    const double y = fa.y.dot(fb.z);
    const double big = r1 * std::hypot(x, y);
    const double psi = std::atan2(y, x);
    const double c = -e / big;
    const double slack = tolerance / big;
    if (c > 1.0 + slack || c < -1.0 - slack) {
        return;
    }
    const double opening = std::acos(std::clamp(c, -1.0, 1.0));
    for (const double theta : {psi - opening, psi + opening}) {
        addArcPoint(a, r1 * Eigen::Vector2d(std::cos(theta), std::sin(theta)), b, tolerance,
                    crossings);
        if (opening == 0.0) {
            break;
        }
    }
}

// Two crossings near a tangency may lie further apart than the tolerance
// while the curves stay within it all the way between them: one touch, so
// one point (design 016 §5.3). The later of two such crossings on a is left
// out when the curves are within the tolerance at points spread between
// them (one point alone may meet by chance: a square around a circle).
constexpr int kTouchChecks = 8;

void mergeTouches(const Curve& a, const Curve& b, std::vector<CurveCrossing>& crossings,
                  double tolerance)
{
    std::ranges::stable_sort(crossings, {}, &CurveCrossing::first);
    std::vector<CurveCrossing> kept;
    kept.reserve(crossings.size());
    for (const CurveCrossing& c : crossings) {
        const bool touch = std::ranges::any_of(kept, [&](const CurveCrossing& k) {
            for (int i = 1; i < kTouchChecks; ++i) {
                const double w = static_cast<double>(i) / kTouchChecks;
                const Vec3 pa = a.point(k.first + w * (c.first - k.first));
                const Vec3 pb = b.point(k.second + w * (c.second - k.second));
                if ((pa - pb).norm() > tolerance) {
                    return false;
                }
            }
            return true;
        });
        if (!touch) {
            kept.push_back(c);
        }
    }
    crossings = std::move(kept);
}

Box boxOf(const Element& e, double tolerance)
{
    return e.arc != nullptr ? grown(e.arc->box(), tolerance) : boxOf(e.piece, tolerance);
}

// The crossings and shared stretches of two elements, in the parameters of
// their curves: each pair by its exact path.
void intersectElements(const Element& p, const Element& q, double tolerance,
                       std::vector<CurveCrossing>& crossings, std::vector<CurveOverlap>& shared)
{
    if (p.arc == nullptr && q.arc == nullptr) {
        collect(intersectPieces(p.piece, q.piece, tolerance), crossings, shared);
        return;
    }
    std::vector<CurveCrossing> found;
    if (p.arc != nullptr && q.arc != nullptr) {
        std::vector<CurveOverlap> overlaps;
        intersectArcs(*p.arc, *q.arc, tolerance, found, overlaps);
        for (const CurveOverlap& o : overlaps) {
            shared.push_back({.first = {.t0 = p.at(o.first.t0), .t1 = p.at(o.first.t1)},
                              .second = {.t0 = q.at(o.second.t0), .t1 = q.at(o.second.t1)}});
        }
        for (CurveCrossing& c : found) {
            c.first = p.at(c.first);
            c.second = q.at(c.second);
        }
    } else if (q.arc != nullptr) {
        intersectPieceArc(p.piece, *q.arc, tolerance, found);
        for (CurveCrossing& c : found) {
            c.second = q.at(c.second);
        }
    } else {
        intersectPieceArc(q.piece, *p.arc, tolerance, found);
        for (CurveCrossing& c : found) {
            std::swap(c.first, c.second);
            c.first = p.at(c.first);
        }
    }
    crossings.insert(crossings.end(), found.begin(), found.end());
}

// The pieces of a line, a polyline or an arc against those of another, by
// their exact paths.
CurveIntersection exactIntersect(const Curve& a, const Curve& b, double tolerance)
{
    const std::vector<Element> first = elementsOf(a);
    const std::vector<Element> second = elementsOf(b);
    std::vector<CurveCrossing> crossings;
    std::vector<CurveOverlap> shared;
    for (const Element& p : first) {
        const Box box = boxOf(p, tolerance);
        for (const Element& q : second) {
            if (overlaps(box, boxOf(q, 0.0))) {
                intersectElements(p, q, tolerance, crossings, shared);
            }
        }
    }
    if (hasArc(a) || hasArc(b)) {
        mergeTouches(a, b, crossings, tolerance);
    }
    return finish(a, b, std::move(crossings), std::move(shared), tolerance);
}

// The pieces of a polyline against each other. The end that neighbours share
// is no crossing (design §5.3).
CurveIntersection exactSelfIntersections(const Curve& curve, double tolerance)
{
    const std::vector<Element> elements = elementsOf(curve);
    const std::size_t n = elements.size();
    std::vector<CurveCrossing> crossings;
    std::vector<CurveOverlap> shared;
    for (std::size_t i = 0; i < n; ++i) {
        const Box box = boxOf(elements[i], tolerance);
        for (std::size_t j = i + 1; j < n; ++j) {
            if (!overlaps(box, boxOf(elements[j], 0.0))) {
                continue;
            }
            std::vector<CurveCrossing> found;
            intersectElements(elements[i], elements[j], tolerance, found, shared);
            const bool next = neighbours(i, j, n, curve.closed());
            const Vec3& common = j == i + 1 ? elements[i].piece.b : elements[i].piece.a;
            for (const CurveCrossing& c : found) {
                if (!next || (c.point - common).norm() > tolerance) {
                    crossings.push_back(ordered(c));
                }
            }
        }
    }
    if (hasArc(curve)) {
        mergeTouches(curve, curve, crossings, tolerance);
    }
    return finish(curve, curve, std::move(crossings), std::move(shared), tolerance);
}

} // namespace

CurveIntersection intersect(const Curve& a, const Curve& b, double tolerance)
{
    if (exact(a) && exact(b)) {
        return exactIntersect(a, b, tolerance);
    }
    return generalIntersect(a, b, tolerance);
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
    if (curve.kind() == CurveKind::Arc) {
        return {}; // an arc never meets itself, and a circle only at its seam
    }
    if (exact(curve)) {
        return exactSelfIntersections(curve, tolerance);
    }
    return generalSelfIntersections(curve, tolerance);
}

} // namespace fem::geom
