#include "detail/segment_contact.hpp"

#include <fem/geom/box_tree.hpp>
#include <fem/geom/curve_algorithms.hpp>

#include <algorithm>
#include <cstddef>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

// Feature 015 (design §5.2): where two curves meet (REQ-015-04), the fast
// path of the straight curves.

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

std::vector<Piece> piecesOf(const Curve& curve)
{
    if (curve.kind() == CurveKind::Line) {
        const auto& line = static_cast<const LineCurve&>(curve);
        const Interval d = line.domain();
        return {{.a = line.start(), .b = line.end(), .t0 = d.t0, .t1 = d.t1}};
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

void addCrossing(std::vector<CurveCrossing>& out, double first, double second, const Vec3& point)
{
    out.push_back({.first = first, .second = second, .point = point});
}

// A piece no longer than the tolerance is a point (design §7).
void intersectPoint(const Piece& point, const Piece& other, bool pointFirst, double tolerance,
                    std::vector<CurveCrossing>& out)
{
    const double u = other.project(point.a);
    const Vec3 on = other.point(u);
    if ((on - point.a).norm() > tolerance) {
        return;
    }
    const Vec3 middle = 0.5 * (point.a + on);
    if (pointFirst) {
        addCrossing(out, point.t0, other.at(u), middle);
    } else {
        addCrossing(out, other.at(u), point.t0, middle);
    }
}

// The parameter (0 or 1) of the end of the piece nearer to p.
double nearerEnd(const Piece& piece, const Vec3& p)
{
    return (p - piece.a).squaredNorm() <= (p - piece.b).squaredNorm() ? 0.0 : 1.0;
}

// Design §5.2: the contact of 009 as crossings and overlaps.
void intersectPieces(const Piece& p, const Piece& q, double tolerance,
                     std::vector<CurveCrossing>& crossings, std::vector<CurveOverlap>& overlaps)
{
    const bool pShort = (p.b - p.a).norm() <= tolerance;
    const bool qShort = (q.b - q.a).norm() <= tolerance;
    if (pShort) {
        intersectPoint(p, q, true, tolerance, crossings);
        return;
    }
    if (qShort) {
        intersectPoint(q, p, false, tolerance, crossings);
        return;
    }
    const detail::Contact contact = detail::classify(p.a, p.b, q.a, q.b, tolerance);
    switch (contact.kind) {
    case detail::ContactKind::None:
        return;
    case detail::ContactKind::Crossing:
        addCrossing(crossings, p.at(*contact.splitFirst), q.at(*contact.splitSecond),
                    contact.position);
        return;
    case detail::ContactKind::TJoint:
        if (contact.splitFirst) {
            addCrossing(crossings, p.at(*contact.splitFirst), q.at(nearerEnd(q, contact.position)),
                        contact.position);
        } else {
            addCrossing(crossings, p.at(nearerEnd(p, contact.position)), q.at(*contact.splitSecond),
                        contact.position);
        }
        return;
    case detail::ContactKind::Ends: {
        // The pair of ends that touch.
        double bu = 0.0;
        double bv = 0.0;
        double least = (p.a - q.a).norm();
        for (const double u : {0.0, 1.0}) {
            for (const double v : {0.0, 1.0}) {
                const double distance = (p.point(u) - q.point(v)).norm();
                if (distance < least) {
                    least = distance;
                    bu = u;
                    bv = v;
                }
            }
        }
        addCrossing(crossings, p.at(bu), q.at(bv), 0.5 * (p.point(bu) + q.point(bv)));
        return;
    }
    case detail::ContactKind::Overlap: {
        const double pFrom = p.project(contact.from);
        const double pTo = p.project(contact.to);
        const double qFrom = q.project(contact.from);
        const double qTo = q.project(contact.to);
        overlaps.push_back(
            {.first = {.t0 = p.at(std::min(pFrom, pTo)), .t1 = p.at(std::max(pFrom, pTo))},
             .second = {.t0 = q.at(std::min(qFrom, qTo)), .t1 = q.at(std::max(qFrom, qTo))}});
        return;
    }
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

// A point strictly inside a shared stretch: farther than the tolerance from
// its ends.
bool insideOverlap(const Curve& a, const CurveCrossing& c, const CurveOverlap& o, double tolerance)
{
    return o.first.t0 < c.first && c.first < o.first.t1 &&
           (a.point(o.first.t0) - c.point).norm() > tolerance &&
           (a.point(o.first.t1) - c.point).norm() > tolerance;
}

bool atEnd(const Curve& curve, double t, double tolerance)
{
    const Interval d = curve.domain();
    return length(curve, d.t0, t) <= tolerance || length(curve, t, d.t1) <= tolerance;
}

} // namespace

CurveIntersection intersect(const Curve& a, const Curve& b, double tolerance)
{
    if (a.kind() == CurveKind::Other || b.kind() == CurveKind::Other) {
        throw std::logic_error("intersect: the general path is not there yet (015 T10)");
    }
    const std::vector<Piece> first = piecesOf(a);
    const std::vector<Piece> second = piecesOf(b);
    std::vector<CurveCrossing> crossings;
    std::vector<CurveOverlap> shared;
    for (const Piece& p : first) {
        const Box box = boxOf(p, tolerance);
        for (const Piece& q : second) {
            if (overlaps(box, boxOf(q, 0.0))) {
                intersectPieces(p, q, tolerance, crossings, shared);
            }
        }
    }

    CurveIntersection out;
    out.overlaps = joinOverlaps(a, b, std::move(shared), tolerance);
    std::ranges::stable_sort(crossings, {}, &CurveCrossing::first);
    for (CurveCrossing& c : crossings) {
        const bool inside = std::ranges::any_of(
            out.overlaps, [&](const CurveOverlap& o) { return insideOverlap(a, c, o, tolerance); });
        // One point for the points within the tolerance: the first kept
        // has the smallest parameter on a.
        const bool repeated = std::ranges::any_of(out.crossings, [&](const CurveCrossing& kept) {
            return (kept.point - c.point).norm() <= tolerance;
        });
        if (inside || repeated) {
            continue;
        }
        c.firstAtEnd = atEnd(a, c.first, tolerance);
        c.secondAtEnd = atEnd(b, c.second, tolerance);
        out.crossings.push_back(c);
    }
    return out;
}

} // namespace fem::geom
