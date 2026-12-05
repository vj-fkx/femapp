#include <fem/geom/curve_algorithms.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <span>
#include <utility>
#include <vector>

// Feature 015 (design §5.2, §5.3): the length of a curve and the parameter at
// a length (REQ-015-02); exact on the arcs (feature 016, design §5.3).

namespace fem::geom {

namespace {

// The 15-point Kronrod rule and the 7-point Gauss rule within it, on [-1, 1]:
// the nodes 0 < x and their weights; the Gauss nodes are the odd ones.
constexpr std::array<double, 8> kKronrodNodes{
    0.991455371120812639206854697526329, 0.949107912342758524526189684047851,
    0.864864423359769072789712788640926, 0.741531185599394439863864773280788,
    0.586087235467691130294144845693013, 0.405845151377397166906606412076961,
    0.207784955007898467600689403773245, 0.0};
constexpr std::array<double, 8> kKronrodWeights{
    0.022935322010529224963732008058970, 0.063092092629978553290700663189204,
    0.104790010322250183839876322541518, 0.140653259715525918745189590510238,
    0.169004726639267902826583426598550, 0.190350578064785409913256402421014,
    0.204432940075298892414161999234649, 0.209482141084727828012999174891714};
constexpr std::array<double, 4> kGaussWeights{
    0.129484966168869693270611432679082, 0.279705391489276667901467771423780,
    0.381830050505118944950369775488975, 0.417959183673469387755102040816327};

// Design §5.3: a step is halved while |K15 - G7| exceeds this part of the
// estimate of the total, down to this many levels.
constexpr double kRelativeTolerance = 1e-12;
constexpr int kMaxDepth = 30;
constexpr int kMaxNewtonSteps = 200;

double speed(const Curve& curve, double t)
{
    return curve.derivatives(t).first.norm();
}

struct Rule
{
    double kronrod = 0.0;
    double gauss = 0.0;
};

Rule gaussKronrod(const Curve& curve, double lo, double hi)
{
    const double centre = 0.5 * (lo + hi);
    const double half = 0.5 * (hi - lo);
    Rule rule;
    for (std::size_t k = 0; k < kKronrodNodes.size(); ++k) {
        const double x = half * kKronrodNodes[k];
        const double f =
            x == 0.0 ? speed(curve, centre) : speed(curve, centre - x) + speed(curve, centre + x);
        rule.kronrod += kKronrodWeights[k] * f;
        if (k % 2 == 1) {
            rule.gauss += kGaussWeights[k / 2] * f;
        }
    }
    rule.kronrod *= half;
    rule.gauss *= half;
    return rule;
}

double adaptive(const Curve& curve, double lo, double hi, double tolerance, int depth)
{
    const Rule rule = gaussKronrod(curve, lo, hi);
    if (std::abs(rule.kronrod - rule.gauss) <= tolerance || depth == kMaxDepth) {
        return rule.kronrod;
    }
    const double mid = 0.5 * (lo + hi);
    if (mid <= lo || hi <= mid) {
        return rule.kronrod;
    }
    return adaptive(curve, lo, mid, tolerance, depth + 1) +
           adaptive(curve, mid, hi, tolerance, depth + 1);
}

// The general path: the integral of |C'| over each interval between breaks.
double generalLength(const Curve& curve, double a, double b)
{
    const std::vector<double> breaks = curve.breaks();
    std::vector<std::pair<double, double>> intervals;
    for (std::size_t k = 0; k + 1 < breaks.size(); ++k) {
        const double lo = std::max(a, breaks[k]);
        const double hi = std::min(b, breaks[k + 1]);
        if (lo < hi) {
            intervals.emplace_back(lo, hi);
        }
    }
    double estimate = 0.0;
    for (const auto& [lo, hi] : intervals) {
        estimate += gaussKronrod(curve, lo, hi).kronrod;
    }
    if (estimate <= 0.0) {
        return 0.0;
    }
    const double tolerance = kRelativeTolerance * estimate;
    double total = 0.0;
    for (const auto& [lo, hi] : intervals) {
        total += adaptive(curve, lo, hi, tolerance, 0);
    }
    return total;
}

double lineLength(const LineCurve& line, double a, double b)
{
    const Interval d = line.domain();
    const double full = (line.end() - line.start()).norm();
    // The whole domain gives the distance between the ends exactly.
    return a == d.t0 && b == d.t1 ? full : full * ((b - a) / (d.t1 - d.t0));
}

// The point of the piece k of a polyline at x in [p_k, p_k+1], the ends exact.
Vec3 piecePoint(const PolylineCurve& polyline, std::size_t k, double x)
{
    const std::span<const double> p = polyline.parameters();
    const LineCurve piece = polyline.pieceAt(k);
    if (x <= p[k]) {
        return piece.start();
    }
    if (x >= p[k + 1]) {
        return piece.end();
    }
    return piece.point((x - p[k]) / (p[k + 1] - p[k]));
}

// The length of the piece k of a polyline over [lo, hi] within it; on an
// arc piece r times the part of the sweep (design 016 §5.2, §5.3).
double pieceLength(const PolylineCurve& polyline, std::size_t k, double lo, double hi)
{
    if (!polyline.straight(k)) {
        const std::span<const double> p = polyline.parameters();
        const ArcCurve& arc = polyline.arcAt(k);
        return arc.radius() * arc.sweep() * ((hi - lo) / (p[k + 1] - p[k]));
    }
    return (piecePoint(polyline, k, hi) - piecePoint(polyline, k, lo)).norm();
}

double polylineLength(const PolylineCurve& polyline, double a, double b)
{
    const std::span<const double> p = polyline.parameters();
    double total = 0.0;
    for (std::size_t k = 0; k < polyline.pieceCount(); ++k) {
        const double lo = std::max(a, p[k]);
        const double hi = std::min(b, p[k + 1]);
        if (lo < hi) {
            total += pieceLength(polyline, k, lo, hi);
        }
    }
    return total;
}

double lineParameterAtLength(const LineCurve& line, double a, double s)
{
    const Interval d = line.domain();
    const double full = (line.end() - line.start()).norm();
    return std::min(a + s * ((d.t1 - d.t0) / full), d.t1);
}

double polylineParameterAtLength(const PolylineCurve& polyline, double a, double s)
{
    const std::span<const double> p = polyline.parameters();
    double remaining = s;
    for (std::size_t k = polyline.locate(a).piece; k < polyline.pieceCount(); ++k) {
        const double lo = std::max(a, p[k]);
        const double hi = p[k + 1];
        const double piece = pieceLength(polyline, k, lo, hi);
        // At a vertex, the smallest parameter: the end of this piece.
        if (piece > 0.0 && remaining <= piece) {
            return std::min(lo + (hi - lo) * (remaining / piece), hi);
        }
        remaining -= piece;
    }
    return p.back();
}

// Design §5.3: Newton on g(t) = length(a, t) - s, g'(t) = |C'(t)|, kept in the
// bracket of the root by bisection. The length is summed from the low end of
// the bracket, so each step integrates less.
double generalParameterAtLength(const Curve& curve, double a, double s, double total)
{
    double lo = a;
    double lengthAtLo = 0.0;
    double hi = curve.domain().t1;
    double t = a + (hi - a) * (s / total);
    for (int step = 0; step < kMaxNewtonSteps; ++step) {
        if (t <= lo || hi <= t || std::isnan(t)) {
            t = 0.5 * (lo + hi);
            if (t <= lo || hi <= t) {
                return t;
            }
        }
        const double lengthAtT = lengthAtLo + generalLength(curve, lo, t);
        const double g = lengthAtT - s;
        if (std::abs(g) <= kRelativeTolerance * total) {
            return t;
        }
        if (g < 0.0) {
            lo = t;
            lengthAtLo = lengthAtT;
        } else {
            hi = t;
        }
        const double v = speed(curve, t);
        // A speed of zero leaves t outside the bracket: the next step bisects.
        t = v > 0.0 ? t - g / v : lo;
    }
    return t;
}

} // namespace

double length(const Curve& curve)
{
    const Interval d = curve.domain();
    return length(curve, d.t0, d.t1);
}

double length(const Curve& curve, double a, double b)
{
    const Interval d = curve.domain();
    a = std::clamp(a, d.t0, d.t1);
    b = std::clamp(b, d.t0, d.t1);
    if (b < a) {
        std::swap(a, b);
    }
    if (a == b) {
        return 0.0;
    }
    switch (curve.kind()) {
    case CurveKind::Line:
        return lineLength(static_cast<const LineCurve&>(curve), a, b);
    case CurveKind::Polyline:
        return polylineLength(static_cast<const PolylineCurve&>(curve), a, b);
    case CurveKind::Arc:
        // Design 016 §5.3: r |b - a|.
        return static_cast<const ArcCurve&>(curve).radius() * (b - a);
    case CurveKind::Ellipse: // design 016 §5.3: the general path
    case CurveKind::Spline:
    case CurveKind::Other:
        break;
    }
    return generalLength(curve, a, b);
}

double parameterAtLength(const Curve& curve, double a, double s)
{
    const Interval d = curve.domain();
    a = std::clamp(a, d.t0, d.t1);
    const double total = length(curve, a, d.t1);
    if (!(s > 0.0) || total == 0.0) {
        return a;
    }
    if (s >= total) {
        return d.t1;
    }
    switch (curve.kind()) {
    case CurveKind::Line:
        return lineParameterAtLength(static_cast<const LineCurve&>(curve), a, s);
    case CurveKind::Polyline:
        return polylineParameterAtLength(static_cast<const PolylineCurve&>(curve), a, s);
    case CurveKind::Arc:
        // Design 016 §5.3: a + s / r, below the end as s < total.
        return std::min(a + s / static_cast<const ArcCurve&>(curve).radius(), d.t1);
    case CurveKind::Ellipse: // design 016 §5.3: the general path
    case CurveKind::Spline:
    case CurveKind::Other:
        break;
    }
    return generalParameterAtLength(curve, a, s, total);
}

} // namespace fem::geom
