#include <fem/geom/curve_algorithms.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <span>
#include <vector>

// Feature 015 (design §5.2, §5.3): the point of a curve closest to a point
// (REQ-015-03).

namespace fem::geom {

namespace {

constexpr int kMaxNewtonSteps = 50;
// Newton has converged when its step moves the point by less than this part
// of the tolerance.
constexpr double kConvergedMove = 1e-2;
// Design §5.3: the sag of the approximation, as a part of the diagonal of the
// box of the curve.
constexpr double kRelativeSag = 1e-3;

// The projection of p on the segment from a to b, relative to a: u in [0, 1].
double segmentParameter(const Vec3& p, const Vec3& a, const Vec3& b)
{
    const Vec3 d = b - a;
    const double squared = d.squaredNorm();
    return squared > 0.0 ? std::clamp((p - a).dot(d) / squared, 0.0, 1.0) : 0.0;
}

// Keeps the candidates and gives the smallest t among those within the
// tolerance of the least distance.
class Candidates
{
public:
    void add(double t, const Vec3& point, const Vec3& p)
    {
        m_all.push_back({.t = t, .point = point, .distance = (point - p).norm()});
    }
    void add(double t, const Vec3& point, double distance)
    {
        m_all.push_back({.t = t, .point = point, .distance = distance});
    }

    // There is always a candidate: an end of the curve or of a piece.
    [[nodiscard]] CurveProjection best(double tolerance) const
    {
        const auto least = std::ranges::min_element(m_all, {}, &CurveProjection::distance);
        CurveProjection best = *least;
        for (const CurveProjection& c : m_all) {
            if (c.distance <= least->distance + tolerance && c.t < best.t) {
                best = c;
            }
        }
        return best;
    }

private:
    std::vector<CurveProjection> m_all;
};

CurveProjection lineClosest(const LineCurve& line, const Vec3& p)
{
    const Interval d = line.domain();
    const double u = segmentParameter(p, line.start(), line.end());
    const Vec3 point = u == 1.0 ? line.end() : line.start() + u * (line.end() - line.start());
    return {.t = d.t0 + u * (d.t1 - d.t0), .point = point, .distance = (point - p).norm()};
}

CurveProjection arcClosest(const ArcCurve& arc, const Vec3& p, double tolerance);

// Each piece by its own path, the arc pieces by the arc's (design 016 §5.2).
CurveProjection polylineClosest(const PolylineCurve& polyline, const Vec3& p, double tolerance)
{
    const std::span<const double> parameters = polyline.parameters();
    Candidates candidates;
    for (std::size_t k = 0; k < polyline.pieceCount(); ++k) {
        const double t0 = parameters[k];
        const double t1 = parameters[k + 1];
        if (!polyline.straight(k)) {
            const ArcCurve& arc = polyline.arcAt(k);
            const CurveProjection local = arcClosest(arc, p, tolerance);
            const double u = (local.t - arc.start()) / arc.sweep();
            // The ends of the piece: its vertices and their parameters.
            if (local.t <= arc.domain().t0) {
                candidates.add(t0, polyline.point(t0), p);
            } else if (local.t >= arc.domain().t1) {
                candidates.add(t1, polyline.point(t1), p);
            } else {
                candidates.add(std::min(t0 + u * (t1 - t0), t1), local.point, local.distance);
            }
            continue;
        }
        const CurveProjection local = lineClosest(polyline.pieceAt(k), p);
        // The ends of the piece keep the parameters of the vertices exactly.
        const double t = local.t == 1.0 ? t1 : t0 + local.t * (t1 - t0);
        candidates.add(t, local.point, p);
    }
    return candidates.best(tolerance);
}

// Design §5.3, step 3: Newton on f(t) = C'(t) . (C(t) - p), kept in the step.
// It has converged when its last step moves the point by less than the
// tolerance: the distance is flat at a minimum, so far from the origin its
// rounding hides the last steps, and only the iterate is precise. Otherwise
// the best t seen is kept (design §7). A t at an end of the step where the
// distance still falls outside it is no minimum: the next step (or the
// break) has it, and it would only blur the tie of REQ-015-03.
void newtonInStep(const Curve& curve, const Vec3& p, double ta, double tb, double start,
                  double tolerance, Candidates& candidates)
{
    double t = start;
    double bestT = t;
    double bestDistance = std::numeric_limits<double>::infinity();
    bool converged = false;
    for (int step = 0; step < kMaxNewtonSteps && !converged; ++step) {
        const CurveDerivatives d = curve.derivatives(t);
        const Vec3 r = d.point - p;
        const double distance = r.norm();
        if (distance < bestDistance) {
            bestDistance = distance;
            bestT = t;
        }
        const double f = d.first.dot(r);
        const double slope = d.second.dot(r) + d.first.squaredNorm();
        if (f == 0.0) {
            converged = true;
            break;
        }
        if (slope <= 0.0) {
            break;
        }
        const double next = std::clamp(t - f / slope, ta, tb);
        const double move = std::abs(next - t) * d.first.norm();
        t = next;
        converged = move <= kConvergedMove * tolerance;
    }
    const double found = converged ? t : bestT;
    const CurveDerivatives d = curve.derivatives(found);
    const double f = d.first.dot(d.point - p);
    if ((found == ta && f > 0.0) || (found == tb && f < 0.0)) {
        return;
    }
    candidates.add(found, d.point, p);
}

// Design 016 §5.3: p - c projected on the plane gives the angle, kept when
// on the arc; the ends compete, and the smallest t within the tolerance of
// the least distance wins. On the axis every point is as far: the start.
// All relative to the center.
CurveProjection arcClosest(const ArcCurve& arc, const Vec3& p, double tolerance)
{
    const PlaneFrame& f = arc.frame();
    const Vec3 v = p - arc.center();
    const Vec3 inPlane = v - v.dot(f.z) * f.z;
    const Interval d = arc.domain();
    const auto offsetAt = [&](double t) {
        return arc.radius() * (std::cos(t) * f.x + std::sin(t) * f.y);
    };
    const auto add = [&](Candidates& candidates, double t) {
        const Vec3 q = offsetAt(t);
        candidates.add(t, arc.point(t), (q - v).norm());
    };
    Candidates candidates;
    add(candidates, d.t0);
    if (inPlane.norm() <= tolerance) {
        return candidates.best(tolerance);
    }
    add(candidates, d.t1);
    double u =
        std::fmod(std::atan2(inPlane.dot(f.y), inPlane.dot(f.x)) - d.t0, 2.0 * std::numbers::pi);
    if (u < 0.0) {
        u += 2.0 * std::numbers::pi;
    }
    if (u <= arc.sweep()) {
        add(candidates, std::min(d.t0 + u, d.t1));
    }
    return candidates.best(tolerance);
}

CurveProjection generalClosest(const Curve& curve, const Vec3& p, double tolerance)
{
    Candidates candidates;
    // Design §5.3, step 4: the ends of the curve, and its breaks, where the
    // tangent may jump and Newton gives up at the end of a step.
    for (const double t : curve.breaks()) {
        candidates.add(t, curve.point(t), p);
    }

    const Box box = curve.box();
    const double sag = kRelativeSag * (box.max - box.min).norm();
    if (!(sag > 0.0) || !std::isfinite(sag)) {
        return candidates.best(tolerance);
    }
    // Steps 1 and 2: the approximation and the bound by its chords.
    const std::vector<double> t = tessellate(curve, sag);
    std::vector<Vec3> points;
    points.reserve(t.size());
    for (const double tk : t) {
        points.push_back(curve.point(tk));
    }
    std::vector<double> u(t.size() - 1);
    std::vector<double> chord(t.size() - 1);
    double bound = std::numeric_limits<double>::infinity();
    for (std::size_t k = 0; k + 1 < t.size(); ++k) {
        u[k] = segmentParameter(p, points[k], points[k + 1]);
        chord[k] = (points[k] + u[k] * (points[k + 1] - points[k]) - p).norm();
        bound = std::min(bound, chord[k]);
    }
    // Step 3: Newton in the steps whose chord is near enough.
    for (std::size_t k = 0; k + 1 < t.size(); ++k) {
        if (chord[k] <= bound + 2.0 * sag) {
            newtonInStep(curve, p, t[k], t[k + 1], t[k] + u[k] * (t[k + 1] - t[k]), tolerance,
                         candidates);
        }
    }
    return candidates.best(tolerance);
}

} // namespace

CurveProjection closestPoint(const Curve& curve, const Vec3& p, double tolerance)
{
    switch (curve.kind()) {
    case CurveKind::Line:
        return lineClosest(static_cast<const LineCurve&>(curve), p);
    case CurveKind::Polyline:
        return polylineClosest(static_cast<const PolylineCurve&>(curve), p, tolerance);
    case CurveKind::Arc:
        return arcClosest(static_cast<const ArcCurve&>(curve), p, tolerance);
    case CurveKind::Ellipse: // design 016 §5.3: the general path
    case CurveKind::Spline:
    case CurveKind::Other:
        break;
    }
    return generalClosest(curve, p, tolerance);
}

} // namespace fem::geom
