#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/modify.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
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

} // namespace fem::geom
