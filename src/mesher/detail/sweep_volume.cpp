#include "detail/sweep_volume.hpp"

#include <fem/geom/box_tree.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/plane_frame.hpp>
#include <fem/geom/region.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <numbers>
#include <utility>
#include <vector>

// Feature 026 (design §5.3, §5.7; REQ-026-13, 15): a sweep as a volume. A
// point is judged by the exact curves of the section: first its distance to
// the caps and the walls (On), then, off all of them, by the crossings of a
// ray in the plane of the section with chords of the curves, each chord made
// shorter until the point is out of the band between it and its curve.

namespace fem::mesher::detail {

namespace {

using Eigen::Vector2d;
using geom::Vec3;

constexpr double kTwoPi = 2.0 * std::numbers::pi;
constexpr double kInfinity = std::numeric_limits<double>::infinity();
// The sag of the chords of an edge, as a part of the diagonal of its box.
constexpr double kChordSag = 1e-4;
// The cells of the arc length table of each smooth stretch, before the
// halvings, and how deep these go.
constexpr int kLengthCells = 16;
constexpr int kLengthDepth = 24;
constexpr int kNewtonSteps = 60;

// The 8-point Gauss rule on [-1, 1].
constexpr std::array<double, 4> kGaussNodes{0.18343464249564980494, 0.52553240991632898582,
                                            0.79666647741362673959, 0.96028985649753623168};
constexpr std::array<double, 4> kGaussWeights{0.36268378337836198297, 0.31370664587788728734,
                                              0.22238103445337447054, 0.10122853629037625915};

double speed(const geom::Curve& curve, double t)
{
    return curve.derivatives(t).first.norm();
}

double gaussLength(const geom::Curve& curve, double a, double b)
{
    const double centre = 0.5 * (a + b);
    const double half = 0.5 * (b - a);
    double sum = 0.0;
    for (std::size_t k = 0; k < kGaussNodes.size(); ++k) {
        const double x = half * kGaussNodes[k];
        sum += kGaussWeights[k] * (speed(curve, centre - x) + speed(curve, centre + x));
    }
    return half * sum;
}

double boxDistance(const geom::Box& box, const Vec3& p)
{
    return (p - p.cwiseMax(box.min).cwiseMin(box.max)).norm();
}

geom::Box joined(const geom::Box& a, const geom::Box& b)
{
    return {.min = a.min.cwiseMin(b.min), .max = a.max.cwiseMax(b.max)};
}

geom::Box emptyBox()
{
    return {.min = Vec3::Constant(kInfinity), .max = Vec3::Constant(-kInfinity)};
}

// The part 0 .. 1 of the way from a to b nearest to p.
template <typename Point>
double segmentPart(const Point& p, const Point& a, const Point& b)
{
    const Point d = b - a;
    const double squared = d.squaredNorm();
    return squared > 0.0 ? std::clamp((p - a).dot(d) / squared, 0.0, 1.0) : 0.0;
}

template <typename Point>
double segmentDistance(const Point& p, const Point& a, const Point& b)
{
    return (a + segmentPart(p, a, b) * (b - a) - p).norm();
}

struct Nearest
{
    double t = 0.0; // of the curve
    Vec3 point = Vec3::Zero();
    double distance = kInfinity;
};

// An edge of the section, with what the repeated questions need.
struct Edge
{
    std::unique_ptr<geom::Curve> curve;
    geom::Interval domain;
    bool straight = false;
    const geom::ArcCurve* arc = nullptr; // when it is one
    bool reversed = false;
    bool closed = false;
    bool onAxis = false;
    double length = 0.0;
    Vec3 start = Vec3::Zero(); // as it is walked
    Vec3 end = Vec3::Zero();
    geom::Box box;
    // The chords, in the sense of the curve; the curve within `sag` of them.
    std::vector<double> chordT;
    std::vector<Vec3> chord;
    double sag = 0.0;
    // Not straight nor an arc: the length up to each of these parameters,
    // one Gauss rule being enough between two.
    std::vector<double> cellT;
    std::vector<double> cellLength;

    // The part of the length up to t, in the sense of the curve.
    [[nodiscard]] double part(double t) const
    {
        if (t <= domain.t0) {
            return 0.0;
        }
        if (t >= domain.t1) {
            return 1.0;
        }
        if (cellT.empty() || length <= 0.0) {
            return (t - domain.t0) / (domain.t1 - domain.t0);
        }
        const std::size_t k = cellOf(cellT, t);
        return std::clamp((cellLength[k] + gaussLength(*curve, cellT[k], t)) / length, 0.0, 1.0);
    }

    // The other way.
    [[nodiscard]] double parameter(double part) const
    {
        if (cellT.empty() || length <= 0.0) {
            return domain.t0 + part * (domain.t1 - domain.t0);
        }
        const double wanted = part * length;
        const std::size_t k = cellOf(cellLength, wanted);
        const double from = cellT[k];
        double lo = from;
        double hi = cellT[k + 1];
        const double cell = cellLength[k + 1] - cellLength[k];
        const double s = wanted - cellLength[k];
        if (!(cell > 0.0)) {
            return lo;
        }
        // From the cubic through the ends with their speeds, Newton: the
        // cells are short, so one or two steps get there.
        const double u = s / cell;
        double t = lo + u * (hi - lo);
        const double v0 = speed(*curve, lo);
        const double v1 = speed(*curve, hi);
        if (v0 > 0.0 && v1 > 0.0) {
            const double c = 1.0 - u;
            const double cubic = (u * u * (3.0 - 2.0 * u) * (hi - lo)) + (u * c * c * cell / v0) -
                                 (u * u * c * cell / v1);
            if (cubic > 0.0 && cubic < hi - lo) {
                t = lo + cubic;
            }
        }
        for (int step = 0; step < kNewtonSteps; ++step) {
            const double g = gaussLength(*curve, from, t) - s;
            (g < 0.0 ? lo : hi) = t;
            // Quadratic: the error after this step is below the rounding.
            const bool close = std::abs(g) <= 1e-8 * cell;
            const double v = speed(*curve, t);
            const double next = v > 0.0 ? t - g / v : lo;
            if (next > lo && next < hi) {
                t = next;
            } else if (!close) {
                t = 0.5 * (lo + hi);
            }
            if (close) {
                break;
            }
        }
        return t;
    }

    [[nodiscard]] Vec3 at(double fraction) const // as it is walked
    {
        if (fraction <= 0.0) {
            return start;
        }
        if (fraction >= 1.0) {
            return end;
        }
        if (straight) {
            return start + fraction * (end - start);
        }
        return curve->point(parameter(reversed ? 1.0 - fraction : fraction));
    }

    [[nodiscard]] Nearest nearest(const Vec3& p) const
    {
        if (straight) {
            const Vec3& a = chord.front();
            const Vec3& b = chord.back();
            const double u = segmentPart(p, a, b);
            const Vec3 q = a + u * (b - a);
            return {.t = domain.t0 + u * (domain.t1 - domain.t0),
                    .point = q,
                    .distance = (q - p).norm()};
        }
        return arc != nullptr ? nearestOnArc(p) : nearestOnCurve(p);
    }

    [[nodiscard]] bool within(const Vec3& p, double reach) const
    {
        return boxDistance(box, p) <= reach && nearest(p).distance <= reach;
    }

private:
    // The k with table[k] <= x, and k + 1 in the table.
    [[nodiscard]] static std::size_t cellOf(const std::vector<double>& table, double x)
    {
        const auto after = std::upper_bound(table.begin() + 1, table.end() - 1, x);
        return static_cast<std::size_t>(after - table.begin()) - 1;
    }

    [[nodiscard]] Nearest candidate(double t, const Vec3& p) const
    {
        const Vec3 q = curve->point(t);
        return {.t = t, .point = q, .distance = (q - p).norm()};
    }

    [[nodiscard]] Nearest nearestOnArc(const Vec3& p) const
    {
        const Vec3 v = p - arc->center();
        double u =
            std::fmod(std::atan2(v.dot(arc->frame().y), v.dot(arc->frame().x)) - domain.t0, kTwoPi);
        if (u < 0.0) {
            u += kTwoPi;
        }
        if (u <= domain.t1 - domain.t0) {
            return candidate(domain.t0 + u, p);
        }
        const Nearest a = candidate(domain.t0, p);
        const Nearest b = candidate(domain.t1, p);
        return b.distance < a.distance ? b : a;
    }

    [[nodiscard]] Nearest nearestOnCurve(const Vec3& p) const
    {
        const Nearest a = candidate(domain.t0, p);
        const Nearest b = candidate(domain.t1, p);
        Nearest best = b.distance < a.distance ? b : a;
        double bound = kInfinity;
        for (std::size_t k = 0; k + 1 < chord.size(); ++k) {
            bound = std::min(bound, segmentDistance(p, chord[k], chord[k + 1]));
        }
        for (std::size_t k = 0; k + 1 < chord.size(); ++k) {
            const double u = segmentPart(p, chord[k], chord[k + 1]);
            const Vec3 q = chord[k] + u * (chord[k + 1] - chord[k]);
            if ((q - p).norm() > bound + 2.0 * sag) {
                continue;
            }
            // Newton on C' . (C - p), kept in the chord.
            double t = chordT[k] + u * (chordT[k + 1] - chordT[k]);
            for (int step = 0; step < kNewtonSteps; ++step) {
                const geom::CurveDerivatives d = curve->derivatives(t);
                const Vec3 r = d.point - p;
                const double distance = r.norm();
                if (distance < best.distance) {
                    best = {.t = t, .point = d.point, .distance = distance};
                }
                double slope = d.first.squaredNorm() + d.second.dot(r);
                if (slope <= 0.0) {
                    slope = d.first.squaredNorm(); // downhill all the same
                }
                if (!(slope > 0.0)) {
                    break;
                }
                const double next =
                    std::clamp(t - d.first.dot(r) / slope, chordT[k], chordT[k + 1]);
                if (std::abs(next - t) <= 1e-15 * (domain.t1 - domain.t0)) {
                    break;
                }
                t = next;
            }
        }
        return best;
    }
};

// The arc length table of a smooth stretch of `edge`, from its last entry.
void addCells(Edge& edge, double a, double b, double tolerance, int depth)
{
    const double middle = 0.5 * (a + b);
    const double whole = gaussLength(*edge.curve, a, b);
    if (depth < kLengthDepth && a < middle && middle < b) {
        const double halves =
            gaussLength(*edge.curve, a, middle) + gaussLength(*edge.curve, middle, b);
        if (std::abs(whole - halves) > tolerance) {
            addCells(edge, a, middle, tolerance, depth + 1);
            addCells(edge, middle, b, tolerance, depth + 1);
            return;
        }
    }
    edge.cellT.push_back(b);
    edge.cellLength.push_back(edge.cellLength.back() + whole);
}

void makeLengthTable(Edge& edge, double diagonal)
{
    const geom::Curve& curve = *edge.curve;
    std::vector<double> breaks = curve.breaks();
    if (curve.kind() == geom::CurveKind::Spline) {
        // The curve is smooth between its knots only.
        for (const double u : static_cast<const geom::NurbsCurve&>(curve).knots()) {
            if (u > edge.domain.t0 && u < edge.domain.t1) {
                breaks.push_back(u);
            }
        }
        std::ranges::sort(breaks);
        const auto repeated = std::ranges::unique(breaks);
        breaks.erase(repeated.begin(), repeated.end());
    }
    edge.cellT = {edge.domain.t0};
    edge.cellLength = {0.0};
    const double allowed = 1e-15 * diagonal;
    for (std::size_t k = 0; k + 1 < breaks.size(); ++k) {
        double a = breaks[k];
        for (int c = 1; c <= kLengthCells; ++c) {
            const double b = c == kLengthCells
                                 ? breaks[k + 1]
                                 : breaks[k] + (breaks[k + 1] - breaks[k]) * c / kLengthCells;
            addCells(edge, a, b, allowed, 0);
            a = b;
        }
    }
    edge.length = edge.cellLength.back();
}

Edge makeEdge(const geom::RegionEdge& from, double tolerance)
{
    Edge edge;
    edge.curve = geom::curveOf(geom::Entity{.id = {}, .shape = geom::edgeShape(from)});
    const geom::Curve& curve = *edge.curve;
    edge.domain = curve.domain();
    edge.straight = curve.kind() == geom::CurveKind::Line;
    if (curve.kind() == geom::CurveKind::Arc) {
        edge.arc = static_cast<const geom::ArcCurve*>(edge.curve.get());
    }
    edge.reversed = from.reversed;
    edge.start = geom::edgeStart(from);
    edge.end = geom::edgeEnd(from);
    edge.closed = !edge.straight && (edge.end - edge.start).norm() <= tolerance;
    edge.box = curve.box();
    const double diagonal = (edge.box.max - edge.box.min).norm();
    if (edge.straight || !(diagonal > 0.0)) {
        edge.chordT = {edge.domain.t0, edge.domain.t1};
    } else {
        edge.sag = kChordSag * diagonal;
        edge.chordT = geom::tessellate(curve, edge.sag);
    }
    edge.chord.reserve(edge.chordT.size());
    for (const double t : edge.chordT) {
        edge.chord.push_back(curve.point(t));
    }
    if (edge.straight || edge.arc != nullptr) {
        edge.length = geom::length(curve);
    } else {
        makeLengthTable(edge, diagonal);
    }
    return edge;
}

// Whether the ray from p along +x crosses the segment.
bool crosses(const Vector2d& p, const Vector2d& a, const Vector2d& b)
{
    if ((a.y() > p.y()) == (b.y() > p.y())) {
        return false;
    }
    return a.x() + (p.y() - a.y()) * (b.x() - a.x()) / (b.y() - a.y()) > p.x();
}

} // namespace

struct SweepVolume::Impl
{
    geom::SweepShape shape;
    double tolerance = 0.0;
    std::vector<std::vector<Edge>> loops;
    std::vector<FaceId> faces;
    geom::Box box;
    // The plane of the section: its normal, and two axes. In a revolution x
    // is the way out of the axis, y the axis, and the origin is on it.
    Vec3 origin = Vec3::Zero();
    Vec3 x = Vec3::UnitX();
    Vec3 y = Vec3::UnitY();
    Vec3 normal = Vec3::UnitZ();
    bool revolution = false;
    bool fullTurn = false;
    // Extrusion: the vector as a unit, and its cosine to the normal.
    Vec3 along = Vec3::UnitZ();
    double cosine = 1.0;

    Impl(geom::SweepShape sweep, double tol)
        : shape(std::move(sweep))
        , tolerance(tol)
    {
        revolution = shape.kind == geom::SweepKind::Revolution;
        fullTurn = shape.fullTurn();
        loops.reserve(shape.section.loops.size());
        for (const geom::RegionLoop& loop : shape.section.loops) {
            std::vector<Edge>& edges = loops.emplace_back();
            edges.reserve(loop.size());
            for (const geom::RegionEdge& edge : loop) {
                edges.push_back(makeEdge(edge, tolerance));
            }
        }
        const geom::PlaneFrame frame = geom::planeFrame(shape.section.normal);
        normal = frame.z;
        const Vec3 first =
            loops.empty() || loops.front().empty() ? Vec3::Zero() : loops.front().front().start;
        if (revolution) {
            shape.axisDirection.normalize();
            y = shape.axisDirection;
            x = normal.cross(y).normalized();
            normal = y.cross(x);
            origin = shape.axisPoint + (first - shape.axisPoint).dot(y) * y;
            for (std::vector<Edge>& loop : loops) {
                for (Edge& edge : loop) {
                    edge.onAxis = std::ranges::all_of(edge.chord, [&](const Vec3& p) {
                        return std::abs((p - origin).dot(x)) <= tolerance;
                    });
                }
            }
        } else {
            x = frame.x;
            y = frame.y;
            origin = first;
            along = shape.vector.normalized();
            cosine = std::abs(along.dot(normal));
        }
        listFaces();
        box = emptyBox();
        for (const FaceId& face : faces) {
            box = joined(box, exactBox(face));
        }
        box = geom::grown(box, tolerance);
    }

    void listFaces()
    {
        if (!fullTurn) {
            faces.push_back({.kind = FaceId::Kind::Start});
            faces.push_back({.kind = FaceId::Kind::End});
        }
        for (std::size_t l = 0; l < loops.size(); ++l) {
            for (std::size_t e = 0; e < loops[l].size(); ++e) {
                if (!loops[l][e].onAxis) {
                    faces.push_back({.kind = FaceId::Kind::Wall,
                                     .loop = static_cast<int>(l),
                                     .edge = static_cast<int>(e)});
                }
            }
        }
    }

    [[nodiscard]] const Edge& edgeOf(int loop, int edge) const
    {
        return loops[static_cast<std::size_t>(loop)][static_cast<std::size_t>(edge)];
    }

    // p, on the end of the sweep, moved back to its start.
    [[nodiscard]] Vec3 back(const Vec3& p) const
    {
        if (!revolution) {
            return p - shape.vector;
        }
        return shape.axisPoint +
               Eigen::AngleAxisd(-shape.angle, shape.axisDirection) * (p - shape.axisPoint);
    }

    [[nodiscard]] Vector2d flat(const Vec3& p) const
    {
        const Vec3 d = p - origin;
        return {d.dot(x), d.dot(y)};
    }

    // Revolution: the radius of p and its angle from the section, the one
    // nearest to the range.
    struct Turned
    {
        double radius = 0.0;
        double height = 0.0;
        double angle = 0.0;
    };
    [[nodiscard]] Turned turned(const Vec3& p) const
    {
        const Vec3 d = p - origin;
        const double a = d.dot(x);
        const double b = d.dot(normal);
        double angle = std::atan2(b, a); // (-pi, pi]
        if (angle < 0.0) {
            const double up = angle + kTwoPi;
            if (fullTurn || up - shape.angle < -angle) {
                angle = up;
            }
        }
        return {.radius = std::hypot(a, b), .height = d.dot(y), .angle = angle};
    }

    [[nodiscard]] Pulled pull(const Vec3& p) const
    {
        if (!revolution) {
            const double f = (p - origin).dot(normal) / shape.vector.dot(normal);
            return {.point = p - f * shape.vector, .fraction = f};
        }
        const Turned at = turned(p);
        return {.point = origin + at.radius * x + at.height * y,
                .fraction = at.radius <= tolerance ? 0.0 : at.angle / shape.angle};
    }

    // --- The section -------------------------------------------------------

    [[nodiscard]] double edgesDistance(const Vec3& p) const
    {
        double best = kInfinity;
        for (const std::vector<Edge>& loop : loops) {
            for (const Edge& edge : loop) {
                if (boxDistance(edge.box, p) < best) {
                    best = std::min(best, edge.nearest(p).distance);
                }
            }
        }
        return best;
    }

    [[nodiscard]] bool nearEdges(const Vec3& p, double reach) const
    {
        return std::ranges::any_of(loops, [&](const std::vector<Edge>& loop) {
            return std::ranges::any_of(loop,
                                       [&](const Edge& edge) { return edge.within(p, reach); });
        });
    }

    // The parity of the crossings of the ray from p with the curve from t0 to
    // t1, within `sag` of its chord: off that band the chord does as well.
    [[nodiscard]] bool curveCrosses(const Edge& edge, const Vector2d& p, double t0,
                                    const Vector2d& a, double t1, const Vector2d& b,
                                    double sag) const
    {
        const double middle = 0.5 * (t0 + t1);
        if (sag <= 1e-3 * tolerance || t0 >= middle || middle >= t1 ||
            segmentDistance(p, a, b) > sag) {
            return crosses(p, a, b);
        }
        // Halving the chord of a smooth curve quarters its sag.
        const Vector2d m = flat(edge.curve->point(middle));
        return curveCrosses(edge, p, t0, a, middle, m, 0.5 * sag) !=
               curveCrosses(edge, p, middle, m, t1, b, 0.5 * sag);
    }

    // The same for a whole edge, with its ends as its neighbours have them.
    [[nodiscard]] bool edgeCrosses(const Edge& edge, const Vector2d& p, const Vector2d& start,
                                   const Vector2d& end) const
    {
        if (edge.straight) {
            return crosses(p, start, end);
        }
        bool odd = false;
        const std::size_t n = edge.chord.size() - 1;
        const Vector2d& last = edge.reversed ? start : end;
        Vector2d before = edge.reversed ? end : start;
        for (std::size_t k = 0; k < n; ++k) {
            const Vector2d after = k + 1 < n ? flat(edge.chord[k + 1]) : last;
            odd ^=
                curveCrosses(edge, p, edge.chordT[k], before, edge.chordT[k + 1], after, edge.sag);
            before = after;
        }
        return odd;
    }

    // p, a point of the plane off the edges, is inside the section. With
    // `acrossAxis` the edges on the axis do not count: the volume goes on.
    [[nodiscard]] bool inSection(const Vec3& point, bool acrossAxis) const
    {
        const Vector2d p = flat(point);
        bool inside = false;
        for (const std::vector<Edge>& loop : loops) {
            for (std::size_t e = 0; e < loop.size(); ++e) {
                const Edge& edge = loop[e];
                if (acrossAxis && edge.onAxis) {
                    continue; // every point is on its right: the ray misses it
                }
                // Each vertex as one point, so that a ray through it counts
                // it once.
                inside ^=
                    edgeCrosses(edge, p, flat(edge.start), flat(loop[(e + 1) % loop.size()].start));
            }
        }
        return inside;
    }

    // --- The faces ---------------------------------------------------------

    // p, moved to the start for the other cap, is on the cap.
    [[nodiscard]] bool onCap(const Vec3& p) const
    {
        const double h = (p - origin).dot(normal);
        if (std::abs(h) > tolerance) {
            return false;
        }
        const Vec3 foot = p - h * normal;
        return nearEdges(foot, std::sqrt((tolerance * tolerance) - (h * h))) ||
               inSection(foot, false);
    }

    [[nodiscard]] double capDistance(const Vec3& p) const
    {
        const double h = (p - origin).dot(normal);
        const Vec3 foot = p - h * normal;
        return inSection(foot, false) ? std::abs(h) : std::hypot(h, edgesDistance(foot));
    }

    // p is on the wall of `edge`, its rims left out: the point of the wall
    // nearest to p is between them.
    [[nodiscard]] bool onWallInside(const Edge& edge, const Vec3& p) const
    {
        if (revolution) {
            const Turned at = turned(p);
            return (fullTurn || (at.angle >= 0.0 && at.angle <= shape.angle)) &&
                   edge.within(origin + at.radius * x + at.height * y, tolerance);
        }
        const Pulled at = pull(p);
        const double reach = tolerance / cosine;
        if (boxDistance(edge.box, at.point) > reach) {
            return false;
        }
        const Nearest closest = edge.nearest(at.point);
        if (closest.distance > reach) {
            return false;
        }
        // The nearest generating line: the curve is straight at this scale.
        Vec3 r = closest.point - at.point;
        const Vec3 tangent = edge.curve->derivatives(closest.t).first.normalized();
        const Vec3 across = tangent - tangent.dot(along) * along;
        if (across.squaredNorm() > 0.0) {
            const double part = edge.part(closest.t);
            r += std::clamp(-r.dot(across) / across.squaredNorm(), -part * edge.length,
                            (1.0 - part) * edge.length) *
                 tangent;
        }
        const double shift = r.dot(along);
        const double fraction = at.fraction - (shift / shape.vector.norm());
        return (r - shift * along).norm() <= tolerance && fraction >= 0.0 && fraction <= 1.0;
    }

    [[nodiscard]] bool onRims(const Edge& edge, const Vec3& p) const
    {
        return !fullTurn && (edge.within(p, tolerance) || edge.within(back(p), tolerance));
    }

    // p is on the path of the vertex `v` of the section.
    [[nodiscard]] bool onPath(const Vec3& v, const Vec3& p) const
    {
        if (!revolution) {
            return segmentDistance(p, v, Vec3(v + shape.vector)) <= tolerance;
        }
        const Vector2d at = flat(v);
        if (std::abs(at.x()) <= tolerance) {
            return false; // it stays where it is
        }
        const Turned t = turned(p);
        return (fullTurn || (t.angle >= 0.0 && t.angle <= shape.angle)) &&
               std::hypot(t.radius - at.x(), t.height - at.y()) <= tolerance;
    }

    [[nodiscard]] bool onBorder(const FaceId& face, const Vec3& p) const
    {
        if (face.kind != FaceId::Kind::Wall) {
            return nearEdges(face.kind == FaceId::Kind::Start ? p : back(p), tolerance);
        }
        const Edge& edge = edgeOf(face.loop, face.edge);
        return onRims(edge, p) || (!edge.closed && (onPath(edge.start, p) || onPath(edge.end, p)));
    }

    // --- The boxes ---------------------------------------------------------

    // The box of `edge` turned over [from, to].
    void addTurned(geom::Box& out, const Edge& edge, double from, double to) const
    {
        for (const Vec3& p : edge.chord) {
            const Vector2d q = flat(p);
            for (int k = 0; k < 3; ++k) {
                const double centre = origin[k] + q.y() * y[k];
                const auto add = [&](double angle) {
                    const double value =
                        centre + q.x() * (std::cos(angle) * x[k] + std::sin(angle) * normal[k]);
                    out.min[k] = std::min(out.min[k], value - edge.sag);
                    out.max[k] = std::max(out.max[k], value + edge.sag);
                };
                add(from);
                add(to);
                const double extreme = std::atan2(normal[k], x[k]);
                for (int turn = -1; turn <= 4; ++turn) {
                    const double angle = extreme + turn * std::numbers::pi;
                    if (angle > from && angle < to) {
                        add(angle);
                    }
                }
            }
        }
    }

    [[nodiscard]] geom::Box exactBox(const FaceId& face) const
    {
        geom::Box out = emptyBox();
        const auto add = [&](const Edge& edge, bool start, bool end) {
            if (start) {
                out = joined(out, edge.box);
            }
            if (end && !revolution) {
                out = joined(
                    out, {.min = edge.box.min + shape.vector, .max = edge.box.max + shape.vector});
            } else if (end) {
                addTurned(out, edge, start ? 0.0 : shape.angle, shape.angle);
            }
        };
        if (face.kind == FaceId::Kind::Wall) {
            add(edgeOf(face.loop, face.edge), true, true);
            return out;
        }
        for (const std::vector<Edge>& loop : loops) {
            for (const Edge& edge : loop) {
                add(edge, face.kind == FaceId::Kind::Start, face.kind == FaceId::Kind::End);
            }
        }
        return out;
    }

    // --- The samples -------------------------------------------------------

    // Points inside the section: the middles of the stretches that some lines
    // along x have in it.
    [[nodiscard]] std::vector<Vec3> insidePoints() const
    {
        std::vector<std::pair<Vector2d, Vector2d>> chords;
        double low = kInfinity;
        double high = -kInfinity;
        for (const std::vector<Edge>& loop : loops) {
            for (const Edge& edge : loop) {
                for (std::size_t k = 0; k + 1 < edge.chord.size(); ++k) {
                    chords.emplace_back(flat(edge.chord[k]), flat(edge.chord[k + 1]));
                    low = std::min({low, chords.back().first.y(), chords.back().second.y()});
                    high = std::max({high, chords.back().first.y(), chords.back().second.y()});
                }
            }
        }
        std::vector<Vec3> out;
        std::vector<double> cuts;
        for (const double part : {0.5, 0.21, 0.83}) {
            const double level = low + part * (high - low);
            cuts.clear();
            for (const auto& [a, b] : chords) {
                if ((a.y() > level) != (b.y() > level)) {
                    cuts.push_back(a.x() + (level - a.y()) * (b.x() - a.x()) / (b.y() - a.y()));
                }
            }
            std::ranges::sort(cuts);
            for (std::size_t k = 0; k + 1 < cuts.size(); k += 2) {
                const Vec3 p = origin + 0.5 * (cuts[k] + cuts[k + 1]) * x + level * y;
                if (inSection(p, false)) {
                    out.push_back(p);
                }
            }
        }
        return out;
    }
};

SweepVolume::SweepVolume(const geom::SweepShape& shape, double tolerance)
    : m_impl(std::make_shared<const Impl>(shape, tolerance))
{}

const geom::SweepShape& SweepVolume::shape() const noexcept
{
    return m_impl->shape;
}

double SweepVolume::tolerance() const noexcept
{
    return m_impl->tolerance;
}

const geom::Box& SweepVolume::box() const noexcept
{
    return m_impl->box;
}

const std::vector<FaceId>& SweepVolume::faces() const noexcept
{
    return m_impl->faces;
}

geom::Box SweepVolume::faceBox(const FaceId& face) const
{
    return geom::grown(m_impl->exactBox(face), m_impl->tolerance);
}

PointPlace SweepVolume::place(const Vec3& p) const
{
    const Impl& v = *m_impl;
    if ((p.array() < v.box.min.array()).any() || (p.array() > v.box.max.array()).any()) {
        return PointPlace::Outside;
    }
    if (!v.fullTurn && (v.onCap(p) || v.onCap(v.back(p)))) {
        return PointPlace::On; // the rims of the walls included
    }
    for (const std::vector<Edge>& loop : v.loops) {
        for (const Edge& edge : loop) {
            if (!edge.onAxis && v.onWallInside(edge, p)) {
                return PointPlace::On;
            }
        }
    }
    const Pulled at = v.pull(p);
    if (!v.fullTurn && (at.fraction < 0.0 || at.fraction > 1.0)) {
        return PointPlace::Outside;
    }
    return v.inSection(at.point, v.revolution) ? PointPlace::Inside : PointPlace::Outside;
}

double SweepVolume::clearance(const Vec3& p) const
{
    if (place(p) != PointPlace::Outside) {
        return 0.0;
    }
    const Impl& v = *m_impl;
    double best = kInfinity;
    if (!v.fullTurn) {
        best = std::min(v.capDistance(p), v.capDistance(v.back(p)));
    }
    const Pulled at = v.pull(p);
    if (v.fullTurn || (at.fraction >= 0.0 && at.fraction <= 1.0)) {
        best = std::min(best, v.cosine * v.edgesDistance(at.point));
    } else if (!v.revolution) {
        // Past a cap an oblique wall may still be nearer than the cap: the
        // volume is inside the slab of the caps and the endless prism.
        const double past =
            std::max(-at.fraction, at.fraction - 1.0) * std::abs(v.shape.vector.dot(v.normal));
        const double beside =
            v.inSection(at.point, false) ? 0.0 : v.cosine * v.edgesDistance(at.point);
        best = std::min(best, std::max(past, beside));
    }
    return best;
}

bool SweepVolume::onFace(const FaceId& face, const Vec3& p) const
{
    switch (face.kind) {
    case FaceId::Kind::Start:
        return m_impl->onCap(p);
    case FaceId::Kind::End:
        return m_impl->onCap(m_impl->back(p));
    case FaceId::Kind::Wall:
        break;
    }
    const Edge& edge = m_impl->edgeOf(face.loop, face.edge);
    return m_impl->onRims(edge, p) || m_impl->onWallInside(edge, p);
}

bool SweepVolume::onBorder(const FaceId& face, const Vec3& p) const
{
    return m_impl->onBorder(face, p);
}

SweepVolume::Samples SweepVolume::samples(const FaceId& face) const
{
    const Impl& v = *m_impl;
    Samples out;
    const auto addEdge = [&](const Edge& edge, double fraction) {
        for (const double s : {0.0, 0.25, 0.5, 0.75, 1.0}) {
            if (s < 1.0 || !edge.closed) {
                out.points.push_back(geom::sweepPoint(v.shape, edge.at(s), fraction));
            }
        }
    };
    if (face.kind != FaceId::Kind::Wall) {
        const double fraction = face.kind == FaceId::Kind::Start ? 0.0 : 1.0;
        for (const std::vector<Edge>& loop : v.loops) {
            for (const Edge& edge : loop) {
                addEdge(edge, fraction);
            }
        }
        out.borderCount = out.points.size();
        for (const Vec3& p : v.insidePoints()) {
            out.points.push_back(geom::sweepPoint(v.shape, p, fraction));
        }
        return out;
    }
    const Edge& edge = v.edgeOf(face.loop, face.edge);
    if (!v.fullTurn) {
        addEdge(edge, 0.0);
        addEdge(edge, 1.0);
    }
    if (!edge.closed) {
        for (const Vec3& p : {edge.start, edge.end}) {
            if (v.revolution && std::abs(v.flat(p).x()) <= v.tolerance) {
                continue; // it stays on the axis
            }
            if (v.fullTurn) {
                out.points.push_back(p);
            }
            for (const double f : {0.25, 0.5, 0.75}) {
                out.points.push_back(geom::sweepPoint(v.shape, p, f));
            }
        }
    }
    out.borderCount = out.points.size();
    for (const double s : {0.21, 0.5, 0.83}) {
        for (const double f : {0.21, 0.5, 0.83}) {
            out.points.push_back(geom::sweepPoint(v.shape, edge.at(s), f));
        }
    }
    return out;
}

Vec3 SweepVolume::edgePoint(int loop, int edge, double s) const
{
    return m_impl->edgeOf(loop, edge).at(s);
}

double SweepVolume::edgeLength(int loop, int edge) const
{
    return m_impl->edgeOf(loop, edge).length;
}

bool SweepVolume::edgeOnAxis(int loop, int edge) const
{
    return m_impl->edgeOf(loop, edge).onAxis;
}

SweepVolume::OnEdge SweepVolume::nearestOnEdge(int loop, int edge, const Vec3& p) const
{
    const Edge& e = m_impl->edgeOf(loop, edge);
    const Nearest closest = e.nearest(p);
    const double part = e.part(closest.t);
    OnEdge out{.fraction = e.reversed ? 1.0 - part : part, .distance = closest.distance};
    // The seam of a closed edge is its start.
    if (e.closed && (1.0 - out.fraction) * e.length <= m_impl->tolerance) {
        out.fraction = 0.0;
    }
    return out;
}

SweepVolume::Pulled SweepVolume::pullBack(const Vec3& p) const
{
    return m_impl->pull(p);
}

bool sameFace(const SweepVolume& a, const FaceId& fa, const SweepVolume& b, const FaceId& fb)
{
    if (!geom::overlaps(a.faceBox(fa), b.faceBox(fb))) {
        return false;
    }
    // The border on the border, not only on the face: a disc and an annulus.
    const auto within = [](const SweepVolume& from, const FaceId& f, const SweepVolume& to,
                           const FaceId& g) {
        const SweepVolume::Samples samples = from.samples(f);
        for (std::size_t k = 0; k < samples.points.size(); ++k) {
            const Vec3& p = samples.points[k];
            if (k < samples.borderCount ? !to.onBorder(g, p) : !to.onFace(g, p)) {
                return false;
            }
        }
        return true;
    };
    return within(a, fa, b, fb) && within(b, fb, a, fa);
}

} // namespace fem::mesher::detail
