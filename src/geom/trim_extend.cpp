#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/modify.hpp>

#include <tl/expected.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <utility>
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

} // namespace fem::geom
