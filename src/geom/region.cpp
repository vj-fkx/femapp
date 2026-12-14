// Feature 019 (design §4.2, §5.4 to §5.6; REQ-019-12 to 15, 19 to 21, 25):
// the regions in geom.

#include "detail/occt_region.hpp"
#include "detail/quadrature.hpp"
#include "detail/region_build.hpp"

#include <fem/geom/box_tree.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/plane_frame.hpp>
#include <fem/geom/region.hpp>

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <type_traits>
#include <unordered_map>
#include <variant>
#include <vector>

namespace fem::geom {

namespace {

// Design §5.5: of an edge in the plane (o; x, y), by Green's formula, in
// the sense it is walked: the area, the first moments Sx (of y) and Sy (of
// x), and the second ones Ixx (of y^2), Iyy (of x^2) and Ixy.
using Moments = Eigen::Matrix<double, 6, 1>;

Moments momentsOf(const RegionEdge& edge, const Vec3& o, const Vec3& ex, const Vec3& ey)
{
    const std::unique_ptr<Curve> curve = curveOf(Entity{.id = {}, .shape = edgeShape(edge)});
    const Moments m = detail::integrateCurve<6>(*curve, [&](const CurveDerivatives& d) {
        const double x = (d.point - o).dot(ex);
        const double y = (d.point - o).dot(ey);
        const double dx = d.first.dot(ex);
        const double dy = d.first.dot(ey);
        Moments f;
        f << (x * dy - y * dx) / 2.0, -y * y * dx / 2.0, x * x * dy / 2.0, -y * y * y * dx / 3.0,
            x * x * x * dy / 3.0, x * x * y * dy / 2.0;
        return f;
    });
    return edge.reversed ? Moments(-m) : m;
}

// The largest value of dir . (C(t) - o) on the curve: 32 samples a piece
// between the breaks, then a golden section search around the best.
double extremeAlong(const Curve& curve, const Vec3& dir, const Vec3& o)
{
    constexpr int kSamples = 32;
    constexpr int kSteps = 100;
    const double golden = (std::sqrt(5.0) - 1.0) / 2.0;
    const auto value = [&](double t) { return dir.dot(curve.point(t) - o); };
    const std::vector<double> breaks = curve.breaks();
    double best = -std::numeric_limits<double>::infinity();
    for (std::size_t k = 0; k + 1 < breaks.size(); ++k) {
        const double a = breaks[k];
        const double h = (breaks[k + 1] - a) / kSamples;
        int at = 0;
        double top = value(a);
        for (int i = 1; i <= kSamples; ++i) {
            const double v = value(a + h * i);
            if (v > top) {
                top = v;
                at = i;
            }
        }
        double lo = a + h * std::max(at - 1, 0);
        double hi = a + h * std::min(at + 1, kSamples);
        for (int step = 0; step < kSteps && hi - lo > 0.0; ++step) {
            const double m1 = hi - golden * (hi - lo);
            const double m2 = lo + golden * (hi - lo);
            if (value(m1) < value(m2)) {
                lo = m1;
            } else {
                hi = m2;
            }
        }
        best = std::max({best, top, value((lo + hi) / 2.0)});
    }
    return best;
}

} // namespace

EntityShape edgeShape(const RegionEdge& edge)
{
    return std::visit([](const auto& shape) -> EntityShape { return shape; }, edge.shape);
}

std::optional<EdgeShape> asEdgeShape(const EntityShape& shape)
{
    return std::visit(
        [](const auto& s) -> std::optional<EdgeShape> {
            using S = std::decay_t<decltype(s)>;
            if constexpr (std::is_same_v<S, LineEntity> || std::is_same_v<S, ArcEntity> ||
                          std::is_same_v<S, CircleEntity> || std::is_same_v<S, EllipseEntity> ||
                          std::is_same_v<S, SplineEntity>) {
                return EdgeShape{s};
            } else {
                return std::nullopt;
            }
        },
        shape);
}

Vec3 edgeStart(const RegionEdge& edge)
{
    const std::unique_ptr<Curve> curve = curveOf(Entity{.id = {}, .shape = edgeShape(edge)});
    const Interval d = curve->domain();
    return curve->point(edge.reversed ? d.t1 : d.t0);
}

Vec3 edgeEnd(const RegionEdge& edge)
{
    const std::unique_ptr<Curve> curve = curveOf(Entity{.id = {}, .shape = edgeShape(edge)});
    const Interval d = curve->domain();
    return curve->point(edge.reversed ? d.t0 : d.t1);
}

std::vector<std::unique_ptr<Curve>> regionCurves(const RegionEntity& region)
{
    std::vector<std::unique_ptr<Curve>> curves;
    for (const RegionLoop& loop : region.loops) {
        for (const RegionEdge& edge : loop) {
            if (auto curve = curveOf(Entity{.id = {}, .shape = edgeShape(edge)})) {
                curves.push_back(std::move(curve));
            }
        }
    }
    return curves;
}

std::vector<EntityShape> explodedRegion(const RegionEntity& region)
{
    std::vector<EntityShape> shapes;
    for (const RegionLoop& loop : region.loops) {
        for (const RegionEdge& edge : loop) {
            shapes.push_back(edgeShape(edge));
        }
    }
    return shapes;
}

std::vector<Vec3> loopPoints(const RegionLoop& loop)
{
    std::vector<Vec3> points;
    for (const RegionEdge& edge : loop) {
        const std::vector<Segment> segments =
            segmentsOf(Entity{.id = {}, .shape = edgeShape(edge)});
        if (segments.empty()) {
            continue;
        }
        std::vector<Vec3> along;
        along.reserve(segments.size() + 1);
        for (const Segment& s : segments) {
            along.push_back(s.a);
        }
        along.push_back(segments.back().b);
        if (edge.reversed) {
            std::ranges::reverse(along);
        }
        // The end of each edge is the start of the next one.
        points.insert(points.end(), along.begin(), along.end() - 1);
    }
    return points;
}

void reverseLoop(RegionLoop& loop)
{
    std::ranges::reverse(loop);
    for (RegionEdge& edge : loop) {
        edge.reversed = !edge.reversed;
    }
}

namespace {

// --- buildRegions (design §5.4) ----------------------------------------------

// A loop being made, with the entities it comes from.
struct Candidate
{
    // NOLINTBEGIN(readability-redundant-member-init): the {} let designated
    // initializers leave them out without -Wmissing-field-initializers.
    RegionLoop loop{};
    std::vector<EntityId> sources{};
    EntityId firstSource{};      // the entity of its first edge
    Vec3 normal = Vec3::UnitZ(); // step 4
    PlaneFrame axes{};
    Vec3 on = Vec3::Zero(); // a point of its plane
    std::vector<Vec3> samples{};
    // NOLINTEND(readability-redundant-member-init)
    bool rejected = false;
};

// An open piece for the chains (step 3): its edges in order, from `start`
// to `end`.
struct Piece
{
    EntityId id{};
    std::vector<RegionEdge> edges{}; // NOLINT(readability-redundant-member-init)
    Vec3 start = Vec3::Zero();
    Vec3 end = Vec3::Zero();
};

double angleIn(const PlaneFrame& f, const Vec3& v)
{
    return std::atan2(v.dot(f.y), v.dot(f.x));
}

// Step 2: the pieces of a polyline as lines and arcs (the bulges about its
// normal).
std::vector<RegionEdge> polylineEdges(const PolylineEntity& polyline, double tol)
{
    const std::vector<Vec3>& v = polyline.vertices;
    const std::size_t pieces = polyline.closed ? v.size() : v.size() - 1;
    const Vec3 n = polyline.normal.normalized();
    const PlaneFrame f = planeFrame(n);
    std::vector<RegionEdge> edges;
    for (std::size_t k = 0; k < pieces; ++k) {
        const Vec3& a = v[k];
        const Vec3& b = v[(k + 1) % v.size()];
        const Vec3 chord = b - a;
        if (!(chord.norm() > tol)) {
            continue;
        }
        const double bulge = k < polyline.bulges.size() ? polyline.bulges[k] : 0.0;
        if (bulge == 0.0) {
            edges.push_back({.shape = LineEntity{.start = a, .end = b}});
            continue;
        }
        // The sweep 4 atan(bulge), counterclockwise about n when positive;
        // the center on the left of the chord by (chord / 2) / tan(sweep / 2).
        const double sweep = 4.0 * std::atan(bulge);
        const double radius = chord.norm() / (2.0 * std::abs(std::sin(sweep / 2.0)));
        const Vec3 left = n.cross(chord).normalized();
        const Vec3 center = (a + b) / 2.0 + (chord.norm() / 2.0) / std::tan(sweep / 2.0) * left;
        const double from = angleIn(f, a - center);
        const double to = angleIn(f, b - center);
        if (sweep > 0.0) {
            edges.push_back({.shape = ArcEntity{.center = center,
                                                .radius = radius,
                                                .normal = n,
                                                .startAngle = from,
                                                .endAngle = to}});
        } else {
            edges.push_back({.shape = ArcEntity{.center = center,
                                                .radius = radius,
                                                .normal = n,
                                                .startAngle = to,
                                                .endAngle = from},
                             .reversed = true});
        }
    }
    return edges;
}

// Steps 1 and 2: a closed loop of its own, or an open piece, or nothing.
void classify(const Entity& entity, double tol, std::vector<Candidate>& closed,
              std::vector<Piece>& open)
{
    const auto piece = [&](std::vector<RegionEdge> edges) {
        if (edges.empty()) {
            return;
        }
        Piece p{.id = entity.id, .edges = std::move(edges)};
        p.start = edgeStart(p.edges.front());
        p.end = edgeEnd(p.edges.back());
        open.push_back(std::move(p));
    };
    const auto loop = [&](std::vector<RegionEdge> edges) {
        if (!edges.empty()) {
            closed.push_back(
                {.loop = std::move(edges), .sources = {entity.id}, .firstSource = entity.id});
        }
    };
    std::visit(
        [&](const auto& shape) {
            using S = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<S, LineEntity> || std::is_same_v<S, ArcEntity>) {
                piece({RegionEdge{.shape = shape}});
            } else if constexpr (std::is_same_v<S, CircleEntity>) {
                loop({RegionEdge{.shape = shape}});
            } else if constexpr (std::is_same_v<S, EllipseEntity> ||
                                 std::is_same_v<S, SplineEntity>) {
                const auto curve = curveOf(entity);
                if (curve != nullptr && curve->closed()) {
                    loop({RegionEdge{.shape = shape}});
                } else {
                    piece({RegionEdge{.shape = shape}});
                }
            } else if constexpr (std::is_same_v<S, PolylineEntity>) {
                if (shape.vertices.size() < 2) {
                    return;
                }
                if (shape.closed) {
                    loop(polylineEdges(shape, tol));
                } else {
                    piece(polylineEdges(shape, tol));
                }
            }
        },
        entity.shape);
}

// The welded end of a line or of a clamped spline (step 3); the curves of
// the other edges are within the tolerance already.
void weld(RegionEdge& edge, const Vec3& start, const Vec3& end)
{
    const Vec3& from = edge.reversed ? end : start;
    const Vec3& to = edge.reversed ? start : end;
    if (auto* line = std::get_if<LineEntity>(&edge.shape)) {
        line->start = from;
        line->end = to;
    } else if (auto* spline = std::get_if<SplineEntity>(&edge.shape)) {
        if (!spline->fitPoints.empty() || spline->controlPoints.size() < 2 || spline->closed) {
            return;
        }
        const auto clamped = [&](bool front) {
            const std::size_t m = static_cast<std::size_t>(spline->degree) + 1;
            if (spline->knots.size() < 2 * m) {
                return false;
            }
            const auto& k = spline->knots;
            return front ? std::all_of(k.begin(), k.begin() + static_cast<std::ptrdiff_t>(m),
                                       [&](double x) { return x == k.front(); })
                         : std::all_of(k.end() - static_cast<std::ptrdiff_t>(m), k.end(),
                                       [&](double x) { return x == k.back(); });
        };
        if (clamped(true)) {
            spline->controlPoints.front() = from;
        }
        if (clamped(false)) {
            spline->controlPoints.back() = to;
        }
    }
}

// Step 3: the open pieces joined at their ends into cycles.
void chain(std::vector<Piece>& pieces, double tol, std::vector<Candidate>& loops,
           RegionBuild& build)
{
    const std::size_t ends = 2 * pieces.size();
    const auto point = [&](std::size_t e) -> const Vec3& {
        return e % 2 == 0 ? pieces[e / 2].start : pieces[e / 2].end;
    };
    // The ends within the tolerance of each other, by a hash grid of cells
    // of 10 tolerances (27 neighbours), joined by union-find.
    std::vector<std::size_t> parent(ends);
    for (std::size_t e = 0; e < ends; ++e) {
        parent[e] = e;
    }
    const auto find = [&](std::size_t e) {
        while (parent[e] != e) {
            parent[e] = parent[parent[e]];
            e = parent[e];
        }
        return e;
    };
    const double cell = 10.0 * tol;
    using Key = std::array<std::int64_t, 3>;
    const auto keyOf = [&](const Vec3& p) {
        return Key{static_cast<std::int64_t>(std::floor(p.x() / cell)),
                   static_cast<std::int64_t>(std::floor(p.y() / cell)),
                   static_cast<std::int64_t>(std::floor(p.z() / cell))};
    };
    struct KeyHash
    {
        std::size_t operator()(const Key& k) const noexcept
        {
            std::uint64_t h = 1469598103934665603ULL;
            for (const std::int64_t v : k) {
                h = (h ^ static_cast<std::uint64_t>(v)) * 1099511628211ULL;
            }
            return static_cast<std::size_t>(h);
        }
    };
    std::unordered_map<Key, std::vector<std::size_t>, KeyHash> grid;
    for (std::size_t e = 0; e < ends; ++e) {
        const Key k = keyOf(point(e));
        for (std::int64_t dx = -1; dx <= 1; ++dx) {
            for (std::int64_t dy = -1; dy <= 1; ++dy) {
                for (std::int64_t dz = -1; dz <= 1; ++dz) {
                    const auto found = grid.find({k[0] + dx, k[1] + dy, k[2] + dz});
                    if (found == grid.end()) {
                        continue;
                    }
                    for (const std::size_t other : found->second) {
                        if ((point(other) - point(e)).norm() <= tol) {
                            parent[find(e)] = find(other);
                        }
                    }
                }
            }
        }
        grid[k].push_back(e);
    }
    // The nodes, their ends and the welded points (the mean of the ends).
    std::unordered_map<std::size_t, std::vector<std::size_t>> nodes;
    for (std::size_t e = 0; e < ends; ++e) {
        nodes[find(e)].push_back(e);
    }
    std::unordered_map<std::size_t, Vec3> welded;
    for (const auto& [node, list] : nodes) {
        Vec3 sum = Vec3::Zero();
        for (const std::size_t e : list) {
            sum += point(e);
        }
        welded[node] = sum / static_cast<double>(list.size());
    }
    // The components of the pieces through the nodes.
    std::vector<std::size_t> component(pieces.size());
    for (std::size_t i = 0; i < pieces.size(); ++i) {
        component[i] = i;
    }
    const auto top = [&](std::size_t i) {
        while (component[i] != i) {
            component[i] = component[component[i]];
            i = component[i];
        }
        return i;
    };
    for (const auto& [node, list] : nodes) {
        for (const std::size_t e : list) {
            component[top(e / 2)] = top(list.front() / 2);
        }
    }
    std::unordered_map<std::size_t, std::vector<std::size_t>> groups;
    for (std::size_t i = 0; i < pieces.size(); ++i) {
        groups[top(i)].push_back(i);
    }
    std::vector<std::vector<std::size_t>> ordered;
    ordered.reserve(groups.size());
    for (auto& [root, members] : groups) {
        ordered.push_back(std::move(members));
    }
    std::ranges::sort(ordered, {}, [](const auto& members) { return members.front(); });
    for (const std::vector<std::size_t>& members : ordered) {
        bool dangling = false;
        bool forked = false;
        for (const std::size_t i : members) {
            for (const std::size_t e : {2 * i, 2 * i + 1}) {
                const std::size_t degree = nodes[find(e)].size();
                dangling = dangling || degree == 1;
                forked = forked || degree > 2;
            }
        }
        if (dangling || forked) {
            (dangling ? build.open : build.branched) += members.size();
            continue;
        }
        // A cycle: from the first piece forward, each next piece turned so
        // that it starts where the last one ended.
        Candidate c;
        std::size_t at = members.front();
        c.firstSource = pieces[at].id;
        bool forward = true;
        const std::size_t first = find(2 * at);
        while (true) {
            const Piece& p = pieces[at];
            RegionLoop edges = p.edges;
            if (!forward) {
                reverseLoop(edges);
            }
            const std::size_t from = find(forward ? 2 * at : 2 * at + 1);
            const std::size_t to = find(forward ? 2 * at + 1 : 2 * at);
            weld(edges.front(), welded[from], edgeEnd(edges.front()));
            weld(edges.back(), edgeStart(edges.back()), welded[to]);
            c.loop.insert(c.loop.end(), edges.begin(), edges.end());
            c.sources.push_back(p.id);
            if (to == first) {
                break;
            }
            const std::size_t mine = forward ? 2 * at + 1 : 2 * at;
            const auto& there = nodes[to];
            const std::size_t next = there[0] == mine ? there[1] : there[0];
            at = next / 2;
            forward = next % 2 == 0;
        }
        std::ranges::sort(c.sources);
        const auto repeated = std::ranges::unique(c.sources);
        c.sources.erase(repeated.begin(), repeated.end());
        loops.push_back(std::move(c));
    }
}

// Step 4: the samples of a loop in its sense (each edge's start and 8
// points inside a curved one), its Newell normal, and whether it is plane.
bool plane(Candidate& c, double tol)
{
    constexpr int kInside = 8;
    for (const RegionEdge& edge : c.loop) {
        const auto curve = curveOf(Entity{.id = {}, .shape = edgeShape(edge)});
        const Interval d = curve->domain();
        const bool straight = std::holds_alternative<LineEntity>(edge.shape);
        const int count = straight ? 0 : kInside;
        for (int i = 0; i <= count; ++i) {
            const double s = static_cast<double>(i) / (kInside + 1);
            c.samples.push_back(
                curve->point(edge.reversed ? d.t1 - s * (d.t1 - d.t0) : d.t0 + s * (d.t1 - d.t0)));
        }
    }
    Vec3 centroid = Vec3::Zero();
    for (const Vec3& p : c.samples) {
        centroid += p;
    }
    centroid /= static_cast<double>(c.samples.size());
    Vec3 n = Vec3::Zero();
    for (std::size_t i = 0; i < c.samples.size(); ++i) {
        n += (c.samples[i] - centroid).cross(c.samples[(i + 1) % c.samples.size()] - centroid);
    }
    if (!(n.norm() > 0.0)) {
        return false;
    }
    n.normalize();
    c.normal = n;
    c.axes = planeFrame(n);
    c.on = centroid;
    return std::ranges::all_of(
        c.samples, [&](const Vec3& p) { return std::abs((p - centroid).dot(n)) <= tol; });
}

bool coplanar(const Candidate& a, const Candidate& b, double tol)
{
    return std::abs(a.normal.dot(b.normal)) > 1.0 - 1e-9 &&
           std::abs((b.on - a.on).dot(a.normal)) <= tol;
}

// Whether the edges i and j (of the same loop or not) meet, other than at
// the ends they share in their loop.
bool meet(const Curve& a, const Curve& b, std::span<const Vec3> shared, double tol)
{
    const CurveIntersection hit = intersect(a, b, tol);
    if (!hit.overlaps.empty()) {
        return true;
    }
    return std::ranges::any_of(hit.crossings, [&](const CurveCrossing& x) {
        return std::ranges::none_of(shared,
                                    [&](const Vec3& p) { return (x.point - p).norm() <= tol; });
    });
}

// Step 5: the loops that cross themselves, and those that cross another
// loop of their plane.
void crossings(std::vector<Candidate>& loops, double tol, RegionBuild& build)
{
    struct Edge
    {
        std::size_t loop = 0;
        std::size_t index = 0;
        std::unique_ptr<Curve> curve;
    };
    std::vector<Edge> edges;
    std::vector<Box> boxes;
    for (std::size_t l = 0; l < loops.size(); ++l) {
        if (loops[l].rejected) {
            continue;
        }
        for (std::size_t k = 0; k < loops[l].loop.size(); ++k) {
            auto curve = curveOf(Entity{.id = {}, .shape = edgeShape(loops[l].loop[k])});
            boxes.push_back(grown(curve->box(), tol));
            edges.push_back({.loop = l, .index = k, .curve = std::move(curve)});
        }
    }
    std::vector<bool> self(loops.size(), false);
    std::vector<bool> across(loops.size(), false);
    for (const Edge& e : edges) {
        if (!selfIntersections(*e.curve, tol).crossings.empty()) {
            self[e.loop] = true;
        }
    }
    const BoxTree tree(boxes);
    for (const auto& [i, j] : tree.pairs(1)) {
        const Edge& a = edges[static_cast<std::size_t>(i)];
        const Edge& b = edges[static_cast<std::size_t>(j)];
        if (a.loop == b.loop) {
            const RegionLoop& loop = loops[a.loop].loop;
            const std::size_t n = loop.size();
            std::vector<Vec3> shared;
            if ((a.index + 1) % n == b.index) {
                shared.push_back(edgeEnd(loop[a.index]));
            }
            if ((b.index + 1) % n == a.index) {
                shared.push_back(edgeEnd(loop[b.index]));
            }
            if (meet(*a.curve, *b.curve, shared, tol)) {
                self[a.loop] = true;
            }
        } else if (coplanar(loops[a.loop], loops[b.loop], tol) &&
                   meet(*a.curve, *b.curve, {}, tol)) {
            across[a.loop] = true;
            across[b.loop] = true;
        }
    }
    for (std::size_t l = 0; l < loops.size(); ++l) {
        if (loops[l].rejected) {
            continue;
        }
        if (self[l]) {
            loops[l].rejected = true;
            build.selfCrossing += loops[l].sources.size();
        } else if (across[l]) {
            loops[l].rejected = true;
            build.crossing += loops[l].sources.size();
        }
    }
}

// Whether `p` (in the plane of the polygon) is inside it, by the crossings
// of a ray along +x in the frame `f`.
bool inside(const std::vector<Vec3>& polygon, const Vec3& p, const PlaneFrame& f)
{
    const double px = p.dot(f.x);
    const double py = p.dot(f.y);
    bool in = false;
    for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
        const double xi = polygon[i].dot(f.x);
        const double yi = polygon[i].dot(f.y);
        const double xj = polygon[j].dot(f.x);
        const double yj = polygon[j].dot(f.y);
        if ((yi > py) != (yj > py) && px < (xj - xi) * (py - yi) / (yj - yi) + xi) {
            in = !in;
        }
    }
    return in;
}

// The points of a loop, with chords within 1e-6 of its size.
std::vector<Vec3> finePoints(const RegionLoop& loop)
{
    Vec3 low = Vec3::Constant(std::numeric_limits<double>::infinity());
    Vec3 high = -low;
    for (const RegionEdge& edge : loop) {
        const auto curve = curveOf(Entity{.id = {}, .shape = edgeShape(edge)});
        const Box b = curve->box();
        low = low.cwiseMin(b.min);
        high = high.cwiseMax(b.max);
    }
    const double sag = std::max(1e-6 * (high - low).norm(), 1e-12);
    std::vector<Vec3> points;
    for (const RegionEdge& edge : loop) {
        const auto segments = segmentsOf(Entity{.id = {}, .shape = edgeShape(edge)}, sag);
        std::vector<Vec3> along;
        along.reserve(segments.size() + 1);
        for (const Segment& s : segments) {
            along.push_back(s.a);
        }
        if (!segments.empty()) {
            along.push_back(segments.back().b);
        }
        if (edge.reversed) {
            std::ranges::reverse(along);
        }
        if (!along.empty()) {
            points.insert(points.end(), along.begin(), along.end() - 1);
        }
    }
    return points;
}

} // namespace

RegionBuild buildRegions(const Drawing& drawing, std::span<const EntityId> ids, const Vec3& facing)
{
    std::vector<const Entity*> entities;
    for (const EntityId id : ids) {
        if (const Entity* entity = drawing.find(id)) {
            entities.push_back(entity);
        }
    }
    return detail::buildRegions(entities, facing, drawing.tolerance());
}

RegionBuild detail::buildRegions(std::span<const Entity* const> entities, const Vec3& facing,
                                 double tol)
{
    RegionBuild build;
    std::vector<Candidate> loops;
    std::vector<Piece> pieces;
    for (const Entity* entity : entities) {
        classify(*entity, tol, loops, pieces);
    }
    chain(pieces, tol, loops, build);
    for (Candidate& c : loops) {
        if (!plane(c, tol)) {
            c.rejected = true;
            build.notPlanar += c.sources.size();
        }
    }
    crossings(loops, tol, build);

    // Step 6: in each plane, the loops by their area, largest first; the
    // parent of each the smallest larger one that holds it.
    std::vector<std::size_t> live;
    for (std::size_t l = 0; l < loops.size(); ++l) {
        if (!loops[l].rejected) {
            live.push_back(l);
        }
    }
    std::vector<double> area(loops.size(), 0.0);
    for (const std::size_t l : live) {
        area[l] = std::abs(signedLoopArea(loops[l].loop, loops[l].normal));
    }
    std::ranges::stable_sort(live, [&](std::size_t a, std::size_t b) { return area[a] > area[b]; });
    std::vector<std::vector<Vec3>> polygons(loops.size());
    std::vector<std::optional<std::size_t>> parentOf(loops.size());
    std::vector<int> depth(loops.size(), 0);
    for (std::size_t k = 0; k < live.size(); ++k) {
        const std::size_t l = live[k];
        for (std::size_t m = k; m-- > 0;) {
            const std::size_t bigger = live[m];
            if (!coplanar(loops[bigger], loops[l], tol)) {
                continue;
            }
            if (polygons[bigger].empty()) {
                polygons[bigger] = finePoints(loops[bigger].loop);
            }
            if (inside(polygons[bigger], loops[l].samples.front(), loops[bigger].axes)) {
                parentOf[l] = bigger;
                depth[l] = depth[bigger] + 1;
                break;
            }
        }
    }
    // Step 7: an even depth is the outer loop of a region, an odd one a hole
    // of its parent.
    std::unordered_map<std::size_t, std::size_t> regionOf;
    for (const std::size_t l : live) {
        if (depth[l] % 2 != 0) {
            continue;
        }
        Vec3 n = loops[l].normal;
        const Vec3 f = facing.normalized();
        if (std::abs(n.dot(f)) > 1.0 - 1e-9) {
            n = n.dot(f) > 0.0 ? f : Vec3(-f);
        }
        regionOf[l] = build.regions.size();
        build.regions.push_back(RegionEntity{.normal = n, .loops = {loops[l].loop}});
        build.firstSources.push_back(loops[l].firstSource);
    }
    for (const std::size_t l : live) {
        // A hole (odd depth) always has a parent.
        const std::optional<std::size_t> parent = parentOf[l];
        if (depth[l] % 2 == 0 || !parent) {
            continue;
        }
        build.regions[regionOf.at(*parent)].loops.push_back(loops[l].loop);
    }
    for (RegionEntity& region : build.regions) {
        orientLoops(region);
    }
    for (const std::size_t l : live) {
        build.used.insert(build.used.end(), loops[l].sources.begin(), loops[l].sources.end());
    }
    std::ranges::sort(build.used);
    const auto repeated = std::ranges::unique(build.used);
    build.used.erase(repeated.begin(), repeated.end());
    build.loops = live.size();
    return build;
}

namespace {

// --- regionTriangles (design §5.6) -------------------------------------------

// A vertex of the polygon to cut: in the plane, and where it is.
struct Corner
{
    Eigen::Vector2d at;
    Vec3 point;
};

double cross2(const Eigen::Vector2d& a, const Eigen::Vector2d& b, const Eigen::Vector2d& c)
{
    return (b - a).x() * (c - a).y() - (b - a).y() * (c - a).x();
}

bool inTriangle(const Eigen::Vector2d& p, const Eigen::Vector2d& a, const Eigen::Vector2d& b,
                const Eigen::Vector2d& c)
{
    return cross2(a, b, p) >= 0.0 && cross2(b, c, p) >= 0.0 && cross2(c, a, p) >= 0.0;
}

// The points of a loop in its sense, chords within `sag`, without repeats.
std::vector<Corner> cornersOf(const RegionLoop& loop, double sag, const PlaneFrame& f)
{
    std::vector<Corner> out;
    for (const RegionEdge& edge : loop) {
        const auto segments = segmentsOf(Entity{.id = {}, .shape = edgeShape(edge)}, sag);
        std::vector<Vec3> along;
        along.reserve(segments.size() + 1);
        for (const Segment& s : segments) {
            along.push_back(s.a);
        }
        if (!segments.empty()) {
            along.push_back(segments.back().b);
        }
        if (edge.reversed) {
            std::ranges::reverse(along);
        }
        for (std::size_t i = 0; i + 1 < along.size(); ++i) {
            const Vec3& p = along[i];
            const Eigen::Vector2d at(p.dot(f.x), p.dot(f.y));
            if (out.empty() || (out.back().at - at).norm() > 0.0) {
                out.push_back({.at = at, .point = p});
            }
        }
    }
    while (out.size() > 1 && (out.front().at - out.back().at).norm() == 0.0) {
        out.pop_back();
    }
    return out;
}

// Eberly's bridge: the hole joined to the outer polygon from its rightmost
// vertex M to a vertex of the outer one that M sees.
void bridge(std::vector<Corner>& outer, const std::vector<Corner>& hole)
{
    std::size_t m = 0;
    for (std::size_t i = 1; i < hole.size(); ++i) {
        if (hole[i].at.x() > hole[m].at.x()) {
            m = i;
        }
    }
    const Eigen::Vector2d mp = hole[m].at;
    // The nearest edge of the outer polygon hit by the ray +x from M.
    double nearest = std::numeric_limits<double>::infinity();
    std::size_t hit = 0;
    Eigen::Vector2d at = mp;
    for (std::size_t i = 0; i < outer.size(); ++i) {
        const Eigen::Vector2d& a = outer[i].at;
        const Eigen::Vector2d& b = outer[(i + 1) % outer.size()].at;
        if ((a.y() > mp.y()) == (b.y() > mp.y())) {
            continue;
        }
        const double x = a.x() + (mp.y() - a.y()) * (b.x() - a.x()) / (b.y() - a.y());
        if (x >= mp.x() && x - mp.x() < nearest) {
            nearest = x - mp.x();
            hit = (a.x() > b.x()) ? i : (i + 1) % outer.size();
            at = Eigen::Vector2d(x, mp.y());
        }
    }
    // A reflex vertex inside the triangle M, I, P hides P: the one of the
    // least angle to the ray is seen.
    std::size_t seen = hit;
    double best = std::numeric_limits<double>::infinity();
    const Eigen::Vector2d p = outer[hit].at;
    for (std::size_t i = 0; i < outer.size(); ++i) {
        if (i == hit) {
            continue;
        }
        const Eigen::Vector2d& q = outer[i].at;
        const Eigen::Vector2d& before = outer[(i + outer.size() - 1) % outer.size()].at;
        const Eigen::Vector2d& after = outer[(i + 1) % outer.size()].at;
        const bool reflex = cross2(before, q, after) <= 0.0;
        const bool within =
            cross2(mp, at, p) >= 0.0 ? inTriangle(q, mp, at, p) : inTriangle(q, mp, p, at);
        if (reflex && within && q.x() >= mp.x()) {
            const Eigen::Vector2d d = q - mp;
            const double angle = std::atan2(std::abs(d.y()), d.x());
            if (angle < best) {
                best = angle;
                seen = i;
            }
        }
    }
    // A vertex an earlier bridge doubled: the copy whose inside angle holds
    // the direction to M (the polygon is counterclockwise).
    const Eigen::Vector2d to = outer[seen].at;
    const double toward = std::atan2(mp.y() - to.y(), mp.x() - to.x());
    constexpr double kTurn = 2.0 * std::numbers::pi;
    const auto around = [&](double angle) {
        return std::fmod(std::fmod(angle, kTurn) + kTurn, kTurn);
    };
    for (std::size_t j = 0; j < outer.size(); ++j) {
        if (outer[j].at != to) {
            continue;
        }
        const Eigen::Vector2d next = outer[(j + 1) % outer.size()].at - to;
        const Eigen::Vector2d before = outer[(j + outer.size() - 1) % outer.size()].at - to;
        const double from = std::atan2(next.y(), next.x());
        const double until = std::atan2(before.y(), before.x());
        if (around(toward - from) < around(until - from)) {
            seen = j;
            break;
        }
    }
    std::vector<Corner> joined;
    joined.reserve(outer.size() + hole.size() + 2);
    joined.insert(joined.end(), outer.begin(),
                  outer.begin() + static_cast<std::ptrdiff_t>(seen) + 1);
    for (std::size_t k = 0; k <= hole.size(); ++k) {
        joined.push_back(hole[(m + k) % hole.size()]);
    }
    joined.push_back(outer[seen]);
    joined.insert(joined.end(), outer.begin() + static_cast<std::ptrdiff_t>(seen) + 1, outer.end());
    outer = std::move(joined);
}

} // namespace

std::vector<std::array<Vec3, 3>> regionTriangles(const RegionEntity& region, double sag)
{
    if (!(sag > 0.0) || !std::isfinite(sag)) {
        throw std::invalid_argument("regionTriangles: the sag must be finite and positive");
    }
    std::vector<std::array<Vec3, 3>> triangles;
    if (region.loops.empty()) {
        return triangles;
    }
    const PlaneFrame f = planeFrame(region.normal);
    std::vector<Corner> polygon = cornersOf(region.loops.front(), sag, f);
    std::vector<std::vector<Corner>> holes;
    for (std::size_t i = 1; i < region.loops.size(); ++i) {
        auto hole = cornersOf(region.loops[i], sag, f);
        if (hole.size() >= 3) {
            holes.push_back(std::move(hole));
        }
    }
    // The holes from the rightmost one, so that each bridge sees the outer
    // polygon with the holes already joined.
    const auto right = [](const std::vector<Corner>& h) {
        double x = -std::numeric_limits<double>::infinity();
        for (const Corner& c : h) {
            x = std::max(x, c.at.x());
        }
        return x;
    };
    std::ranges::sort(holes, [&](const auto& a, const auto& b) { return right(a) > right(b); });
    for (const auto& hole : holes) {
        bridge(polygon, hole);
    }
    // Ear clipping, O(n^2). A vertex on the line of its neighbours (as along
    // a bridge that runs on with a side of its hole) goes without a
    // triangle; a pass with no ear (rounding) cuts the most convex vertex.
    std::vector<std::size_t> live(polygon.size());
    for (std::size_t k = 0; k < live.size(); ++k) {
        live[k] = k;
    }
    std::size_t guard = 0;
    std::size_t i = 0;
    while (live.size() > 3) {
        const std::size_t n = live.size();
        i %= n;
        const auto corner = [&](std::size_t k) -> const Corner& { return polygon[live[k % n]]; };
        const Corner& a = corner(i + n - 1);
        const Corner& b = corner(i);
        const Corner& c = corner(i + 1);
        const double turn = cross2(a.at, b.at, c.at);
        bool ear = turn > 0.0;
        for (std::size_t k = 0; ear && k < n; ++k) {
            const Eigen::Vector2d& q = polygon[live[k]].at;
            if (q == a.at || q == b.at || q == c.at) {
                continue;
            }
            ear = !inTriangle(q, a.at, b.at, c.at);
        }
        if (turn == 0.0 || ear || guard >= n) {
            if (guard >= n) {
                // No ear in a whole pass: the most convex vertex.
                std::size_t best = 0;
                double most = -std::numeric_limits<double>::infinity();
                for (std::size_t k = 0; k < n; ++k) {
                    const double t = cross2(corner(k + n - 1).at, corner(k).at, corner(k + 1).at);
                    if (t > most) {
                        most = t;
                        best = k;
                    }
                }
                i = best;
            }
            const Corner& p0 = corner(i + n - 1);
            const Corner& p1 = corner(i);
            const Corner& p2 = corner(i + 1);
            if (cross2(p0.at, p1.at, p2.at) > 0.0) {
                triangles.push_back({p0.point, p1.point, p2.point});
            }
            live.erase(live.begin() + static_cast<std::ptrdiff_t>(i));
            guard = 0;
        } else {
            ++i;
            ++guard;
        }
    }
    if (live.size() == 3) {
        const Corner& a = polygon[live[0]];
        const Corner& b = polygon[live[1]];
        const Corner& c = polygon[live[2]];
        if (cross2(a.at, b.at, c.at) > 0.0) {
            triangles.push_back({a.point, b.point, c.point});
        }
    }
    return triangles;
}

tl::expected<std::vector<RegionEntity>, BooleanProblem>
regionBoolean(RegionBoolean op, std::span<const RegionEntity> first,
              std::span<const RegionEntity> second, double tol)
{
    if (first.empty()) {
        return std::vector<RegionEntity>{};
    }
    // Design §5.8, step 1: coplanar, and all made to face the first.
    const Vec3 n = first.front().normal.normalized();
    const Vec3 on = first.front().loops.empty() || first.front().loops.front().empty()
                        ? Vec3::Zero()
                        : edgeStart(first.front().loops.front().front());
    const auto facing =
        [&](std::span<const RegionEntity> regions) -> std::optional<std::vector<RegionEntity>> {
        std::vector<RegionEntity> out;
        for (const RegionEntity& region : regions) {
            const double along = region.normal.normalized().dot(n);
            if (!(std::abs(along) > 1.0 - 1e-9)) {
                return std::nullopt;
            }
            for (const RegionLoop& loop : region.loops) {
                for (const RegionEdge& edge : loop) {
                    if (std::abs((edgeStart(edge) - on).dot(n)) > tol) {
                        return std::nullopt;
                    }
                }
            }
            RegionEntity turned = region;
            if (along < 0.0) {
                turned.normal = n;
                orientLoops(turned);
            }
            out.push_back(std::move(turned));
        }
        return out;
    };
    const auto a = facing(first);
    const auto b = facing(second);
    if (!a || !b) {
        return tl::unexpected(BooleanProblem::NotCoplanar);
    }
    // INTERSECT of a set: the common part of each with what is left.
    if (op == RegionBoolean::Intersect && b->empty()) {
        std::vector<RegionEntity> left{a->front()};
        for (std::size_t i = 1; i < a->size() && !left.empty(); ++i) {
            auto next = detail::occtBoolean(op, left, std::span(a->data() + i, 1), tol);
            if (!next) {
                return next;
            }
            left = std::move(*next);
        }
        return left;
    }
    return detail::occtBoolean(op, *a, *b, tol);
}

double signedLoopArea(const RegionLoop& loop, const Vec3& normal)
{
    if (loop.empty()) {
        return 0.0;
    }
    const PlaneFrame axes = planeFrame(normal);
    const Vec3 o = edgeStart(loop.front());
    double area = 0.0;
    for (const RegionEdge& edge : loop) {
        area += momentsOf(edge, o, axes.x, axes.y)(0);
    }
    return area;
}

void orientLoops(RegionEntity& region)
{
    for (std::size_t i = 0; i < region.loops.size(); ++i) {
        const double area = signedLoopArea(region.loops[i], region.normal);
        const bool outer = i == 0;
        if ((outer && area < 0.0) || (!outer && area > 0.0)) {
            reverseLoop(region.loops[i]);
        }
    }
}

std::optional<AreaProperties> areaProperties(std::span<const RegionEntity> regions,
                                             const WorkPlane& frame, double tol)
{
    if (regions.empty()) {
        return std::nullopt;
    }
    const Vec3& o = frame.origin;
    const Vec3& ex = frame.axes.x;
    const Vec3& ey = frame.axes.y;
    const Vec3& ez = frame.axes.z;
    Moments sum = Moments::Zero();
    AreaProperties p;
    double lowX = std::numeric_limits<double>::infinity();
    double lowY = lowX;
    double highX = -lowX;
    double highY = -lowX;
    for (const RegionEntity& region : regions) {
        // REQ-019-20: coplanar only.
        const double along = region.normal.normalized().dot(ez);
        if (!(std::abs(along) > 1.0 - 1e-9)) {
            return std::nullopt;
        }
        const double sign = along > 0.0 ? 1.0 : -1.0;
        for (const RegionLoop& loop : region.loops) {
            for (const RegionEdge& edge : loop) {
                if (std::abs((edgeStart(edge) - o).dot(ez)) > tol) {
                    return std::nullopt;
                }
                sum += sign * momentsOf(edge, o, ex, ey);
                const std::unique_ptr<Curve> curve =
                    curveOf(Entity{.id = {}, .shape = edgeShape(edge)});
                p.perimeter += length(*curve);
                highX = std::max(highX, extremeAlong(*curve, ex, o));
                highY = std::max(highY, extremeAlong(*curve, ey, o));
                lowX = std::min(lowX, -extremeAlong(*curve, -ex, o));
                lowY = std::min(lowY, -extremeAlong(*curve, -ey, o));
            }
        }
    }
    p.area = sum(0);
    if (!(p.area > 0.0)) {
        return std::nullopt;
    }
    p.box = Box{.min = Vec3(lowX, lowY, 0.0), .max = Vec3(highX, highY, 0.0)};
    p.centroid = Eigen::Vector2d(sum(2) / p.area, sum(1) / p.area);
    p.ixx = sum(3);
    p.iyy = sum(4);
    p.ixy = sum(5);
    const double cx = p.centroid.x();
    const double cy = p.centroid.y();
    p.icx = p.ixx - p.area * cy * cy;
    p.icy = p.iyy - p.area * cx * cx;
    p.icxy = p.ixy - p.area * cx * cy;
    p.radiusX = std::sqrt(std::max(p.icx, 0.0) / p.area);
    p.radiusY = std::sqrt(std::max(p.icy, 0.0) / p.area);
    // The moment about the axis u is u^T M u, M = [[Icx, -Icxy], [-Icxy, Icy]].
    Eigen::Matrix2d m;
    m << p.icx, -p.icxy, -p.icxy, p.icy;
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(m);
    p.i1 = solver.eigenvalues()(1);
    p.i2 = solver.eigenvalues()(0);
    p.axis1 = solver.eigenvectors().col(1);
    p.axis2 = solver.eigenvectors().col(0);
    return p;
}

Vec3 regionCentroid(const RegionEntity& region)
{
    const Vec3 n = region.normal.normalized();
    const Vec3 on = region.loops.empty() || region.loops.front().empty()
                        ? Vec3::Zero()
                        : edgeStart(region.loops.front().front());
    const WorkPlane frame{.origin = on, .axes = planeFrame(n)};
    // The region lies in its plane: the tolerance only absorbs rounding.
    const double size = std::max(1.0, on.norm());
    const auto p = areaProperties(std::span(&region, 1), frame, 1e-9 * size);
    if (!p) {
        return on;
    }
    return on + p->centroid.x() * frame.axes.x + p->centroid.y() * frame.axes.y;
}

WorkPlane massPropFrame(const RegionEntity& first, const Ucs& ucs, double tol)
{
    const Vec3 n = first.normal.normalized();
    const Vec3 z = ucs.z();
    const Vec3 on = first.loops.empty() || first.loops.front().empty()
                        ? Vec3::Zero()
                        : edgeStart(first.loops.front().front());
    if (std::abs(n.dot(z)) > 1.0 - 1e-9 && std::abs((on - ucs.origin).dot(z)) <= tol) {
        return WorkPlane{.origin = ucs.origin, .axes = {.x = ucs.x, .y = ucs.y, .z = z}};
    }
    return WorkPlane{.origin = on.dot(n) * n, .axes = planeFrame(n)};
}

} // namespace fem::geom
