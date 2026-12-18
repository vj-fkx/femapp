#include "detail/region_border.hpp"

#include "detail/node_merge.hpp"
#include "detail/size_field.hpp"

#include <fem/geom/box_tree.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/plane_frame.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/region_corners.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <numeric>
#include <optional>
#include <stop_token>
#include <thread>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

namespace fem::mesher::detail {

namespace {

using geom::Curve;
using geom::EntityId;
using geom::Vec3;
using CurvePtr = std::shared_ptr<const Curve>;

constexpr std::size_t kNone = std::numeric_limits<std::size_t>::max();

CurvePtr curveOfShape(geom::EntityShape shape)
{
    return geom::curveOf(geom::Entity{.id = {}, .shape = std::move(shape)});
}

geom::Box pointBox(const Vec3& p)
{
    return {.min = p, .max = p};
}

geom::Box joined(const geom::Box& a, const Vec3& p)
{
    return {.min = a.min.cwiseMin(p), .max = a.max.cwiseMax(p)};
}

geom::Box joined(const geom::Box& a, const geom::Box& b)
{
    return {.min = a.min.cwiseMin(b.min), .max = a.max.cwiseMax(b.max)};
}

bool overlapping(const geom::Box& a, const geom::Box& b)
{
    return (a.min.array() <= b.max.array()).all() && (b.min.array() <= a.max.array()).all();
}

// The parameter at the arc length `s` from the start of the walk a -> b.
double parameterAt(const Curve& curve, double a, double b, double length, double s)
{
    if (a <= b) {
        return geom::parameterAtLength(curve, a, s);
    }
    return geom::parameterAtLength(curve, b, length - s);
}

// A region seen from the points: its plane, its loops in the plane and the
// curves of its loops.
struct Shape
{
    geom::PlaneFrame frame;
    Vec3 origin = Vec3::Zero();
    std::vector<std::vector<Eigen::Vector2d>> polygons; // [0] the outer loop
    std::vector<CurvePtr> curves;
    geom::Box box;
};

Shape shapeOf(const geom::RegionEntity& region)
{
    Shape shape;
    shape.frame = geom::planeFrame(region.normal);
    bool first = true;
    for (const geom::RegionLoop& loop : region.loops) {
        const std::vector<Vec3> points = geom::loopPoints(loop);
        if (first && !points.empty()) {
            shape.origin = points.front();
            shape.box = pointBox(points.front());
        }
        first = false;
        std::vector<Eigen::Vector2d> polygon;
        polygon.reserve(points.size());
        for (const Vec3& p : points) {
            const Vec3 d = p - shape.origin;
            polygon.emplace_back(d.dot(shape.frame.x), d.dot(shape.frame.y));
        }
        shape.polygons.push_back(std::move(polygon));
        for (const geom::RegionEdge& edge : loop) {
            if (CurvePtr curve = curveOfShape(geom::edgeShape(edge))) {
                shape.box = joined(shape.box, curve->box());
                shape.curves.push_back(std::move(curve));
            }
        }
    }
    return shape;
}

bool insidePolygon(const std::vector<Eigen::Vector2d>& polygon, const Eigen::Vector2d& p)
{
    bool inside = false;
    const std::size_t n = polygon.size();
    for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
        const Eigen::Vector2d& a = polygon[i];
        const Eigen::Vector2d& b = polygon[j];
        if ((a.y() > p.y()) != (b.y() > p.y()) &&
            p.x() < ((b.x() - a.x()) * (p.y() - a.y()) / (b.y() - a.y())) + a.x()) {
            inside = !inside;
        }
    }
    return inside;
}

double distanceToCurves(std::span<const CurvePtr> curves, const Vec3& p, double tolerance)
{
    double best = std::numeric_limits<double>::infinity();
    for (const CurvePtr& curve : curves) {
        const geom::Box box = geom::grown(curve->box(), tolerance);
        if (((p.array() < box.min.array()) || (p.array() > box.max.array())).any()) {
            continue;
        }
        best = std::min(best, geom::closestPoint(*curve, p, tolerance).distance);
    }
    return best;
}

// `p` strictly inside the region: in its plane, in its outer loop, out of
// its holes and off its loops.
bool insideShape(const Shape& shape, const Vec3& p, double tolerance)
{
    const Vec3 d = p - shape.origin;
    if (std::abs(d.dot(shape.frame.z)) > tolerance || shape.polygons.empty()) {
        return false;
    }
    const Eigen::Vector2d q(d.dot(shape.frame.x), d.dot(shape.frame.y));
    if (!insidePolygon(shape.polygons.front(), q)) {
        return false;
    }
    for (std::size_t h = 1; h < shape.polygons.size(); ++h) {
        if (insidePolygon(shape.polygons[h], q)) {
            return false;
        }
    }
    return distanceToCurves(shape.curves, p, tolerance) > tolerance;
}

// A point well inside the region: the centroid of its largest triangle.
std::optional<Vec3> innerPoint(const geom::RegionEntity& region, const geom::Box& box)
{
    const double sag = std::max(1e-12, (box.max - box.min).norm() * 1e-3);
    const auto triangles = geom::regionTriangles(region, sag);
    std::optional<Vec3> best;
    double largest = 0.0;
    for (const auto& t : triangles) {
        const double area = (t[1] - t[0]).cross(t[2] - t[0]).norm();
        if (area > largest) {
            largest = area;
            best = (t[0] + t[1] + t[2]) / 3.0;
        }
    }
    return best;
}

class UnionFind
{
public:
    explicit UnionFind(std::size_t n)
        : m_parent(n)
    {
        std::iota(m_parent.begin(), m_parent.end(), std::size_t{0});
    }

    std::size_t find(std::size_t i)
    {
        while (m_parent[i] != i) {
            m_parent[i] = m_parent[m_parent[i]];
            i = m_parent[i];
        }
        return i;
    }

    void unite(std::size_t a, std::size_t b)
    {
        a = find(a);
        b = find(b);
        if (a != b) {
            m_parent[std::max(a, b)] = std::min(a, b);
        }
    }

private:
    std::vector<std::size_t> m_parent;
};

// An edge of a loop of a free region, walked from `a` to `b`.
struct EdgeWalk
{
    std::size_t region = 0; // in the free regions
    int loop = 0;
    int edge = 0;
    CurvePtr curve;
    double a = 0.0;
    double b = 0.0;
    Vec3 start = Vec3::Zero();
    Vec3 end = Vec3::Zero();
    geom::Box box;
};

// A stretch of a curve walked from `a` to `b`, with its points at the
// quarters of its length (design §5.4).
struct Stretch
{
    CurvePtr curve;
    double a = 0.0;
    double b = 0.0;
    double length = 0.0;
    Vec3 start = Vec3::Zero();
    Vec3 end = Vec3::Zero();
    std::array<Vec3, 3> quarters{};
    geom::Box box;
};

Stretch stretchOf(CurvePtr curve, double a, double b)
{
    Stretch s;
    s.length = geom::length(*curve, a, b);
    s.start = curve->point(a);
    s.end = curve->point(b);
    s.box = joined(pointBox(s.start), s.end);
    for (std::size_t k = 0; k < 3; ++k) {
        const double at = s.length * static_cast<double>(k + 1) / 4.0;
        s.quarters.at(k) = curve->point(parameterAt(*curve, a, b, s.length, at));
        s.box = joined(s.box, s.quarters.at(k));
    }
    constexpr int kSamples = 8;
    for (int k = 1; k < kSamples; ++k) {
        s.box = joined(s.box,
                       curve->point(parameterAt(*curve, a, b, s.length, s.length * k / kSamples)));
    }
    s.curve = std::move(curve);
    s.a = a;
    s.b = b;
    return s;
}

// +1 the same stretch walked the same way, -1 the other way, 0 another.
int sameStretch(const Stretch& x, const Stretch& y, double tol)
{
    if (std::abs(x.length - y.length) > tol) {
        return 0;
    }
    const auto near = [tol](const Vec3& p, const Vec3& q) { return (p - q).norm() <= tol; };
    if (near(x.start, y.start) && near(x.end, y.end) && near(x.quarters[0], y.quarters[0]) &&
        near(x.quarters[1], y.quarters[1]) && near(x.quarters[2], y.quarters[2])) {
        return 1;
    }
    if (near(x.start, y.end) && near(x.end, y.start) && near(x.quarters[0], y.quarters[2]) &&
        near(x.quarters[1], y.quarters[1]) && near(x.quarters[2], y.quarters[0])) {
        return -1;
    }
    return 0;
}

// The nodes of a stretch and their parameters on its curve.
struct Divided
{
    std::vector<Vec3> nodes;
    std::vector<double> at;
};

// Design §5.4, item 4: n = max(1, ceil(integral of ds / h)) segments at
// equal steps of the integral (Simpson on each sample interval).
template <typename SizeAt>
Divided divided(const Stretch& s, const SizeAt& sizeAt, double minSize, bool even)
{
    const Curve& curve = *s.curve;
    // A closed stretch (a whole circle) needs three segments at least.
    const bool closed = s.length > 0.0 && (s.start - s.end).norm() <= 1e-9 * s.length;
    const double step = std::max(minSize, 1e-300) * 0.25;
    const auto m = static_cast<int>(std::clamp(std::ceil(s.length / step), 4.0, 4096.0));
    const auto pointAt = [&](double length) {
        return curve.point(parameterAt(curve, s.a, s.b, s.length, length));
    };
    std::vector<double> cumulative(static_cast<std::size_t>(m) + 1, 0.0);
    double before = 1.0 / sizeAt(s.start);
    for (int i = 0; i < m; ++i) {
        const double s0 = s.length * i / m;
        const double s1 = s.length * (i + 1) / m;
        const double middle = 1.0 / sizeAt(pointAt(0.5 * (s0 + s1)));
        const double after = 1.0 / sizeAt(i + 1 == m ? s.end : pointAt(s1));
        cumulative[static_cast<std::size_t>(i) + 1] =
            cumulative[static_cast<std::size_t>(i)] +
            ((s1 - s0) * (before + 4.0 * middle + after) / 6.0);
        before = after;
    }
    const double total = cumulative.back();
    double count = std::ceil(total - 1e-9);
    count = std::clamp(count, 1.0, 1e7);
    auto n = static_cast<int>(count);
    if (closed) {
        n = std::max(n, 3);
    }
    if (even && n % 2 != 0) {
        ++n;
    }
    Divided out;
    out.nodes.reserve(static_cast<std::size_t>(n) + 1);
    out.at.reserve(static_cast<std::size_t>(n) + 1);
    out.nodes.push_back(s.start);
    out.at.push_back(s.a);
    std::size_t i = 0;
    for (int k = 1; k < n; ++k) {
        const double target = total * k / n;
        while (i + 1 < static_cast<std::size_t>(m) && cumulative[i + 1] < target) {
            ++i;
        }
        const double c0 = cumulative[i];
        const double c1 = cumulative[i + 1];
        const double f = c1 > c0 ? std::clamp((target - c0) / (c1 - c0), 0.0, 1.0) : 0.0;
        const double length = s.length * (static_cast<double>(i) + f) / m;
        const double t = parameterAt(curve, s.a, s.b, s.length, length);
        out.nodes.push_back(curve.point(t));
        out.at.push_back(t);
    }
    out.nodes.push_back(s.end);
    out.at.push_back(s.b);
    return out;
}

// A side of the plan with its curves (to tell the runs over it).
struct SideCurves
{
    std::vector<CurvePtr> curves;
    geom::Box box;
};

SideCurves sideCurvesOf(const geom::RegionSide& side, double tolerance)
{
    SideCurves out;
    out.box = joined(pointBox(side.start), side.end);
    for (const geom::RegionSide::Piece& piece : side.pieces) {
        geom::EntityShape shape =
            std::visit([](const auto& x) -> geom::EntityShape { return x; }, piece.shape);
        std::unique_ptr<Curve> curve =
            geom::curveOf(geom::Entity{.id = {}, .shape = std::move(shape)});
        if (curve == nullptr) {
            continue;
        }
        const double lo = std::min(piece.from, piece.to);
        const double hi = std::max(piece.from, piece.to);
        const geom::Interval d = curve->domain();
        if (hi > lo && (lo > d.t0 || hi < d.t1)) {
            curve = curve->piece(lo, hi);
        }
        out.box = joined(out.box, curve->box());
        out.curves.emplace_back(std::move(curve));
    }
    out.box = geom::grown(out.box, tolerance);
    return out;
}

// A run of a free loop, before the equal ones are joined.
struct Run
{
    std::size_t edge = 0; // in the edge walks
    Stretch stretch;
};

// The runs joined: one per stretch, with the free regions that own it.
struct Canonical
{
    std::vector<std::size_t> owners; // free regions
    bool frozen = false;
    std::size_t side = kNone; // the structured side it runs over
    Divided divided;
};

// A piece of a bar between its cuts.
struct Piece
{
    EntityId bar{};
    Stretch stretch;
    std::size_t region = kNone; // the free region it runs inside
};

} // namespace

std::vector<DivisionConflict> findOverlaps(std::span<const BorderRegion> regions, double tolerance,
                                           int threads)
{
    std::vector<DivisionConflict> out;
    if (regions.size() < 2) {
        return out;
    }
    std::vector<Shape> shapes;
    shapes.reserve(regions.size());
    std::vector<geom::Box> boxes;
    boxes.reserve(regions.size());
    for (const BorderRegion& r : regions) {
        shapes.push_back(shapeOf(*r.region));
        boxes.push_back(geom::grown(shapes.back().box, tolerance));
    }
    std::vector<std::optional<std::optional<Vec3>>> inner(regions.size());
    const auto innerOf = [&](std::size_t i) -> const std::optional<Vec3>& {
        if (!inner[i]) {
            inner[i] = innerPoint(*regions[i].region, shapes[i].box);
        }
        return *inner[i];
    };
    const geom::BoxTree tree(boxes);
    for (const auto& [i32, j32] : tree.pairs(threads)) {
        const auto i = static_cast<std::size_t>(i32);
        const auto j = static_cast<std::size_t>(j32);
        const Shape& a = shapes[i];
        const Shape& b = shapes[j];
        // Coplanar only: regions in other planes meet along a line at most.
        if (a.frame.z.cross(b.frame.z).norm() > 1e-9 ||
            std::abs((b.origin - a.origin).dot(a.frame.z)) > tolerance) {
            continue;
        }
        std::optional<Vec3> at;
        // A proper crossing of the loops: off the ends, not a tangency.
        for (const CurvePtr& ca : a.curves) {
            const geom::Box boxA = geom::grown(ca->box(), tolerance);
            for (const CurvePtr& cb : b.curves) {
                if (at || !overlapping(boxA, cb->box())) {
                    continue;
                }
                const geom::CurveIntersection meet = geom::intersect(*ca, *cb, tolerance);
                for (const geom::CurveCrossing& c : meet.crossings) {
                    if (c.firstAtEnd || c.secondAtEnd) {
                        continue;
                    }
                    const Vec3 ta = ca->derivatives(c.first).first;
                    const Vec3 tb = cb->derivatives(c.second).first;
                    if (ta.cross(tb).norm() > 1e-6 * ta.norm() * tb.norm()) {
                        at = c.point;
                        break;
                    }
                }
            }
        }
        // A point inside one, inside the other.
        if (!at) {
            if (const auto& p = innerOf(i); p && insideShape(b, *p, tolerance)) {
                at = p;
            } else if (const auto& q = innerOf(j); q && insideShape(a, *q, tolerance)) {
                at = q;
            }
        }
        if (at) {
            out.push_back({.first = regions[i].id, .second = regions[j].id, .at = *at});
        }
    }
    return out;
}

std::vector<std::array<Vec3, 3>> evenSidesOf(std::span<const BorderRegion> regions,
                                             double tolerance)
{
    std::vector<std::array<Vec3, 3>> out;
    std::vector<CurvePtr> curves;
    std::vector<geom::Box> boxes;
    for (const BorderRegion& r : regions) {
        if (!r.free || r.region->mesh.element != geom::RegionElement::Quad) {
            continue;
        }
        for (const geom::RegionLoop& loop : r.region->loops) {
            for (const geom::RegionEdge& edge : loop) {
                if (CurvePtr curve = curveOfShape(geom::edgeShape(edge))) {
                    boxes.push_back(geom::grown(curve->box(), tolerance));
                    curves.push_back(std::move(curve));
                }
            }
        }
    }
    if (curves.empty()) {
        return out;
    }
    const geom::BoxTree tree(boxes);
    std::vector<std::int32_t> found;
    const auto onFree = [&](const Vec3& p) {
        tree.near(p, tolerance, found);
        return std::ranges::any_of(found, [&](std::int32_t k) {
            return geom::closestPoint(*curves[static_cast<std::size_t>(k)], p, tolerance)
                       .distance <= tolerance;
        });
    };
    for (const BorderRegion& r : regions) {
        if (r.free) {
            continue;
        }
        const geom::RegionCorners corners = geom::regionCorners(*r.region, tolerance);
        if (corners.problem != geom::RegionCorners::Problem::None) {
            continue;
        }
        for (const geom::RegionSide& side : geom::regionSides(*r.region, corners)) {
            const Vec3 middle = geom::sidePoint(side, side.length / 2.0);
            if (onFree(geom::sidePoint(side, side.length / 4.0)) && onFree(middle) &&
                onFree(geom::sidePoint(side, 3.0 * side.length / 4.0))) {
                out.push_back({side.start, side.end, middle});
            }
        }
    }
    return out;
}

tl::expected<FreeBorders, std::vector<DivisionConflict>>
freeBorders(const geom::Drawing& drawing, std::span<const BorderRegion> regions,
            std::span<const EntityId> bars, TransfinitePlan& plan, double tolerance, int threads,
            const std::stop_token& stop)
{
    FreeBorders result;
    std::vector<std::size_t> freeOf; // index in `regions` of each free region
    for (std::size_t r = 0; r < regions.size(); ++r) {
        if (regions[r].free) {
            freeOf.push_back(r);
        }
    }
    if (freeOf.empty()) {
        return result;
    }
    const std::size_t freeCount = freeOf.size();
    std::vector<Shape> shapes;
    shapes.reserve(freeCount);
    std::vector<geom::Box> shapeBoxes;
    shapeBoxes.reserve(freeCount);
    for (const std::size_t r : freeOf) {
        shapes.push_back(shapeOf(*regions[r].region));
        shapeBoxes.push_back(geom::grown(shapes.back().box, tolerance));
    }
    const geom::BoxTree shapeTree(shapeBoxes);
    std::vector<std::int32_t> found;

    // The edges of the free loops.
    std::vector<EdgeWalk> edges;
    for (std::size_t f = 0; f < freeCount; ++f) {
        const geom::RegionEntity& region = *regions[freeOf[f]].region;
        for (std::size_t l = 0; l < region.loops.size(); ++l) {
            const geom::RegionLoop& loop = region.loops[l];
            for (std::size_t e = 0; e < loop.size(); ++e) {
                CurvePtr const curve = curveOfShape(geom::edgeShape(loop[e]));
                if (curve == nullptr) {
                    continue;
                }
                const geom::Interval d = curve->domain();
                EdgeWalk walk{.region = f,
                              .loop = static_cast<int>(l),
                              .edge = static_cast<int>(e),
                              .curve = curve,
                              .a = loop[e].reversed ? d.t1 : d.t0,
                              .b = loop[e].reversed ? d.t0 : d.t1,
                              .start = Vec3::Zero(),
                              .end = Vec3::Zero(),
                              .box = geom::grown(curve->box(), tolerance)};
                walk.start = curve->point(walk.a);
                walk.end = curve->point(walk.b);
                edges.push_back(std::move(walk));
            }
        }
    }
    std::vector<geom::Box> edgeBoxes;
    edgeBoxes.reserve(edges.size());
    for (const EdgeWalk& e : edges) {
        edgeBoxes.push_back(e.box);
    }
    const geom::BoxTree edgeTree(edgeBoxes);

    // The points of the drawing among the bars.
    std::vector<Vec3> points;
    std::vector<const geom::Entity*> lines;
    for (const EntityId id : bars) {
        const geom::Entity* entity = drawing.find(id);
        if (entity == nullptr) {
            continue;
        }
        if (const auto* point = std::get_if<geom::PointEntity>(&entity->shape)) {
            points.push_back(point->position);
        } else {
            lines.push_back(entity);
        }
    }

    // Design §5.5: the pieces of the bars near a free region, cut at their
    // vertices, their crossings with each other and with the free loops, and
    // the points on them.
    std::vector<Piece> pieces;
    {
        struct Bar
        {
            EntityId id{};
            CurvePtr curve;
            geom::Box box;
            std::vector<double> cuts;
        };
        std::vector<Bar> near;
        for (const geom::Entity* entity : lines) {
            CurvePtr const curve(geom::curveOf(*entity));
            if (curve == nullptr) {
                continue;
            }
            const geom::Box box = geom::grown(curve->box(), tolerance);
            shapeTree.query(box, found);
            if (found.empty()) {
                continue;
            }
            Bar bar{.id = entity->id, .curve = curve, .box = box, .cuts = curve->breaks()};
            edgeTree.query(box, found);
            for (const std::int32_t e : found) {
                const geom::CurveIntersection meet =
                    geom::intersect(*curve, *edges[static_cast<std::size_t>(e)].curve, tolerance);
                for (const geom::CurveCrossing& c : meet.crossings) {
                    bar.cuts.push_back(c.first);
                }
                for (const geom::CurveOverlap& o : meet.overlaps) {
                    bar.cuts.push_back(o.first.t0);
                    bar.cuts.push_back(o.first.t1);
                }
            }
            for (const Vec3& p : points) {
                const geom::CurveProjection q = geom::closestPoint(*curve, p, tolerance);
                if (q.distance <= tolerance) {
                    bar.cuts.push_back(q.t);
                }
            }
            near.push_back(std::move(bar));
        }
        std::vector<geom::Box> barBoxes;
        barBoxes.reserve(near.size());
        for (const Bar& bar : near) {
            barBoxes.push_back(bar.box);
        }
        const geom::BoxTree barTree(barBoxes);
        for (const auto& [i, j] : barTree.pairs()) {
            Bar& a = near[static_cast<std::size_t>(i)];
            Bar& b = near[static_cast<std::size_t>(j)];
            const geom::CurveIntersection meet = geom::intersect(*a.curve, *b.curve, tolerance);
            for (const geom::CurveCrossing& c : meet.crossings) {
                a.cuts.push_back(c.first);
                b.cuts.push_back(c.second);
            }
            for (const geom::CurveOverlap& o : meet.overlaps) {
                a.cuts.push_back(o.first.t0);
                a.cuts.push_back(o.first.t1);
                b.cuts.push_back(o.second.t0);
                b.cuts.push_back(o.second.t1);
            }
        }
        for (Bar& bar : near) {
            const geom::Interval d = bar.curve->domain();
            bar.cuts.push_back(d.t0);
            bar.cuts.push_back(d.t1);
            for (double& t : bar.cuts) {
                t = std::clamp(t, d.t0, d.t1);
            }
            std::ranges::sort(bar.cuts);
            std::vector<double> kept;
            for (const double t : bar.cuts) {
                if (kept.empty() ||
                    (bar.curve->point(t) - bar.curve->point(kept.back())).norm() > tolerance) {
                    kept.push_back(t);
                }
            }
            if (kept.size() >= 2 && kept.back() < d.t1) {
                kept.back() = d.t1;
            }
            for (std::size_t k = 1; k < kept.size(); ++k) {
                Stretch s = stretchOf(bar.curve, kept[k - 1], kept[k]);
                if (s.length <= tolerance) {
                    continue;
                }
                pieces.push_back({.bar = bar.id, .stretch = std::move(s), .region = kNone});
            }
        }
    }
    // REQ-022-13: the pieces inside a free region are its constraints; the
    // others along a free loop freeze it.
    std::vector<std::size_t> along;
    for (std::size_t p = 0; p < pieces.size(); ++p) {
        Piece& piece = pieces[p];
        const Vec3& middle = piece.stretch.quarters[1];
        shapeTree.near(middle, tolerance, found);
        for (const std::int32_t f : found) {
            if (insideShape(shapes[static_cast<std::size_t>(f)], middle, tolerance)) {
                piece.region = static_cast<std::size_t>(f);
                break;
            }
        }
        if (piece.region == kNone) {
            edgeTree.near(middle, tolerance, found);
            if (std::ranges::any_of(found, [&](std::int32_t e) {
                    return geom::closestPoint(*edges[static_cast<std::size_t>(e)].curve, middle,
                                              tolerance)
                               .distance <= tolerance;
                })) {
                along.push_back(p);
            }
        } else if (std::ranges::find(result.inside, piece.bar) == result.inside.end()) {
            result.inside.push_back(piece.bar);
        }
    }
    std::vector<std::vector<std::size_t>> pointsInside(freeCount);
    for (std::size_t k = 0; k < points.size(); ++k) {
        shapeTree.near(points[k], tolerance, found);
        for (const std::int32_t f : found) {
            if (insideShape(shapes[static_cast<std::size_t>(f)], points[k], tolerance)) {
                pointsInside[static_cast<std::size_t>(f)].push_back(k);
                break;
            }
        }
    }

    // Design §5.3: the size field of each free region, with its bars and
    // points inside.
    std::vector<std::shared_ptr<const SizeField>> fields(freeCount);
    {
        std::vector<std::vector<std::vector<Vec3>>> inside(freeCount);
        for (const Piece& piece : pieces) {
            if (piece.region == kNone) {
                continue;
            }
            const Stretch& s = piece.stretch;
            inside[piece.region].push_back(
                {s.start, s.quarters[0], s.quarters[1], s.quarters[2], s.end});
        }
        for (std::size_t f = 0; f < freeCount; ++f) {
            for (const std::size_t k : pointsInside[f]) {
                inside[f].push_back({points[k]});
            }
        }
        // Each field reads only its region: built in parallel, the stop
        // checked between regions (REQ-023-20).
        std::atomic<std::size_t> next{0};
        const auto build = [&] {
            for (std::size_t f = next++; f < freeCount && !stop.stop_requested(); f = next++) {
                fields[f] = std::make_shared<const SizeField>(regionSizeField(
                    *regions[freeOf[f]].region, regions[freeOf[f]].size, inside[f], tolerance));
            }
        };
        const auto hardware = static_cast<std::size_t>(
            threads > 0 ? threads : std::max(1U, std::thread::hardware_concurrency()));
        const std::size_t count = std::min(hardware, freeCount);
        if (count <= 1) {
            build();
        } else {
            std::vector<std::jthread> workers;
            workers.reserve(count);
            for (std::size_t w = 0; w < count; ++w) {
                workers.emplace_back(build);
            }
        }
    }
    if (stop.stop_requested()) {
        return FreeBorders{};
    }

    // Design §5.4, items 1 and 2: the cuts of the free edges and the runs.
    std::vector<Vec3> cutPoints;
    cutPoints.reserve(edges.size());
    for (const EdgeWalk& e : edges) {
        cutPoints.push_back(e.start);
    }
    for (const CanonicalSide& side : plan.sides) {
        cutPoints.push_back(side.side.start);
        cutPoints.push_back(side.side.end);
    }
    for (const Piece& piece : pieces) {
        cutPoints.push_back(piece.stretch.start);
        cutPoints.push_back(piece.stretch.end);
    }
    for (const Vec3& p : points) {
        cutPoints.push_back(p);
    }
    std::vector<std::vector<double>> cuts(edges.size());
    for (const Vec3& p : cutPoints) {
        edgeTree.near(p, tolerance, found);
        for (const std::int32_t e32 : found) {
            const auto e = static_cast<std::size_t>(e32);
            const EdgeWalk& walk = edges[e];
            if ((p - walk.start).norm() <= tolerance || (p - walk.end).norm() <= tolerance) {
                continue;
            }
            const geom::CurveProjection q = geom::closestPoint(*walk.curve, p, tolerance);
            if (q.distance <= tolerance) {
                cuts[e].push_back(q.t);
            }
        }
    }
    std::vector<Run> runs;
    std::vector<std::vector<std::size_t>> runsOf(freeCount); // in walk order
    for (std::size_t e = 0; e < edges.size(); ++e) {
        const EdgeWalk& walk = edges[e];
        std::vector<double>& c = cuts[e];
        if (walk.a <= walk.b) {
            std::ranges::sort(c);
        } else {
            std::ranges::sort(c, std::greater<>());
        }
        std::vector<double> at{walk.a};
        for (const double t : c) {
            if ((walk.curve->point(t) - walk.curve->point(at.back())).norm() > tolerance &&
                (walk.curve->point(t) - walk.end).norm() > tolerance) {
                at.push_back(t);
            }
        }
        at.push_back(walk.b);
        for (std::size_t k = 1; k < at.size(); ++k) {
            runsOf[walk.region].push_back(runs.size());
            runs.push_back({.edge = e, .stretch = stretchOf(walk.curve, at[k - 1], at[k])});
        }
    }

    // The equal runs (design §5.4, item 2): the first is the canonical one.
    UnionFind same(runs.size());
    {
        std::vector<geom::Box> boxes;
        boxes.reserve(runs.size());
        for (const Run& run : runs) {
            boxes.push_back(geom::grown(run.stretch.box, tolerance));
        }
        const geom::BoxTree tree(boxes);
        for (const auto& [i, j] : tree.pairs()) {
            const Run& a = runs[static_cast<std::size_t>(i)];
            const Run& b = runs[static_cast<std::size_t>(j)];
            if (edges[a.edge].region != edges[b.edge].region &&
                sameStretch(a.stretch, b.stretch, tolerance) != 0) {
                same.unite(static_cast<std::size_t>(i), static_cast<std::size_t>(j));
            }
        }
    }
    std::vector<std::size_t> canonicalOf(runs.size(), kNone);
    std::vector<std::size_t> rootOf; // the run of each canonical
    std::vector<Canonical> canonicals;
    for (std::size_t r = 0; r < runs.size(); ++r) {
        const std::size_t root = same.find(r);
        if (canonicalOf[root] == kNone) {
            canonicalOf[root] = canonicals.size();
            canonicals.emplace_back();
            rootOf.push_back(root);
        }
        canonicalOf[r] = canonicalOf[root];
        Canonical& c = canonicals[canonicalOf[r]];
        const std::size_t owner = edges[runs[r].edge].region;
        if (std::ranges::find(c.owners, owner) == c.owners.end()) {
            c.owners.push_back(owner);
        }
    }

    // Design §5.4, item 3: frozen runs; those over a structured side.
    std::vector<SideCurves> sideCurves;
    sideCurves.reserve(plan.sides.size());
    std::vector<geom::Box> sideBoxes;
    sideBoxes.reserve(plan.sides.size());
    for (const CanonicalSide& side : plan.sides) {
        sideCurves.push_back(sideCurvesOf(side.side, tolerance));
        sideBoxes.push_back(sideCurves.back().box);
    }
    const geom::BoxTree sideTree(sideBoxes);
    std::vector<geom::Box> alongBoxes;
    std::vector<CurvePtr> alongCurves;
    for (const std::size_t p : along) {
        alongBoxes.push_back(geom::grown(pieces[p].stretch.box, tolerance));
        alongCurves.push_back(pieces[p].stretch.curve);
    }
    const geom::BoxTree alongTree(alongBoxes);
    for (std::size_t c = 0; c < canonicals.size(); ++c) {
        Canonical& canonical = canonicals[c];
        const Stretch& s = runs[rootOf[c]].stretch;
        canonical.frozen = canonical.owners.size() > 1;
        sideTree.near(s.quarters[1], tolerance, found);
        for (const std::int32_t side : found) {
            const SideCurves& g = sideCurves[static_cast<std::size_t>(side)];
            if (std::ranges::all_of(s.quarters, [&](const Vec3& q) {
                    return distanceToCurves(g.curves, q, tolerance) <= tolerance;
                })) {
                canonical.side = static_cast<std::size_t>(side);
                canonical.frozen = true;
                break;
            }
        }
        if (!canonical.frozen) {
            alongTree.near(s.quarters[1], tolerance, found);
            canonical.frozen = std::ranges::any_of(found, [&](std::int32_t k) {
                return geom::closestPoint(*alongCurves[static_cast<std::size_t>(k)], s.quarters[1],
                                          tolerance)
                           .distance <= tolerance;
            });
        }
    }

    // Design §5.4, item 4: the runs over a structured side pull its nodes
    // to their ends (all first), then take the nodes between them.
    std::vector<DivisionConflict> conflicts;
    const auto structuredOf = [&](std::size_t side) {
        for (const PlannedRegion& region : plan.regions) {
            for (const auto& [index, reversed] : region.sides) {
                if (index == side) {
                    return region.id;
                }
            }
        }
        return EntityId{};
    };
    const auto conflict = [&](std::size_t c, const Vec3& at) {
        const Canonical& canonical = canonicals[c];
        const EntityId first = regions[freeOf[canonical.owners.front()]].id;
        const EntityId second = structuredOf(canonical.side);
        if (std::ranges::none_of(conflicts, [&](const DivisionConflict& x) {
                return x.first == first && x.second == second;
            })) {
            conflicts.push_back({.first = first, .second = second, .at = at});
        }
    };
    for (std::size_t c = 0; c < canonicals.size(); ++c) {
        if (canonicals[c].side == kNone) {
            continue;
        }
        CanonicalSide& side = plan.sides[canonicals[c].side];
        const Stretch& s = runs[rootOf[c]].stretch;
        for (const Vec3& p : {s.start, s.end}) {
            if (pullSideNode(side, p, tolerance) == Pull::NoNode) {
                conflict(c, p);
            }
        }
    }
    if (!conflicts.empty()) {
        return tl::unexpected(std::move(conflicts));
    }
    const auto nodeAt = [&](const CanonicalSide& side,
                            const Vec3& p) -> std::optional<std::size_t> {
        std::optional<std::size_t> best;
        double distance = tolerance;
        for (std::size_t k = 0; k < side.nodes.size(); ++k) {
            const double d = (side.nodes[k] - p).norm();
            if (d <= distance) {
                distance = d;
                best = k;
            }
        }
        return best;
    };
    for (std::size_t c = 0; c < canonicals.size(); ++c) {
        Canonical& canonical = canonicals[c];
        const Stretch& s = runs[rootOf[c]].stretch;
        if (canonical.side != kNone) {
            const CanonicalSide& side = plan.sides[canonical.side];
            const auto from = nodeAt(side, s.start);
            const auto to = nodeAt(side, s.end);
            if (!from || !to || *from == *to) {
                conflict(c, !from ? s.start : s.end);
                continue;
            }
            const bool up = *from < *to;
            for (std::size_t k = *from;; k = up ? k + 1 : k - 1) {
                const Vec3& p = side.nodes[k];
                canonical.divided.nodes.push_back(p);
                canonical.divided.at.push_back(
                    k == *from ? s.a
                               : (k == *to ? s.b : geom::closestPoint(*s.curve, p, tolerance).t));
                if (k == *to) {
                    break;
                }
            }
            canonical.divided.nodes.front() = s.start;
            canonical.divided.nodes.back() = s.end;
            continue;
        }
        double minSize = std::numeric_limits<double>::infinity();
        bool even = false;
        for (const std::size_t owner : canonical.owners) {
            minSize = std::min(minSize, fields[owner]->minSize());
            even = even || regions[freeOf[owner]].region->mesh.element == geom::RegionElement::Quad;
        }
        const auto sizeAt = [&](const Vec3& p) {
            double h = std::numeric_limits<double>::infinity();
            for (const std::size_t owner : canonical.owners) {
                h = std::min(h, fields[owner]->at(p));
            }
            return h;
        };
        canonical.divided = divided(s, sizeAt, minSize, even);
    }
    if (!conflicts.empty()) {
        return tl::unexpected(std::move(conflicts));
    }

    // The ends of the runs, of the pieces inside and the points inside, one
    // node per place (within the tolerance).
    std::vector<Vec3> ends;
    for (const Canonical& c : canonicals) {
        ends.push_back(c.divided.nodes.front());
        ends.push_back(c.divided.nodes.back());
    }
    const std::size_t pieceEnds = ends.size();
    for (const Piece& piece : pieces) {
        ends.push_back(piece.stretch.start);
        ends.push_back(piece.stretch.end);
    }
    const std::size_t pointEnds = ends.size();
    for (const Vec3& p : points) {
        ends.push_back(p);
    }
    Merge merge(ends.size());
    mergeClose(ends.size(), [&](std::size_t i) { return ends[i]; }, tolerance, merge);

    // The FreeInput of each free region.
    result.inputs.resize(freeCount);
    result.region = freeOf;
    result.nodeEdges.resize(freeCount);
    result.loopRuns.resize(freeCount);
    for (std::size_t f = 0; f < freeCount; ++f) {
        const BorderRegion& source = regions[freeOf[f]];
        FreeInput& input = result.inputs[f];
        auto& nodeEdges = result.nodeEdges[f];
        input.frame = shapes[f].frame;
        input.origin = shapes[f].origin;
        input.size = fields[f];
        input.element = source.region->mesh.element;
        input.tolerance = tolerance;
        input.loops.resize(source.region->loops.size());
        std::unordered_map<std::int32_t, std::int32_t> junction;
        std::unordered_map<const Curve*, std::int32_t> curveIndex;
        const auto curveOfRun = [&](const CurvePtr& curve) {
            const auto [where, added] =
                curveIndex.try_emplace(curve.get(), static_cast<std::int32_t>(input.curves.size()));
            if (added) {
                input.curves.push_back(curve);
            }
            return where->second;
        };
        const auto addNode = [&](const Vec3& p, std::int32_t place) {
            input.nodes.push_back({.point = p, .place = place});
            nodeEdges.emplace_back();
            return static_cast<std::int32_t>(input.nodes.size() - 1);
        };
        const auto endNode = [&](std::size_t end, std::int32_t place) {
            const std::int32_t root = merge.root(static_cast<std::int32_t>(end));
            const auto [where, added] = junction.try_emplace(root, -1);
            if (added) {
                where->second = addNode(ends[static_cast<std::size_t>(root)], place);
            }
            return where->second;
        };
        const auto addEdge = [&](std::int32_t node, int loop, int edge) {
            auto& list = nodeEdges[static_cast<std::size_t>(node)];
            const std::pair<int, int> item{loop, edge};
            if (std::ranges::find(list, item) == list.end()) {
                list.push_back(item);
            }
        };
        std::int32_t runIndex = 0;
        for (const std::size_t r : runsOf[f]) {
            const EdgeWalk& walk = edges[runs[r].edge];
            const std::size_t c = canonicalOf[r];
            const Canonical& canonical = canonicals[c];
            const bool reversed =
                sameStretch(runs[rootOf[c]].stretch, runs[r].stretch, tolerance) < 0;
            const auto place = static_cast<std::int32_t>(input.places.size());
            input.places.push_back(
                {.loop = walk.loop, .edge = walk.edge, .side = -1, .bar = false, .run = runIndex});
            BorderRun run;
            run.frozen = canonical.frozen;
            run.place = place;
            run.curve = curveOfRun(runs[rootOf[c]].stretch.curve);
            const std::size_t n = canonical.divided.nodes.size();
            for (std::size_t k = 0; k < n; ++k) {
                const std::size_t from = reversed ? n - 1 - k : k;
                const Vec3& p = canonical.divided.nodes[from];
                std::int32_t node = 0;
                if (from == 0 || from + 1 == n) {
                    node = endNode((2 * c) + (from == 0 ? 0 : 1), place);
                } else {
                    node = addNode(p, place);
                }
                addEdge(node, walk.loop, walk.edge);
                run.nodes.push_back(node);
                run.at.push_back(canonical.divided.at[from]);
            }
            input.loops[static_cast<std::size_t>(walk.loop)].push_back(std::move(run));
            ++runIndex;
        }
        result.loopRuns[f] = runIndex;
        for (std::size_t p = 0; p < pieces.size(); ++p) {
            const Piece& piece = pieces[p];
            if (piece.region != f) {
                continue;
            }
            const auto place = static_cast<std::int32_t>(input.places.size());
            input.places.push_back(
                {.loop = 0, .edge = -1, .side = -1, .bar = true, .run = runIndex});
            const Divided d = divided(
                piece.stretch, [&](const Vec3& x) { return fields[f]->at(x); },
                fields[f]->minSize(), input.element == geom::RegionElement::Quad);
            BorderRun run;
            run.frozen = false;
            run.place = place;
            run.curve = curveOfRun(piece.stretch.curve);
            for (std::size_t k = 0; k < d.nodes.size(); ++k) {
                std::int32_t node = 0;
                if (k == 0) {
                    node = endNode(pieceEnds + (2 * p), place);
                } else if (k + 1 == d.nodes.size()) {
                    node = endNode(pieceEnds + (2 * p) + 1, place);
                } else {
                    node = addNode(d.nodes[k], place);
                }
                run.nodes.push_back(node);
                run.at.push_back(d.at[k]);
            }
            input.bars.push_back(std::move(run));
            ++runIndex;
        }
        for (const std::size_t k : pointsInside[f]) {
            const std::int32_t node = endNode(pointEnds + k, -1);
            if (std::ranges::find(input.points, node) == input.points.end()) {
                input.points.push_back(node);
            }
        }
    }
    return result;
}

} // namespace fem::mesher::detail
