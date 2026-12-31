#include "detail/sweep_plan.hpp"

#include "detail/size_field.hpp"

#include <fem/geom/box_tree.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/region_corners.hpp>

#include <queue>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iterator>
#include <limits>
#include <memory>
#include <numbers>
#include <numeric>
#include <optional>
#include <span>
#include <stdexcept>
#include <stop_token>
#include <thread>
#include <utility>
#include <vector>

// Feature 026 (design §5.2 to §5.5; REQ-026-03, 08, 13 to 15): the plan of
// the sweeps.
//
// The variables are the *lines* of the items: the edges of the section, by
// the fraction of their length, and the sweep, by its fraction. A wall is the
// product of an edge and the sweep, and a cap the edges at one end. Two walls
// that are the same point set have the same grids only when each line of the
// one is a line of the other, whole: walked the same way, the other way, or
// turned by an angle when it is closed. The borders of the caps match by
// stretches. Either way a contact is a list of `Link`s, stretches of a line
// of an item that are stretches of a line of the other, by the same
// proportion. The cuts, the classes and the counts then need no geometry.

namespace fem::mesher::detail {

namespace {

using geom::RegionElement;
using geom::RegionMethod;
using geom::Vec3;

constexpr std::size_t kNone = std::numeric_limits<std::size_t>::max();
constexpr double kMaxCount = 1e7;
constexpr std::size_t kMaxCuts = 1000; // of a line: beyond, the contacts never close
constexpr double kLayerAngle = std::numbers::pi / 6.0; // REQ-026-08
constexpr int kMinRound = 3;                           // divisions of a closed line

// The stretch [a0, a1] (a0 < a1) of the line `a` of the first item is the
// stretch b0 -> b1 of the line `b` of the second (b0 > b1: the other way).
struct Link
{
    std::size_t a = 0;
    double a0 = 0.0;
    double a1 = 1.0;
    std::size_t b = 0;
    double b0 = 0.0;
    double b1 = 1.0;
};
using Links = std::optional<std::vector<Link>>; // nothing: the grids cannot coincide

// A mode of an item, with its lines: the edges of the section, loop by loop,
// then the sweep.
struct Body
{
    explicit Body(const geom::SweepShape& shape, double tolerance);

    SweepVolume volume;
    std::vector<std::pair<int, int>> edges;
    std::vector<std::size_t> loopStart;
    std::vector<double> lengths; // of the lines; the sweep at the greatest radius
    std::vector<double> eps;     // of the lines: closer fractions are one
    Vec3 far = Vec3::Zero();     // the vertex of the section with the longest sweep

    [[nodiscard]] std::size_t sweepLine() const { return edges.size(); }
    [[nodiscard]] std::size_t line(const FaceId& wall) const
    {
        return loopStart[static_cast<std::size_t>(wall.loop)] + static_cast<std::size_t>(wall.edge);
    }
    [[nodiscard]] bool closedLine(std::size_t l) const
    {
        const geom::SweepShape& shape = volume.shape();
        return l == sweepLine()
                   ? shape.fullTurn()
                   : shape.section.loops[static_cast<std::size_t>(edges[l].first)].size() == 1;
    }
    [[nodiscard]] Vec3 edgePoint(std::size_t l, double u) const
    {
        return volume.edgePoint(edges[l].first, edges[l].second, u);
    }
    // The point of a line: an edge where the section is, the sweep at `far`.
    [[nodiscard]] Vec3 point(std::size_t l, double u) const
    {
        return l == sweepLine() ? geom::sweepPoint(volume.shape(), far, u) : edgePoint(l, u);
    }
};

double axisDistance(const geom::SweepShape& shape, const Vec3& p)
{
    return (p - shape.axisPoint).cross(shape.axisDirection.normalized()).norm();
}

Body::Body(const geom::SweepShape& shape, double tolerance)
    : volume(shape, tolerance)
{
    double farthest = -1.0;
    for (std::size_t l = 0; l < shape.section.loops.size(); ++l) {
        loopStart.push_back(edges.size());
        for (std::size_t e = 0; e < shape.section.loops[l].size(); ++e) {
            edges.emplace_back(static_cast<int>(l), static_cast<int>(e));
            lengths.push_back(volume.edgeLength(edges.back().first, edges.back().second));
            const Vec3 p = edgePoint(edges.size() - 1, 0.0);
            const double r =
                shape.kind == geom::SweepKind::Revolution ? axisDistance(shape, p) : 0.0;
            if (r > farthest) {
                farthest = r;
                far = p;
            }
        }
    }
    lengths.push_back(shape.height());
    for (const double length : lengths) {
        eps.push_back(length > 0.0 ? std::clamp(4.0 * tolerance / length, 1e-9, 0.1) : 0.1);
    }
}

// ---- The contact of two faces -------------------------------------------

// A border curve of a face: a line of the item, at a place.
struct BorderCurve
{
    std::size_t line = 0;
    bool sweep = false;
    double level = 0.0;       // of an edge: 0 or 1
    Vec3 base = Vec3::Zero(); // of the sweep: the vertex that moves
    double length = 0.0;
};

std::vector<BorderCurve> borderOf(const Body& body, const FaceId& face)
{
    std::vector<BorderCurve> out;
    const geom::SweepShape& shape = body.volume.shape();
    if (face.kind != FaceId::Kind::Wall) {
        for (std::size_t l = 0; l < body.edges.size(); ++l) {
            out.push_back({.line = l,
                           .level = face.kind == FaceId::Kind::End ? 1.0 : 0.0,
                           .length = body.lengths[l]});
        }
        return out;
    }
    const std::size_t line = body.line(face);
    if (!shape.fullTurn()) {
        out.push_back({.line = line, .level = 0.0, .length = body.lengths[line]});
        out.push_back({.line = line, .level = 1.0, .length = body.lengths[line]});
    }
    if (!body.closedLine(line)) {
        for (const double s : {0.0, 1.0}) {
            const Vec3 base = body.edgePoint(line, s);
            const double length = shape.kind == geom::SweepKind::Revolution
                                      ? axisDistance(shape, base) * shape.angle
                                      : shape.vector.norm();
            // On the axis the sweep is a point.
            if (length > 4.0 * body.volume.tolerance()) {
                out.push_back(
                    {.line = body.sweepLine(), .sweep = true, .base = base, .length = length});
            }
        }
    }
    return out;
}

Vec3 pointOn(const Body& body, const BorderCurve& curve, double u)
{
    const geom::SweepShape& shape = body.volume.shape();
    return curve.sweep ? geom::sweepPoint(shape, curve.base, u)
                       : geom::sweepPoint(shape, body.edgePoint(curve.line, u), curve.level);
}

struct Located
{
    double u = 0.0;
    double distance = 0.0;
};

Located locate(const Body& body, const BorderCurve& curve, const Vec3& p)
{
    const SweepVolume::Pulled pulled = body.volume.pullBack(p);
    double u = std::clamp(pulled.fraction, 0.0, 1.0);
    if (!curve.sweep) {
        const auto [loop, edge] = body.edges[curve.line];
        u = body.volume.nearestOnEdge(loop, edge, pulled.point).fraction;
    }
    return {.u = u, .distance = (pointOn(body, curve, u) - p).norm()};
}

double snapped(double u, double eps)
{
    if (u <= eps) {
        return 0.0;
    }
    return u >= 1.0 - eps ? 1.0 : u;
}

// The stretches of the borders of two faces that are the same point set, at
// least one of them a cap.
Links borderLinks(const Body& a, const FaceId& fa, const Body& b, const FaceId& fb)
{
    const std::vector<BorderCurve> curvesA = borderOf(a, fa);
    const std::vector<BorderCurve> curvesB = borderOf(b, fb);
    const double tolerance = std::max(a.volume.tolerance(), b.volume.tolerance());
    std::vector<Vec3> ends;
    for (const BorderCurve& cb : curvesB) {
        ends.push_back(pointOn(b, cb, 0.0));
        ends.push_back(pointOn(b, cb, 1.0));
    }
    std::vector<Link> links;
    for (const BorderCurve& ca : curvesA) {
        const double near = std::max(10.0 * tolerance, 1e-9 * ca.length);
        const double eps = a.eps[ca.line];
        std::vector<double> breaks{0.0, 1.0};
        for (const Vec3& p : ends) {
            const Located at = locate(a, ca, p);
            if (at.distance <= near && at.u > eps && at.u < 1.0 - eps) {
                breaks.push_back(at.u);
            }
        }
        std::ranges::sort(breaks);
        const auto repeated =
            std::ranges::unique(breaks, [eps](double x, double y) { return y - x <= eps; });
        breaks.erase(repeated.begin(), repeated.end());
        for (std::size_t k = 0; k + 1 < breaks.size(); ++k) {
            const double a0 = breaks[k];
            const double a1 = breaks[k + 1];
            const Vec3 middle = pointOn(a, ca, 0.5 * (a0 + a1));
            const BorderCurve* best = nullptr;
            Located at{.u = 0.0, .distance = near};
            for (const BorderCurve& cb : curvesB) {
                const Located here = locate(b, cb, middle);
                if (here.distance <= at.distance) {
                    at = here;
                    best = &cb;
                }
            }
            if (best == nullptr) {
                return std::nullopt;
            }
            const double half = 0.5 * (a1 - a0) * ca.length / best->length;
            const double loose = std::max(1e-6, 4.0 * b.eps[best->line]);
            if (at.u - half < -loose || at.u + half > 1.0 + loose) {
                return std::nullopt;
            }
            // Which way: by the point at a quarter, for the two ends of a
            // closed curve are one.
            const Vec3 quarter = pointOn(a, ca, a0 + (0.25 * (a1 - a0)));
            const double same = (pointOn(b, *best, at.u - (0.5 * half)) - quarter).norm();
            const double other = (pointOn(b, *best, at.u + (0.5 * half)) - quarter).norm();
            if (std::min(same, other) > std::max(near, 1e-6 * ca.length)) {
                return std::nullopt;
            }
            const double low = snapped(at.u - half, loose);
            const double high = snapped(at.u + half, loose);
            links.push_back({.a = ca.line,
                             .a0 = a0,
                             .a1 = a1,
                             .b = best->line,
                             .b0 = same <= other ? low : high,
                             .b1 = same <= other ? high : low});
        }
    }
    return links;
}

// y = shift + sign * x, modulo 1 for closed lines.
struct LineMap
{
    double shift = 0.0;
    double sign = 1.0;
};
using GridSamples = std::array<double, 9>;

std::optional<LineMap> lineMap(const GridSamples& x, const GridSamples& y, bool closed)
{
    constexpr double kFit = 1e-6;
    for (const double sign : {1.0, -1.0}) {
        double shift = y[0] - (sign * x[0]);
        bool fits = true;
        for (std::size_t i = 0; i < x.size() && fits; ++i) {
            double r = y.at(i) - (sign * x.at(i)) - shift;
            r -= closed ? std::round(r) : 0.0;
            fits = std::abs(r) <= kFit;
        }
        if (closed) {
            shift -= std::floor(shift);
        } else {
            const double whole = sign > 0.0 ? 0.0 : 1.0;
            fits = fits && std::abs(shift - whole) <= kFit;
            shift = whole;
        }
        if (fits) {
            return LineMap{.shift = shift, .sign = sign};
        }
    }
    return std::nullopt;
}

void addLineLinks(std::vector<Link>& links, std::size_t a, std::size_t b, const LineMap& map,
                  bool closed, double eps)
{
    const double c = map.shift;
    const bool same = map.sign > 0.0;
    const auto add = [&](double a0, double a1, double b0, double b1) {
        links.push_back({.a = a, .a0 = a0, .a1 = a1, .b = b, .b0 = b0, .b1 = b1});
    };
    if (!closed || c <= eps || c >= 1.0 - eps) {
        add(0.0, 1.0, same ? 0.0 : 1.0, same ? 1.0 : 0.0);
    } else if (same) {
        add(0.0, 1.0 - c, c, 1.0);
        add(1.0 - c, 1.0, 0.0, c);
    } else {
        add(0.0, c, c, 0.0);
        add(c, 1.0, 1.0, c);
    }
}

// Two walls that are the same point set: their lines one to one, aligned or
// crossed (an edge of the one along the sweep of the other).
Links wallLinks(const Body& a, const FaceId& fa, const Body& b, const FaceId& fb)
{
    constexpr std::array<double, 3> kAt{0.2, 0.5, 0.83};
    const std::size_t lineA = a.line(fa);
    const std::size_t lineB = b.line(fb);
    GridSamples edgeA{};
    GridSamples sweepA{};
    GridSamples edgeB{};
    GridSamples sweepB{};
    std::size_t n = 0;
    for (const double s : kAt) {
        const Vec3 start = a.edgePoint(lineA, s);
        for (const double v : kAt) {
            const SweepVolume::Pulled pulled =
                b.volume.pullBack(geom::sweepPoint(a.volume.shape(), start, v));
            edgeA.at(n) = s;
            sweepA.at(n) = v;
            edgeB.at(n) = b.volume.nearestOnEdge(fb.loop, fb.edge, pulled.point).fraction;
            sweepB.at(n) = pulled.fraction;
            ++n;
        }
    }
    const bool roundA = a.closedLine(lineA);
    const bool turnA = a.closedLine(a.sweepLine());
    for (const bool crossed : {false, true}) {
        // The lines of b along the edge and along the sweep of a.
        const std::size_t alongEdge = crossed ? b.sweepLine() : lineB;
        const std::size_t alongSweep = crossed ? lineB : b.sweepLine();
        if (roundA != b.closedLine(alongEdge) || turnA != b.closedLine(alongSweep)) {
            continue;
        }
        const auto edges = lineMap(edgeA, crossed ? sweepB : edgeB, roundA);
        const auto sweeps = lineMap(sweepA, crossed ? edgeB : sweepB, turnA);
        if (edges && sweeps) {
            std::vector<Link> links;
            addLineLinks(links, lineA, alongEdge, *edges, roundA, a.eps[lineA]);
            addLineLinks(links, a.sweepLine(), alongSweep, *sweeps, turnA, a.eps[a.sweepLine()]);
            return links;
        }
    }
    return std::nullopt;
}

// The vertices of the section on the axis with no edge along it: a
// quadrilateral there has a single node on the axis, and no element of
// design §5.6 comes from it.
std::vector<Vec3> loneAxisVertices(const Body& body)
{
    std::vector<Vec3> out;
    const geom::SweepShape& shape = body.volume.shape();
    if (shape.kind != geom::SweepKind::Revolution) {
        return out;
    }
    for (std::size_t l = 0; l < body.edges.size(); ++l) {
        const auto [loop, edge] = body.edges[l];
        const auto n = static_cast<int>(shape.section.loops[static_cast<std::size_t>(loop)].size());
        const Vec3 p = body.edgePoint(l, 0.0);
        if (axisDistance(shape, p) <= body.volume.tolerance() &&
            !body.volume.edgeOnAxis(loop, edge) &&
            !body.volume.edgeOnAxis(loop, (edge + n - 1) % n)) {
            out.push_back(p);
        }
    }
    return out;
}

// p, on a wall of `body`, is where the wall closes at the axis of `body`:
// its grid has triangles there, not quadrilaterals.
bool onOwnAxis(const Body& body, const Vec3& p)
{
    const geom::SweepShape& shape = body.volume.shape();
    return shape.kind == geom::SweepKind::Revolution &&
           axisDistance(shape, p) <= 4.0 * body.volume.tolerance();
}

// The grid of a wall of `wall` serves the cap `face` of `cap`.
bool capTakesGrid(const Body& cap, const FaceId& face, const Body& wall)
{
    const double level = face.kind == FaceId::Kind::End ? 1.0 : 0.0;
    return std::ranges::all_of(loneAxisVertices(cap), [&](const Vec3& p) {
        return onOwnAxis(wall, geom::sweepPoint(cap.volume.shape(), p, level));
    });
}

Links linksOf(const Body& a, const FaceId& fa, const Body& b, const FaceId& fb)
{
    const bool wallA = fa.kind == FaceId::Kind::Wall;
    const bool wallB = fb.kind == FaceId::Kind::Wall;
    if (wallA && wallB) {
        return wallLinks(a, fa, b, fb);
    }
    if ((wallB && !capTakesGrid(a, fa, b)) || (wallA && !capTakesGrid(b, fb, a))) {
        return std::nullopt;
    }
    return borderLinks(a, fa, b, fb);
}

// ---- The faces of the items, in all their modes --------------------------

// A face of an item as a point set, and what it is in each mode.
struct ItemFace
{
    std::size_t item = 0;
    std::size_t mode = 0; // where it was found first
    FaceId face{};
    geom::Box box{};
    Vec3 inner = Vec3::Zero(); // a point inside it
    std::vector<std::optional<FaceId>> inMode;
};

bool inside(const geom::Box& box, const Vec3& p)
{
    return (p.array() >= box.min.array()).all() && (p.array() <= box.max.array()).all();
}

// Two faces that are the same point set, and their links in the modes asked.
struct FacePair
{
    struct InModes
    {
        std::size_t modeA = 0;
        std::size_t modeB = 0;
        Links links;
    };
    std::size_t a = 0; // into the faces; the item of a comes before that of b
    std::size_t b = 0;
    std::vector<InModes> known;
};

// A contact of the chosen modes.
struct Contact
{
    SweepContact faces;
    std::vector<Link> links;
};

// ---- Classes --------------------------------------------------------------

// The classes of things that are walked one way or the other.
class Classes
{
public:
    explicit Classes(std::size_t n)
        : m_parent(n)
        , m_flip(n, false)
        , m_mirrored(n, false)
    {
        std::iota(m_parent.begin(), m_parent.end(), std::size_t{0});
    }

    // The class (its first member), and whether i is walked against it.
    [[nodiscard]] std::pair<std::size_t, bool> find(std::size_t i)
    {
        std::size_t root = i;
        bool flip = false;
        while (m_parent[root] != root) {
            flip = flip != m_flip[root];
            root = m_parent[root];
        }
        // Every member on the way points at the root.
        for (bool left = flip; m_parent[i] != i;) {
            const std::size_t next = m_parent[i];
            const bool step = m_flip[i];
            m_parent[i] = root;
            m_flip[i] = left;
            left = left != step;
            i = next;
        }
        return {root, flip};
    }

    void unite(std::size_t a, std::size_t b, bool flip)
    {
        auto [rootA, flipA] = find(a);
        auto [rootB, flipB] = find(b);
        const bool between = (flipA != flipB) != flip;
        if (rootA == rootB) {
            m_mirrored[rootA] = m_mirrored[rootA] || between;
            return;
        }
        if (rootB < rootA) {
            std::swap(rootA, rootB);
        }
        m_parent[rootB] = rootA;
        m_flip[rootB] = between;
        m_mirrored[rootA] = m_mirrored[rootA] || m_mirrored[rootB];
    }

    // The class was tied to itself the other way round.
    [[nodiscard]] bool mirrored(std::size_t root) const { return m_mirrored[root]; }

private:
    std::vector<std::size_t> m_parent;
    std::vector<bool> m_flip;
    std::vector<bool> m_mirrored;
};

// ---- What an item wants by itself ----------------------------------------

int countFor(double wanted)
{
    const double n = std::ceil(wanted - (1e-9 * std::max(1.0, wanted)));
    return static_cast<int>(std::clamp(n, 1.0, kMaxCount));
}

// Design §5.2: a full turn has no grading.
bool graded(const SweepItem& item, const geom::SweepShape& shape)
{
    return item.layers.grading != geom::LayerOptions::Grading::None && item.layers.ratio > 1.0 &&
           std::isfinite(item.layers.ratio) && !shape.fullTurn();
}

// REQ-026-08: the levels of n layers of the whole sweep.
std::vector<double> ownLevels(const SweepItem& item, const geom::SweepShape& shape, int n)
{
    using Grading = geom::LayerOptions::Grading;
    if (!graded(item, shape)) {
        return geom::gradedFractions(n, 1.0, geom::Grading::TowardEnd);
    }
    std::vector<double> out =
        geom::gradedFractions(n, item.layers.ratio,
                              item.layers.grading == Grading::Both ? geom::Grading::TowardBoth
                                                                   : geom::Grading::TowardEnd);
    if (item.layers.grading == Grading::End) {
        std::ranges::reverse(out);
        for (double& f : out) {
            f = 1.0 - f;
        }
    }
    return out;
}

// The place of the fraction u among the levels: k at levels[k], in proportion
// between them; and the other way.
double indexAt(const std::vector<double>& levels, double u)
{
    const auto next = std::ranges::upper_bound(levels, u);
    if (next == levels.end()) {
        return static_cast<double>(levels.size() - 1);
    }
    const auto k = static_cast<std::size_t>(std::max<std::ptrdiff_t>(next - levels.begin(), 1)) - 1;
    return static_cast<double>(k) + ((u - levels[k]) / (levels[k + 1] - levels[k]));
}

double fractionAt(const std::vector<double>& levels, double index)
{
    const double k = std::clamp(std::floor(index), 0.0, static_cast<double>(levels.size() - 2));
    const auto i = static_cast<std::size_t>(k);
    return levels[i] + ((index - k) * (levels[i + 1] - levels[i]));
}

// Design §5.2: the layers of an item without a number.
int automaticLayers(const SweepItem& item, const geom::SweepShape& shape)
{
    int n = countFor(shape.height() / item.size);
    if (shape.kind != geom::SweepKind::Revolution) {
        return n;
    }
    n = std::max({n, countFor(shape.angle / kLayerAngle), shape.fullTurn() ? kMinRound : 1});
    // Graded, the largest layer keeps the 30 degrees too.
    const auto largest = [&] {
        const std::vector<double> f = ownLevels(item, shape, n);
        double most = 0.0;
        for (std::size_t k = 0; k + 1 < f.size(); ++k) {
            most = std::max(most, f[k + 1] - f[k]);
        }
        return most * shape.angle;
    };
    while (graded(item, shape) && n < 10'000 && largest() > kLayerAngle * (1.0 + 1e-9)) {
        ++n;
    }
    return n;
}

// A stretch of an edge of the outer loop.
struct SideStretch
{
    std::size_t line = 0;
    double from = 0.0;
    double to = 1.0;
};

// The sides of a structured section over its edges (none when it has no
// corners for them: it is meshed free, 021), and the corners inside an edge.
struct Sides
{
    std::vector<std::vector<SideStretch>> sides;
    std::vector<std::pair<std::size_t, double>> cuts;
};

Sides sidesOf(const Body& body)
{
    Sides out;
    const geom::RegionEntity& section = body.volume.shape().section;
    const geom::RegionCorners corners = geom::regionCorners(section, body.volume.tolerance());
    const std::size_t count = corners.corners.size();
    if (corners.problem != geom::RegionCorners::Problem::None || (count != 3 && count != 4)) {
        return out;
    }
    const std::size_t n = section.loops.front().size();
    std::vector<std::pair<std::size_t, double>> at; // the edge and the fraction of it
    for (const geom::LoopPlace& corner : corners.corners) {
        double u = 0.0;
        if ((corner.point - body.edgePoint(corner.edge, 0.0)).norm() >
            4.0 * body.volume.tolerance()) {
            const int edge = static_cast<int>(corner.edge);
            u = snapped(body.volume.nearestOnEdge(0, edge, corner.point).fraction,
                        body.eps[corner.edge]);
        }
        // The end of an edge is the start of the next.
        at.emplace_back(u >= 1.0 ? (corner.edge + 1) % n : corner.edge, u >= 1.0 ? 0.0 : u);
        if (at.back().second > 0.0) {
            out.cuts.push_back(at.back());
        }
    }
    for (std::size_t k = 0; k < count; ++k) {
        const auto [e0, u0] = at[k];
        const auto [e1, u1] = at[(k + 1) % count];
        std::vector<SideStretch>& side = out.sides.emplace_back();
        if (e0 == e1 && u1 > u0) {
            side.push_back({.line = e0, .from = u0, .to = u1});
            continue;
        }
        side.push_back({.line = e0, .from = u0, .to = 1.0});
        for (std::size_t e = (e0 + 1) % n; e != e1; e = (e + 1) % n) {
            side.push_back({.line = e, .from = 0.0, .to = 1.0});
        }
        if (u1 > 0.0) {
            side.push_back({.line = e1, .from = 0.0, .to = u1});
        }
    }
    return out;
}

// The elements that an edge wants up to each of equal steps of its length:
// the integral of ds / h.
using Wish = std::vector<double>;

double wishAt(const Wish& wish, double u)
{
    const double x = std::clamp(u, 0.0, 1.0) * static_cast<double>(wish.size() - 1);
    const std::size_t k = std::min(static_cast<std::size_t>(x), wish.size() - 2);
    return wish[k] + ((x - static_cast<double>(k)) * (wish[k + 1] - wish[k]));
}

template <typename SizeAt>
Wish integrated(double length, int steps, const SizeAt& sizeAt)
{
    Wish out(static_cast<std::size_t>(steps) + 1, 0.0);
    double before = 1.0 / sizeAt(0.0);
    for (int i = 0; i < steps; ++i) { // Simpson
        const double middle = 1.0 / sizeAt((i + 0.5) / steps);
        const double after = 1.0 / sizeAt((i + 1.0) / steps);
        out[static_cast<std::size_t>(i) + 1] =
            out[static_cast<std::size_t>(i)] +
            (length / steps * (before + (4.0 * middle) + after) / 6.0);
        before = after;
    }
    return out;
}

// Design §5.4, item 3: the wishes of the edges of a section. The curvature as
// 022 has it (R * pi / 8); the borders near each other only for a free mesh
// (022), not for a grid (021).
std::vector<Wish> wishesOf(const Body& body, double size, bool freeMesh)
{
    std::vector<Wish> out;
    const geom::RegionEntity& section = body.volume.shape().section;
    const SizeField field =
        freeMesh ? regionSizeField(section, size, {}, body.volume.tolerance()) : SizeField(size);
    for (std::size_t l = 0; l < body.edges.size(); ++l) {
        const double length = body.lengths[l];
        if (freeMesh && field.minSize() < size) {
            const double steps = std::clamp(std::ceil(4.0 * length / field.minSize()), 4.0, 4096.0);
            out.push_back(integrated(length, static_cast<int>(steps),
                                     [&](double u) { return field.at(body.edgePoint(l, u)); }));
            continue;
        }
        const auto [loop, edge] = body.edges[l];
        const geom::RegionEdge& shape =
            section.loops[static_cast<std::size_t>(loop)][static_cast<std::size_t>(edge)];
        const std::unique_ptr<geom::Curve> curve =
            geom::curveOf(geom::Entity{.id = {}, .shape = geom::edgeShape(shape)});
        if (freeMesh || curve->kind() == geom::CurveKind::Line) {
            out.push_back({0.0, length / size});
            continue;
        }
        out.push_back(integrated(length, 32, [&](double u) {
            const double s = length * (shape.reversed ? 1.0 - u : u);
            const geom::CurveDerivatives d =
                curve->derivatives(geom::parameterAtLength(*curve, curve->domain().t0, s));
            const double speed = d.first.norm();
            const double bend = d.first.cross(d.second).norm();
            if (!(bend > 0.0) || !(speed > 0.0)) {
                return size;
            }
            return std::min(size, speed * speed * speed / bend * std::numbers::pi / 8.0);
        }));
    }
    return out;
}

// ---- Sections --------------------------------------------------------------

// Where the section of an item comes from (design §5.5).
struct SectionPlan
{
    PlannedItem::Section from = PlannedItem::Section::Own;
    std::size_t source = 0;
    FaceId sourceFace{};
    bool ownEnd = false;
    // Of the class:
    RegionElement element = RegionElement::Quad;
    std::size_t sectionClass = 0;
    std::size_t root = 0;    // the item whose section it is
    bool wall = false;       // from the grid of a wall
    bool structured = false; // the root has it structured
};

struct Sections
{
    std::vector<SectionPlan> of; // by slot
    std::vector<std::size_t> order;
};

// ---- Counts ----------------------------------------------------------------

// Pieces whose counts add up to n.
struct Exact
{
    std::vector<std::size_t> pieces;
    std::vector<double> weights;
    int n = 1;
    std::size_t owner = 0; // the item with the number
    std::size_t item = 0;  // the item of the pieces
    // The other side of a grid has n: no other total will do.
    bool strict = false;
    bool done = false;
};

// The pieces of two opposite sides of a grid.
struct Equal
{
    std::vector<std::size_t> first;
    std::vector<std::size_t> second;
    std::size_t item = 0;
    bool done = false;
};

struct Cut
{
    double u = 0.0;
    std::size_t origin = 0; // the item that brings it
};

struct Solution
{
    std::vector<PlannedItem> items; // by slot
    std::vector<bool> raised;       // by slot: a number of its own not kept
};

// What the steps of the plan share: the bodies of the chosen modes and what
// is known of them, and the conflicts found.
struct Context
{
    std::span<const SweepItem> items;
    std::vector<const Body*> bodies;
    std::vector<std::optional<Sides>> sides;
    std::vector<std::array<std::vector<Wish>, 2>> wishes; // [free mesh]
    std::vector<std::size_t> slot;                        // of each item among those being solved
    std::vector<SweepConflict> conflicts;

    // Each pair once.
    void conflict(SweepConflict::Kind kind, std::size_t a, std::size_t b, const Vec3& at)
    {
        const SweepConflict made{.kind = kind,
                                 .first = items[std::min(a, b)].id,
                                 .second = items[std::max(a, b)].id,
                                 .at = at};
        const bool known = std::ranges::any_of(conflicts, [&](const SweepConflict& c) {
            return c.kind == kind && c.first == made.first && c.second == made.second;
        });
        if (!known) {
            conflicts.push_back(made);
        }
    }

    [[nodiscard]] const geom::RegionMeshOptions& meshOf(std::size_t item) const
    {
        return bodies[item]->volume.shape().section.mesh;
    }

    // None for a section that is not structured.
    const Sides& sidesOfItem(std::size_t item)
    {
        std::optional<Sides>& known = sides[item];
        if (!known) {
            known =
                meshOf(item).method == RegionMethod::Structured ? sidesOf(*bodies[item]) : Sides{};
        }
        return *known;
    }

    const std::vector<Wish>& wishesOfItem(std::size_t item, bool freeMesh)
    {
        std::vector<Wish>& known = wishes[item].at(freeMesh ? 1 : 0);
        if (known.empty()) {
            known = wishesOf(*bodies[item], items[item].size, freeMesh);
        }
        return known;
    }
};

// Design §5.5: the items whose caps coincide have one section: the grid of a
// wall that one of them lies on, else the own section of the first structured
// one, else of the first. The others take it in breadth-first order.
Sections sectionsOf(Context& context, std::span<const std::size_t> which,
                    std::span<const Contact> contacts)
{
    struct CapLink
    {
        std::size_t other = 0; // slot
        FaceId otherFace{};
        bool ownEnd = false;
    };
    const std::size_t n = which.size();
    std::vector<std::vector<CapLink>> caps(n);  // a cap on a cap of the other
    std::vector<std::vector<CapLink>> walls(n); // a cap on a wall of the other
    const auto add = [&](std::size_t item, const FaceId& face, std::size_t other,
                         const FaceId& otherFace) {
        if (face.kind != FaceId::Kind::Wall) {
            auto& links = otherFace.kind == FaceId::Kind::Wall ? walls : caps;
            links[context.slot[item]].push_back({.other = context.slot[other],
                                                 .otherFace = otherFace,
                                                 .ownEnd = face.kind == FaceId::Kind::End});
        }
    };
    for (const Contact& c : contacts) {
        add(c.faces.first, c.faces.firstFace, c.faces.second, c.faces.secondFace);
        add(c.faces.second, c.faces.secondFace, c.faces.first, c.faces.firstFace);
    }

    Sections out;
    out.of.resize(n);
    std::vector<bool> seen(n, false);
    std::vector<bool> taken(n, false);
    std::size_t classes = 0;
    for (std::size_t s = 0; s < n; ++s) {
        if (seen[s]) {
            continue;
        }
        std::vector<std::size_t> members{s};
        seen[s] = true;
        for (std::size_t k = 0; k < members.size(); ++k) {
            for (const CapLink& link : caps[members[k]]) {
                if (!seen[link.other]) {
                    seen[link.other] = true;
                    members.push_back(link.other);
                }
            }
        }
        std::ranges::sort(members);

        std::size_t root = members.front();
        const CapLink* wall = nullptr;
        for (std::size_t k = 0; k < members.size() && wall == nullptr; ++k) {
            for (const CapLink& link : walls[members[k]]) {
                if (wall == nullptr || (wall->ownEnd && !link.ownEnd)) { // the start first
                    wall = &link;
                    root = members[k];
                }
            }
        }
        SectionPlan shared{.sectionClass = classes++, .wall = wall != nullptr};
        if (wall == nullptr) {
            const auto grid = std::ranges::find_if(members, [&](std::size_t m) {
                return !context.sidesOfItem(which[m]).sides.empty();
            });
            shared.structured = grid != members.end();
            root = shared.structured ? *grid : root;
            const bool tri = std::ranges::any_of(members, [&](std::size_t m) {
                return context.meshOf(which[m]).element == RegionElement::Tri;
            });
            shared.element = tri ? RegionElement::Tri : RegionElement::Quad;
        }
        shared.root = which[root];
        out.of[root] = shared;
        if (wall != nullptr) {
            out.of[root].from = PlannedItem::Section::Wall;
            out.of[root].source = which[wall->other];
            out.of[root].sourceFace = wall->otherFace;
            out.of[root].ownEnd = wall->ownEnd;
        }
        std::vector<std::size_t> queue{root};
        taken[root] = true;
        for (std::size_t k = 0; k < queue.size(); ++k) {
            const std::size_t from = queue[k];
            out.order.push_back(which[from]);
            for (const CapLink& link : caps[from]) {
                if (taken[link.other]) {
                    continue;
                }
                taken[link.other] = true;
                queue.push_back(link.other);
                SectionPlan& section = out.of[link.other];
                section = shared;
                section.from = PlannedItem::Section::Cap;
                section.source = which[from];
                section.sourceFace = {.kind =
                                          link.ownEnd ? FaceId::Kind::End : FaceId::Kind::Start};
                section.ownEnd = link.otherFace.kind == FaceId::Kind::End;
            }
        }
    }
    return out;
}

// p, of the plane of the section of `item`, in the plane of that of the root
// of its class: back through the sweeps between them.
Vec3 toRoot(const Context& context, const Sections& sections, std::size_t item, Vec3 p)
{
    while (sections.of[item].from == PlannedItem::Section::Cap) {
        const SectionPlan& section = sections.of[item];
        const Vec3 onCap =
            section.ownEnd ? geom::sweepPoint(context.bodies[item]->volume.shape(), p, 1.0) : p;
        item = section.source;
        p = context.bodies[item]->volume.pullBack(onCap).point;
    }
    return p;
}

// What the pairs of faces do not show, with all the items: the grid of a wall
// that reaches, through other items, a lone vertex on an axis; and a ring of
// items that brings a section back turned.
void checkSections(Context& context, const Sections& sections, std::span<const Contact> contacts)
{
    for (std::size_t i = 0; i < context.items.size(); ++i) {
        const SectionPlan& section = sections.of[i];
        if (!section.wall || section.from != PlannedItem::Section::Cap) {
            continue;
        }
        const SectionPlan& root = sections.of[section.root];
        for (const Vec3& p : loneAxisVertices(*context.bodies[i])) {
            const Vec3 onWall =
                geom::sweepPoint(context.bodies[section.root]->volume.shape(),
                                 toRoot(context, sections, i, p), root.ownEnd ? 1.0 : 0.0);
            if (!onOwnAxis(*context.bodies[root.source], onWall)) {
                context.conflict(SweepConflict::Kind::Modes, i, section.source, p);
                break;
            }
        }
    }
    const auto carries = [&](std::size_t item, const FaceId& face, std::size_t other,
                             const FaceId& otherFace) {
        const SectionPlan& s = sections.of[item];
        return s.from == PlannedItem::Section::Cap && s.source == other &&
               s.sourceFace == otherFace && s.ownEnd == (face.kind == FaceId::Kind::End);
    };
    for (const Contact& contact : contacts) {
        const SweepContact& c = contact.faces;
        if (c.firstFace.kind == FaceId::Kind::Wall || c.secondFace.kind == FaceId::Kind::Wall ||
            sections.of[c.first].wall || carries(c.first, c.firstFace, c.second, c.secondFace) ||
            carries(c.second, c.secondFace, c.first, c.firstFace)) {
            continue;
        }
        // Two points tell: the motions are rigid and keep the sides.
        const Body& a = *context.bodies[c.first];
        const Body& b = *context.bodies[c.second];
        const double level = c.firstFace.kind == FaceId::Kind::End ? 1.0 : 0.0;
        const geom::Box& box = a.volume.box();
        const double near = 1e-6 * (box.max - box.min).norm();
        for (const double s : {0.0, 0.37}) {
            const Vec3 p = a.edgePoint(0, s);
            const Vec3 at = geom::sweepPoint(a.volume.shape(), p, level);
            const Vec3 q = b.volume.pullBack(at).point;
            if ((toRoot(context, sections, c.first, p) - toRoot(context, sections, c.second, q))
                    .norm() > near) {
                context.conflict(SweepConflict::Kind::Modes, c.first, c.second, at);
                break;
            }
        }
    }
}

// ---- The divisions ---------------------------------------------------------

// Design §5.4 for the items `which`, in order, tied by `contacts`: the cuts,
// the classes, the counts and the places of the nodes. The lines of the
// items are numbered one item after the other; a slot is an index into
// `which`.
class Divider
{
public:
    Divider(Context& context, std::span<const std::size_t> which, std::span<const Contact> contacts,
            const Sections& sections)
        : m_context(context)
        , m_which(which)
        , m_contacts(contacts)
        , m_sections(sections)
        , m_lineStart(which.size() + 1, 0)
        , m_raised(which.size(), false)
    {
        for (std::size_t k = 0; k < which.size(); ++k) {
            m_lineStart[k + 1] = m_lineStart[k] + body(k).edges.size() + 1;
            m_slotOf.insert(m_slotOf.end(), body(k).edges.size() + 1, k);
        }
        m_cuts.resize(m_slotOf.size());
        m_linksOf.resize(m_slotOf.size());
        for (const Contact& c : contacts) {
            for (Link link : c.links) {
                link.a += m_lineStart[context.slot[c.faces.first]];
                link.b += m_lineStart[context.slot[c.faces.second]];
                m_linksOf[link.a].push_back(m_links.size());
                m_linksOf[link.b].push_back(m_links.size());
                m_links.push_back(link);
            }
        }
    }

    // The items are left empty when there are conflicts.
    Solution solve()
    {
        const std::size_t before = m_context.conflicts.size();
        if (makeCuts()) {
            makePieces();
            makeClasses();
            makeGroups();
            wishBySize();
            settleNumbers();
            evenOut();
        }
        Solution out;
        if (m_context.conflicts.size() == before) {
            grade();
            out.items = items();
        }
        out.raised = std::move(m_raised);
        return out;
    }

private:
    using Pieces = std::vector<std::size_t>;

    [[nodiscard]] const Body& body(std::size_t slot) const
    {
        return *m_context.bodies[m_which[slot]];
    }
    [[nodiscard]] std::size_t itemOf(std::size_t line) const { return m_which[m_slotOf[line]]; }
    [[nodiscard]] std::size_t localLine(std::size_t line) const
    {
        return line - m_lineStart[m_slotOf[line]];
    }
    [[nodiscard]] double epsOf(std::size_t line) const
    {
        return body(m_slotOf[line]).eps[localLine(line)];
    }
    [[nodiscard]] Vec3 pointAt(std::size_t line, double u) const
    {
        return body(m_slotOf[line]).point(localLine(line), u);
    }

    // The pieces of a line are m_pieceStart[line] to m_pieceStart[line + 1].
    [[nodiscard]] double startOf(std::size_t p) const
    {
        const std::size_t l = m_lineOf[p];
        return p == m_pieceStart[l] ? 0.0 : m_cuts[l][p - m_pieceStart[l] - 1].u;
    }
    [[nodiscard]] double endOf(std::size_t p) const
    {
        const std::size_t l = m_lineOf[p];
        return p + 1 == m_pieceStart[l + 1] ? 1.0 : m_cuts[l][p - m_pieceStart[l]].u;
    }
    [[nodiscard]] double middleOf(std::size_t p) const { return 0.5 * (startOf(p) + endOf(p)); }
    [[nodiscard]] Vec3 middlePoint(std::size_t p) const
    {
        return pointAt(m_lineOf[p], middleOf(p));
    }
    [[nodiscard]] Vec3 placeOf(std::size_t p, std::size_t a, std::size_t b) const;
    [[nodiscard]] double lengthOf(std::size_t p) const
    {
        const std::size_t l = m_lineOf[p];
        return (endOf(p) - startOf(p)) * body(m_slotOf[l]).lengths[localLine(l)];
    }
    [[nodiscard]] int step(std::size_t c) const { return m_even[c] ? 2 : 1; }
    [[nodiscard]] int countOf(std::size_t p) const
    {
        const std::size_t c = m_classOf[p];
        return m_fixed[c].value_or(m_wanted[c]);
    }
    [[nodiscard]] int sumOf(const Pieces& pieces) const
    {
        return std::accumulate(pieces.begin(), pieces.end(), 0,
                               [this](int sum, std::size_t p) { return sum + countOf(p); });
    }
    [[nodiscard]] std::size_t openClasses(const Pieces& pieces) const;

    void addCut(std::size_t line, double u, std::size_t origin);
    bool makeCuts();
    void makePieces();
    void makeClasses();
    void makeGroups();
    void wishBySize();
    void settleNumbers();
    [[nodiscard]] bool cutsLeaveRoom(const Exact& g);
    void settle(const Exact& g);
    void evenOut();
    void grade();
    [[nodiscard]] std::vector<double> nodesOf(std::size_t line);
    [[nodiscard]] std::vector<PlannedItem> items();

    Context& m_context;
    std::span<const std::size_t> m_which;
    std::span<const Contact> m_contacts;
    const Sections& m_sections;
    std::vector<std::size_t> m_lineStart; // by slot; one more
    std::vector<bool> m_raised;           // by slot
    std::vector<std::size_t> m_slotOf;    // by line
    std::vector<Link> m_links;
    std::vector<std::vector<std::size_t>> m_linksOf; // by line
    std::vector<std::vector<Cut>> m_cuts;            // by line, in order
    std::queue<std::pair<std::size_t, Cut>> m_fresh; // cuts still to carry
    bool m_endless = false;
    std::vector<std::size_t> m_pieceStart; // by line; one more
    std::vector<std::size_t> m_lineOf;     // by piece
    // The pieces that are one in space, with the way each is walked; and
    // those that have the same count, also through the grids.
    Classes m_same{0};
    std::vector<std::size_t> m_classOf; // by piece: the class of the count
    std::vector<Exact> m_exacts;
    std::vector<Equal> m_equals;
    // By class of the count.
    std::vector<int> m_wanted;
    std::vector<int> m_least;
    std::vector<bool> m_even;
    std::vector<std::optional<int>> m_fixed; // by the numbers of the user
    std::vector<std::size_t> m_fixedBy;
    std::vector<std::vector<double>> m_places; // by class of m_same; empty: uniform
};

// Where the items a and b disagree on the class of the piece p: on their
// common face when a piece of the class is there, else on p.
Vec3 Divider::placeOf(std::size_t p, std::size_t a, std::size_t b) const
{
    for (const Contact& contact : m_contacts) {
        const SweepContact& c = contact.faces;
        if (c.first != std::min(a, b) || c.second != std::max(a, b)) {
            continue;
        }
        const std::size_t slot = m_context.slot[c.first];
        const geom::SweepShape& shape = body(slot).volume.shape();
        for (const Link& link : contact.links) {
            const std::size_t line = m_lineStart[slot] + link.a;
            for (std::size_t q = m_pieceStart[line]; q < m_pieceStart[line + 1]; ++q) {
                const double u = middleOf(q);
                if (u < link.a0 || u > link.a1 || m_classOf[q] != m_classOf[p]) {
                    continue;
                }
                if (link.a != body(slot).sweepLine()) {
                    return geom::sweepPoint(shape, body(slot).edgePoint(link.a, u),
                                            c.firstFace.kind == FaceId::Kind::End ? 1.0 : 0.0);
                }
                // The sweep is in the links of a wall only.
                return geom::sweepPoint(shape,
                                        body(slot).edgePoint(body(slot).line(c.firstFace), 0.0), u);
            }
        }
    }
    return middlePoint(p);
}

void Divider::addCut(std::size_t line, double u, std::size_t origin)
{
    const double eps = epsOf(line);
    if (u <= eps || u >= 1.0 - eps) {
        return;
    }
    std::vector<Cut>& cuts = m_cuts[line];
    const auto at = std::ranges::lower_bound(cuts, u, std::ranges::less{}, &Cut::u);
    if ((at != cuts.end() && at->u - u <= eps) ||
        (at != cuts.begin() && u - std::prev(at)->u <= eps)) {
        return;
    }
    if (cuts.size() >= kMaxCuts) {
        m_endless = true;
        return;
    }
    const Cut cut{.u = u, .origin = origin};
    cuts.insert(at, cut);
    m_fresh.emplace(line, cut);
}

// Design §5.4, item 1: the vertices of one side of a contact inside a line of
// the other cut it, all along the item, and so on to its other contacts.
bool Divider::makeCuts()
{
    for (std::size_t k = 0; k < m_which.size(); ++k) {
        const std::size_t item = m_which[k];
        const std::size_t sweep = m_lineStart[k] + body(k).sweepLine();
        // A wall of the solid divided along the sweep (ADR 0025).
        for (const auto& loop : body(k).volume.shape().walls) {
            for (const geom::SweepWall& wall : loop) {
                for (const geom::SweepWall::Part& part : wall.parts) {
                    addCut(sweep, part.from, item);
                    addCut(sweep, part.to, item);
                }
            }
        }
        for (const auto& [line, u] : m_context.sidesOfItem(item).cuts) {
            addCut(m_lineStart[k] + line, u, item);
        }
    }
    for (const Link& link : m_links) {
        addCut(link.a, link.a0, itemOf(link.b));
        addCut(link.a, link.a1, itemOf(link.b));
        addCut(link.b, link.b0, itemOf(link.a));
        addCut(link.b, link.b1, itemOf(link.a));
    }
    while (!m_fresh.empty()) {
        const auto [line, cut] = m_fresh.front();
        m_fresh.pop();
        const double eps = epsOf(line);
        for (const std::size_t i : m_linksOf[line]) {
            const Link& link = m_links[i];
            const bool first = link.a == line;
            const double from = first ? link.a0 : link.b0;
            const double to = first ? link.a1 : link.b1;
            if (cut.u < std::min(from, to) - eps || cut.u > std::max(from, to) + eps) {
                continue;
            }
            const std::size_t other = first ? link.b : link.a;
            const double otherFrom = first ? link.b0 : link.a0;
            const double otherTo = first ? link.b1 : link.a1;
            addCut(other, otherFrom + ((cut.u - from) / (to - from) * (otherTo - otherFrom)),
                   cut.origin);
            if (m_endless) {
                m_context.conflict(SweepConflict::Kind::Modes, itemOf(line), itemOf(other),
                                   pointAt(line, cut.u));
                return false;
            }
        }
    }
    return true;
}

void Divider::makePieces()
{
    m_pieceStart.assign(m_cuts.size() + 1, 0);
    for (std::size_t l = 0; l < m_cuts.size(); ++l) {
        m_pieceStart[l + 1] = m_pieceStart[l] + m_cuts[l].size() + 1;
        m_lineOf.insert(m_lineOf.end(), m_cuts[l].size() + 1, l);
    }
    m_same = Classes(m_lineOf.size());
}

// Design §5.4, item 2.
void Divider::makeClasses()
{
    for (const Link& link : m_links) {
        const auto map = [&](double u) {
            return link.b0 + ((u - link.a0) / (link.a1 - link.a0) * (link.b1 - link.b0));
        };
        const bool flip = link.b1 < link.b0;
        const double loose = 8.0 * (epsOf(link.a) + epsOf(link.b)) + 2e-6;
        for (std::size_t p = m_pieceStart[link.a]; p < m_pieceStart[link.a + 1]; ++p) {
            const double middle = middleOf(p);
            if (middle < link.a0 || middle > link.a1) {
                continue;
            }
            const std::vector<Cut>& cuts = m_cuts[link.b];
            const auto next =
                std::ranges::upper_bound(cuts, map(middle), std::ranges::less{}, &Cut::u);
            const std::size_t q =
                m_pieceStart[link.b] + static_cast<std::size_t>(next - cuts.begin());
            const double start = map(flip ? endOf(p) : startOf(p));
            const double end = map(flip ? startOf(p) : endOf(p));
            if (std::abs(start - startOf(q)) > loose || std::abs(end - endOf(q)) > loose) {
                m_context.conflict(SweepConflict::Kind::Modes, itemOf(link.a), itemOf(link.b),
                                   middlePoint(p));
                continue;
            }
            m_same.unite(p, q, flip);
        }
    }
}

// The classes of the counts, with the sides of the grids: opposite ones have
// as many divisions, piece by piece when they are cut at the same places. And
// the divisions that the user gave the sections (021).
void Divider::makeGroups()
{
    Classes counts(m_lineOf.size());
    for (std::size_t p = 0; p < m_lineOf.size(); ++p) {
        counts.unite(p, m_same.find(p).first, false);
    }
    const auto places = [&](const Pieces& pieces) {
        std::vector<double> at;
        double total = 0.0;
        for (const std::size_t p : pieces) {
            total += lengthOf(p);
            at.push_back(total);
        }
        for (double& x : at) {
            x /= total;
        }
        return at;
    };
    for (std::size_t k = 0; k < m_which.size(); ++k) {
        const std::size_t item = m_which[k];
        const SectionPlan& section = m_sections.of[k];
        const std::optional<std::array<int, 2>>& divisions = m_context.meshOf(item).divisions;
        const Sides& own = m_context.sidesOfItem(item);
        const bool grid = section.structured && section.root == item;
        if (own.sides.empty() || (!grid && !divisions)) {
            continue;
        }
        std::vector<Pieces> sides;
        for (const std::vector<SideStretch>& stretches : own.sides) {
            Pieces& side = sides.emplace_back();
            for (const SideStretch& s : stretches) {
                const std::size_t l = m_lineStart[k] + s.line;
                for (std::size_t p = m_pieceStart[l]; p < m_pieceStart[l + 1]; ++p) {
                    if (middleOf(p) > s.from && middleOf(p) < s.to) {
                        side.push_back(p);
                    }
                }
            }
        }
        // With three sides, the two at the apex are opposite (REQ-021-05).
        for (std::size_t s = 0; grid && s + 2 < sides.size(); ++s) {
            Pieces opposite = sides[s + 2];
            std::ranges::reverse(opposite);
            const bool tied =
                std::ranges::equal(places(sides[s]), places(opposite),
                                   [](double x, double y) { return std::abs(x - y) <= 1e-6; });
            if (!tied) {
                m_equals.push_back({.first = sides[s], .second = opposite, .item = item});
                continue;
            }
            for (std::size_t i = 0; i < opposite.size(); ++i) {
                counts.unite(sides[s][i], opposite[i], false);
            }
        }
        for (std::size_t s = 0; divisions && s < sides.size(); ++s) {
            std::vector<double> weights;
            for (const std::size_t p : sides[s]) {
                weights.push_back(lengthOf(p));
            }
            m_exacts.push_back({.pieces = sides[s],
                                .weights = std::move(weights),
                                .n = std::max(1, divisions->at(s % 2)),
                                .owner = item,
                                .item = item});
        }
    }
    for (std::size_t p = 0; p < m_lineOf.size(); ++p) {
        m_classOf.push_back(counts.find(p).first);
    }
}

// Design §5.4, item 3: the largest wish by size. The pieces of a closed line
// need three divisions between them, and those of the border of a free Quad
// section an even number each (REQ-022-08).
void Divider::wishBySize()
{
    const std::size_t pieceCount = m_lineOf.size();
    m_wanted.assign(pieceCount, 1);
    m_least.assign(pieceCount, 1);
    m_even.assign(pieceCount, false);
    m_fixed.assign(pieceCount, std::nullopt);
    m_fixedBy.assign(pieceCount, kNone);
    const auto want = [&](std::size_t p, int n) {
        int& wanted = m_wanted[m_classOf[p]];
        wanted = std::max(wanted, n);
    };
    for (std::size_t k = 0; k < m_which.size(); ++k) {
        const SectionPlan& section = m_sections.of[k];
        const Body& b = body(k);
        const bool freeMesh = !section.wall && !section.structured;
        const std::vector<Wish>& wishes = m_context.wishesOfItem(m_which[k], freeMesh);
        for (std::size_t l = m_lineStart[k]; l < m_lineStart[k + 1]; ++l) {
            const std::size_t pieces = m_pieceStart[l + 1] - m_pieceStart[l];
            for (std::size_t p = m_pieceStart[l]; p < m_pieceStart[l + 1]; ++p) {
                const std::size_t c = m_classOf[p];
                if (b.closedLine(localLine(l)) && pieces < kMinRound) {
                    m_least[c] = std::max(m_least[c], pieces == 1 ? 3 : 2);
                }
                if (localLine(l) != b.sweepLine()) {
                    const Wish& wish = wishes[localLine(l)];
                    want(p, countFor(wishAt(wish, endOf(p)) - wishAt(wish, startOf(p))));
                    m_even[c] = m_even[c] || (freeMesh && section.element == RegionElement::Quad);
                }
            }
        }

        // REQ-026-08: the layers.
        const SweepItem& item = m_context.items[m_which[k]];
        const geom::SweepShape& shape = b.volume.shape();
        const int layers = item.layers.count
                               ? std::max(*item.layers.count, shape.fullTurn() ? kMinRound : 1)
                               : automaticLayers(item, shape);
        // The pieces share them as the grading does.
        const std::vector<double> levels = ownLevels(item, shape, layers);
        Exact exact{
            .pieces = {}, .weights = {}, .n = layers, .owner = m_which[k], .item = m_which[k]};
        const std::size_t sweep = m_lineStart[k] + b.sweepLine();
        for (std::size_t p = m_pieceStart[sweep]; p < m_pieceStart[sweep + 1]; ++p) {
            const double share = indexAt(levels, endOf(p)) - indexAt(levels, startOf(p));
            const double part = endOf(p) - startOf(p);
            if (item.layers.count) {
                exact.pieces.push_back(p);
                exact.weights.push_back(share);
            } else if (graded(item, shape)) {
                want(p, countFor(share));
            } else {
                want(p, countFor(part * shape.height() / item.size));
                if (shape.kind == geom::SweepKind::Revolution) {
                    want(p, countFor(part * shape.angle / kLayerAngle));
                }
            }
        }
        if (item.layers.count) {
            m_exacts.push_back(std::move(exact));
        }
    }
    for (std::size_t c = 0; c < pieceCount; ++c) {
        m_least[c] += m_least[c] % step(c);
        m_wanted[c] = std::max(m_wanted[c], m_least[c]);
        m_wanted[c] += m_wanted[c] % step(c);
    }
}

std::size_t Divider::openClasses(const Pieces& pieces) const
{
    std::size_t first = kNone;
    std::size_t open = 0; // 0, 1 or more: no matter how many
    for (const std::size_t p : pieces) {
        const std::size_t c = m_classOf[p];
        if (!m_fixed[c] && c != first) {
            first = c;
            ++open;
        }
    }
    return open;
}

// The numbers of the user beat the sizes. One with a single open class goes
// first, so that the others are shared out around it.
void Divider::settleNumbers()
{
    bool more = true;
    while (more) {
        more = false;
        for (Exact& g : m_exacts) {
            if (!g.done && openClasses(g.pieces) <= 1) {
                g.done = true;
                more = true;
                if (cutsLeaveRoom(g)) {
                    settle(g);
                }
            }
        }
        for (Equal& e : m_equals) {
            const bool first = openClasses(e.first) == 0;
            const bool second = openClasses(e.second) == 0;
            if (e.done || first == second) {
                e.done = e.done || first;
                continue;
            }
            // One side has its number: the other takes it.
            e.done = true;
            more = true;
            const Pieces& from = first ? e.first : e.second;
            Exact exact{.pieces = first ? e.second : e.first,
                        .weights = {},
                        .n = sumOf(from),
                        .owner = m_fixedBy[m_classOf[from.front()]],
                        .item = e.item,
                        .strict = true};
            for (const std::size_t p : exact.pieces) {
                exact.weights.push_back(lengthOf(p));
            }
            settle(exact);
        }
        if (more) {
            continue;
        }
        const auto next = std::ranges::find_if(m_exacts, [](const Exact& g) { return !g.done; });
        if (next != m_exacts.end()) {
            next->done = true;
            more = true;
            if (cutsLeaveRoom(*next)) {
                settle(*next);
            }
        }
    }
}

// False, with the conflict, when the cuts of a neighbour make more pieces
// than the number has divisions. (The cuts of the item itself, the faces of
// its solid, just raise the number.)
bool Divider::cutsLeaveRoom(const Exact& g)
{
    if (static_cast<int>(g.pieces.size()) <= g.n) {
        return true;
    }
    for (const std::size_t p : g.pieces) {
        const std::size_t l = m_lineOf[p];
        if (p == m_pieceStart[l]) {
            continue;
        }
        const std::size_t origin = m_cuts[l][p - m_pieceStart[l] - 1].origin;
        if (origin != g.item) {
            m_context.conflict(SweepConflict::Kind::Divisions, g.owner, origin,
                               pointAt(l, startOf(p)));
            return false;
        }
    }
    return true;
}

// Shares g.n among its open classes, by weight. A class that has to be even
// or has a least number may not allow g.n: then it is the next total
// possible, also for LayerOptions::count, and the item is marked `raised`.
void Divider::settle(const Exact& g)
{
    struct Member
    {
        std::size_t c = 0;
        int times = 0;
        double weight = 0.0;
        std::size_t piece = 0;
    };
    std::vector<Member> members;
    for (std::size_t i = 0; i < g.pieces.size(); ++i) {
        const std::size_t c = m_classOf[g.pieces[i]];
        const auto known = std::ranges::find(members, c, &Member::c);
        if (known == members.end()) {
            members.push_back({.c = c, .times = 1, .weight = g.weights[i], .piece = g.pieces[i]});
        } else {
            ++known->times;
            known->weight = std::max(known->weight, g.weights[i]);
        }
    }
    int least = 0;
    int unit = 0;
    int sum = 0;       // of the fixed ones
    int leastOpen = 0; // of the others
    std::vector<Member> open;
    for (const Member& m : members) {
        least += m.times * m_least[m.c];
        unit = std::gcd(unit, m.times * step(m.c));
        if (const auto& fixed = m_fixed[m.c]) {
            sum += m.times * *fixed;
        } else {
            leastOpen += m.times * m_least[m.c];
            open.push_back(m);
        }
    }
    int target = g.n;
    if (!g.strict) {
        target = least + ((std::max(g.n - least, 0) + unit - 1) / unit * unit);
    }
    const auto refuse = [&] {
        std::size_t other = g.owner;
        std::size_t at = g.pieces.front();
        for (const Member& m : members) {
            const std::size_t by = m_fixedBy[m.c];
            if (by != kNone && other == g.owner) {
                other = by;
                at = m.piece;
            }
        }
        other = other == g.owner ? g.item : other;
        m_context.conflict(SweepConflict::Kind::Divisions, g.owner, other,
                           placeOf(at, g.owner, other));
    };
    int left = target - sum - leastOpen;
    if (open.empty() ? (sum != g.n && sum != target) : left < 0) {
        refuse();
        return;
    }
    for (const Member& m : open) {
        m_fixed[m.c] = m_least[m.c];
        m_fixedBy[m.c] = g.owner;
    }
    const auto give = [&](const Member& m, int steps) {
        m_fixed[m.c] = m_fixed[m.c].value_or(0) + (steps * step(m.c));
        left -= steps * m.times * step(m.c);
    };
    if (open.size() == 1 && left > 0) { // the common case, at once
        give(open.front(), left / (open.front().times * step(open.front().c)));
    }
    while (!open.empty() && left > 0) {
        const Member* next = nullptr; // the one with the longest divisions
        const Member* smallest = &open.front();
        const auto share = [&](const Member& m) { return m.weight / m_fixed[m.c].value_or(1); };
        for (const Member& m : open) {
            const int by = m.times * step(m.c);
            if (by < smallest->times * step(smallest->c)) {
                smallest = &m;
            }
            if (by <= left && (next == nullptr || share(m) > share(*next))) {
                next = &m;
            }
        }
        give(next == nullptr ? *smallest : *next, 1);
    }
    for (const Member& m : open) {
        sum += m.times * m_fixed[m.c].value_or(0);
    }
    if (g.strict && sum != g.n) {
        refuse();
    } else if (sum != g.n) {
        m_raised[m_context.slot[g.owner]] = true;
    }
}

// Opposite sides of a grid cut at different places: the lower total goes up
// by its last piece that can.
void Divider::evenOut()
{
    constexpr int kRounds = 1000;
    bool changed = true;
    for (int round = 0; changed; ++round) {
        changed = false;
        for (const Equal& e : m_equals) {
            const int difference = sumOf(e.first) - sumOf(e.second);
            if (difference == 0) {
                continue;
            }
            const Pieces& low = difference < 0 ? e.first : e.second;
            const Pieces& high = difference < 0 ? e.second : e.first;
            const auto gain = [&](std::size_t c) {
                const auto in = [&](std::size_t p) { return m_classOf[p] == c; };
                return static_cast<int>(std::ranges::count_if(low, in) -
                                        std::ranges::count_if(high, in));
            };
            std::size_t chosen = kNone;
            for (const std::size_t p : low) {
                const std::size_t c = m_classOf[p];
                if (!m_fixed[c] && gain(c) > 0) {
                    chosen = c;
                }
            }
            if (chosen == kNone || round >= kRounds) {
                std::size_t other = e.item;
                std::size_t at = low.front();
                for (const Pieces* side : {&low, &high}) {
                    for (const std::size_t p : *side) {
                        const std::size_t by = m_fixedBy[m_classOf[p]];
                        if (by != kNone && other == e.item) {
                            other = by;
                            at = p;
                        }
                    }
                }
                m_context.conflict(SweepConflict::Kind::Divisions, e.item, other,
                                   placeOf(at, e.item, other));
                continue;
            }
            const int by = gain(chosen) * step(chosen);
            m_wanted[chosen] += (std::abs(difference) + by - 1) / by * step(chosen);
            changed = true;
        }
    }
}

// Design §5.4, item 4: a graded piece of the sweep gives its places to its
// class; the first item with a grading wins.
void Divider::grade()
{
    m_places.resize(m_lineOf.size());
    for (std::size_t k = 0; k < m_which.size(); ++k) {
        const SweepItem& item = m_context.items[m_which[k]];
        const geom::SweepShape& shape = body(k).volume.shape();
        if (!graded(item, shape)) {
            continue;
        }
        const std::size_t sweep = m_lineStart[k] + body(k).sweepLine();
        int total = 0;
        for (std::size_t p = m_pieceStart[sweep]; p < m_pieceStart[sweep + 1]; ++p) {
            total += countOf(p);
        }
        const std::vector<double> levels = ownLevels(item, shape, total);
        for (std::size_t p = m_pieceStart[sweep]; p < m_pieceStart[sweep + 1]; ++p) {
            const auto [root, flip] = m_same.find(p);
            if (!m_places[root].empty()) {
                continue;
            }
            const int n = countOf(p);
            const double u0 = startOf(p);
            const double u1 = endOf(p);
            const double i0 = indexAt(levels, u0);
            const double i1 = indexAt(levels, u1);
            std::vector<double> places{0.0};
            for (int i = 1; i < n; ++i) {
                places.push_back((fractionAt(levels, i0 + ((i1 - i0) * i / n)) - u0) / (u1 - u0));
            }
            places.push_back(1.0);
            std::vector<double> back(places.rbegin(), places.rend());
            for (double& f : back) {
                f = 1.0 - f;
            }
            const bool symmetric = std::ranges::equal(
                places, back, [](double x, double y) { return std::abs(x - y) <= 1e-12; });
            // Tied to itself the other way round, only a symmetric one fits.
            if (!m_same.mirrored(root) || symmetric) {
                m_places[root] = flip ? std::move(back) : std::move(places);
            }
        }
    }
}

std::vector<double> Divider::nodesOf(std::size_t line)
{
    std::vector<double> nodes{0.0};
    for (std::size_t p = m_pieceStart[line]; p < m_pieceStart[line + 1]; ++p) {
        const auto [root, flip] = m_same.find(p);
        const std::vector<double>& places = m_places[root];
        const int n = countOf(p);
        const double u0 = startOf(p);
        const double u1 = endOf(p);
        for (int i = 1; i < n; ++i) {
            double at = static_cast<double>(i) / n;
            if (!places.empty()) {
                at = flip ? 1.0 - places[static_cast<std::size_t>(n - i)]
                          : places[static_cast<std::size_t>(i)];
            }
            nodes.push_back(u0 + (at * (u1 - u0)));
        }
        nodes.push_back(u1);
    }
    return nodes;
}

std::vector<PlannedItem> Divider::items()
{
    std::vector<PlannedItem> out(m_which.size());
    for (std::size_t k = 0; k < m_which.size(); ++k) {
        const Body& b = body(k);
        const SectionPlan& section = m_sections.of[k];
        PlannedItem& item = out[k];
        item.edges.resize(b.loopStart.size());
        for (std::size_t l = 0; l < b.edges.size(); ++l) {
            item.edges[static_cast<std::size_t>(b.edges[l].first)].push_back(
                nodesOf(m_lineStart[k] + l));
        }
        item.levels = nodesOf(m_lineStart[k] + b.sweepLine());
        item.section = section.from;
        item.source = section.source;
        item.sourceFace = section.sourceFace;
        item.ownEnd = section.ownEnd;
        item.element = section.element;
        item.sectionClass = section.sectionClass;
    }
    return out;
}

// ---- The plan --------------------------------------------------------------

class Planner
{
public:
    Planner(std::span<const SweepItem> items, const SweepOptions& options, std::stop_token stop)
        : m_items(items)
        , m_options(options)
        , m_stop(std::move(stop))
        , m_mode(items.size(), 0)
    {
        m_context.items = items;
        m_context.sides.resize(items.size());
        m_context.wishes.resize(items.size());
    }

    tl::expected<SweepPlan, SweepError> run();

private:
    [[nodiscard]] bool stopped() const { return m_stop.stop_requested(); }

    void makeBodies();
    void findFaces();
    void findPairs();
    bool possible(FacePair& pair, std::size_t modeA, std::size_t modeB);
    void chooseModes();
    void makeContacts();
    void findWishes(const Sections& sections);
    void markPropagated(std::vector<PlannedItem>& items, const Sections& sections);

    std::span<const SweepItem> m_items;
    SweepOptions m_options;
    std::stop_token m_stop;
    std::vector<std::vector<Body>> m_bodies; // by item, by mode
    std::vector<std::size_t> m_mode;
    std::vector<ItemFace> m_faces;
    std::vector<FacePair> m_pairs;
    std::vector<Contact> m_contacts;
    Context m_context;
};

void Planner::makeBodies()
{
    m_bodies.resize(m_items.size());
    for (std::size_t i = 0; i < m_items.size() && !stopped(); ++i) {
        if (m_items[i].modes.empty() || !(m_items[i].size > 0.0)) {
            throw std::invalid_argument("planSweeps: an item without a mode or a size");
        }
        for (const geom::SweepShape& shape : m_items[i].modes) {
            m_bodies[i].emplace_back(shape, m_options.tolerance);
        }
    }
}

// The faces of every mode of every item; one that is the same point set in
// two modes is one. An item away from the others needs none.
void Planner::findFaces()
{
    if (m_items.empty() || stopped()) {
        return;
    }
    std::vector<geom::Box> boxes;
    boxes.reserve(m_items.size());
    for (const std::vector<Body>& modes : m_bodies) {
        geom::Box box = modes.front().volume.box();
        for (const Body& mode : modes) {
            box.min = box.min.cwiseMin(mode.volume.box().min);
            box.max = box.max.cwiseMax(mode.volume.box().max);
        }
        boxes.push_back(box);
    }
    std::vector<bool> near(m_items.size(), false);
    for (const auto& [i, j] : geom::BoxTree(boxes).pairs(m_options.threads)) {
        near[static_cast<std::size_t>(i)] = true;
        near[static_cast<std::size_t>(j)] = true;
    }
    for (std::size_t i = 0; i < m_items.size() && !stopped(); ++i) {
        if (!near[i]) {
            continue;
        }
        const std::vector<Body>& modes = m_bodies[i];
        const std::size_t first = m_faces.size();
        for (std::size_t m = 0; m < modes.size(); ++m) {
            const std::size_t known = m_faces.size();
            for (const FaceId& face : modes[m].volume.faces()) {
                ItemFace made{.item = i,
                              .mode = m,
                              .face = face,
                              .box = modes[m].volume.faceBox(face),
                              .inner = modes[m].volume.samples(face).points.back(),
                              .inMode = {}};
                bool found = false;
                for (std::size_t k = first; k < known && !found; ++k) {
                    ItemFace& other = m_faces[k];
                    found = !other.inMode[m] && inside(other.box, made.inner) &&
                            inside(made.box, other.inner) &&
                            sameFace(modes[other.mode].volume, other.face, modes[m].volume, face);
                    if (found) {
                        other.inMode[m] = face;
                    }
                }
                if (!found) {
                    made.inMode.resize(modes.size());
                    made.inMode[m] = face;
                    m_faces.push_back(std::move(made));
                }
            }
        }
    }
}

void Planner::findPairs()
{
    std::vector<geom::Box> boxes;
    boxes.reserve(m_faces.size());
    for (const ItemFace& face : m_faces) {
        boxes.push_back(face.box);
    }
    if (boxes.empty() || stopped()) {
        return;
    }
    std::size_t looked = 0;
    for (const auto& [i, j] : geom::BoxTree(boxes).pairs(m_options.threads)) {
        if (++looked % 256 == 0 && stopped()) {
            return;
        }
        const ItemFace& a = m_faces[static_cast<std::size_t>(i)];
        const ItemFace& b = m_faces[static_cast<std::size_t>(j)];
        if (a.item != b.item && inside(a.box, b.inner) && inside(b.box, a.inner) &&
            sameFace(m_bodies[a.item][a.mode].volume, a.face, m_bodies[b.item][b.mode].volume,
                     b.face)) {
            m_pairs.push_back(
                {.a = static_cast<std::size_t>(i), .b = static_cast<std::size_t>(j), .known = {}});
        }
    }
}

// The common face can have one mesh with those modes. One that a mode does
// not have as a whole face would be a contact in part: impossible too.
bool Planner::possible(FacePair& pair, std::size_t modeA, std::size_t modeB)
{
    for (const FacePair::InModes& known : pair.known) {
        if (known.modeA == modeA && known.modeB == modeB) {
            return known.links.has_value();
        }
    }
    const ItemFace& a = m_faces[pair.a];
    const ItemFace& b = m_faces[pair.b];
    const std::optional<FaceId>& faceA = a.inMode[modeA];
    const std::optional<FaceId>& faceB = b.inMode[modeB];
    Links links;
    if (faceA && faceB) {
        links = linksOf(m_bodies[a.item][modeA], *faceA, m_bodies[b.item][modeB], *faceB);
    }
    const bool has = links.has_value();
    pair.known.push_back({.modeA = modeA, .modeB = modeB, .links = std::move(links)});
    return has;
}

// REQ-026-03 (design §5.3): coordinate descent. Each change lowers the
// impossible contacts of all, or keeps them and lowers a mode: it ends.
void Planner::chooseModes()
{
    std::vector<std::vector<std::size_t>> pairsOf(m_items.size());
    for (std::size_t p = 0; p < m_pairs.size(); ++p) {
        pairsOf[m_faces[m_pairs[p].a].item].push_back(p);
        pairsOf[m_faces[m_pairs[p].b].item].push_back(p);
    }
    bool changed = true;
    while (changed && !stopped()) {
        changed = false;
        for (std::size_t i = 0; i < m_items.size() && !stopped(); ++i) {
            if (m_bodies[i].size() < 2 || pairsOf[i].empty()) {
                continue;
            }
            std::size_t best = 0;
            std::size_t least = kNone;
            for (std::size_t m = 0; m < m_bodies[i].size() && least > 0; ++m) {
                std::size_t cost = 0;
                for (const std::size_t p : pairsOf[i]) {
                    FacePair& pair = m_pairs[p];
                    const std::size_t a = m_faces[pair.a].item;
                    const std::size_t b = m_faces[pair.b].item;
                    cost += possible(pair, a == i ? m : m_mode[a], b == i ? m : m_mode[b]) ? 0 : 1;
                }
                if (cost < least) {
                    least = cost;
                    best = m;
                }
            }
            changed = changed || best != m_mode[i];
            m_mode[i] = best;
        }
    }
}

void Planner::makeContacts()
{
    std::size_t looked = 0;
    for (FacePair& pair : m_pairs) {
        if (++looked % 256 == 0 && stopped()) {
            return;
        }
        const ItemFace& a = m_faces[pair.a];
        const ItemFace& b = m_faces[pair.b];
        const std::size_t modeA = m_mode[a.item];
        const std::size_t modeB = m_mode[b.item];
        if (!possible(pair, modeA, modeB)) {
            m_context.conflict(SweepConflict::Kind::Modes, a.item, b.item, a.inner);
            continue;
        }
        for (FacePair::InModes& known : pair.known) {
            if (known.modeA == modeA && known.modeB == modeB) {
                m_contacts.push_back(
                    {.faces = {.first = a.item,
                               .firstFace = a.inMode[modeA].value_or(FaceId{}),
                               .second = b.item,
                               .secondFace = b.inMode[modeB].value_or(FaceId{})},
                     .links = std::move(known.links).value_or(std::vector<Link>{})});
            }
        }
    }
}

// The wishes of the edges take the most time (the size fields of 022): found
// ahead, on all the threads. Each item writes only its own.
void Planner::findWishes(const Sections& sections)
{
    std::atomic<std::size_t> next{0};
    const auto run = [&] {
        for (std::size_t i = next++; i < m_items.size() && !stopped(); i = next++) {
            const SectionPlan& section = sections.of[i];
            m_context.wishesOfItem(i, !section.wall && !section.structured);
        }
    };
    const auto wanted = static_cast<std::size_t>(
        m_options.threads > 0 ? m_options.threads
                              : std::max(1U, std::thread::hardware_concurrency()));
    std::vector<std::jthread> workers;
    for (std::size_t t = 1; t < std::min(wanted, m_items.size()); ++t) {
        workers.emplace_back(run);
    }
    run();
}

// SweepSummary::propagated: an item with a neighbour does not get what it
// would alone.
void Planner::markPropagated(std::vector<PlannedItem>& items, const Sections& sections)
{
    std::vector<bool> touched(m_items.size(), false);
    for (const Contact& c : m_contacts) {
        touched[c.faces.first] = true;
        touched[c.faces.second] = true;
    }
    const auto near = [](double x, double y) { return std::abs(x - y) <= 1e-6; };
    for (std::size_t i = 0; i < items.size() && !stopped(); ++i) {
        PlannedItem& item = items[i];
        if (!touched[i] || item.propagated) {
            continue;
        }
        const std::array<std::size_t, 1> one{i};
        m_context.slot[i] = 0;
        const Sections alone = sectionsOf(m_context, one, {});
        const Solution own = Divider(m_context, one, {}, alone).solve();
        m_context.slot[i] = i;
        const SectionPlan& section = sections.of[i];
        const SectionPlan& ownSection = alone.of.front();
        const bool same =
            !own.items.empty() && !section.wall && section.element == ownSection.element &&
            section.structured == ownSection.structured &&
            m_items[section.root].size == m_items[i].size &&
            std::ranges::equal(own.items.front().levels, item.levels, near) &&
            std::ranges::equal(
                own.items.front().edges, item.edges, [](const auto& x, const auto& y) {
                    return std::ranges::equal(
                        x, y, [](const auto& p, const auto& q) { return p.size() == q.size(); });
                });
        item.propagated = !same;
    }
}

tl::expected<SweepPlan, SweepError> Planner::run()
{
    const auto failed = [this] {
        const bool cancelled = stopped();
        return tl::unexpected(SweepError{.cancelled = cancelled,
                                         .conflicts = cancelled ? std::vector<SweepConflict>{}
                                                                : std::move(m_context.conflicts)});
    };
    makeBodies();
    if (stopped()) {
        return failed();
    }
    findFaces();
    findPairs();
    chooseModes();
    makeContacts();
    if (stopped() || !m_context.conflicts.empty()) {
        return failed();
    }
    m_context.slot.resize(m_items.size());
    std::iota(m_context.slot.begin(), m_context.slot.end(), std::size_t{0});
    const std::vector<std::size_t> all = m_context.slot;
    for (std::size_t i = 0; i < m_items.size(); ++i) {
        m_context.bodies.push_back(&m_bodies[i][m_mode[i]]);
    }
    const Sections sections = sectionsOf(m_context, all, m_contacts);
    checkSections(m_context, sections, m_contacts);
    if (stopped() || !m_context.conflicts.empty()) {
        return failed();
    }
    findWishes(sections);
    if (stopped()) {
        return failed();
    }
    Solution solution = Divider(m_context, all, m_contacts, sections).solve();
    if (stopped() || !m_context.conflicts.empty()) {
        return failed();
    }
    SweepPlan plan;
    plan.items = std::move(solution.items);
    for (std::size_t i = 0; i < m_items.size(); ++i) {
        plan.items[i].mode = m_mode[i];
        plan.items[i].propagated = solution.raised[i];
        plan.volumes.push_back(m_context.bodies[i]->volume);
    }
    markPropagated(plan.items, sections);
    if (stopped()) {
        return failed();
    }
    plan.order = sections.order;
    plan.contacts.reserve(m_contacts.size());
    for (const Contact& c : m_contacts) {
        plan.contacts.push_back(c.faces);
    }
    return plan;
}

} // namespace

tl::expected<SweepPlan, SweepError> planSweeps(std::span<const SweepItem> items,
                                               const SweepOptions& options,
                                               const std::stop_token& stop)
{
    return Planner(items, options, stop).run();
}

} // namespace fem::mesher::detail
