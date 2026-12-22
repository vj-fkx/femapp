#include "detail/surface_edges.hpp"

#include "detail/node_merge.hpp"

#include <fem/geom/box_tree.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <numbers>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace fem::mesher::detail {

namespace {

using geom::Vec3;

constexpr double kInfinity = std::numeric_limits<double>::infinity();

std::size_t ix(std::int64_t i)
{
    return static_cast<std::size_t>(i);
}

geom::Box pointBox(const Vec3& p)
{
    return {.min = p, .max = p};
}

geom::Box joined(const geom::Box& a, const geom::Box& b)
{
    return {.min = a.min.cwiseMin(b.min), .max = a.max.cwiseMax(b.max)};
}

// The closest point to p on the segment a-b, as a fraction along it.
double fractionOnSegment(const Vec3& p, const Vec3& a, const Vec3& b)
{
    const Vec3 ab = b - a;
    const double squared = ab.squaredNorm();
    if (squared <= 0.0) {
        return 0.0;
    }
    return std::clamp((p - a).dot(ab) / squared, 0.0, 1.0);
}

// R * pi / 8 at b from the circle through a, b, c; infinity on a straight
// stretch.
double curvatureLimit(const Vec3& a, const Vec3& b, const Vec3& c)
{
    const Vec3 u = a - b;
    const Vec3 v = c - b;
    const double cross = u.cross(v).norm();
    const double product = u.norm() * v.norm() * (u - v).norm();
    if (!(cross > 1e-12 * product) || product <= 0.0) {
        return kInfinity;
    }
    const double radius = product / (2.0 * cross);
    return radius * std::numbers::pi / 8.0;
}

// Union-find with the direction of each member relative to its root: the
// smallest index is the root.
class ParityFind
{
public:
    explicit ParityFind(std::size_t count)
        : m_parent(count)
        , m_parity(count, 0)
    {
        for (std::size_t i = 0; i < count; ++i) {
            m_parent[i] = static_cast<std::int32_t>(i);
        }
    }

    // The root and the parity of i relative to it.
    std::pair<std::int32_t, std::uint8_t> find(std::int32_t i)
    {
        m_path.clear();
        std::int32_t r = i;
        while (m_parent[ix(r)] != r) {
            m_path.push_back(r);
            r = m_parent[ix(r)];
        }
        // From the top of the path down, the parity to the root.
        for (std::size_t k = m_path.size(); k-- > 0;) {
            const std::int32_t n = m_path[k];
            const std::int32_t p = m_parent[ix(n)];
            if (p != r) {
                m_parity[ix(n)] ^= m_parity[ix(p)];
            }
            m_parent[ix(n)] = r;
        }
        return {r, m_parity[ix(i)]};
    }

    // a and b on the same stretch; `reversed`: in opposite directions.
    void join(std::int32_t a, std::int32_t b, bool reversed)
    {
        const auto [ra, pa] = find(a);
        const auto [rb, pb] = find(b);
        if (ra == rb) {
            return;
        }
        const auto rel = static_cast<std::uint8_t>(pa ^ pb ^ (reversed ? 1U : 0U));
        if (ra < rb) {
            m_parent[ix(rb)] = ra;
            m_parity[ix(rb)] = rel;
        } else {
            m_parent[ix(ra)] = rb;
            m_parity[ix(ra)] = rel;
        }
    }

private:
    std::vector<std::int32_t> m_parent;
    std::vector<std::uint8_t> m_parity;
    std::vector<std::int32_t> m_path;
};

// An edge of one of the shells.
struct GlobalEdge
{
    std::size_t item = 0;
    int edge = -1;
    const geom::TopoEdge* topo = nullptr;
    bool usable = false; // a curve, not degenerate
    CurveSamples samples;
    double lo = 0.0;
    double hi = 1.0;
};

// A stretch of an edge between two cuts.
struct Piece
{
    std::size_t edge = 0; // into the global edges
    double t0 = 0.0;
    double t1 = 1.0;
    Vec3 p0 = Vec3::Zero();
    Vec3 p1 = Vec3::Zero();
    geom::Box box{};
    std::int32_t a = -1; // the vertex nodes (global)
    std::int32_t b = -1;
    bool dead = false; // shorter than the tolerance
};

// A node of a divided stretch, along the canonical piece.
struct Division
{
    std::vector<std::int32_t> nodes;
    std::vector<Vec3> points;
    std::vector<double> t; // on the canonical piece's edge
    bool fixedInside = false;
};

std::uint64_t segmentKey(std::int32_t a, std::int32_t b)
{
    const auto lo = static_cast<std::uint64_t>(static_cast<std::uint32_t>(std::min(a, b)));
    const auto hi = static_cast<std::uint64_t>(static_cast<std::uint32_t>(std::max(a, b)));
    return (lo << 32U) | hi;
}

class Registry
{
public:
    explicit Registry(const EdgeRegistryInput& input)
        : m_in(input)
        , m_tol(input.tolerance > 0.0 ? input.tolerance : 1e-9)
        , m_fixedCount(static_cast<std::int32_t>(input.fixedNodes.size()))
    {}

    std::optional<EdgeDivision> run()
    {
        collectEdges();
        if (stopped()) {
            return std::nullopt;
        }
        cutEdges();
        if (stopped()) {
            return std::nullopt;
        }
        mergeVertices();
        matchPieces();
        if (stopped()) {
            return std::nullopt;
        }
        if (!divide()) {
            return std::nullopt;
        }
        return output();
    }

private:
    [[nodiscard]] bool stopped() const { return m_in.stop.stop_requested(); }

    void collectEdges()
    {
        for (std::size_t i = 0; i < m_in.items.size(); ++i) {
            const geom::ShellTopology* shell = m_in.items[i].shell;
            m_firstEdge.push_back(m_edges.size());
            if (shell == nullptr) {
                continue;
            }
            for (std::size_t e = 0; e < shell->edges.size(); ++e) {
                const geom::TopoEdge& topo = shell->edges[e];
                GlobalEdge g;
                g.item = i;
                g.edge = static_cast<int>(e);
                g.topo = &topo;
                g.lo = std::min(topo.first, topo.last);
                g.hi = std::max(topo.first, topo.last);
                g.usable = !topo.degenerate && topo.curve != nullptr && g.hi > g.lo;
                if (g.usable) {
                    g.samples = sampleCurve(*topo.curve, g.lo, g.hi);
                    double chord = 0.0;
                    for (std::size_t k = 1; k < g.samples.points.size(); ++k) {
                        chord += (g.samples.points[k] - g.samples.points[k - 1]).norm();
                    }
                    g.usable = chord > m_tol;
                }
                m_edges.push_back(std::move(g));
            }
        }
        m_firstEdge.push_back(m_edges.size());
    }

    // 1. An end of one edge on the inside of another cuts the other there.
    void cutEdges()
    {
        std::vector<std::vector<double>> cuts(m_edges.size());
        std::vector<geom::Box> boxes;
        std::vector<std::size_t> of;
        for (std::size_t e = 0; e < m_edges.size(); ++e) {
            if (m_edges[e].usable) {
                boxes.push_back(geom::grown(m_edges[e].samples.box, m_tol));
                of.push_back(e);
            }
        }
        const auto tryCut = [&](std::size_t target, const Vec3& p) {
            const GlobalEdge& g = m_edges[target];
            if ((p - g.samples.points.front()).norm() <= m_tol ||
                (p - g.samples.points.back()).norm() <= m_tol) {
                return;
            }
            const geom::CurveProjection near = nearestOn(g.samples, p);
            if (near.distance <= m_tol && near.t > g.lo && near.t < g.hi) {
                cuts[target].push_back(near.t);
            }
        };
        if (!boxes.empty()) {
            const geom::BoxTree tree(boxes);
            for (const auto& [i, j] : tree.pairs(1)) {
                const std::size_t a = of[ix(i)];
                const std::size_t b = of[ix(j)];
                tryCut(a, m_edges[b].samples.points.front());
                tryCut(a, m_edges[b].samples.points.back());
                tryCut(b, m_edges[a].samples.points.front());
                tryCut(b, m_edges[a].samples.points.back());
            }
        }
        m_piecesOf.resize(m_edges.size());
        for (std::size_t e = 0; e < m_edges.size(); ++e) {
            const GlobalEdge& g = m_edges[e];
            if (!g.usable) {
                continue;
            }
            std::vector<double>& c = cuts[e];
            std::ranges::sort(c);
            std::vector<double> kept{g.lo};
            std::vector<Vec3> keptPoints{g.samples.points.front()};
            const Vec3 end = g.samples.points.back();
            for (const double t : c) {
                const Vec3 p = g.topo->curve->point(t);
                if ((p - keptPoints.back()).norm() > m_tol && (p - end).norm() > m_tol) {
                    kept.push_back(t);
                    keptPoints.push_back(p);
                }
            }
            kept.push_back(g.hi);
            keptPoints.push_back(end);
            for (std::size_t k = 0; k + 1 < kept.size(); ++k) {
                Piece piece;
                piece.edge = e;
                piece.t0 = kept[k];
                piece.t1 = kept[k + 1];
                piece.p0 = keptPoints[k];
                piece.p1 = keptPoints[k + 1];
                geom::Box box = joined(pointBox(piece.p0), pointBox(piece.p1));
                double chord = 0.0;
                for (std::size_t s = 0; s < g.samples.t.size(); ++s) {
                    if (g.samples.t[s] > piece.t0 && g.samples.t[s] < piece.t1) {
                        box = joined(box, pointBox(g.samples.points[s]));
                    }
                    if (s > 0) {
                        chord =
                            std::max(chord, (g.samples.points[s] - g.samples.points[s - 1]).norm());
                    }
                }
                piece.box = geom::grown(box, m_tol + (0.25 * chord));
                m_piecesOf[e].push_back(m_pieces.size());
                m_pieces.push_back(piece);
            }
        }
    }

    // The ends of the pieces, the poles and the fixed nodes near them as
    // global nodes; the fixed ones win.
    void mergeVertices()
    {
        std::vector<std::int32_t> candidates(m_in.fixedCandidates.begin(),
                                             m_in.fixedCandidates.end());
        if (candidates.empty()) {
            for (std::int32_t n = 0; n < m_fixedCount; ++n) {
                candidates.push_back(n);
            }
        }
        std::ranges::sort(candidates);
        candidates.erase(std::ranges::unique(candidates).begin(), candidates.end());
        std::erase_if(candidates, [&](std::int32_t n) { return n < 0 || n >= m_fixedCount; });
        m_candidates = std::move(candidates);

        std::vector<Vec3> positions;
        positions.reserve(m_candidates.size() + (2 * m_pieces.size()) + m_edges.size());
        for (const std::int32_t n : m_candidates) {
            positions.push_back(m_in.fixedNodes[ix(n)]);
        }
        const std::size_t firstEnd = positions.size();
        for (const Piece& p : m_pieces) {
            positions.push_back(p.p0);
            positions.push_back(p.p1);
        }
        const std::size_t firstPole = positions.size();
        std::vector<std::size_t> poleEdges;
        for (std::size_t e = 0; e < m_edges.size(); ++e) {
            if (!m_edges[e].usable) {
                poleEdges.push_back(e);
                positions.push_back(poleOf(m_edges[e]));
            }
        }
        Merge merge(positions.size());
        mergeClose(positions.size(), [&](std::size_t i) { return positions[i]; }, m_tol, merge);
        std::vector<std::int32_t> idOf(positions.size(), -1);
        const auto idAt = [&](std::size_t k) {
            const auto r = ix(merge.root(static_cast<std::int32_t>(k)));
            if (r < m_candidates.size()) {
                return m_candidates[r];
            }
            if (idOf[r] < 0) {
                idOf[r] = m_fixedCount + static_cast<std::int32_t>(m_newNodes.size());
                m_newNodes.push_back(positions[r]);
            }
            return idOf[r];
        };
        for (std::size_t k = 0; k < m_pieces.size(); ++k) {
            Piece& p = m_pieces[k];
            p.a = idAt(firstEnd + (2 * k));
            p.b = idAt(firstEnd + (2 * k) + 1);
            if (p.a == p.b) {
                // Closed (a whole closed edge) or shorter than the tolerance.
                const GlobalEdge& g = m_edges[p.edge];
                const Vec3 mid = g.topo->curve->point(0.5 * (p.t0 + p.t1));
                p.dead = (mid - p.p0).norm() <= 2.0 * m_tol;
            }
        }
        m_poleNode.assign(m_edges.size(), -1);
        for (std::size_t k = 0; k < poleEdges.size(); ++k) {
            m_poleNode[poleEdges[k]] = idAt(firstPole + k);
        }
    }

    static Vec3 poleOf(const GlobalEdge& g)
    {
        if (!g.topo->degenerate && g.topo->curve != nullptr) {
            return g.topo->curve->point(g.lo);
        }
        return g.topo->point;
    }

    // Whether piece b runs over piece a, and in which direction.
    std::optional<bool> sameStretch(const Piece& a, const Piece& b)
    {
        const bool forward = a.a == b.a && a.b == b.b;
        const bool backward = a.a == b.b && a.b == b.a;
        if (!forward && !backward) {
            return std::nullopt;
        }
        const GlobalEdge& ea = m_edges[a.edge];
        const GlobalEdge& eb = m_edges[b.edge];
        std::array<double, 3> quarters{};
        for (std::size_t k = 0; k < quarters.size(); ++k) {
            const double f = 0.25 * static_cast<double>(k + 1);
            const Vec3 p = ea.topo->curve->point(a.t0 + (f * (a.t1 - a.t0)));
            const geom::CurveProjection near = nearestOn(eb.samples, p, b.t0, b.t1);
            if (near.distance > m_tol) {
                return std::nullopt;
            }
            quarters[k] = near.t;
        }
        {
            const Vec3 p = eb.topo->curve->point(0.5 * (b.t0 + b.t1));
            if (nearestOn(ea.samples, p, a.t0, a.t1).distance > m_tol) {
                return std::nullopt;
            }
        }
        if (forward && backward) {
            return quarters[0] > quarters[2]; // a closed stretch: by the order of its quarters on b
        }
        return backward;
    }

    // 2. Whole pieces on the same stretch are one class; its first piece is
    // the canonical one.
    void matchPieces()
    {
        m_find = std::make_unique<ParityFind>(m_pieces.size());
        std::vector<geom::Box> boxes;
        std::vector<std::size_t> of;
        for (std::size_t k = 0; k < m_pieces.size(); ++k) {
            if (!m_pieces[k].dead) {
                boxes.push_back(m_pieces[k].box);
                of.push_back(k);
            }
        }
        if (boxes.empty()) {
            return;
        }
        const geom::BoxTree tree(boxes);
        for (const auto& [i, j] : tree.pairs(1)) {
            const std::size_t a = of[ix(i)];
            const std::size_t b = of[ix(j)];
            if (m_pieces[a].edge == m_pieces[b].edge) {
                continue;
            }
            if (const auto reversed = sameStretch(m_pieces[a], m_pieces[b])) {
                m_find->join(static_cast<std::int32_t>(a), static_cast<std::int32_t>(b), *reversed);
            }
        }
    }

    [[nodiscard]] double sizeAt(const std::vector<std::size_t>& members, const Vec3& x) const
    {
        double h = kInfinity;
        if (!m_in.size) {
            return h;
        }
        for (const std::size_t m : members) {
            const GlobalEdge& g = m_edges[m_pieces[m].edge];
            for (const int f : g.topo->faces) {
                h = std::min(h, m_in.size(g.item, f, x));
            }
        }
        return h;
    }

    // ∫ ds / h over [ta, tb] of the canonical edge, cumulated at the samples.
    struct Integral
    {
        std::vector<double> t;
        std::vector<double> cumulative;
        [[nodiscard]] double total() const { return cumulative.back(); }
    };

    [[nodiscard]] Integral integrate(const GlobalEdge& g, const std::vector<std::size_t>& members,
                                     double ta, double tb, int count) const
    {
        Integral out;
        const auto n = static_cast<std::size_t>(count);
        out.t.resize(n + 1);
        std::vector<Vec3> x(n + 1);
        for (std::size_t k = 0; k <= n; ++k) {
            out.t[k] = ta + ((tb - ta) * static_cast<double>(k) / static_cast<double>(n));
            x[k] = g.topo->curve->point(out.t[k]);
        }
        std::vector<double> inverse(n + 1);
        for (std::size_t k = 0; k <= n; ++k) {
            const std::size_t a = k == 0 ? 0 : k - 1;
            const std::size_t c = k == n ? n : k + 1;
            double limit = kInfinity;
            if (n >= 2) {
                const std::size_t a2 = k == 0 ? 0 : (k == n ? n - 2 : a);
                const std::size_t b2 = k == 0 ? 1 : (k == n ? n - 1 : k);
                const std::size_t c2 = k == 0 ? 2 : (k == n ? n : c);
                limit = curvatureLimit(x[a2], x[b2], x[c2]);
            }
            const double h = std::min(sizeAt(members, x[k]), limit);
            inverse[k] = std::isfinite(h) && h > 0.0 ? 1.0 / h : 0.0;
        }
        out.cumulative.assign(n + 1, 0.0);
        for (std::size_t k = 1; k <= n; ++k) {
            out.cumulative[k] = out.cumulative[k - 1] +
                                ((x[k] - x[k - 1]).norm() * 0.5 * (inverse[k - 1] + inverse[k]));
        }
        return out;
    }

    // 3. Each class divided once: by its fixed nodes where linked, else by
    // ∫ ds / h.
    bool divide()
    {
        std::unordered_set<std::uint64_t> segments;
        segments.reserve(m_in.fixedSegments.size());
        for (const auto& s : m_in.fixedSegments) {
            segments.insert(segmentKey(s[0], s[1]));
        }
        std::optional<geom::BoxTree> fixedTree;
        if (!m_candidates.empty()) {
            std::vector<geom::Box> boxes;
            boxes.reserve(m_candidates.size());
            for (const std::int32_t n : m_candidates) {
                boxes.push_back(pointBox(m_in.fixedNodes[ix(n)]));
            }
            fixedTree.emplace(boxes);
        }
        m_members.assign(m_pieces.size(), {});
        for (std::size_t k = 0; k < m_pieces.size(); ++k) {
            if (!m_pieces[k].dead) {
                m_members[ix(m_find->find(static_cast<std::int32_t>(k)).first)].push_back(k);
            }
        }
        m_divisions.assign(m_pieces.size(), {});
        std::vector<std::int32_t> found;
        for (std::size_t c = 0; c < m_pieces.size(); ++c) {
            if (m_members[c].empty()) {
                continue;
            }
            if (stopped()) {
                return false;
            }
            const Piece& piece = m_pieces[c];
            const GlobalEdge& g = m_edges[piece.edge];
            const std::vector<std::size_t>& members = m_members[c];
            bool even = false;
            for (const std::size_t m : members) {
                even = even || m_in.items[m_edges[m_pieces[m].edge].item].even;
            }
            // The breaks: the ends and the fixed nodes inside.
            struct Break
            {
                double t;
                std::int32_t node;
                Vec3 point;
            };
            std::vector<Break> breaks{{.t = piece.t0, .node = piece.a, .point = piece.p0}};
            if (fixedTree) {
                fixedTree->query(piece.box, found);
                for (const std::int32_t f : found) {
                    const std::int32_t node = m_candidates[ix(f)];
                    if (node == piece.a || node == piece.b) {
                        continue;
                    }
                    const Vec3& p = m_in.fixedNodes[ix(node)];
                    if ((p - piece.p0).norm() <= m_tol || (p - piece.p1).norm() <= m_tol) {
                        continue;
                    }
                    const geom::CurveProjection near = nearestOn(g.samples, p, piece.t0, piece.t1);
                    if (near.distance <= m_tol && near.t > piece.t0 && near.t < piece.t1) {
                        breaks.push_back({.t = near.t, .node = node, .point = p});
                    }
                }
            }
            std::sort(breaks.begin() + 1, breaks.end(),
                      [](const Break& x, const Break& y) { return x.t < y.t; });
            breaks.push_back({.t = piece.t1, .node = piece.b, .point = piece.p1});
            Division& d = m_divisions[c];
            d.fixedInside = breaks.size() > 2;

            // The divisions of each gap.
            const std::size_t gaps = breaks.size() - 1;
            std::vector<Integral> integrals(gaps);
            std::vector<int> counts(gaps, 1);
            std::vector<bool> fixed(gaps, false);
            for (std::size_t k = 0; k < gaps; ++k) {
                const Break& x = breaks[k];
                const Break& y = breaks[k + 1];
                fixed[k] = x.node < m_fixedCount && y.node < m_fixedCount &&
                           segments.contains(segmentKey(x.node, y.node));
                if (fixed[k]) {
                    continue;
                }
                Integral in = integrate(g, members, x.t, y.t, 32);
                if (in.total() > 32.0 / 4.0) {
                    const int samples =
                        static_cast<int>(std::min(200'000.0, std::ceil(in.total() * 8.0)));
                    in = integrate(g, members, x.t, y.t, samples);
                }
                counts[k] = std::max(1, static_cast<int>(std::ceil(in.total() - 0.01)));
                integrals[k] = std::move(in);
            }
            const auto bump = [&] {
                // The free gap whose pieces are the longest by ∫ ds / h.
                std::optional<std::size_t> best;
                double worst = -1.0;
                for (std::size_t k = 0; k < gaps; ++k) {
                    if (fixed[k]) {
                        continue;
                    }
                    const double per = integrals[k].total() / counts[k];
                    if (!best || per > worst) {
                        best = k;
                        worst = per;
                    }
                }
                if (best) {
                    ++counts[*best];
                }
                return best.has_value();
            };
            const auto total = [&] {
                int sum = 0;
                for (const int n : counts) {
                    sum += n;
                }
                return sum;
            };
            if (piece.a == piece.b) {
                while (total() < 3 && bump()) {
                }
            }
            if (even && total() % 2 != 0) {
                bump();
            }

            // The nodes.
            for (std::size_t k = 0; k < gaps; ++k) {
                const Break& x = breaks[k];
                d.nodes.push_back(x.node);
                d.points.push_back(x.point);
                d.t.push_back(x.t);
                if (fixed[k] || counts[k] < 2) {
                    continue;
                }
                const Integral& in = integrals[k];
                const double whole = in.total();
                std::size_t s = 0;
                for (int j = 1; j < counts[k]; ++j) {
                    double t = 0.0;
                    if (whole > 0.0) {
                        const double target = whole * j / counts[k];
                        while (s + 2 < in.cumulative.size() && in.cumulative[s + 1] < target) {
                            ++s;
                        }
                        const double span = in.cumulative[s + 1] - in.cumulative[s];
                        const double f =
                            span > 0.0 ? std::clamp((target - in.cumulative[s]) / span, 0.0, 1.0)
                                       : 0.0;
                        t = in.t[s] + (f * (in.t[s + 1] - in.t[s]));
                    } else {
                        t = x.t + ((breaks[k + 1].t - x.t) * j / counts[k]);
                    }
                    const Vec3 p = g.topo->curve->point(t);
                    d.nodes.push_back(m_fixedCount + static_cast<std::int32_t>(m_newNodes.size()));
                    m_newNodes.push_back(p);
                    d.points.push_back(p);
                    d.t.push_back(t);
                }
            }
            d.nodes.push_back(piece.b);
            d.points.push_back(piece.p1);
            d.t.push_back(piece.t1);
        }
        return true;
    }

    EdgeDivision output()
    {
        EdgeDivision out;
        out.nodes = std::move(m_newNodes);
        for (const auto& members : m_members) {
            if (!members.empty()) {
                ++out.pieces;
                out.shared += members.size() > 1 ? 1U : 0U;
            }
        }
        out.edges.resize(m_in.items.size());
        for (std::size_t i = 0; i < m_in.items.size(); ++i) {
            const std::size_t first = m_firstEdge[i];
            const std::size_t last = m_firstEdge[i + 1];
            out.edges[i].resize(last - first);
            for (std::size_t e = first; e < last; ++e) {
                out.edges[i][e - first] = edgeNodes(e);
            }
        }
        return out;
    }

    FaceEdgeNodes edgeNodes(std::size_t e)
    {
        const GlobalEdge& g = m_edges[e];
        FaceEdgeNodes out;
        if (!g.usable) {
            const std::int32_t node = m_poleNode[e];
            const Vec3 p =
                node < m_fixedCount ? m_in.fixedNodes[ix(node)] : nodeAt(node, poleOf(g));
            out.nodes.push_back({.node = node, .point = p, .t = g.topo->first});
            return out;
        }
        bool frozen = g.topo->faces.size() > 1;
        for (const std::size_t k : m_piecesOf[e]) {
            const Piece& piece = m_pieces[k];
            if (piece.dead) {
                continue;
            }
            const auto [root, parity] = m_find->find(static_cast<std::int32_t>(k));
            const Division& d = m_divisions[ix(root)];
            frozen = frozen || m_members[ix(root)].size() > 1 || d.fixedInside;
            const std::size_t n = d.nodes.size();
            for (std::size_t j = 0; j < n; ++j) {
                const std::size_t src = parity != 0 ? n - 1 - j : j;
                double t = 0.0;
                if (j == 0) {
                    t = piece.t0;
                } else if (j + 1 == n) {
                    t = piece.t1;
                } else if (ix(root) == k) {
                    t = d.t[src];
                } else {
                    t = nearestOn(g.samples, d.points[src], piece.t0, piece.t1).t;
                }
                if (j == 0 && !out.nodes.empty() && out.nodes.back().node == d.nodes[src]) {
                    continue;
                }
                out.nodes.push_back({.node = d.nodes[src], .point = d.points[src], .t = t});
            }
        }
        if (g.topo->first > g.topo->last) {
            std::ranges::reverse(out.nodes);
        }
        out.frozen = frozen;
        return out;
    }

    [[nodiscard]] Vec3 nodeAt(std::int32_t node, const Vec3& fallback) const
    {
        const auto k = node - m_fixedCount;
        return k >= 0 && ix(k) < m_newNodes.size() ? m_newNodes[ix(k)] : fallback;
    }

    const EdgeRegistryInput& m_in;
    double m_tol;
    std::int32_t m_fixedCount;
    std::vector<GlobalEdge> m_edges;
    std::vector<std::size_t> m_firstEdge; // per item, one more
    std::vector<Piece> m_pieces;
    std::vector<std::vector<std::size_t>> m_piecesOf; // per edge, in order
    std::vector<std::int32_t> m_candidates;
    std::vector<std::int32_t> m_poleNode; // per edge without a curve
    std::vector<Vec3> m_newNodes;
    std::unique_ptr<ParityFind> m_find;
    std::vector<std::vector<std::size_t>> m_members; // per root
    std::vector<Division> m_divisions;               // per root
};

} // namespace

CurveSamples sampleCurve(const geom::Curve& curve, double first, double last, int count)
{
    CurveSamples s;
    s.curve = &curve;
    s.first = first;
    s.last = last;
    const auto n = static_cast<std::size_t>(std::max(count, 2));
    s.t.resize(n + 1);
    s.points.resize(n + 1);
    double chord = 0.0;
    for (std::size_t k = 0; k <= n; ++k) {
        s.t[k] = first + ((last - first) * static_cast<double>(k) / static_cast<double>(n));
        s.points[k] = curve.point(s.t[k]);
        if (k > 0) {
            chord = std::max(chord, (s.points[k] - s.points[k - 1]).norm());
        }
    }
    geom::Box box = pointBox(s.points.front());
    for (const Vec3& p : s.points) {
        box = joined(box, pointBox(p));
    }
    s.box = geom::grown(box, 0.25 * chord);
    return s;
}

geom::CurveProjection nearestOn(const CurveSamples& samples, const geom::Vec3& p, double lo,
                                double hi)
{
    const geom::Curve& curve = *samples.curve;
    if (hi < lo) {
        std::swap(lo, hi);
    }
    // The nearest sampled chord, clipped to [lo, hi].
    double bestT = lo;
    double bestD = kInfinity;
    const std::size_t n = samples.t.size();
    for (std::size_t k = 0; k + 1 < n; ++k) {
        const double ta = std::max(samples.t[k], lo);
        const double tb = std::min(samples.t[k + 1], hi);
        if (tb < ta) {
            continue;
        }
        const Vec3 a = ta == samples.t[k] ? samples.points[k] : curve.point(ta);
        const Vec3 b = tb == samples.t[k + 1] ? samples.points[k + 1] : curve.point(tb);
        const double f = fractionOnSegment(p, a, b);
        const double d = (a + (f * (b - a)) - p).norm();
        if (d < bestD) {
            bestD = d;
            bestT = ta + (f * (tb - ta));
        }
    }
    if (!std::isfinite(bestD)) {
        bestT = std::clamp(0.5 * (lo + hi), lo, hi);
    }
    // Newton on (C(t) - p) . C'(t) = 0.
    double t = bestT;
    for (int it = 0; it < 30; ++it) {
        const geom::CurveDerivatives d = curve.derivatives(t);
        const Vec3 r = d.point - p;
        const double g = r.dot(d.first);
        double h = d.first.squaredNorm() + r.dot(d.second);
        if (!(h > 0.0)) {
            h = d.first.squaredNorm();
        }
        if (!(h > 0.0)) {
            break;
        }
        const double next = std::clamp(t - (g / h), lo, hi);
        const double step = std::abs(next - t);
        t = next;
        if (step <= 1e-15 * (1.0 + std::abs(t))) {
            break;
        }
    }
    geom::CurveProjection out;
    const Vec3 at = curve.point(t);
    const Vec3 start = curve.point(bestT);
    if ((start - p).norm() < (at - p).norm()) {
        out.t = bestT;
        out.point = start;
    } else {
        out.t = t;
        out.point = at;
    }
    out.distance = (out.point - p).norm();
    return out;
}

geom::CurveProjection nearestOn(const CurveSamples& samples, const geom::Vec3& p)
{
    return nearestOn(samples, p, samples.first, samples.last);
}

std::optional<EdgeDivision> divideEdges(const EdgeRegistryInput& input)
{
    return Registry(input).run();
}

} // namespace fem::mesher::detail
