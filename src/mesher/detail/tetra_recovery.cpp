#include "detail/tetra_recovery.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace fem::mesher::detail {

namespace {

using Triangle = std::array<std::int32_t, 3>;

constexpr int kFlips = 60; // per edge or face, before points are used

std::size_t ix(std::int64_t i)
{
    return static_cast<std::size_t>(i);
}

std::uint64_t directedKey(std::int32_t a, std::int32_t b)
{
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(a)) << 32U) |
           static_cast<std::uint32_t>(b);
}

std::uint64_t edgeKey(std::int32_t a, std::int32_t b)
{
    return directedKey(std::min(a, b), std::max(a, b));
}

int signOf(double x)
{
    return (x > 0.0 ? 1 : 0) - (x < 0.0 ? 1 : 0);
}

class Recovery
{
public:
    Recovery(TetraComplex& complex, std::span<const Triangle> triangles,
             const std::stop_token& stop)
        : m_complex(complex)
        , m_triangles(triangles)
        , m_stop(stop)
        , m_first(static_cast<std::int32_t>(complex.points.size()))
    {}

    std::optional<RecoveryFailure> run()
    {
        if (!collectEdges()) {
            return RecoveryFailure{.kind = RecoveryFailure::Kind::Open, .where = m_where};
        }
        if (!recoverEdges() || !recoverFaces() || !classify() || !clearSkin() || !check()) {
            return RecoveryFailure{.kind = m_kind, .where = m_where};
        }
        return std::nullopt;
    }

    RecoveryCounts counts;

private:
    struct SkinEdge
    {
        std::int32_t a = -1;
        std::int32_t b = -1;
        std::vector<std::int32_t> chain; // from a to b
    };

    [[nodiscard]] const Vec3& x(std::int32_t node) const { return m_complex.points[ix(node)]; }

    bool fail(RecoveryFailure::Kind kind, const Vec3& where)
    {
        m_kind = kind;
        m_where = where;
        return false;
    }

    // The edges of the skin, each run once each way by its triangles.
    bool collectEdges()
    {
        std::unordered_map<std::uint64_t, int> balance;
        balance.reserve(3 * m_triangles.size());
        for (const Triangle& t : m_triangles) {
            for (std::size_t k = 0; k < 3; ++k) {
                const std::int32_t a = t[k];
                const std::int32_t b = t[(k + 1) % 3];
                m_where = x(a);
                if (a == b) {
                    return false;
                }
                balance[edgeKey(a, b)] += a < b ? 1 : -1;
                const auto [at, isNew] =
                    m_edgeOf.try_emplace(edgeKey(a, b), static_cast<std::int32_t>(m_edges.size()));
                if (isNew) {
                    m_edges.push_back({.a = std::min(a, b), .b = std::max(a, b), .chain = {}});
                }
            }
        }
        for (const SkinEdge& e : m_edges) {
            if (balance[edgeKey(e.a, e.b)] != 0) {
                m_where = x(e.a);
                return false;
            }
        }
        return m_triangles.size() >= 4;
    }

    bool stopped(std::size_t k)
    {
        return k % 16 == 0 && m_stop.stop_requested() &&
               !fail(RecoveryFailure::Kind::Cancelled, Vec3::Zero());
    }

    // --- Edges ---------------------------------------------------------------

    bool recoverEdges()
    {
        std::vector<std::size_t> missing;
        for (std::size_t e = 0; e < m_edges.size(); ++e) {
            if (stopped(e)) {
                return false;
            }
            if (m_complex.findEdge(m_edges[e].a, m_edges[e].b) >= 0) {
                m_edges[e].chain = {m_edges[e].a, m_edges[e].b};
                m_segments.insert(edgeKey(m_edges[e].a, m_edges[e].b));
            } else {
                missing.push_back(e);
            }
        }
        counts.edges = static_cast<int>(missing.size());
        for (std::size_t k = 0; k < missing.size(); ++k) {
            if (stopped(k) || !recoverEdge(static_cast<std::int32_t>(missing[k]))) {
                return false;
            }
        }
        return true;
    }

    // What the segment from u to b meets first in the tetrahedra of u.
    struct Exit
    {
        std::int32_t tet = -1;
        std::array<std::int32_t, 3> face{-1, -1, -1}; // (u, face) positive
        std::array<int, 3> side{};                    // of b: u-0-1, u-1-2, u-2-0
    };

    Exit exitOf(std::int32_t u, std::int32_t b)
    {
        m_complex.star(u, m_star);
        for (const std::int32_t t : m_star) {
            const TetraNodes& v = m_complex.tet(t).v;
            for (std::size_t i = 0; i < 4; ++i) {
                if (v[i] != u) {
                    continue;
                }
                const auto& f = kTetraFace[i];
                const std::array<std::int32_t, 3> face{v[ix(f[0])], v[ix(f[2])], v[ix(f[1])]};
                Exit out{.tet = t, .face = face, .side = {}};
                bool inside = true;
                for (std::size_t k = 0; k < 3 && inside; ++k) {
                    out.side[k] = signOf(orient3d(x(u), x(face[k]), x(face[(k + 1) % 3]), x(b)));
                    inside = out.side[k] >= 0;
                }
                if (inside) {
                    return out;
                }
            }
        }
        return {};
    }

    // Exchanges near u that bring its tetrahedra towards b.
    bool flipTowards(std::int32_t u, std::int32_t b)
    {
        for (int k = 0; k < kFlips; ++k) {
            const Exit exit = exitOf(u, b);
            if (exit.tet < 0) {
                return false;
            }
            const TetraNodes v = m_complex.tet(exit.tet).v;
            const auto i = static_cast<int>(std::ranges::find(v, u) - v.begin());
            if (std::ranges::all_of(exit.side, [](int s) { return s > 0; })) {
                const std::int32_t face = (4 * exit.tet) + i;
                const std::int32_t other = m_complex.tet(exit.tet).n[ix(i)];
                if (other < 0) {
                    return false;
                }
                const std::int32_t w = m_complex.tet(other / 4).v[ix(other % 4)];
                if (m_complex.openFace(face, 0.0)) {
                    if (w == b) {
                        return true;
                    }
                    continue;
                }
                // An edge of the face that bars the way to w.
                bool turned = false;
                for (std::size_t e = 0; e < 3 && !turned; ++e) {
                    const std::int32_t p = exit.face[e];
                    const std::int32_t q = exit.face[(e + 1) % 3];
                    turned = orient3d(x(u), x(p), x(q), x(w)) <= 0.0 && turnEdge(exit.tet, p, q);
                }
                if (!turned) {
                    return false;
                }
            } else {
                bool turned = false;
                for (std::size_t e = 0; e < 3 && !turned; ++e) {
                    turned = exit.side[e] == 0 &&
                             turnEdge(exit.tet, exit.face[e], exit.face[(e + 1) % 3]);
                }
                if (!turned) {
                    return false;
                }
            }
            if (m_complex.findEdge(u, b) >= 0) {
                return true;
            }
        }
        return false;
    }

    // Takes a free edge away, if it can be.
    bool turnEdge(std::int32_t t, std::int32_t p, std::int32_t q)
    {
        if (m_segments.contains(edgeKey(p, q))) {
            return false;
        }
        m_complex.ring(t, p, q, m_ring);
        return m_ring.link.size() <= 7 && m_complex.removeEdge(m_ring, p, q, 0.0);
    }

    // Puts a point at p in place of the inside of some tetrahedra; -1 when one
    // of the new ones would not be positive.
    std::int32_t splitAt(const std::vector<std::int32_t>& set, const Vec3& p)
    {
        const auto node = static_cast<std::int32_t>(m_complex.points.size());
        m_complex.points.push_back(p);
        std::vector<TetraNodes> made;
        for (const std::int32_t t : set) {
            const Tetra& y = m_complex.tet(t);
            for (std::size_t i = 0; i < 4; ++i) {
                if (y.n[i] >= 0 && std::ranges::find(set, y.n[i] / 4) != set.end()) {
                    continue;
                }
                const auto& f = kTetraFace[i];
                made.push_back({y.v[ix(f[0])], y.v[ix(f[1])], y.v[ix(f[2])], node});
            }
        }
        if (!std::ranges::all_of(made,
                                 [this](const TetraNodes& v) { return m_complex.positive(v); })) {
            m_complex.points.pop_back();
            return -1;
        }
        m_complex.replace(set, made);
        ++counts.steiner;
        m_onEdge.resize(m_complex.points.size() - ix(m_first), -1);
        m_onFace.resize(m_complex.points.size() - ix(m_first), -1);
        return node;
    }

    bool recoverEdge(std::int32_t e)
    {
        const std::int32_t a = m_edges[ix(e)].a;
        const std::int32_t b = m_edges[ix(e)].b;
        std::vector<std::int32_t> chain{a};
        if (m_complex.findEdge(a, b) < 0 && !flipTowards(a, b)) {
            (void)flipTowards(b, a);
        }
        std::int32_t u = a;
        while (m_complex.findEdge(u, b) < 0) {
            if (flipTowards(u, b)) {
                break;
            }
            const std::int32_t next = stepTowards(u, b);
            if (next < 0) {
                return false;
            }
            m_onEdge[ix(next - m_first)] = e;
            m_segments.insert(edgeKey(u, next));
            chain.push_back(next);
            u = next;
        }
        m_segments.insert(edgeKey(u, b));
        chain.push_back(b);
        m_edges[ix(e)].chain = std::move(chain);
        return true;
    }

    // A point where the segment from u to b leaves the tetrahedra of u.
    std::int32_t stepTowards(std::int32_t u, std::int32_t b)
    {
        const Exit exit = exitOf(u, b);
        if (exit.tet < 0) {
            (void)fail(RecoveryFailure::Kind::Failed, x(u));
            return -1;
        }
        const auto zeros = std::ranges::count(exit.side, 0);
        if (zeros >= 2) {
            // Through a node.
            (void)fail(RecoveryFailure::Kind::Crosses, x(u));
            for (std::size_t k = 0; k < 3; ++k) {
                if (exit.side[k] == 0 && exit.side[(k + 1) % 3] == 0) {
                    m_where = x(exit.face[(k + 1) % 3]);
                }
            }
            return -1;
        }
        // Where the segment meets the plane of the face.
        const Vec3& p0 = x(exit.face[0]);
        const Vec3 normal = (x(exit.face[1]) - p0).cross(x(exit.face[2]) - p0);
        const double from = normal.dot(p0 - x(u));
        const double along = normal.dot(x(b) - x(u));
        const double f = along != 0.0 ? std::clamp(from / along, 0.0, 1.0) : 0.5;
        const Vec3 p = x(u) + (f * (x(b) - x(u)));
        const TetraNodes v = m_complex.tet(exit.tet).v;
        const auto i = static_cast<int>(std::ranges::find(v, u) - v.begin());
        const std::int32_t other = m_complex.tet(exit.tet).n[ix(i)];
        if (zeros == 0) {
            if ((m_complex.tet(exit.tet).fixed >> static_cast<unsigned>(i) & 1U) != 0) {
                (void)fail(RecoveryFailure::Kind::Crosses, p);
                return -1;
            }
            if (other >= 0) {
                const std::int32_t node = splitAt({exit.tet, other / 4}, p);
                if (node >= 0) {
                    return node;
                }
            }
        }
        // Through an edge, exactly or nearly.
        for (const bool exact : {true, false}) {
            for (std::size_t k = 0; k < 3; ++k) {
                if ((exit.side[k] == 0) != exact) {
                    continue;
                }
                const std::int32_t c = exit.face[k];
                const std::int32_t d = exit.face[(k + 1) % 3];
                if (m_segments.contains(edgeKey(c, d))) {
                    if (exact) {
                        (void)fail(RecoveryFailure::Kind::Crosses, p);
                        return -1;
                    }
                    continue;
                }
                m_complex.ring(exit.tet, c, d, m_ring);
                if (!m_ring.closed) {
                    continue;
                }
                const std::int32_t node = splitAt(m_ring.tets, p);
                if (node >= 0) {
                    return node;
                }
            }
        }
        (void)fail(RecoveryFailure::Kind::Failed, p);
        return -1;
    }

    // --- Faces ---------------------------------------------------------------

    void addSkinFace(std::int32_t code, const Triangle& t)
    {
        m_complex.fix(code);
        m_faces.push_back(t);
    }

    bool recoverFaces()
    {
        std::vector<std::size_t> missing;
        for (std::size_t f = 0; f < m_triangles.size(); ++f) {
            if (stopped(f)) {
                return false;
            }
            const Triangle& t = m_triangles[f];
            const bool whole = std::ranges::all_of(std::array{0, 1, 2}, [&](int k) {
                return edgeOf(t[ix(k)], t[ix((k + 1) % 3)]).chain.size() == 2;
            });
            const std::int32_t code = whole ? m_complex.findFace(t[0], t[1], t[2]) : -1;
            if (code >= 0) {
                addSkinFace(code, t);
            } else {
                missing.push_back(f);
            }
        }
        counts.faces = static_cast<int>(missing.size());
        for (std::size_t k = 0; k < missing.size(); ++k) {
            if (stopped(k) || !recoverFace(static_cast<std::int32_t>(missing[k]))) {
                return false;
            }
        }
        return true;
    }

    [[nodiscard]] const SkinEdge& edgeOf(std::int32_t a, std::int32_t b) const
    {
        return m_edges[ix(m_edgeOf.at(edgeKey(a, b)))];
    }

    // From the edges of the triangle inwards, a face at a time.
    bool recoverFace(std::int32_t f)
    {
        const Triangle t = m_triangles[ix(f)];
        const Vec3 a = x(t[0]);
        const Vec3 b = x(t[1]);
        const Vec3 c = x(t[2]);
        const Vec3 normal = (b - a).cross(c - a);
        std::vector<std::array<std::int32_t, 2>> open;
        std::unordered_set<std::int32_t> on;
        for (std::size_t k = 0; k < 3; ++k) {
            const SkinEdge& e = edgeOf(t[k], t[(k + 1) % 3]);
            std::vector<std::int32_t> chain = e.chain;
            if (chain.front() != t[k]) {
                std::ranges::reverse(chain);
            }
            for (std::size_t i = 0; i + 1 < chain.size(); ++i) {
                open.push_back({chain[i], chain[i + 1]});
                on.insert(chain[i]);
            }
        }
        const auto side = [&](std::int32_t node) {
            return on.contains(node) ? 0 : signOf(orient3d(a, b, c, x(node)));
        };
        int flips = 0;
        while (!open.empty()) {
            const auto [p, q] = open.back();
            const std::int32_t at = m_complex.findEdge(p, q);
            if (at < 0) {
                return fail(RecoveryFailure::Kind::Failed, x(p));
            }
            m_complex.ring(at, p, q, m_ring);
            const Vec3 inward = normal.cross(x(q) - x(p));
            std::int32_t third = -1;
            for (const std::int32_t w : m_ring.link) {
                if (on.contains(w) && inward.dot(x(w) - x(p)) > 0.0) {
                    third = w;
                }
            }
            if (third >= 0) {
                const std::int32_t code = m_complex.findFace(p, q, third);
                addSkinFace(code, {p, q, third});
                for (const auto& [u, w] :
                     {std::array{p, q}, std::array{q, third}, std::array{third, p}}) {
                    const auto found = std::ranges::find(open, std::array{u, w});
                    if (found != open.end()) {
                        open.erase(found);
                    } else {
                        open.push_back({w, u});
                        m_segments.insert(edgeKey(u, w));
                    }
                }
                continue;
            }
            // The edge of the ring that goes through the triangle.
            std::int32_t up = -1;
            std::int32_t down = -1;
            std::int32_t between = -1;
            Vec3 cut = Vec3::Zero();
            const std::size_t n = m_ring.link.size();
            for (std::size_t i = 0; i < m_ring.tets.size() && up < 0; ++i) {
                const std::int32_t w0 = m_ring.link[i];
                const std::int32_t w1 = m_ring.link[(i + 1) % n];
                if (side(w0) * side(w1) >= 0) {
                    continue;
                }
                const double d0 = normal.dot(x(w0) - a);
                const double d1 = normal.dot(x(w1) - a);
                const double s = d0 != d1 ? std::clamp(d0 / (d0 - d1), 0.0, 1.0) : 0.5;
                cut = x(w0) + (s * (x(w1) - x(w0)));
                if (inward.dot(cut - x(p)) > 0.0) {
                    up = w0;
                    down = w1;
                    between = m_ring.tets[i];
                }
            }
            if (up < 0) {
                // A node of something else lies on the triangle.
                return fail(RecoveryFailure::Kind::Crosses, 0.5 * (x(p) + x(q)));
            }
            if (m_segments.contains(edgeKey(up, down))) {
                return fail(RecoveryFailure::Kind::Crosses, cut);
            }
            m_complex.ring(between, up, down, m_ring);
            if (!m_ring.closed) {
                return fail(RecoveryFailure::Kind::Failed, cut);
            }
            if (flips < kFlips && m_ring.link.size() <= 7) {
                ++flips;
                if (m_complex.removeEdge(m_ring, up, down, 0.0)) {
                    continue;
                }
                m_complex.ring(between, up, down, m_ring);
            }
            const std::int32_t node = splitAt(m_ring.tets, cut);
            if (node < 0) {
                return fail(RecoveryFailure::Kind::Failed, cut);
            }
            m_onFace[ix(node - m_first)] = f;
            on.insert(node);
        }
        return true;
    }

    // --- Inside and outside --------------------------------------------------

    bool classify()
    {
        // 0: not reached, 1: inside, 2: outside.
        std::vector<std::uint8_t> where(m_complex.tets().size(), 0);
        std::vector<std::int32_t> queue;
        const auto reach = [&](std::int32_t t, std::uint8_t what) {
            if (where[ix(t)] == 0) {
                where[ix(t)] = what;
                queue.push_back(t);
            }
            return where[ix(t)] == what;
        };
        for (const Triangle& f : m_faces) {
            const std::int32_t code = m_complex.findFace(f[0], f[1], f[2]);
            if (code < 0) {
                return fail(RecoveryFailure::Kind::Failed, x(f[0]));
            }
            // Seen from outside f runs counterclockwise; the face of a
            // tetrahedron, seen from inside it.
            const TetraNodes& v = m_complex.tet(code / 4).v;
            const auto& local = kTetraFace[ix(code % 4)];
            bool same = false;
            for (std::size_t k = 0; k < 3; ++k) {
                same = same || (v[ix(local[k])] == f[0] && v[ix(local[(k + 1) % 3])] == f[1]);
            }
            const std::int32_t other = m_complex.tet(code / 4).n[ix(code % 4)];
            const std::uint8_t here = same ? 2 : 1;
            if (!reach(code / 4, here) ||
                (other >= 0 && !reach(other / 4, static_cast<std::uint8_t>(3 - here)))) {
                return fail(RecoveryFailure::Kind::Crosses, x(f[0]));
            }
        }
        // NOLINTNEXTLINE(modernize-loop-convert): the queue grows in the loop.
        for (std::size_t k = 0; k < queue.size(); ++k) {
            const Tetra& t = m_complex.tet(queue[k]);
            const std::uint8_t what = where[ix(queue[k])];
            for (std::size_t i = 0; i < 4; ++i) {
                if (t.n[i] >= 0 && (t.fixed >> i & 1U) == 0 && !reach(t.n[i] / 4, what)) {
                    return fail(RecoveryFailure::Kind::Crosses, x(t.v[0]));
                }
            }
        }
        std::vector<std::uint8_t> keep(where.size(), 0);
        for (std::size_t t = 0; t < where.size(); ++t) {
            keep[t] = where[t] == 1 ? 1 : 0;
            if (keep[t] != 0) {
                for (const std::int32_t node : m_complex.tet(static_cast<std::int32_t>(t)).v) {
                    if (node >= m_first - 4 && node < m_first) {
                        // One of the far points: inside out.
                        return fail(RecoveryFailure::Kind::Open, x(m_triangles[0][0]));
                    }
                }
            }
        }
        m_complex.keepOnly(keep);
        return m_complex.count() > 0 || fail(RecoveryFailure::Kind::Open, x(m_triangles[0][0]));
    }

    // --- The points on the skin go inside ------------------------------------

    bool clearSkin()
    {
        for (std::size_t k = 0; k < m_onFace.size(); ++k) {
            const auto node = m_first + static_cast<std::int32_t>(k);
            if (m_onFace[k] >= 0 && !moveInside(node, -1, -1)) {
                return false;
            }
        }
        for (SkinEdge& e : m_edges) {
            while (e.chain.size() > 2) {
                if (!moveInside(e.chain[1], e.chain[0], e.chain[2])) {
                    return false;
                }
                e.chain.erase(e.chain.begin() + 1);
            }
        }
        return true;
    }

    // ADR 0035: the triangles of the skin around the node are made anew
    // without it and the node moves inwards, where it sees them and the outside
    // of its tetrahedra. On an edge, `before` and `after` are its neighbours.
    bool moveInside(std::int32_t node, std::int32_t before, std::int32_t after)
    {
        m_complex.star(node, m_star);
        std::unordered_map<std::int32_t, std::int32_t> next;
        double length = 0.0;
        std::size_t lengths = 0;
        for (const std::int32_t t : m_star) {
            const Tetra& y = m_complex.tet(t);
            for (std::size_t i = 0; i < 4; ++i) {
                if (y.v[i] == node) {
                    continue;
                }
                length += (x(y.v[i]) - x(node)).norm();
                ++lengths;
                if (y.n[i] >= 0) {
                    continue;
                }
                // Seen from outside: the face the other way round.
                const auto& f = kTetraFace[i];
                Triangle out{y.v[ix(f[0])], y.v[ix(f[2])], y.v[ix(f[1])]};
                while (out[0] != node) {
                    std::ranges::rotate(out, out.begin() + 1);
                }
                if (!next.emplace(out[1], out[2]).second) {
                    return fail(RecoveryFailure::Kind::Crosses, x(node));
                }
            }
        }
        if (next.empty()) {
            return fail(RecoveryFailure::Kind::Failed, x(node));
        }
        length /= static_cast<double>(std::max<std::size_t>(1, lengths));
        std::vector<std::int32_t> loop;
        std::int32_t at = before;
        if (before < 0) {
            // The first by number: the same whatever the order of the table.
            at = std::numeric_limits<std::int32_t>::max();
            for (const auto& [from, to] : next) {
                at = std::min(at, from);
            }
        }
        for (std::size_t k = 0; k < next.size(); ++k) {
            loop.push_back(at);
            const auto found = next.find(at);
            if (found == next.end()) {
                return fail(RecoveryFailure::Kind::Failed, x(node));
            }
            at = found->second;
        }
        if (at != loop.front()) {
            return fail(RecoveryFailure::Kind::Crosses, x(node));
        }
        std::vector<std::vector<std::int32_t>> polygons;
        if (before < 0) {
            polygons.push_back(loop);
        } else {
            const auto split = std::ranges::find(loop, after);
            if (split == loop.end()) {
                return fail(RecoveryFailure::Kind::Failed, x(node));
            }
            polygons.emplace_back(loop.begin(), split + 1);
            polygons.emplace_back(split, loop.end());
            polygons.back().push_back(loop.front());
        }
        std::vector<Triangle> skin;
        Vec3 inward = Vec3::Zero();
        for (const auto& polygon : polygons) {
            Vec3 normal = Vec3::Zero();
            for (std::size_t k = 0; k < polygon.size(); ++k) {
                normal +=
                    (x(polygon[k]) - x(node)).cross(x(polygon[(k + 1) % polygon.size()]) - x(node));
            }
            normal.normalize();
            inward -= normal;
            std::vector<std::array<int, 3>> triangles;
            const auto worst = triangulateLoop(
                static_cast<int>(polygon.size()),
                [&](int i, int j, int k) {
                    const Vec3& p = x(polygon[ix(i)]);
                    const Vec3& q = x(polygon[ix(j)]);
                    const Vec3& r = x(polygon[ix(k)]);
                    const double sides =
                        (q - p).squaredNorm() + (r - q).squaredNorm() + (p - r).squaredNorm();
                    return (q - p).cross(r - p).dot(normal) / sides;
                },
                triangles);
            if (!(worst > 0.0)) {
                return fail(RecoveryFailure::Kind::Failed, x(node));
            }
            for (const auto& [i, j, k] : triangles) {
                skin.push_back({polygon[ix(i)], polygon[ix(j)], polygon[ix(k)]});
            }
        }
        std::vector<TetraNodes> made;
        made.reserve(m_star.size() + skin.size());
        for (const std::int32_t t : m_star) {
            made.push_back(m_complex.tet(t).v);
        }
        for (const Triangle& s : skin) {
            made.push_back({s[0], s[2], s[1], node});
        }
        const Vec3 start = x(node);
        inward.normalize();
        // The step whose worst tetrahedron is the best, among the good ones.
        double best = 0.0;
        double bestStep = 0.0;
        double step = 0.7 * length;
        for (int k = 0; k < 60 && (best <= 0.0 || k < 12); ++k, step *= 0.6) {
            m_complex.points[ix(node)] = start + (step * inward);
            double worst = std::numeric_limits<double>::infinity();
            for (const TetraNodes& v : made) {
                if (!m_complex.positive(v)) {
                    worst = 0.0;
                    break;
                }
                worst = std::min(worst, tetraQuality(x(v[0]), x(v[1]), x(v[2]), x(v[3])));
            }
            if (worst > best) {
                best = worst;
                bestStep = step;
            }
        }
        if (!(best > 0.0)) {
            m_complex.points[ix(node)] = start;
            return fail(RecoveryFailure::Kind::Failed, start);
        }
        m_complex.points[ix(node)] = start + (bestStep * inward);
        m_complex.replace(m_star, made, node);
        return true;
    }

    // REQ-037-03: the border is the skin, a face for a face.
    bool check()
    {
        std::size_t border = 0;
        for (const Tetra& t : m_complex.tets()) {
            for (std::size_t i = 0; t.v[0] >= 0 && i < 4; ++i) {
                border += t.n[i] < 0 ? 1 : 0;
            }
        }
        if (border != m_triangles.size()) {
            return fail(RecoveryFailure::Kind::Failed, Vec3::Zero());
        }
        for (const Triangle& f : m_triangles) {
            const std::int32_t code = m_complex.findFace(f[0], f[1], f[2]);
            if (code < 0 || m_complex.tet(code / 4).n[ix(code % 4)] >= 0) {
                return fail(RecoveryFailure::Kind::Failed, x(f[0]));
            }
        }
        return true;
    }

    TetraComplex& m_complex;
    std::span<const Triangle> m_triangles;
    const std::stop_token& m_stop;
    std::int32_t m_first = 0; // the first node added
    std::vector<SkinEdge> m_edges;
    std::unordered_map<std::uint64_t, std::int32_t> m_edgeOf;
    std::unordered_set<std::uint64_t> m_segments; // edges that must stay
    std::vector<Triangle> m_faces;                // of the skin, seen from outside
    std::vector<std::int32_t> m_onEdge;           // per node added
    std::vector<std::int32_t> m_onFace;
    std::vector<std::int32_t> m_star;
    EdgeRing m_ring;
    RecoveryFailure::Kind m_kind = RecoveryFailure::Kind::Failed;
    Vec3 m_where = Vec3::Zero();
};

} // namespace

std::optional<RecoveryFailure> recoverSkin(TetraComplex& complex,
                                           std::span<const std::array<std::int32_t, 3>> triangles,
                                           const std::stop_token& stop, RecoveryCounts* counts)
{
    Recovery recovery(complex, triangles, stop);
    auto failure = recovery.run();
    if (counts != nullptr) {
        *counts = recovery.counts;
    }
    return failure;
}

} // namespace fem::mesher::detail
