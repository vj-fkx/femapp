#include "detail/tetra_complex.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <utility>

namespace fem::mesher::detail {

namespace {

std::size_t ix(std::int64_t i)
{
    return static_cast<std::size_t>(i);
}

std::array<std::int32_t, 3> sorted(std::array<std::int32_t, 3> f)
{
    if (f[0] > f[1]) {
        std::swap(f[0], f[1]);
    }
    if (f[1] > f[2]) {
        std::swap(f[1], f[2]);
    }
    if (f[0] > f[1]) {
        std::swap(f[0], f[1]);
    }
    return f;
}

std::array<std::int32_t, 3> faceOf(const TetraNodes& v, int i)
{
    const auto& f = kTetraFace[ix(i)];
    return {v[ix(f[0])], v[ix(f[1])], v[ix(f[2])]};
}

int indexOf(const TetraNodes& v, std::int32_t node)
{
    for (int i = 0; i < 4; ++i) {
        if (v[ix(i)] == node) {
            return i;
        }
    }
    return -1;
}

// The cell of a point in a curve that keeps near points near (Morton).
std::uint64_t mortonOf(const Vec3& unit)
{
    const auto spread = [](std::uint64_t x) {
        x &= 0x1fffffU;
        x = (x | (x << 32U)) & 0x1f00000000ffffU;
        x = (x | (x << 16U)) & 0x1f0000ff0000ffU;
        x = (x | (x << 8U)) & 0x100f00f00f00f00fU;
        x = (x | (x << 4U)) & 0x10c30c30c30c30c3U;
        x = (x | (x << 2U)) & 0x1249249249249249U;
        return x;
    };
    std::uint64_t code = 0;
    for (int k = 0; k < 3; ++k) {
        const double c = std::clamp(unit(k), 0.0, 1.0) * 2097151.0;
        code |= spread(static_cast<std::uint64_t>(c)) << static_cast<unsigned>(k);
    }
    return code;
}

std::uint64_t scrambled(std::uint64_t x)
{
    x += 0x9e3779b97f4a7c15U;
    x = (x ^ (x >> 30U)) * 0xbf58476d1ce4e5b9U;
    x = (x ^ (x >> 27U)) * 0x94d049bb133111ebU;
    return x ^ (x >> 31U);
}

} // namespace

double tetraQuality(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) noexcept
{
    const Vec3 ab = b - a;
    const Vec3 ac = c - a;
    const Vec3 ad = d - a;
    const double lab = ab.squaredNorm();
    const double lac = ac.squaredNorm();
    const double lad = ad.squaredNorm();
    const double lbc = (c - b).squaredNorm();
    const double lbd = (d - b).squaredNorm();
    const double lcd = (d - c).squaredNorm();
    const double most =
        std::max({lab * lac * lad, lab * lbc * lbd, lac * lbc * lcd, lad * lbd * lcd});
    return most > 0.0 ? std::numbers::sqrt2 * ab.cross(ac).dot(ad) / std::sqrt(most) : 0.0;
}

double triangulateLoop(int n, const std::function<double(int, int, int)>& worth,
                       std::vector<std::array<int, 3>>& out)
{
    out.clear();
    const auto at = [n](int i, int j) { return ix((static_cast<std::int64_t>(i) * n) + j); };
    std::vector<double> best(ix(static_cast<std::int64_t>(n) * n),
                             std::numeric_limits<double>::infinity());
    std::vector<int> cut(best.size(), -1);
    for (int span = 2; span < n; ++span) {
        for (int i = 0; i + span < n; ++i) {
            const int k = i + span;
            double most = -std::numeric_limits<double>::infinity();
            for (int j = i + 1; j < k; ++j) {
                const double sides = std::min(best[at(i, j)], best[at(j, k)]);
                if (sides <= most) {
                    continue;
                }
                const double w = std::min(sides, worth(i, j, k));
                if (w > most) {
                    most = w;
                    cut[at(i, k)] = j;
                }
            }
            best[at(i, k)] = most;
        }
    }
    std::vector<std::array<int, 2>> todo{{0, n - 1}};
    while (!todo.empty()) {
        const auto [i, k] = todo.back();
        todo.pop_back();
        if (k - i < 2) {
            continue;
        }
        const int j = cut[at(i, k)];
        if (j < 0) {
            out.clear();
            return -std::numeric_limits<double>::infinity();
        }
        out.push_back({i, j, k});
        todo.push_back({i, j});
        todo.push_back({j, k});
    }
    return best[at(0, n - 1)];
}

std::uint32_t TetraComplex::nextStamp() const
{
    m_mark.resize(m_tets.size(), 0);
    if (++m_stamp == 0) {
        std::ranges::fill(m_mark, 0U);
        m_stamp = 1;
    }
    return m_stamp;
}

std::int32_t TetraComplex::tetOf(std::int32_t node) const
{
    return ix(node) < m_tetOf.size() ? m_tetOf[ix(node)] : -1;
}

double TetraComplex::volume6(const TetraNodes& v) const
{
    return orient3d(points[ix(v[0])], points[ix(v[1])], points[ix(v[2])], points[ix(v[3])]);
}

std::int32_t TetraComplex::newTet(const TetraNodes& v)
{
    std::int32_t t = -1;
    if (m_free.empty()) {
        t = static_cast<std::int32_t>(m_tets.size());
        m_tets.emplace_back();
    } else {
        t = m_free.back();
        m_free.pop_back();
    }
    m_tets[ix(t)] = {.v = v, .n = {-1, -1, -1, -1}, .fixed = 0};
    if (m_tetOf.size() < points.size()) {
        m_tetOf.resize(points.size(), -1);
    }
    for (const std::int32_t node : v) {
        m_tetOf[ix(node)] = t;
    }
    ++m_count;
    return t;
}

void TetraComplex::star(std::int32_t node, std::vector<std::int32_t>& out) const
{
    out.clear();
    const std::int32_t first = tetOf(node);
    if (first < 0) {
        return;
    }
    const std::uint32_t stamp = nextStamp();
    m_mark[ix(first)] = stamp;
    out.push_back(first);
    for (std::size_t k = 0; k < out.size(); ++k) {
        const Tetra& t = tet(out[k]);
        for (int i = 0; i < 4; ++i) {
            if (t.v[ix(i)] == node || t.n[ix(i)] < 0) {
                continue;
            }
            const std::int32_t next = t.n[ix(i)] / 4;
            if (m_mark[ix(next)] != stamp) {
                m_mark[ix(next)] = stamp;
                out.push_back(next);
            }
        }
    }
}

std::int32_t TetraComplex::findEdge(std::int32_t a, std::int32_t b) const
{
    std::vector<std::int32_t> around;
    star(a, around);
    for (const std::int32_t t : around) {
        if (indexOf(tet(t).v, b) >= 0) {
            return t;
        }
    }
    return -1;
}

std::int32_t TetraComplex::findFace(std::int32_t a, std::int32_t b, std::int32_t c) const
{
    std::vector<std::int32_t> around;
    star(a, around);
    for (const std::int32_t t : around) {
        const TetraNodes& v = tet(t).v;
        if (indexOf(v, b) >= 0 && indexOf(v, c) >= 0) {
            for (int i = 0; i < 4; ++i) {
                const std::int32_t o = v[ix(i)];
                if (o != a && o != b && o != c) {
                    return (4 * t) + i;
                }
            }
        }
    }
    return -1;
}

// The neighbour of t across its face with a, b and not `out`.
std::int32_t TetraComplex::rotated(std::int32_t t, std::int32_t /*a*/, std::int32_t /*b*/,
                                   std::int32_t out) const
{
    const std::int32_t n = tet(t).n[ix(indexOf(tet(t).v, out))];
    return n < 0 ? -1 : n / 4;
}

void TetraComplex::ring(std::int32_t t, std::int32_t a, std::int32_t b, EdgeRing& out) const
{
    out.tets.clear();
    out.link.clear();
    out.closed = false;
    // The two other nodes of a tetrahedron, (a, b, c, d) positive.
    const auto others = [&](std::int32_t at) {
        const TetraNodes& v = tet(at).v;
        const int ia = indexOf(v, a);
        const int ib = indexOf(v, b);
        std::array<int, 2> rest{};
        int k = 0;
        for (int i = 0; i < 4; ++i) {
            if (i != ia && i != ib) {
                rest[ix(k++)] = i;
            }
        }
        // The parity of (ia, ib, rest[0], rest[1]).
        const std::array<int, 4> p{ia, ib, rest[0], rest[1]};
        int swaps = 0;
        for (std::size_t i = 0; i < 4; ++i) {
            for (std::size_t j = i + 1; j < 4; ++j) {
                swaps += p[i] > p[j] ? 1 : 0;
            }
        }
        if (swaps % 2 != 0) {
            std::swap(rest[0], rest[1]);
        }
        return std::array<std::int32_t, 2>{v[ix(rest[0])], v[ix(rest[1])]};
    };
    // Back to the border, or once around.
    std::int32_t start = t;
    for (;;) {
        const std::int32_t back = rotated(start, a, b, others(start)[1]);
        if (back < 0) {
            break;
        }
        start = back;
        if (start == t) {
            out.closed = true;
            break;
        }
    }
    std::int32_t at = start;
    for (;;) {
        const auto [c, d] = others(at);
        out.tets.push_back(at);
        out.link.push_back(c);
        const std::int32_t next = rotated(at, a, b, c);
        if (next < 0) {
            out.link.push_back(d);
            return;
        }
        if (next == start) {
            return;
        }
        at = next;
    }
}

void TetraComplex::fix(std::int32_t face)
{
    m_tets[ix(face / 4)].fixed |= static_cast<std::uint8_t>(1U << static_cast<unsigned>(face % 4));
    const std::int32_t other = m_tets[ix(face / 4)].n[ix(face % 4)];
    if (other >= 0) {
        m_tets[ix(other / 4)].fixed |=
            static_cast<std::uint8_t>(1U << static_cast<unsigned>(other % 4));
    }
}

void TetraComplex::replace(std::span<const std::int32_t> old, std::span<const TetraNodes> made,
                           std::int32_t released)
{
    // A table of the faces still open: the outside of `old`, then those of
    // `made` that wait for their other side.
    std::size_t size = 32;
    while (size < 8 * (old.size() + made.size())) {
        size *= 2;
    }
    if (m_open.size() < size) {
        m_open.assign(size, {});
        m_openStamp = 0;
    }
    if (++m_openStamp == 0) {
        m_open.assign(m_open.size(), {});
        m_openStamp = 1;
    }
    const std::size_t mask = m_open.size() - 1;
    const auto slot = [&](const std::array<std::int32_t, 3>& key) -> Open& {
        const std::uint64_t h = scrambled((static_cast<std::uint64_t>(key[0]) << 42U) ^
                                          (static_cast<std::uint64_t>(key[1]) << 21U) ^
                                          static_cast<std::uint64_t>(key[2]));
        std::size_t at = static_cast<std::size_t>(h) & mask;
        while (m_open[at].stamp == m_openStamp && m_open[at].key != key) {
            at = (at + 1) & mask;
        }
        Open& o = m_open[at];
        if (o.stamp != m_openStamp) {
            o = {.key = key, .code = -1, .stamp = m_openStamp, .fixed = false, .used = false};
        }
        return o;
    };
    const std::uint32_t stamp = nextStamp();
    for (const std::int32_t t : old) {
        m_mark[ix(t)] = stamp;
    }
    for (const std::int32_t t : old) {
        const Tetra& x = m_tets[ix(t)];
        for (int i = 0; i < 4; ++i) {
            const std::int32_t n = x.n[ix(i)];
            const bool border = (x.fixed >> static_cast<unsigned>(i) & 1U) != 0;
            if (n < 0 && released >= 0 && x.v[ix(i)] != released && indexOf(x.v, released) >= 0) {
                continue;
            }
            if (n < 0 || m_mark[ix(n / 4)] != stamp) {
                Open& o = slot(sorted(faceOf(x.v, i)));
                o.code = n;
                o.fixed = border;
                o.used = true;
                if (n >= 0) {
                    // Open until a new one comes, if one does.
                    Tetra& y = m_tets[ix(n / 4)];
                    y.n[ix(n % 4)] = -1;
                    y.fixed |= static_cast<std::uint8_t>(1U << static_cast<unsigned>(n % 4));
                    if (made.empty()) {
                        for (const std::int32_t node : y.v) {
                            m_tetOf[ix(node)] = n / 4;
                        }
                    }
                }
            }
        }
    }
    for (const std::int32_t t : old) {
        m_tets[ix(t)].v[0] = -1;
        m_free.push_back(t);
        --m_count;
    }
    m_made.clear();
    for (const TetraNodes& v : made) {
        m_made.push_back(newTet(v));
    }
    for (const std::int32_t t : m_made) {
        for (int i = 0; i < 4; ++i) {
            Tetra& x = m_tets[ix(t)];
            Open& o = slot(sorted(faceOf(x.v, i)));
            const std::int32_t code = (4 * t) + i;
            if (!o.used) {
                o.used = true;
                o.code = code;
                o.fixed = false;
                // The border until its other side comes.
                x.fixed |= static_cast<std::uint8_t>(1U << static_cast<unsigned>(i));
                continue;
            }
            x.n[ix(i)] = o.code;
            const auto bit = static_cast<std::uint8_t>(1U << static_cast<unsigned>(i));
            if (o.fixed) {
                x.fixed |= bit;
            }
            if (o.code >= 0) {
                Tetra& y = m_tets[ix(o.code / 4)];
                y.n[ix(o.code % 4)] = code;
                if (!o.fixed) {
                    y.fixed &=
                        static_cast<std::uint8_t>(~(1U << static_cast<unsigned>(o.code % 4)));
                }
            }
        }
    }
}

bool TetraComplex::removeEdge(const EdgeRing& ring, std::int32_t a, std::int32_t b, double atLeast)
{
    const auto n = static_cast<int>(ring.link.size());
    if (!ring.closed || n < 3) {
        return false;
    }
    for (std::size_t k = 0; k < ring.tets.size(); ++k) {
        // The face opposite link[k + 1], shared with the one before.
        const Tetra& x = tet(ring.tets[k]);
        const int i = indexOf(x.v, ring.link[(k + 1) % ring.link.size()]);
        if ((x.fixed >> static_cast<unsigned>(i) & 1U) != 0) {
            return false;
        }
    }
    const Vec3& pa = points[ix(a)];
    const Vec3& pb = points[ix(b)];
    const auto link = [&](int i) -> const Vec3& { return points[ix(ring.link[ix(i)])]; };
    std::vector<std::array<int, 3>> triangles;
    const double worst = triangulateLoop(
        n,
        [&](int i, int j, int k) {
            return std::min(tetraQuality(link(i), link(j), link(k), pb),
                            tetraQuality(link(i), link(k), link(j), pa));
        },
        triangles);
    if (!(worst > atLeast)) {
        return false;
    }
    std::vector<TetraNodes> made;
    made.reserve(2 * triangles.size());
    for (const auto& [i, j, k] : triangles) {
        made.push_back({ring.link[ix(i)], ring.link[ix(j)], ring.link[ix(k)], b});
        made.push_back({ring.link[ix(i)], ring.link[ix(k)], ring.link[ix(j)], a});
    }
    if (!std::ranges::all_of(made, [this](const TetraNodes& v) { return positive(v); })) {
        return false;
    }
    replace(ring.tets, made);
    return true;
}

bool TetraComplex::openFace(std::int32_t face, double atLeast)
{
    const Tetra& x = tet(face / 4);
    const std::int32_t other = x.n[ix(face % 4)];
    if (other < 0 || (x.fixed >> static_cast<unsigned>(face % 4) & 1U) != 0) {
        return false;
    }
    const auto f = faceOf(x.v, face % 4);
    const std::int32_t up = x.v[ix(face % 4)];
    const std::int32_t down = tet(other / 4).v[ix(other % 4)];
    // f counterclockwise about the edge from down to up.
    const std::array<TetraNodes, 3> made{
        {{down, up, f[0], f[1]}, {down, up, f[1], f[2]}, {down, up, f[2], f[0]}}};
    for (const TetraNodes& v : made) {
        if (!(tetraQuality(points[ix(v[0])], points[ix(v[1])], points[ix(v[2])], points[ix(v[3])]) >
              atLeast) ||
            !positive(v)) {
            return false;
        }
    }
    const std::array<std::int32_t, 2> old{face / 4, other / 4};
    replace(old, made);
    return true;
}

void TetraComplex::keepOnly(const std::vector<std::uint8_t>& keep)
{
    std::vector<std::int32_t> renumber(m_tets.size(), -1);
    std::vector<Tetra> kept;
    for (std::size_t t = 0; t < m_tets.size(); ++t) {
        if (m_tets[t].v[0] >= 0 && keep[t] != 0) {
            renumber[t] = static_cast<std::int32_t>(kept.size());
            kept.push_back(m_tets[t]);
        }
    }
    std::ranges::fill(m_tetOf, -1);
    for (std::size_t t = 0; t < kept.size(); ++t) {
        for (std::size_t i = 0; i < 4; ++i) {
            std::int32_t& n = kept[t].n[i];
            if (n >= 0) {
                const std::int32_t to = renumber[ix(n / 4)];
                n = to < 0 ? -1 : (4 * to) + (n % 4);
            }
            if (n < 0) {
                kept[t].fixed |= static_cast<std::uint8_t>(1U << i);
            }
            m_tetOf[ix(kept[t].v[i])] = static_cast<std::int32_t>(t);
        }
    }
    m_tets = std::move(kept);
    m_count = m_tets.size();
    m_free.clear();
    m_mark.assign(m_tets.size(), 0);
    m_stamp = 0;
}

std::int32_t TetraComplex::locate(const Vec3& p, std::int32_t from) const
{
    std::int32_t t = from;
    std::uint64_t turn = 1;
    const std::size_t most = (4 * m_tets.size()) + 64;
    for (std::size_t step = 0; step < most; ++step) {
        const Tetra& x = tet(t);
        turn = scrambled(turn);
        const auto first = static_cast<int>(turn & 3U);
        bool moved = false;
        for (int k = 0; k < 4 && !moved; ++k) {
            const int i = (first + k) % 4;
            const auto f = faceOf(x.v, i);
            if (orient3d(points[ix(f[0])], points[ix(f[1])], points[ix(f[2])], p) < 0.0) {
                if (x.n[ix(i)] < 0 || (x.fixed >> static_cast<unsigned>(i) & 1U) != 0) {
                    continue; // another face may still lead there
                }
                t = x.n[ix(i)] / 4;
                moved = true;
            }
        }
        if (!moved) {
            for (int i = 0; i < 4; ++i) {
                const auto f = faceOf(x.v, i);
                if (orient3d(points[ix(f[0])], points[ix(f[1])], points[ix(f[2])], p) < 0.0) {
                    return -1;
                }
            }
            return t;
        }
    }
    return -1;
}

void TetraComplex::collectShell()
{
    m_shell.clear();
    m_shellFixed.clear();
    for (const std::int32_t t : m_cavity) {
        const Tetra& x = tet(t);
        for (int i = 0; i < 4; ++i) {
            const std::int32_t n = x.n[ix(i)];
            const bool border = (x.fixed >> static_cast<unsigned>(i) & 1U) != 0;
            if (n < 0 || border || m_mark[ix(n / 4)] != m_stamp) {
                m_shell.push_back(faceOf(x.v, i));
                m_shellFixed.push_back(border || n < 0 ? 1 : 0);
            }
        }
    }
}

bool TetraComplex::findCavity(const Vec3& p, std::int32_t at)
{
    m_cavity.clear();
    const auto has = [&](std::int32_t t) {
        const TetraNodes& v = tet(t).v;
        return insphere(points[ix(v[0])], points[ix(v[1])], points[ix(v[2])], points[ix(v[3])], p) >
               0.0;
    };
    const std::uint32_t stamp = nextStamp();
    m_mark[ix(at)] = stamp;
    m_cavity.push_back(at);
    for (std::size_t k = 0; k < m_cavity.size(); ++k) {
        const Tetra& x = tet(m_cavity[k]);
        for (int i = 0; i < 4; ++i) {
            const std::int32_t n = x.n[ix(i)];
            if (n < 0 || (x.fixed >> static_cast<unsigned>(i) & 1U) != 0) {
                continue;
            }
            if (m_mark[ix(n / 4)] != stamp && has(n / 4)) {
                m_mark[ix(n / 4)] = stamp;
                m_cavity.push_back(n / 4);
            }
        }
    }
    for (;;) {
        collectShell();
        // Tetrahedra with a face of the outside that does not see p go.
        bool cut = false;
        for (const std::int32_t t : m_cavity) {
            const Tetra& x = tet(t);
            for (int i = 0; i < 4; ++i) {
                const std::int32_t n = x.n[ix(i)];
                const bool outside = n < 0 || (x.fixed >> static_cast<unsigned>(i) & 1U) != 0 ||
                                     m_mark[ix(n / 4)] != stamp;
                if (!outside) {
                    continue;
                }
                const auto f = faceOf(x.v, i);
                if (!(orient3d(points[ix(f[0])], points[ix(f[1])], points[ix(f[2])], p) > 0.0)) {
                    if (t == at) {
                        return false;
                    }
                    m_mark[ix(t)] = stamp - 1;
                    cut = true;
                    break;
                }
            }
        }
        if (!cut) {
            break;
        }
        // Only what is still joined to the one with p.
        std::vector<std::int32_t> joined{at};
        std::vector<std::int32_t> left;
        std::swap(left, m_cavity);
        std::vector<std::int32_t> inside;
        for (const std::int32_t t : left) {
            if (m_mark[ix(t)] == stamp) {
                inside.push_back(t);
            }
        }
        std::ranges::sort(inside);
        std::vector<std::uint8_t> reached(inside.size(), 0);
        const auto reach = [&](std::int32_t t) {
            const auto found = std::ranges::lower_bound(inside, t);
            if (found == inside.end() || *found != t) {
                return false;
            }
            auto& r = reached[ix(found - inside.begin())];
            if (r != 0) {
                return false;
            }
            r = 1;
            return true;
        };
        (void)reach(at);
        for (std::size_t k = 0; k < joined.size(); ++k) {
            const Tetra& x = tet(joined[k]);
            for (int i = 0; i < 4; ++i) {
                const std::int32_t n = x.n[ix(i)];
                if (n >= 0 && (x.fixed >> static_cast<unsigned>(i) & 1U) == 0 && reach(n / 4)) {
                    joined.push_back(n / 4);
                }
            }
        }
        for (std::size_t k = 0; k < inside.size(); ++k) {
            if (reached[k] == 0) {
                m_mark[ix(inside[k])] = stamp - 1;
            }
        }
        m_cavity = std::move(joined);
    }
    // No node of the cavity may be left without a tetrahedron.
    m_nodeMark.resize(points.size() + 1, 0);
    if (++m_nodeStamp == 0) {
        std::ranges::fill(m_nodeMark, 0U);
        m_nodeStamp = 1;
    }
    for (const auto& f : m_shell) {
        for (const std::int32_t node : f) {
            m_nodeMark[ix(node)] = m_nodeStamp;
        }
    }
    return std::ranges::all_of(m_cavity, [&](std::int32_t t) {
        return std::ranges::all_of(
            tet(t).v, [&](std::int32_t node) { return m_nodeMark[ix(node)] == m_nodeStamp; });
    });
}

void TetraComplex::fillCavity(std::int32_t node)
{
    m_fill.clear();
    for (const auto& f : m_shell) {
        m_fill.push_back({f[0], f[1], f[2], node});
    }
    const std::vector<std::int32_t> old = m_cavity;
    replace(old, m_fill);
}

bool TetraComplex::triangulate(const std::stop_token& stop)
{
    m_tets.clear();
    m_free.clear();
    m_count = 0;
    const std::size_t n = points.size();
    Vec3 low = Vec3::Constant(std::numeric_limits<double>::infinity());
    Vec3 high = -low;
    for (const Vec3& p : points) {
        low = low.cwiseMin(p);
        high = high.cwiseMax(p);
    }
    const Vec3 centre = 0.5 * (low + high);
    const double reach = 16.0 * std::max((high - low).norm(), 1e-300);
    points.emplace_back(centre + (reach * Vec3(1.0, 1.0, 1.0)));
    points.emplace_back(centre + (reach * Vec3(1.0, -1.0, -1.0)));
    points.emplace_back(centre + (reach * Vec3(-1.0, 1.0, -1.0)));
    points.emplace_back(centre + (reach * Vec3(-1.0, -1.0, 1.0)));
    m_tetOf.assign(points.size(), -1);
    const auto far = static_cast<std::int32_t>(n);
    TetraNodes first{far, far + 1, far + 2, far + 3};
    if (!positive(first)) {
        std::swap(first[2], first[3]);
    }
    (void)newTet(first);
    // In rounds of growing size, each along the curve.
    const double span = std::max((high - low).maxCoeff(), 1e-300);
    std::vector<std::pair<std::uint64_t, std::int32_t>> order(n);
    for (std::size_t i = 0; i < n; ++i) {
        std::uint64_t r = scrambled(i);
        std::uint64_t round = 15;
        while (round > 0 && (r & 1U) != 0) {
            r >>= 1U;
            --round;
        }
        order[i] = {(round << 60U) | (mortonOf((points[i] - low) / span) >> 4U),
                    static_cast<std::int32_t>(i)};
    }
    std::ranges::sort(order);
    std::int32_t last = 0;
    std::size_t done = 0;
    for (const auto& [key, node] : order) {
        // Often: with points on one sphere each insertion takes exact arithmetic.
        if (++done % 16 == 0 && stop.stop_requested()) {
            return false;
        }
        const Vec3 p = points[ix(node)];
        const std::int32_t at = locate(p, last);
        if (at < 0 || !findCavity(p, at)) {
            return false;
        }
        fillCavity(node);
        last = m_made.front();
    }
    return true;
}

} // namespace fem::mesher::detail
