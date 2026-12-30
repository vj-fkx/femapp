// Feature 022 (design §5.2, §5.6): the constrained Delaunay triangulation of
// a region in its plane (Bowyer-Watson insertion in a Hilbert order, the
// segments recovered by Sloan's edge flips, inside and outside by the parity
// of the loop segments crossed) and its Ruppert/Chew refinement
// (circumcentres, encroached segments split on their curve, concentric
// shells at acute corners, frozen runs never split).
// REQ-022-04, REQ-022-05, NFR-022-02, NFR-022-04.
// Feature 027 (design §5.5 step 3): the refinement in a metric
// (RefineOptions::metric). REQ-027-14, REQ-027-15.

#include "detail/cdt.hpp"

#include "detail/predicates.hpp"

#include <Eigen/Core>
#include <Eigen/LU>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <numbers>
#include <numeric>
#include <optional>
#include <utility>
#include <vector>

namespace fem::mesher::detail {

namespace {

using Tri = std::array<std::int32_t, 3>;

constexpr std::int32_t kNone = -1;
constexpr std::int32_t kSuperCount = 3;
constexpr std::size_t kNoEdge = 3;
constexpr std::size_t kCheckEvery = 4096;
constexpr double kSuperScale = 1e4;
constexpr double kAcuteAngle = std::numbers::pi / 3.0;
constexpr double kAngleSlack = 1e-12;
constexpr double kMinSizeFactor = 100.0;
constexpr double kShellMin = 0.25;
constexpr double kShellMax = 0.75;
// 027: the largest stretch ratio of a metric where the shape is refined.
constexpr double kMaxAnisotropy = 4.0;
constexpr std::uint32_t kHilbertSide = 1U << 16U;
constexpr double kHilbertMax = kHilbertSide - 1;

constexpr std::size_t next3(std::size_t k) noexcept
{
    return k == 2 ? 0 : k + 1;
}

constexpr std::size_t prev3(std::size_t k) noexcept
{
    return k == 0 ? 2 : k - 1;
}

constexpr std::size_t ix(std::int32_t i) noexcept
{
    return static_cast<std::size_t>(i);
}

bool oppositeSigns(double x, double y) noexcept
{
    return (x > 0.0 && y < 0.0) || (x < 0.0 && y > 0.0);
}

bool finite(const Vec2& p) noexcept
{
    return std::isfinite(p.x()) && std::isfinite(p.y());
}

// The distance along the Hilbert curve of a cell of a 2^16 grid.
std::uint64_t hilbert(std::uint32_t x, std::uint32_t y) noexcept
{
    std::uint64_t d = 0;
    for (std::uint32_t s = kHilbertSide / 2; s > 0; s /= 2) {
        const std::uint32_t rx = (x & s) != 0 ? 1U : 0U;
        const std::uint32_t ry = (y & s) != 0 ? 1U : 0U;
        d += static_cast<std::uint64_t>(s) * s * ((3U * rx) ^ ry);
        if (ry == 0) {
            if (rx == 1) {
                x = kHilbertSide - 1 - x;
                y = kHilbertSide - 1 - y;
            }
            std::swap(x, y);
        }
    }
    return d;
}

// A constraint segment: a piece of a run, split into two children when a
// point is put on it.
struct Seg
{
    std::int32_t a = kNone;
    std::int32_t b = kNone;
    std::int32_t run = kNone;
    std::int32_t root = kNone;  // the input segment it comes from
    std::int32_t alias = kNone; // the segment already on the same edge
    std::array<std::int32_t, 2> child{kNone, kNone};
    double atA = 0.0;
    double atB = 0.0;
    bool parity = false; // crossing it toggles inside and outside
    bool frozen = false;
    bool attached = false; // an edge of the triangulation
    bool stuck = false;    // can not be split
};

// The edge of triangle `tri` opposite its vertex `k`.
struct EdgeRef
{
    std::int32_t tri = kNone;
    std::size_t k = 0;
};

struct Walk
{
    std::int32_t tri = kNone;
    std::int32_t seg = kNone; // the constrained edge that stopped the walk
};

// A boundary edge of a cavity, a -> b counterclockwise around it.
struct CavityEdge
{
    std::int32_t a = kNone;
    std::int32_t b = kNone;
    std::int32_t outer = kNone;
    std::int32_t seg = kNone;
};

enum class Star : std::uint8_t { Ok, Duplicate, Bad };
enum class Recovery : std::uint8_t { Ok, Split, Crossing, Fail };

struct SegTask
{
    std::int32_t seg = kNone;
    bool force = false; // split even if no apex encroaches it now
};

struct TriTask
{
    std::int32_t tri = kNone;
    std::uint32_t version = 0;
};

class Cdt
{
public:
    Cdt(const CdtInput& input, const RefineOptions* refine)
        : m_input(input)
        , m_refine(refine)
    {}

    tl::expected<PlanarMesh, CdtError> run()
    {
        if (!setUp()) {
            return tl::unexpected(CdtError::Degenerate);
        }
        if (const auto error = insertInputPoints()) {
            return tl::unexpected(*error);
        }
        if (const auto error = recoverRuns()) {
            return tl::unexpected(*error);
        }
        classify();
        if (!anyInside()) {
            return tl::unexpected(CdtError::Degenerate);
        }
        if (m_refine != nullptr) {
            findAcute();
            if (const auto error = refine()) {
                return tl::unexpected(*error);
            }
        }
        return output();
    }

private:
    // --- Set-up -------------------------------------------------------------

    // Validates the input and merges the points closer than the tolerance
    // (REQ-022-04). The points keep their coordinates (no shift), so the
    // result is exactly the triangulation the exact predicates saw.
    bool setUp()
    {
        const auto& points = m_input.points;
        m_tol = std::max(m_input.tolerance, 0.0);
        if (points.size() < 3) {
            return false;
        }
        Vec2 lo = points.front();
        Vec2 hi = points.front();
        for (const Vec2& p : points) {
            if (!finite(p)) {
                return false;
            }
            lo = lo.cwiseMin(p);
            hi = hi.cwiseMax(p);
        }
        m_center = 0.5 * (lo + hi);
        m_extent = (hi - lo).maxCoeff();
        if (!(m_extent > 0.0)) {
            return false;
        }

        const std::size_t n = points.size();
        std::vector<std::size_t> parent(n);
        std::iota(parent.begin(), parent.end(), std::size_t{0});
        const auto find = [&parent](std::size_t i) {
            while (parent[i] != i) {
                parent[i] = parent[parent[i]];
                i = parent[i];
            }
            return i;
        };
        std::vector<std::size_t> order(n);
        std::iota(order.begin(), order.end(), std::size_t{0});
        std::ranges::sort(order, [&points](std::size_t i, std::size_t j) {
            return points[i].x() < points[j].x() || (points[i].x() == points[j].x() && i < j);
        });
        for (std::size_t ii = 0; ii < n; ++ii) {
            const std::size_t i = order[ii];
            for (std::size_t jj = ii + 1; jj < n && points[order[jj]].x() - points[i].x() <= m_tol;
                 ++jj) {
                const std::size_t j = order[jj];
                if ((points[j] - points[i]).norm() <= m_tol) {
                    const std::size_t ri = find(i);
                    const std::size_t rj = find(j);
                    parent[std::max(ri, rj)] = std::min(ri, rj);
                }
            }
        }

        const double far = kSuperScale * m_extent;
        m_pts.clear();
        for (const Vec2& p : {Vec2(-far, -far), Vec2(far, -far), Vec2(0.0, far)}) {
            addPoint(m_center + p);
        }
        m_distinct.assign(n, kNone);
        for (std::size_t i = 0; i < n; ++i) {
            if (find(i) == i) {
                const std::int32_t id = addPoint(points[i]);
                m_inputOf[ix(id)] = static_cast<std::int32_t>(i);
                m_distinct[i] = id;
            }
        }
        for (std::size_t i = 0; i < n; ++i) {
            m_distinct[i] = m_distinct[find(i)];
        }
        m_firstSteiner = static_cast<std::int32_t>(m_pts.size());
        if (m_firstSteiner - kSuperCount < 3) {
            return false;
        }

        bool anyLoop = false;
        for (std::size_t r = 0; r < m_input.runs.size(); ++r) {
            const CdtRun& run = m_input.runs[r];
            for (std::size_t i = 0; i < run.points.size(); ++i) {
                const std::int32_t p = run.points[i];
                if (p < 0 || ix(p) >= n) {
                    return false;
                }
                RunPlace& place = m_place[ix(m_distinct[ix(p)])];
                if (place.run < 0) {
                    place = RunPlace{.run = static_cast<std::int32_t>(r), .at = runAt(run, i)};
                }
            }
            anyLoop = anyLoop || (run.loop && run.points.size() >= 2);
        }
        return anyLoop;
    }

    static double runAt(const CdtRun& run, std::size_t i)
    {
        if (run.at.size() == run.points.size()) {
            return i < run.at.size() ? run.at[i] : run.atEnd;
        }
        return static_cast<double>(i);
    }

    std::int32_t addPoint(const Vec2& p)
    {
        const auto id = static_cast<std::int32_t>(m_pts.size());
        m_pts.push_back(p);
        m_place.push_back(RunPlace{});
        m_inputOf.push_back(kNone);
        m_cornerOf.push_back(kNone);
        m_rootOf.push_back(kNone);
        m_acute.push_back(0);
        m_vt.push_back(kNone);
        m_vmark.push_back(0);
        return id;
    }

    [[nodiscard]] std::size_t pointCount() const
    {
        return m_pts.size() - static_cast<std::size_t>(kSuperCount);
    }

    [[nodiscard]] const Vec2& pt(std::int32_t i) const { return m_pts[ix(i)]; }

    [[nodiscard]] bool stopRequested() const
    {
        return m_refine != nullptr && m_refine->stop.stop_requested();
    }

    // --- Triangles ----------------------------------------------------------

    std::int32_t newTri(std::int32_t a, std::int32_t b, std::int32_t c)
    {
        std::int32_t t = kNone;
        if (!m_free.empty()) {
            t = m_free.back();
            m_free.pop_back();
        } else {
            t = static_cast<std::int32_t>(m_v.size());
            m_v.emplace_back();
            m_n.emplace_back();
            m_s.emplace_back();
            m_ver.push_back(0);
            m_alive.push_back(0);
            m_inside.push_back(0);
            m_done.push_back(0);
            m_mark.push_back(0);
            m_mark2.push_back(0);
        }
        const std::size_t i = ix(t);
        m_v[i] = Tri{a, b, c};
        m_n[i] = Tri{kNone, kNone, kNone};
        m_s[i] = Tri{kNone, kNone, kNone};
        ++m_ver[i];
        m_alive[i] = 1;
        m_inside[i] = 0;
        m_done[i] = 0;
        m_vt[ix(a)] = t;
        m_vt[ix(b)] = t;
        m_vt[ix(c)] = t;
        m_touched.push_back(t);
        return t;
    }

    void killTri(std::int32_t t)
    {
        m_alive[ix(t)] = 0;
        ++m_ver[ix(t)];
        m_free.push_back(t);
    }

    [[nodiscard]] bool hasSuper(std::int32_t t) const
    {
        const Tri& v = m_v[ix(t)];
        return v[0] < kSuperCount || v[1] < kSuperCount || v[2] < kSuperCount;
    }

    [[nodiscard]] bool isDomain(std::int32_t t) const
    {
        return t >= 0 && m_alive[ix(t)] != 0 && m_inside[ix(t)] != 0 && !hasSuper(t);
    }

    [[nodiscard]] std::size_t indexOf(std::int32_t t, std::int32_t v) const
    {
        const Tri& tv = m_v[ix(t)];
        for (std::size_t k = 0; k < 3; ++k) {
            if (tv[k] == v) {
                return k;
            }
        }
        return kNoEdge;
    }

    // The index k of the edge p -> q of t (v[k+1] == p, v[k+2] == q).
    [[nodiscard]] std::size_t edgeIndex(std::int32_t t, std::int32_t p, std::int32_t q) const
    {
        const Tri& tv = m_v[ix(t)];
        for (std::size_t k = 0; k < 3; ++k) {
            if (tv[next3(k)] == p && tv[prev3(k)] == q) {
                return k;
            }
        }
        return kNoEdge;
    }

    [[nodiscard]] std::int32_t apexOf(std::int32_t t, std::int32_t p, std::int32_t q) const
    {
        for (const std::int32_t v : m_v[ix(t)]) {
            if (v != p && v != q) {
                return v;
            }
        }
        return kNone;
    }

    void setNeighbor(std::int32_t x, std::int32_t p, std::int32_t q, std::int32_t nt)
    {
        if (x < 0) {
            return;
        }
        const Tri& v = m_v[ix(x)];
        for (std::size_t k = 0; k < 3; ++k) {
            const std::int32_t a = v[next3(k)];
            const std::int32_t b = v[prev3(k)];
            if ((a == p && b == q) || (a == q && b == p)) {
                m_n[ix(x)][k] = nt;
                return;
            }
        }
    }

    // The triangle with the directed edge a -> b, rotating around a.
    [[nodiscard]] EdgeRef findDirected(std::int32_t a, std::int32_t b) const
    {
        const std::int32_t t0 = m_vt[ix(a)];
        if (t0 < 0) {
            return {};
        }
        const std::size_t limit = m_v.size() + 3;
        std::int32_t t = t0;
        bool open = false;
        for (std::size_t step = 0; step < limit; ++step) {
            const std::size_t i = indexOf(t, a);
            if (i == kNoEdge) {
                return {};
            }
            if (m_v[ix(t)][next3(i)] == b) {
                return EdgeRef{.tri = t, .k = prev3(i)};
            }
            const std::int32_t nt = m_n[ix(t)][next3(i)];
            if (nt < 0) {
                open = true;
                break;
            }
            if (nt == t0) {
                break;
            }
            t = nt;
        }
        if (open) {
            t = t0;
            for (std::size_t step = 0; step < limit; ++step) {
                const std::size_t i = indexOf(t, a);
                if (i == kNoEdge) {
                    return {};
                }
                if (m_v[ix(t)][next3(i)] == b) {
                    return EdgeRef{.tri = t, .k = prev3(i)};
                }
                const std::int32_t nt = m_n[ix(t)][prev3(i)];
                if (nt < 0 || nt == t0) {
                    break;
                }
                t = nt;
            }
        }
        return {};
    }

    // Flips the edge of t opposite its vertex k (not constrained).
    void flip(std::int32_t t, std::size_t k)
    {
        const Tri tv = m_v[ix(t)];
        const std::int32_t p = tv[k];
        const std::int32_t a = tv[next3(k)];
        const std::int32_t b = tv[prev3(k)];
        const std::int32_t u = m_n[ix(t)][k];
        const std::size_t m = u < 0 ? kNoEdge : edgeIndex(u, b, a);
        if (m == kNoEdge) {
            return;
        }
        const std::int32_t q = m_v[ix(u)][m];
        const std::int32_t tA = m_n[ix(t)][next3(k)];
        const std::int32_t sA = m_s[ix(t)][next3(k)];
        const std::int32_t tB = m_n[ix(t)][prev3(k)];
        const std::int32_t sB = m_s[ix(t)][prev3(k)];
        const std::int32_t uB = m_n[ix(u)][next3(m)];
        const std::int32_t suB = m_s[ix(u)][next3(m)];
        const std::int32_t uA = m_n[ix(u)][prev3(m)];
        const std::int32_t suA = m_s[ix(u)][prev3(m)];

        m_v[ix(t)] = Tri{p, a, q};
        m_n[ix(t)] = Tri{uB, u, tB};
        m_s[ix(t)] = Tri{suB, kNone, sB};
        m_v[ix(u)] = Tri{q, b, p};
        m_n[ix(u)] = Tri{tA, t, uA};
        m_s[ix(u)] = Tri{sA, kNone, suA};
        setNeighbor(uB, a, q, t);
        setNeighbor(tA, b, p, u);
        m_vt[ix(p)] = t;
        m_vt[ix(a)] = t;
        m_vt[ix(q)] = t;
        m_vt[ix(b)] = u;
        for (const std::int32_t x : {t, u}) {
            ++m_ver[ix(x)];
            m_done[ix(x)] = 0;
            m_touched.push_back(x);
        }
    }

    // --- Point location -----------------------------------------------------

    [[nodiscard]] Vec2 centroid(std::int32_t t) const
    {
        const Tri& v = m_v[ix(t)];
        return (pt(v[0]) + pt(v[1]) + pt(v[2])) / 3.0;
    }

    [[nodiscard]] bool contains(std::int32_t t, const Vec2& q) const
    {
        const Tri& v = m_v[ix(t)];
        for (std::size_t k = 0; k < 3; ++k) {
            if (orient2d(pt(v[next3(k)]), pt(v[prev3(k)]), q) < 0.0) {
                return false;
            }
        }
        return true;
    }

    [[nodiscard]] std::int32_t scan(const Vec2& q) const
    {
        for (std::size_t t = 0; t < m_v.size(); ++t) {
            const auto ti = static_cast<std::int32_t>(t);
            if (m_alive[t] != 0 && contains(ti, q)) {
                return ti;
            }
        }
        return kNone;
    }

    [[nodiscard]] std::int32_t anyAlive() const
    {
        for (std::size_t t = 0; t < m_v.size(); ++t) {
            if (m_alive[t] != 0) {
                return static_cast<std::int32_t>(t);
            }
        }
        return kNone;
    }

    // A visibility walk, its first edge turning with the step (no cycles in
    // a constrained triangulation), then a scan.
    [[nodiscard]] std::int32_t visibilityWalk(std::int32_t t, const Vec2& q) const
    {
        const std::size_t limit = 4 * m_v.size() + 64;
        for (std::size_t step = 0; step < limit && t >= 0; ++step) {
            const Tri& v = m_v[ix(t)];
            std::int32_t next = kNone;
            bool moved = false;
            for (std::size_t kk = 0; kk < 3 && !moved; ++kk) {
                const std::size_t k = (kk + step) % 3;
                if (orient2d(pt(v[next3(k)]), pt(v[prev3(k)]), q) < 0.0) {
                    next = m_n[ix(t)][k];
                    moved = true;
                }
            }
            if (!moved) {
                return t;
            }
            t = next;
        }
        return t < 0 ? kNone : scan(q);
    }

    // The triangle holding q by a straight walk from the centroid of
    // `start`; with `stopAtSegment`, the first constrained edge crossed.
    [[nodiscard]] Walk locate(std::int32_t start, const Vec2& q, bool stopAtSegment) const
    {
        if (start < 0 || m_alive[ix(start)] == 0) {
            start = anyAlive();
        }
        std::int32_t t = start;
        const Vec2 g = centroid(t);
        const std::size_t limit = 4 * m_v.size() + 64;
        for (std::size_t step = 0; step < limit; ++step) {
            const Tri& v = m_v[ix(t)];
            std::size_t exit = kNoEdge;
            bool inside = true;
            for (std::size_t k = 0; k < 3; ++k) {
                const Vec2& a = pt(v[next3(k)]);
                const Vec2& b = pt(v[prev3(k)]);
                if (orient2d(a, b, q) < 0.0) {
                    inside = false;
                    if (exit == kNoEdge && orient2d(g, q, a) <= 0.0 && orient2d(g, q, b) >= 0.0) {
                        exit = k;
                    }
                }
            }
            if (inside) {
                return Walk{.tri = t, .seg = kNone};
            }
            if (exit == kNoEdge) {
                break;
            }
            if (stopAtSegment && m_s[ix(t)][exit] >= 0) {
                return Walk{.tri = t, .seg = m_s[ix(t)][exit]};
            }
            const std::int32_t nt = m_n[ix(t)][exit];
            if (nt < 0) {
                return {};
            }
            t = nt;
        }
        return Walk{.tri = visibilityWalk(t, q), .seg = kNone};
    }

    // --- Insertion (Bowyer-Watson, constrained) -----------------------------

    [[nodiscard]] double inCircle(std::int32_t t, const Vec2& q) const
    {
        const Tri& v = m_v[ix(t)];
        return incircle(pt(v[0]), pt(v[1]), pt(v[2]), q);
    }

    // The triangles whose circumcircle holds q, from t0, not across
    // constrained edges, and their boundary.
    void computeCavity(std::int32_t t0, const Vec2& q)
    {
        m_cavity.clear();
        m_boundary.clear();
        ++m_stamp;
        m_mark[ix(t0)] = m_stamp;
        m_cavity.push_back(t0);
        for (std::size_t c = 0; c < m_cavity.size(); ++c) {
            const std::int32_t t = m_cavity[c];
            for (std::size_t k = 0; k < 3; ++k) {
                const std::int32_t x = m_n[ix(t)][k];
                if (x >= 0 && m_s[ix(t)][k] < 0 && m_mark[ix(x)] != m_stamp &&
                    inCircle(x, q) > 0.0) {
                    m_mark[ix(x)] = m_stamp;
                    m_cavity.push_back(x);
                }
            }
        }
        for (const std::int32_t t : m_cavity) {
            const Tri& v = m_v[ix(t)];
            for (std::size_t k = 0; k < 3; ++k) {
                const std::int32_t x = m_n[ix(t)][k];
                if (x < 0 || m_mark[ix(x)] != m_stamp || m_s[ix(t)][k] >= 0) {
                    m_boundary.push_back(CavityEdge{
                        .a = v[next3(k)], .b = v[prev3(k)], .outer = x, .seg = m_s[ix(t)][k]});
                }
            }
        }
    }

    // Whether the cavity is star-shaped from q, every vertex of it on its
    // boundary, and q no existing vertex.
    Star checkStar(const Vec2& q)
    {
        for (const std::int32_t t : m_cavity) {
            for (const std::int32_t v : m_v[ix(t)]) {
                if ((pt(v) - q).norm() <= m_tol) {
                    return Star::Duplicate;
                }
            }
        }
        ++m_vstamp;
        for (const CavityEdge& e : m_boundary) {
            if (!(orient2d(pt(e.a), pt(e.b), q) > 0.0)) {
                return Star::Bad;
            }
            m_vmark[ix(e.a)] = m_vstamp;
            m_vmark[ix(e.b)] = m_vstamp;
        }
        for (const std::int32_t t : m_cavity) {
            for (const std::int32_t v : m_v[ix(t)]) {
                if (m_vmark[ix(v)] != m_vstamp) {
                    return Star::Bad;
                }
            }
        }
        return Star::Ok;
    }

    // Replaces the cavity by the fan of the new vertex `id`.
    void commit(std::int32_t id)
    {
        for (const std::int32_t t : m_cavity) {
            killTri(t);
        }
        m_fan.clear();
        for (const CavityEdge& e : m_boundary) {
            const std::int32_t nt = newTri(id, e.a, e.b);
            m_n[ix(nt)][0] = e.outer;
            m_s[ix(nt)][0] = e.seg;
            setNeighbor(e.outer, e.a, e.b, nt);
            m_fan.emplace_back(e.a, nt);
        }
        std::ranges::sort(m_fan);
        for (const auto& [a, nt] : m_fan) {
            const std::int32_t b = m_v[ix(nt)][2];
            const auto it =
                std::ranges::lower_bound(m_fan, std::pair<std::int32_t, std::int32_t>{b, kNone});
            if (it != m_fan.end() && it->first == b) {
                m_n[ix(nt)][1] = it->second;
                m_n[ix(it->second)][2] = nt;
            }
        }
        if (!m_fan.empty()) {
            m_vt[ix(id)] = m_fan.front().second;
            m_last = m_fan.front().second;
        }
    }

    std::optional<CdtError> insertInputPoints()
    {
        m_v.clear();
        const std::int32_t t0 = newTri(0, 1, 2);
        m_last = t0;
        std::vector<std::pair<std::uint64_t, std::int32_t>> order;
        order.reserve(ix(m_firstSteiner - kSuperCount));
        const double half = 0.5 * m_extent;
        const double scale = static_cast<double>(kHilbertSide - 1) / m_extent;
        for (std::int32_t id = kSuperCount; id < m_firstSteiner; ++id) {
            const Vec2 p = pt(id) - m_center;
            const auto hx =
                static_cast<std::uint32_t>(std::clamp((p.x() + half) * scale, 0.0, kHilbertMax));
            const auto hy =
                static_cast<std::uint32_t>(std::clamp((p.y() + half) * scale, 0.0, kHilbertMax));
            order.emplace_back(hilbert(hx, hy), id);
        }
        std::ranges::sort(order);
        std::size_t ops = 0;
        for (const auto& [key, id] : order) {
            if (++ops % kCheckEvery == 0 && stopRequested()) {
                return CdtError::Cancelled;
            }
            const Vec2& p = pt(id);
            Walk w = locate(m_last, p, false);
            if (w.tri < 0) {
                w.tri = scan(p);
            }
            if (w.tri < 0) {
                return CdtError::Degenerate;
            }
            computeCavity(w.tri, p);
            if (checkStar(p) != Star::Ok) {
                return CdtError::Degenerate;
            }
            commit(id);
        }
        return std::nullopt;
    }

    // --- Constraints (Sloan 1993) -------------------------------------------

    std::int32_t addSeg(const Seg& s)
    {
        const auto id = static_cast<std::int32_t>(m_segs.size());
        m_segs.push_back(s);
        return id;
    }

    // The two halves of segment `sid` at its vertex m, parameter atM.
    std::pair<std::int32_t, std::int32_t> makeChildren(std::int32_t sid, std::int32_t m, double atM)
    {
        Seg c0 = m_segs[ix(sid)];
        c0.child = {kNone, kNone};
        c0.alias = kNone;
        c0.attached = false;
        c0.stuck = false;
        Seg c1 = c0;
        c0.b = m;
        c0.atB = atM;
        c1.a = m;
        c1.atA = atM;
        const std::int32_t i0 = addSeg(c0);
        const std::int32_t i1 = addSeg(c1);
        m_segs[ix(sid)].child = {i0, i1};
        m_segs[ix(sid)].attached = false;
        return {i0, i1};
    }

    // Splits segment `sid` at the existing vertex x lying on it.
    std::pair<std::int32_t, std::int32_t> splitAtVertex(std::int32_t sid, std::int32_t x)
    {
        const Seg s = m_segs[ix(sid)];
        const Vec2 d = pt(s.b) - pt(s.a);
        const double f = std::clamp((pt(x) - pt(s.a)).dot(d) / d.squaredNorm(), 0.0, 1.0);
        const double atX = s.atA + f * (s.atB - s.atA);
        if (m_place[ix(x)].run < 0) {
            m_place[ix(x)] = RunPlace{.run = s.run, .at = atX};
        }
        return makeChildren(sid, x, atX);
    }

    void setEdgeSeg(std::int32_t a, std::int32_t b, std::int32_t sid)
    {
        const EdgeRef e = findDirected(a, b);
        if (e.tri < 0) {
            return;
        }
        m_s[ix(e.tri)][e.k] = sid;
        const std::int32_t nb = m_n[ix(e.tri)][e.k];
        if (nb >= 0) {
            const std::size_t kk = edgeIndex(nb, b, a);
            if (kk != kNoEdge) {
                m_s[ix(nb)][kk] = sid;
            }
        }
    }

    // Marks the existing edge of segment `sid`; a second segment on the same
    // edge becomes an alias of the first (both frozen, parities combined).
    void attach(std::int32_t sid)
    {
        Seg& s = m_segs[ix(sid)];
        const EdgeRef e = findDirected(s.a, s.b);
        const std::int32_t existing = m_s[ix(e.tri)][e.k];
        if (existing >= 0 && existing != sid) {
            s.alias = existing;
            s.frozen = true;
            Seg& first = m_segs[ix(existing)];
            first.parity = first.parity != s.parity;
            first.frozen = true;
            return;
        }
        setEdgeSeg(s.a, s.b, sid);
        s.attached = true;
    }

    // Recovers one segment: Ok when attached, Split with the vertex x lying
    // on it, Crossing when a constrained edge crosses it.
    Recovery recoverOne(std::int32_t sid, std::int32_t& x)
    {
        const std::int32_t a = m_segs[ix(sid)].a;
        const std::int32_t b = m_segs[ix(sid)].b;
        if (findDirected(a, b).tri >= 0) {
            attach(sid);
            return Recovery::Ok;
        }
        const Vec2& pa = pt(a);
        const Vec2& pb = pt(b);

        // The triangle around a that the segment leaves through.
        std::int32_t t = m_vt[ix(a)];
        std::size_t k = kNoEdge;
        std::int32_t right = kNone;
        std::int32_t left = kNone;
        const std::int32_t t0 = t;
        for (std::size_t step = 0; step < m_v.size() + 3 && t >= 0; ++step) {
            const std::size_t i = indexOf(t, a);
            if (i == kNoEdge) {
                return Recovery::Fail;
            }
            const std::int32_t p = m_v[ix(t)][next3(i)];
            const std::int32_t q = m_v[ix(t)][prev3(i)];
            const double op = orient2d(pa, pt(p), pb);
            const double oq = orient2d(pa, pt(q), pb);
            if (op == 0.0 && (pt(p) - pa).dot(pb - pa) > 0.0) {
                x = p;
                return Recovery::Split;
            }
            if (oq == 0.0 && (pt(q) - pa).dot(pb - pa) > 0.0) {
                x = q;
                return Recovery::Split;
            }
            if (op > 0.0 && oq < 0.0) {
                k = i;
                right = p;
                left = q;
                break;
            }
            t = m_n[ix(t)][next3(i)];
            if (t == t0) {
                break;
            }
        }
        if (k == kNoEdge) {
            return Recovery::Fail;
        }

        // The edges it crosses.
        std::vector<std::pair<std::int32_t, std::int32_t>> crossed;
        for (std::size_t step = 0;; ++step) {
            if (step > m_v.size() + 3) {
                return Recovery::Fail;
            }
            if (m_s[ix(t)][k] >= 0) {
                return Recovery::Crossing;
            }
            crossed.emplace_back(right, left);
            const std::int32_t nt = m_n[ix(t)][k];
            if (nt < 0) {
                return Recovery::Fail;
            }
            const std::int32_t v = apexOf(nt, right, left);
            if (v == b) {
                break;
            }
            if (v == kNone) {
                return Recovery::Fail;
            }
            const double o = orient2d(pa, pb, pt(v));
            if (o == 0.0) {
                x = v;
                return Recovery::Split;
            }
            if (o > 0.0) {
                k = indexOf(nt, left);
                left = v;
            } else {
                k = indexOf(nt, right);
                right = v;
            }
            if (k == kNoEdge) {
                return Recovery::Fail;
            }
            t = nt;
        }

        // Flip them away.
        std::deque<std::pair<std::int32_t, std::int32_t>> queue(crossed.begin(), crossed.end());
        std::vector<std::pair<std::int32_t, std::int32_t>> fresh;
        const std::size_t limit = 64 * (crossed.size() + 1) * (crossed.size() + 1) + 1024;
        for (std::size_t guard = 0; !queue.empty(); ++guard) {
            if (guard > limit) {
                return Recovery::Fail;
            }
            const auto [u, w] = queue.front();
            queue.pop_front();
            const EdgeRef e = findDirected(u, w);
            if (e.tri < 0) {
                return Recovery::Fail;
            }
            const std::int32_t p = m_v[ix(e.tri)][e.k];
            const std::int32_t nb = m_n[ix(e.tri)][e.k];
            if (nb < 0) {
                return Recovery::Fail;
            }
            const std::int32_t q = apexOf(nb, u, w);
            if (q == kNone) {
                return Recovery::Fail;
            }
            if (!oppositeSigns(orient2d(pt(p), pt(q), pt(u)), orient2d(pt(p), pt(q), pt(w)))) {
                queue.emplace_back(u, w);
                continue;
            }
            flip(e.tri, e.k);
            if (p != a && p != b && q != a && q != b &&
                oppositeSigns(orient2d(pa, pb, pt(p)), orient2d(pa, pb, pt(q)))) {
                queue.emplace_back(p, q);
            } else {
                fresh.emplace_back(p, q);
            }
        }
        attach(sid);
        legalize(fresh);
        return Recovery::Ok;
    }

    // Lawson's flips from the given edges until all are constrained Delaunay.
    void legalize(const std::vector<std::pair<std::int32_t, std::int32_t>>& edges)
    {
        std::deque<std::pair<std::int32_t, std::int32_t>> queue(edges.begin(), edges.end());
        const std::size_t limit = 1024 * (edges.size() + 1) + 16 * m_v.size();
        for (std::size_t guard = 0; !queue.empty() && guard < limit; ++guard) {
            const auto [u, w] = queue.front();
            queue.pop_front();
            const EdgeRef e = findDirected(u, w);
            if (e.tri < 0 || m_s[ix(e.tri)][e.k] >= 0) {
                continue;
            }
            const std::int32_t nb = m_n[ix(e.tri)][e.k];
            if (nb < 0) {
                continue;
            }
            const std::int32_t q = apexOf(nb, u, w);
            if (q == kNone || !(inCircle(e.tri, pt(q)) > 0.0)) {
                continue;
            }
            const std::int32_t p = m_v[ix(e.tri)][e.k];
            flip(e.tri, e.k);
            queue.emplace_back(p, u);
            queue.emplace_back(u, q);
            queue.emplace_back(q, w);
            queue.emplace_back(w, p);
        }
    }

    Recovery recover(std::int32_t sid)
    {
        std::vector<std::int32_t> stack{sid};
        while (!stack.empty()) {
            const std::int32_t s = stack.back();
            stack.pop_back();
            std::int32_t x = kNone;
            switch (recoverOne(s, x)) {
            case Recovery::Ok:
                break;
            case Recovery::Split: {
                const auto [c0, c1] = splitAtVertex(s, x);
                stack.push_back(c1);
                stack.push_back(c0);
                break;
            }
            case Recovery::Crossing:
                return Recovery::Crossing;
            case Recovery::Fail:
                return Recovery::Fail;
            }
        }
        return Recovery::Ok;
    }

    std::optional<CdtError> recoverRuns()
    {
        m_runRoots.assign(m_input.runs.size(), {});
        for (std::size_t r = 0; r < m_input.runs.size(); ++r) {
            const CdtRun& run = m_input.runs[r];
            const std::size_t n = run.points.size();
            if (n < 2) {
                continue;
            }
            const std::size_t count = run.closed ? n : n - 1;
            for (std::size_t i = 0; i < count; ++i) {
                const std::size_t j = (i + 1) % n;
                Seg s;
                s.a = m_distinct[ix(run.points[i])];
                s.b = m_distinct[ix(run.points[j])];
                if (s.a == s.b) {
                    continue;
                }
                s.run = static_cast<std::int32_t>(r);
                s.atA = runAt(run, i);
                s.atB = i + 1 < n            ? runAt(run, i + 1)
                        : run.at.size() == n ? run.atEnd
                                             : static_cast<double>(n);
                s.parity = run.loop;
                s.frozen = run.frozen;
                const std::int32_t id = addSeg(s);
                m_segs[ix(id)].root = id;
                m_runRoots[r].push_back(id);
            }
        }
        for (const auto& roots : m_runRoots) {
            for (const std::int32_t sid : roots) {
                const Recovery rec = recover(sid);
                if (rec == Recovery::Crossing) {
                    return CdtError::CrossingConstraints;
                }
                if (rec == Recovery::Fail) {
                    return CdtError::Degenerate;
                }
            }
        }
        return std::nullopt;
    }

    // --- Inside and outside -------------------------------------------------

    [[nodiscard]] bool crossToggles(std::int32_t t, std::size_t k) const
    {
        const std::int32_t s = m_s[ix(t)][k];
        return s >= 0 && m_segs[ix(s)].parity;
    }

    void setInside(std::int32_t t, bool inside)
    {
        m_inside[ix(t)] = inside && !hasSuper(t) ? 1 : 0;
    }

    // The parity of loop segments crossed from the enclosing triangle.
    void classify()
    {
        ++m_stamp;
        std::int32_t start = m_vt[0];
        if (start < 0 || m_alive[ix(start)] == 0) {
            start = anyAlive();
        }
        std::vector<std::pair<std::int32_t, bool>> stack{{start, false}};
        m_mark[ix(start)] = m_stamp;
        while (!stack.empty()) {
            const auto [t, in] = stack.back();
            stack.pop_back();
            setInside(t, in);
            for (std::size_t k = 0; k < 3; ++k) {
                const std::int32_t x = m_n[ix(t)][k];
                if (x >= 0 && m_mark[ix(x)] != m_stamp) {
                    m_mark[ix(x)] = m_stamp;
                    stack.emplace_back(x, in != crossToggles(t, k));
                }
            }
        }
    }

    // Classifies the touched triangles from their untouched neighbours.
    void reclassifyLocal()
    {
        ++m_stamp;
        std::vector<std::int32_t> set;
        for (const std::int32_t t : m_touched) {
            if (m_alive[ix(t)] != 0 && m_mark[ix(t)] != m_stamp) {
                m_mark[ix(t)] = m_stamp;
                set.push_back(t);
            }
        }
        std::vector<std::int32_t> queue;
        queue.reserve(set.size());
        for (const std::int32_t t : set) {
            for (std::size_t k = 0; k < 3; ++k) {
                const std::int32_t x = m_n[ix(t)][k];
                if (x >= 0 && m_mark[ix(x)] != m_stamp) {
                    const bool in = (m_inside[ix(x)] != 0) != crossToggles(t, k);
                    setInside(t, in);
                    m_mark2[ix(t)] = m_stamp;
                    queue.push_back(t);
                    break;
                }
            }
        }
        for (std::size_t q = 0; q < queue.size(); ++q) {
            const std::int32_t t = queue[q];
            const bool in = m_inside[ix(t)] != 0;
            for (std::size_t k = 0; k < 3; ++k) {
                const std::int32_t x = m_n[ix(t)][k];
                if (x >= 0 && m_mark[ix(x)] == m_stamp && m_mark2[ix(x)] != m_stamp) {
                    setInside(x, in != crossToggles(t, k));
                    m_mark2[ix(x)] = m_stamp;
                    queue.push_back(x);
                }
            }
        }
        if (queue.size() != set.size()) {
            classify();
        }
    }

    [[nodiscard]] bool anyInside() const
    {
        for (std::size_t t = 0; t < m_v.size(); ++t) {
            if (isDomain(static_cast<std::int32_t>(t))) {
                return true;
            }
        }
        return false;
    }

    // --- Refinement (Ruppert/Chew) ------------------------------------------

    // The input vertices where two constrained edges make a sector of the
    // domain under 60 degrees (REQ-022-05).
    void findAcute()
    {
        std::vector<std::pair<std::int32_t, std::size_t>> ring;
        for (std::int32_t v = kSuperCount; v < m_firstSteiner; ++v) {
            ring.clear();
            const std::int32_t t0 = m_vt[ix(v)];
            std::int32_t t = t0;
            for (std::size_t step = 0; step < m_v.size() + 3 && t >= 0; ++step) {
                const std::size_t i = indexOf(t, v);
                if (i == kNoEdge) {
                    break;
                }
                ring.emplace_back(t, i);
                t = m_n[ix(t)][next3(i)];
                if (t == t0) {
                    break;
                }
            }
            if (t != t0 || ring.empty()) {
                continue;
            }
            const std::size_t n = ring.size();
            std::size_t j0 = n;
            for (std::size_t j = 0; j < n; ++j) {
                if (m_s[ix(ring[j].first)][next3(ring[j].second)] >= 0) {
                    j0 = j;
                    break;
                }
            }
            if (j0 == n) {
                continue;
            }
            double sum = 0.0;
            bool allInside = true;
            // 027: the angles in the metric of the corner.
            const bool metric = hasMetric();
            const Eigen::Matrix2d m = metric ? metricAt(pt(v)) : Eigen::Matrix2d::Identity();
            const double stretch = metric ? std::sqrt(std::max(0.0, m.determinant())) : 1.0;
            for (std::size_t step = 1; step <= n; ++step) {
                const auto [tt, i] = ring[(j0 + step) % n];
                const Vec2 e1 = pt(m_v[ix(tt)][next3(i)]) - pt(v);
                const Vec2 e2 = pt(m_v[ix(tt)][prev3(i)]) - pt(v);
                if (metric) {
                    sum +=
                        std::atan2(stretch * (e1.x() * e2.y() - e1.y() * e2.x()), e1.dot(m * e2));
                } else {
                    sum += std::atan2(e1.x() * e2.y() - e1.y() * e2.x(), e1.dot(e2));
                }
                allInside = allInside && isDomain(tt);
                if (m_s[ix(tt)][next3(i)] >= 0) {
                    if (allInside && sum < kAcuteAngle - kAngleSlack) {
                        m_acute[ix(v)] = 1;
                        m_cornerOf[ix(v)] = v;
                    }
                    sum = 0.0;
                    allInside = true;
                }
            }
        }
    }

    [[nodiscard]] double segLength(std::int32_t sid) const
    {
        const Seg& s = m_segs[ix(sid)];
        if (hasMetric()) {
            return metricNorm(metricAt(0.5 * (pt(s.a) + pt(s.b))), pt(s.b) - pt(s.a));
        }
        return (pt(s.b) - pt(s.a)).norm();
    }

    // The split fraction: a power-of-two distance from an acute end
    // (concentric shells), else the middle.
    [[nodiscard]] double splitFraction(std::int32_t sid) const
    {
        const Seg& s = m_segs[ix(sid)];
        const bool acuteA = m_acute[ix(s.a)] != 0;
        const bool acuteB = m_acute[ix(s.b)] != 0;
        if (acuteA == acuteB) {
            return 0.5;
        }
        const double length = segLength(sid);
        const double d = std::exp2(std::round(std::log2(0.5 * length)));
        const double f = std::clamp(d / length, kShellMin, kShellMax);
        return acuteA ? f : 1.0 - f;
    }

    [[nodiscard]] bool splittable(std::int32_t sid) const
    {
        const Seg& s = m_segs[ix(sid)];
        if (s.child[0] >= 0 || s.alias >= 0 || !s.attached || s.frozen || s.stuck) {
            return false;
        }
        const double f = splitFraction(sid);
        return segLength(sid) * std::min(f, 1.0 - f) >= m_minSize;
    }

    // p inside the diametral circle of the segment.
    [[nodiscard]] bool encroachesBy(std::int32_t sid, const Vec2& p) const
    {
        const Seg& s = m_segs[ix(sid)];
        if (hasMetric()) {
            if (m_input.runs[ix(s.run)].degenerate) {
                return false;
            }
            const Eigen::Matrix2d m = metricAt(0.5 * (pt(s.a) + pt(s.b)));
            return (pt(s.a) - p).dot(m * (pt(s.b) - p)) < 0.0;
        }
        return (pt(s.a) - p).dot(pt(s.b) - p) < 0.0;
    }

    // An apex of a domain triangle on the segment encroaches it.
    [[nodiscard]] bool encroached(std::int32_t sid) const
    {
        const Seg& s = m_segs[ix(sid)];
        const EdgeRef e = findDirected(s.a, s.b);
        if (e.tri < 0) {
            return false;
        }
        for (const std::int32_t t : {e.tri, m_n[ix(e.tri)][e.k]}) {
            if (isDomain(t) && encroachesBy(sid, pt(apexOf(t, s.a, s.b)))) {
                return true;
            }
        }
        return false;
    }

    // A skinny triangle whose shortest edge joins two segments leaving the
    // same acute corner: its small angle comes from the input.
    [[nodiscard]] bool cornerSkinny(std::int32_t u, std::int32_t w) const
    {
        const std::int32_t cu = m_cornerOf[ix(u)];
        return cu != kNone && cu == m_cornerOf[ix(w)] && m_rootOf[ix(u)] != m_rootOf[ix(w)];
    }

    // Whether triangle t must be split, and its circumcentre c.
    bool needsSplit(std::int32_t t, Vec2& c) const
    {
        if (hasMetric()) {
            return needsSplitInMetric(t, c);
        }
        const Tri& v = m_v[ix(t)];
        const Vec2& pa = pt(v[0]);
        const Vec2 b = pt(v[1]) - pa;
        const Vec2 d = pt(v[2]) - pa;
        const double det = 2.0 * (b.x() * d.y() - b.y() * d.x());
        if (!(det > 0.0)) {
            return false;
        }
        const double b2 = b.squaredNorm();
        const double d2 = d.squaredNorm();
        const Vec2 u((d.y() * b2 - b.y() * d2) / det, (b.x() * d2 - d.x() * b2) / det);
        c = pa + u;
        const double radius = u.norm();
        if (!finite(c) || radius < m_minSize) {
            return false;
        }
        bool big = false;
        if (m_refine->size) {
            const double h = m_refine->size(c);
            big = h > 0.0 && radius > m_refine->sizeFactor * h / std::numbers::sqrt3;
        }
        if (big) {
            return true;
        }
        if (m_acute[ix(v[0])] != 0 || m_acute[ix(v[1])] != 0 || m_acute[ix(v[2])] != 0) {
            return false;
        }
        std::size_t shortest = 0;
        double lmin = std::numeric_limits<double>::infinity();
        for (std::size_t k = 0; k < 3; ++k) {
            const double l = (pt(v[next3(k)]) - pt(v[prev3(k)])).norm();
            if (l < lmin) {
                lmin = l;
                shortest = k;
            }
        }
        if (!(radius > m_refine->maxRatio * lmin)) {
            return false;
        }
        return !cornerSkinny(v[next3(shortest)], v[prev3(shortest)]);
    }

    // --- Refinement in a metric (027) ----------------------------------------

    [[nodiscard]] bool hasMetric() const
    {
        return m_refine != nullptr && static_cast<bool>(m_refine->metric);
    }

    [[nodiscard]] Eigen::Matrix2d metricAt(const Vec2& p) const { return m_refine->metric(p); }

    [[nodiscard]] static double metricNorm(const Eigen::Matrix2d& m, const Vec2& d)
    {
        return std::sqrt(std::max(0.0, d.dot(m * d)));
    }

    // Whether triangle t has an edge on a degenerate run (a pole).
    [[nodiscard]] bool onPole(std::int32_t t) const
    {
        for (const std::int32_t sid : m_s[ix(t)]) {
            if (sid >= 0 && m_input.runs[ix(m_segs[ix(sid)].run)].degenerate) {
                return true;
            }
        }
        return false;
    }

    // needsSplit in the metric of the centroid of t (design §5.5 step 3):
    // the circumcentre, circumradius, shortest edge and size measured there.
    // The point is the circumcentre in the metric when it lies strictly
    // inside the Euclidean circumcircle of t (so that the insertion removes
    // t); else the Euclidean circumcentre when t is too big, or skinny in the
    // plane too; else t stays, for the caller's own pass.
    bool needsSplitInMetric(std::int32_t t, Vec2& c) const
    {
        const Tri& v = m_v[ix(t)];
        const Vec2& pa = pt(v[0]);
        const Vec2 b = pt(v[1]) - pa;
        const Vec2 d = pt(v[2]) - pa;
        if (!(b.x() * d.y() - b.y() * d.x() > 0.0)) {
            return false;
        }
        const Eigen::Matrix2d m = metricAt(centroid(t));
        // Where the metric is too anisotropic (near a pole), the Euclidean
        // connectivity can not give good shapes in it, and the circumradius
        // of a flat triangle says nothing of its size: there the longest
        // edge is split at its middle when over the size, and the shape is
        // the caller's.
        const double half = 0.5 * m.trace();
        const double root = std::sqrt(std::max(0.0, (half * half) - m.determinant()));
        const bool isotropic =
            half - root > 0.0 && half + root <= kMaxAnisotropy * kMaxAnisotropy * (half - root);
        if (!isotropic) {
            if (!m_refine->size) {
                return false;
            }
            std::size_t longest = 0;
            double lmax = -1.0;
            for (std::size_t k = 0; k < 3; ++k) {
                const double l = metricNorm(m, pt(v[next3(k)]) - pt(v[prev3(k)]));
                if (l > lmax) {
                    lmax = l;
                    longest = k;
                }
            }
            c = 0.5 * (pt(v[next3(longest)]) + pt(v[prev3(longest)]));
            const double h = m_refine->size(c);
            return finite(c) && h > 0.0 && lmax > m_refine->sizeFactor * h &&
                   0.5 * lmax >= m_minSize;
        }
        const Vec2 mb = m * b;
        const Vec2 md = m * d;
        const double det = 2.0 * (mb.x() * md.y() - mb.y() * md.x());
        if (!(std::abs(det) > 0.0)) {
            return false;
        }
        const double rb = b.dot(mb);
        const double rd = d.dot(md);
        const Vec2 u((rb * md.y() - mb.y() * rd) / det, (mb.x() * rd - md.x() * rb) / det);
        c = pa + u;
        const double radius = metricNorm(m, u);
        if (!finite(c) || radius < m_minSize) {
            return false;
        }
        bool big = false;
        if (m_refine->size) {
            const double h = m_refine->size(c);
            big = h > 0.0 && radius > m_refine->sizeFactor * h / std::numbers::sqrt3;
        }
        if (!big) {
            if (onPole(t) || m_acute[ix(v[0])] != 0 || m_acute[ix(v[1])] != 0 ||
                m_acute[ix(v[2])] != 0) {
                return false;
            }
            std::size_t shortest = 0;
            double lmin = std::numeric_limits<double>::infinity();
            for (std::size_t k = 0; k < 3; ++k) {
                const double l = metricNorm(m, pt(v[next3(k)]) - pt(v[prev3(k)]));
                if (l < lmin) {
                    lmin = l;
                    shortest = k;
                }
            }
            if (!(radius > m_refine->maxRatio * lmin) ||
                cornerSkinny(v[next3(shortest)], v[prev3(shortest)])) {
                return false;
            }
        }
        if (incircle(pt(v[0]), pt(v[1]), pt(v[2]), c) > 0.0) {
            return true;
        }
        // The Euclidean circumcentre and shape.
        const double det2 = 2.0 * (b.x() * d.y() - b.y() * d.x());
        const double b2 = b.squaredNorm();
        const double d2 = d.squaredNorm();
        const Vec2 ue((d.y() * b2 - b.y() * d2) / det2, (b.x() * d2 - d.x() * b2) / det2);
        double lmin = std::numeric_limits<double>::infinity();
        for (std::size_t k = 0; k < 3; ++k) {
            lmin = std::min(lmin, (pt(v[next3(k)]) - pt(v[prev3(k)])).norm());
        }
        if (big || ue.norm() > m_refine->maxRatio * lmin) {
            c = pa + ue;
            return finite(c);
        }
        return false;
    }

    // Adds to the touched triangles those inside the triangle a, m, b: the
    // sliver between the old chord a-b and the new sides a-m-b on the curve,
    // the only place where inside and outside may change. Every triangle
    // there that was not touched is reached from a touched one.
    void touchSliver(std::int32_t a, std::int32_t m, std::int32_t b)
    {
        const double side = orient2d(pt(a), pt(m), pt(b));
        if (side == 0.0) {
            return;
        }
        const auto within = [&](std::int32_t t) {
            const Vec2 g = centroid(t);
            const double s1 = orient2d(pt(a), pt(m), g);
            const double s2 = orient2d(pt(m), pt(b), g);
            const double s3 = orient2d(pt(b), pt(a), g);
            return side > 0.0 ? (s1 > 0.0 && s2 > 0.0 && s3 > 0.0)
                              : (s1 < 0.0 && s2 < 0.0 && s3 < 0.0);
        };
        ++m_stamp;
        std::vector<std::int32_t> queue;
        for (const std::int32_t t : m_touched) {
            if (m_alive[ix(t)] != 0 && m_mark[ix(t)] != m_stamp) {
                m_mark[ix(t)] = m_stamp;
                queue.push_back(t);
            }
        }
        for (std::size_t q = 0; q < queue.size(); ++q) {
            const std::int32_t t = queue[q];
            for (const std::int32_t x : m_n[ix(t)]) {
                if (x >= 0 && m_mark[ix(x)] != m_stamp && within(x)) {
                    m_mark[ix(x)] = m_stamp;
                    queue.push_back(x);
                    m_touched.push_back(x);
                }
            }
        }
    }

    // Queues the touched domain triangles and the segments their apexes
    // encroach.
    void afterChange()
    {
        ++m_stamp;
        for (const std::int32_t t : m_touched) {
            if (m_alive[ix(t)] == 0 || m_mark[ix(t)] == m_stamp) {
                continue;
            }
            m_mark[ix(t)] = m_stamp;
            if (!isDomain(t)) {
                continue;
            }
            m_triQueue.push_back(TriTask{.tri = t, .version = m_ver[ix(t)]});
            for (std::size_t k = 0; k < 3; ++k) {
                const std::int32_t s = m_s[ix(t)][k];
                if (s >= 0 && splittable(s) && encroachesBy(s, pt(m_v[ix(t)][k]))) {
                    m_segQueue.push_back(SegTask{.seg = s, .force = false});
                }
            }
        }
        m_touched.clear();
    }

    void markStuck(std::int32_t sid) { m_segs[ix(sid)].stuck = true; }

    // Splits a segment at the middle of its parameter (on its curve) or at a
    // shell; a segment that can not be split becomes stuck.
    std::optional<CdtError> splitSegment(std::int32_t sid)
    {
        const Seg s = m_segs[ix(sid)];
        if (pointCount() >= m_refine->maxPoints) {
            return CdtError::TooManyPoints;
        }
        const double f = splitFraction(sid);
        const double atM = s.atA + f * (s.atB - s.atA);
        const Vec2& pa = pt(s.a);
        const Vec2& pb = pt(s.b);
        Vec2 m = pa + f * (pb - pa);
        bool onCurve = false;
        const CdtRun& run = m_input.runs[ix(s.run)];
        if (run.curve) {
            const Vec2 c = run.curve(atM);
            if (finite(c)) {
                m = c;
                onCurve = true;
            }
        }
        if ((m - pa).norm() <= m_tol || (m - pb).norm() <= m_tol) {
            markStuck(sid);
            return std::nullopt;
        }
        const EdgeRef e = findDirected(s.a, s.b);
        if (e.tri < 0) {
            markStuck(sid);
            return std::nullopt;
        }
        setEdgeSeg(s.a, s.b, kNone);
        const Walk w = locate(e.tri, m, false);
        bool ok = w.tri >= 0;
        if (ok) {
            computeCavity(w.tri, m);
            ok = checkStar(m) == Star::Ok;
        }
        if (!ok) {
            setEdgeSeg(s.a, s.b, sid);
            markStuck(sid);
            return std::nullopt;
        }
        m_touched.clear();
        const std::int32_t id = addPoint(m);
        m_place[ix(id)] = RunPlace{.run = s.run, .at = atM};
        m_rootOf[ix(id)] = s.root;
        if (m_acute[ix(s.a)] != m_acute[ix(s.b)]) {
            m_cornerOf[ix(id)] = m_acute[ix(s.a)] != 0 ? s.a : s.b;
        } else if (m_acute[ix(s.a)] == 0 && m_cornerOf[ix(s.a)] != kNone &&
                   m_cornerOf[ix(s.a)] == m_cornerOf[ix(s.b)]) {
            m_cornerOf[ix(id)] = m_cornerOf[ix(s.a)];
        }
        commit(id);
        const auto [c0, c1] = makeChildren(sid, id, atM);
        for (const std::int32_t c : {c0, c1}) {
            const Recovery rec = recover(c);
            if (rec == Recovery::Crossing) {
                return CdtError::CrossingConstraints;
            }
            if (rec == Recovery::Fail) {
                return CdtError::Degenerate;
            }
        }
        if (onCurve) {
            touchSliver(s.a, id, s.b);
        }
        reclassifyLocal();
        afterChange();
        m_segQueue.push_back(SegTask{.seg = c0, .force = false});
        m_segQueue.push_back(SegTask{.seg = c1, .force = false});
        return std::nullopt;
    }

    // Inserts the circumcentre c of the domain triangle t, or splits the
    // segments it encroaches.
    std::optional<CdtError> splitTriangle(std::int32_t t, const Vec2& c)
    {
        const Walk w = locate(t, c, true);
        if (w.seg >= 0) {
            if (!splittable(w.seg)) {
                m_done[ix(t)] = 1;
                return std::nullopt;
            }
            if (const auto error = splitSegment(w.seg)) {
                return error;
            }
            if (isDomain(t)) {
                m_triQueue.push_back(TriTask{.tri = t, .version = m_ver[ix(t)]});
            }
            return std::nullopt;
        }
        if (w.tri < 0 || !isDomain(w.tri)) {
            m_done[ix(t)] = 1;
            return std::nullopt;
        }
        computeCavity(w.tri, c);
        bool encroaches = false;
        bool queued = false;
        for (const CavityEdge& e : m_boundary) {
            if (e.seg >= 0 && encroachesBy(e.seg, c)) {
                encroaches = true;
                if (splittable(e.seg)) {
                    m_segQueue.push_back(SegTask{.seg = e.seg, .force = true});
                    queued = true;
                }
            }
        }
        // Encroaching segments that can not be split (frozen, or at the
        // minimum size): the triangle stays (design §5.6, like Triangle -Y).
        if (encroaches) {
            if (queued) {
                m_triQueue.push_back(TriTask{.tri = t, .version = m_ver[ix(t)]});
            } else {
                m_done[ix(t)] = 1;
            }
            return std::nullopt;
        }
        if (checkStar(c) != Star::Ok) {
            m_done[ix(t)] = 1;
            return std::nullopt;
        }
        if (pointCount() >= m_refine->maxPoints) {
            return CdtError::TooManyPoints;
        }
        m_touched.clear();
        const std::int32_t id = addPoint(c);
        commit(id);
        for (const std::int32_t nt : m_touched) {
            setInside(nt, true);
        }
        afterChange();
        return std::nullopt;
    }

    std::optional<CdtError> refine()
    {
        m_minSize = std::max(m_refine->minSize, kMinSizeFactor * m_tol);
        for (std::size_t t = 0; t < m_v.size(); ++t) {
            const auto ti = static_cast<std::int32_t>(t);
            if (isDomain(ti)) {
                m_triQueue.push_back(TriTask{.tri = ti, .version = m_ver[t]});
            }
        }
        for (std::size_t s = 0; s < m_segs.size(); ++s) {
            const auto si = static_cast<std::int32_t>(s);
            if (splittable(si) && encroached(si)) {
                m_segQueue.push_back(SegTask{.seg = si, .force = false});
            }
        }
        std::size_t ops = 0;
        while (true) {
            if (++ops % kCheckEvery == 0 && m_refine->stop.stop_requested()) {
                return CdtError::Cancelled;
            }
            if (!m_segQueue.empty()) {
                const SegTask task = m_segQueue.front();
                m_segQueue.pop_front();
                if (!splittable(task.seg) || (!task.force && !encroached(task.seg))) {
                    continue;
                }
                if (const auto error = splitSegment(task.seg)) {
                    return error;
                }
                continue;
            }
            if (m_triQueue.empty()) {
                break;
            }
            const TriTask task = m_triQueue.front();
            m_triQueue.pop_front();
            const std::int32_t t = task.tri;
            if (!isDomain(t) || task.version != m_ver[ix(t)] || m_done[ix(t)] != 0) {
                continue;
            }
            Vec2 c;
            if (!needsSplit(t, c)) {
                continue;
            }
            if (const auto error = splitTriangle(t, c)) {
                return error;
            }
        }
        return std::nullopt;
    }

    // --- Output -------------------------------------------------------------

    [[nodiscard]] PlanarMesh output() const
    {
        PlanarMesh mesh;
        const std::size_t n = pointCount();
        mesh.points.reserve(n);
        mesh.place.reserve(n);
        mesh.inputPoint.reserve(n);
        for (auto i = static_cast<std::size_t>(kSuperCount); i < m_pts.size(); ++i) {
            const std::int32_t input = m_inputOf[i];
            mesh.points.push_back(m_pts[i]);
            mesh.place.push_back(m_place[i]);
            mesh.inputPoint.push_back(input);
        }
        for (std::size_t t = 0; t < m_v.size(); ++t) {
            if (isDomain(static_cast<std::int32_t>(t))) {
                const Tri& v = m_v[t];
                mesh.elements.push_back(
                    {v[0] - kSuperCount, v[1] - kSuperCount, v[2] - kSuperCount, kNone});
            }
        }
        std::vector<std::int32_t> stack;
        for (const auto& roots : m_runRoots) {
            for (const std::int32_t root : roots) {
                stack.push_back(root);
                while (!stack.empty()) {
                    const Seg& s = m_segs[ix(stack.back())];
                    stack.pop_back();
                    if (s.child[0] >= 0) {
                        stack.push_back(s.child[1]);
                        stack.push_back(s.child[0]);
                    } else if (s.attached || s.alias >= 0) {
                        mesh.constrained.push_back(RunEdge{.a = s.a - kSuperCount,
                                                           .b = s.b - kSuperCount,
                                                           .run = s.run,
                                                           .atA = s.atA,
                                                           .atB = s.atB});
                    }
                }
            }
        }
        return mesh;
    }

    // --- Data ---------------------------------------------------------------

    const CdtInput& m_input;
    const RefineOptions* m_refine = nullptr;
    Vec2 m_center = Vec2::Zero(); // of the box of the input points
    double m_extent = 0.0;
    double m_tol = 0.0;
    double m_minSize = 0.0;

    // Per point: 0..2 the enclosing triangle, then the distinct input
    // points in input order, then the new ones.
    std::vector<Vec2> m_pts;
    std::vector<RunPlace> m_place;
    std::vector<std::int32_t> m_inputOf;  // the input point, or -1
    std::vector<std::int32_t> m_cornerOf; // the acute corner of its shells, or -1
    std::vector<std::int32_t> m_rootOf;   // the input segment it was put on, or -1
    std::vector<char> m_acute;
    std::vector<std::int32_t> m_vt; // a triangle of each point
    std::vector<std::uint32_t> m_vmark;
    std::uint32_t m_vstamp = 0;
    std::vector<std::int32_t> m_distinct; // input point -> point
    std::int32_t m_firstSteiner = 0;

    // Per triangle: vertices (counterclockwise), the neighbour across the
    // edge opposite each vertex, and its segment (or -1).
    std::vector<Tri> m_v;
    std::vector<Tri> m_n;
    std::vector<Tri> m_s;
    std::vector<std::uint32_t> m_ver;
    std::vector<char> m_alive;
    std::vector<char> m_inside;
    std::vector<char> m_done;
    std::vector<std::uint32_t> m_mark;
    std::vector<std::uint32_t> m_mark2;
    std::uint32_t m_stamp = 0;
    std::vector<std::int32_t> m_free;
    std::vector<std::int32_t> m_touched;
    std::int32_t m_last = kNone;

    std::vector<Seg> m_segs;
    std::vector<std::vector<std::int32_t>> m_runRoots;

    std::vector<std::int32_t> m_cavity;
    std::vector<CavityEdge> m_boundary;
    std::vector<std::pair<std::int32_t, std::int32_t>> m_fan;
    std::deque<SegTask> m_segQueue;
    std::deque<TriTask> m_triQueue;
};

// 027 (RefineOptions::metric): the constant map A with A^T A = the mean
// metric over the input points (upper Cholesky factor), or nothing when the
// mean is not positive definite.
std::optional<Eigen::Matrix2d> metricMap(const CdtInput& input, const RefineOptions& refine)
{
    Eigen::Matrix2d mean = Eigen::Matrix2d::Zero();
    std::size_t count = 0;
    for (const Vec2& p : input.points) {
        const Eigen::Matrix2d m = refine.metric(p);
        if (m.allFinite()) {
            mean += m;
            ++count;
        }
    }
    if (count == 0) {
        return std::nullopt;
    }
    mean /= static_cast<double>(count);
    const double a = mean(0, 0);
    const double b = 0.5 * (mean(0, 1) + mean(1, 0));
    if (!(a > 0.0)) {
        return std::nullopt;
    }
    const double c = mean(1, 1) - (b * b / a);
    if (!(c > 1e-12 * a)) {
        return std::nullopt;
    }
    Eigen::Matrix2d map;
    map << std::sqrt(a), b / std::sqrt(a), 0.0, std::sqrt(c);
    return map;
}

} // namespace

tl::expected<PlanarMesh, CdtError> triangulate(const CdtInput& input, const RefineOptions* refine)
{
    if (refine == nullptr || !refine->metric) {
        Cdt cdt(input, refine);
        return cdt.run();
    }
    // 027: the triangulation of the input mapped by A, in the metric
    // A^-T M A^-1 (the identity for a constant metric).
    const std::optional<Eigen::Matrix2d> found = metricMap(input, *refine);
    Eigen::Matrix2d map = Eigen::Matrix2d::Identity();
    if (found) {
        map = *found;
    }
    // A is upper triangular with a positive diagonal.
    Eigen::Matrix2d inverse;
    inverse << 1.0 / map(0, 0), -map(0, 1) / (map(0, 0) * map(1, 1)), 0.0, 1.0 / map(1, 1);
    CdtInput mapped;
    mapped.points.reserve(input.points.size());
    for (const Vec2& p : input.points) {
        mapped.points.emplace_back(map * p);
    }
    mapped.runs = input.runs;
    for (CdtRun& run : mapped.runs) {
        if (run.curve) {
            run.curve = [curve = run.curve, map](double t) -> Vec2 { return map * curve(t); };
        }
    }
    // The least eigenvalue of A^T A: the square of the least stretch.
    const Eigen::Matrix2d mean = map.transpose() * map;
    const double half = 0.5 * mean.trace();
    const double least = half - std::sqrt(std::max(0.0, (half * half) - mean.determinant()));
    mapped.tolerance = input.tolerance * std::sqrt(std::max(0.0, least));
    RefineOptions options = *refine;
    if (refine->size) {
        options.size = [size = refine->size, inverse](const Vec2& p) { return size(inverse * p); };
    }
    options.metric = [metric = refine->metric, inverse](const Vec2& p) -> Eigen::Matrix2d {
        return inverse.transpose() * metric(inverse * p) * inverse;
    };
    Cdt cdt(mapped, &options);
    auto result = cdt.run();
    if (result) {
        for (std::size_t i = 0; i < result->points.size(); ++i) {
            const std::int32_t from = result->inputPoint[i];
            result->points[i] =
                from >= 0 ? input.points[ix(from)] : Vec2(inverse * result->points[i]);
        }
    }
    return result;
}

bool isConstrainedDelaunay(const PlanarMesh& mesh)
{
    const auto& p = mesh.points;
    const auto np = static_cast<std::int32_t>(p.size());
    struct HalfEdge
    {
        std::int32_t lo = 0;
        std::int32_t hi = 0;
        std::size_t tri = 0;
        std::size_t k = 0;
        bool forward = false;
    };
    std::vector<HalfEdge> edges;
    edges.reserve(3 * mesh.elements.size());
    for (std::size_t t = 0; t < mesh.elements.size(); ++t) {
        const auto& e = mesh.elements[t];
        if (e[3] != kNone) {
            return false;
        }
        for (std::size_t k = 0; k < 3; ++k) {
            if (e[k] < 0 || e[k] >= np) {
                return false;
            }
        }
        if (!(orient2d(p[ix(e[0])], p[ix(e[1])], p[ix(e[2])]) > 0.0)) {
            return false;
        }
        for (std::size_t k = 0; k < 3; ++k) {
            const std::int32_t a = e[next3(k)];
            const std::int32_t b = e[prev3(k)];
            edges.push_back(HalfEdge{
                .lo = std::min(a, b), .hi = std::max(a, b), .tri = t, .k = k, .forward = a < b});
        }
    }
    const auto byKey = [](const HalfEdge& x, const HalfEdge& y) {
        return x.lo < y.lo || (x.lo == y.lo && x.hi < y.hi);
    };
    std::ranges::sort(edges, byKey);

    std::vector<std::pair<std::int32_t, std::int32_t>> cons;
    cons.reserve(mesh.constrained.size());
    for (const RunEdge& r : mesh.constrained) {
        cons.emplace_back(std::min(r.a, r.b), std::max(r.a, r.b));
    }
    std::ranges::sort(cons);
    const auto [dupFirst, dupLast] = std::ranges::unique(cons);
    cons.erase(dupFirst, dupLast);
    for (const auto& [lo, hi] : cons) {
        const HalfEdge key{.lo = lo, .hi = hi, .tri = 0, .k = 0, .forward = false};
        if (!std::ranges::binary_search(edges, key, byKey)) {
            return false;
        }
    }

    for (std::size_t i = 0; i < edges.size();) {
        std::size_t j = i + 1;
        while (j < edges.size() && edges[j].lo == edges[i].lo && edges[j].hi == edges[i].hi) {
            ++j;
        }
        if (j - i > 2) {
            return false;
        }
        if (j - i == 2) {
            const HalfEdge& x = edges[i];
            const HalfEdge& y = edges[i + 1];
            if (x.forward == y.forward) {
                return false;
            }
            const bool constrained =
                std::ranges::binary_search(cons, std::pair<std::int32_t, std::int32_t>{x.lo, x.hi});
            if (!constrained) {
                const auto& ex = mesh.elements[x.tri];
                const auto& ey = mesh.elements[y.tri];
                const Vec2& apexY = p[ix(ey[y.k])];
                if (incircle(p[ix(ex[0])], p[ix(ex[1])], p[ix(ex[2])], apexY) > 0.0) {
                    return false;
                }
            }
        }
        i = j;
    }
    return true;
}

} // namespace fem::mesher::detail
