#include "detail/tetra_refine.hpp"

#include <queue>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <utility>

namespace fem::mesher::detail {

namespace {

constexpr double kInfinity = std::numeric_limits<double>::infinity();
constexpr double kGrade = 0.3; // REQ-037-07
// The radius of the sphere of a regular tetrahedron is 0.612 of its edge. A
// tetrahedron with a larger sphere than this times the size gets a node.
constexpr double kLargest = 0.78;
constexpr double kNearNode = 0.62; // the least distance to a node, times the size
constexpr double kNearSkin = 0.42; // and to the skin

constexpr double kGood = 0.45; // the shapes below are worked on
constexpr double kPoor = 0.25; // and below, harder
constexpr int kPasses = 4;
constexpr int kHardPasses = 12;

std::size_t ix(std::int64_t i)
{
    return static_cast<std::size_t>(i);
}

// The centre of the sphere through four points, from a.
Vec3 centreOf(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d)
{
    const Vec3 ab = b - a;
    const Vec3 ac = c - a;
    const Vec3 ad = d - a;
    const Vec3 across = ac.cross(ad);
    const double volume = 2.0 * ab.dot(across);
    if (volume == 0.0) {
        return Vec3::Constant(kInfinity);
    }
    return a + (((ab.squaredNorm() * across) + (ac.squaredNorm() * ad.cross(ab)) +
                 (ad.squaredNorm() * ab.cross(ac))) /
                volume);
}

// Moves nodes and exchanges tetrahedra while the worst around gets better.
class Improver
{
public:
    explicit Improver(TetraRefiner& refiner)
        : r(refiner)
        , m(refiner.complex)
    {}

    bool run()
    {
        for (int pass = 0; pass < kPasses; ++pass) {
            if (!exchange(kGood) || !moveAll(false)) {
                return false;
            }
            progress(0.8 * (pass + 1) / kPasses);
        }
        double before = -1.0;
        for (int pass = 0; pass < kHardPasses; ++pass) {
            if (!exchange(kPoor) || !movePoor()) {
                return false;
            }
            const double now = r.worst();
            if (now >= kPoor || (pass % 3 == 2 && now <= before * 1.02)) {
                break;
            }
            if (pass % 3 == 2) {
                before = now;
            }
        }
        progress(1.0);
        return true;
    }

private:
    [[nodiscard]] const Vec3& x(std::int32_t node) const { return m.points[ix(node)]; }
    [[nodiscard]] double quality(const TetraNodes& v) const
    {
        return tetraQuality(x(v[0]), x(v[1]), x(v[2]), x(v[3]));
    }
    void progress(double f) const
    {
        if (r.report) {
            r.report(f);
        }
    }
    [[nodiscard]] bool stopped(std::size_t k) const
    {
        return k % 1024 == 0 && r.stop.stop_requested();
    }

    bool exchange(double below)
    {
        for (std::size_t t = 0; t < m.tets().size(); ++t) {
            if (stopped(t)) {
                return false;
            }
            const auto at = static_cast<std::int32_t>(t);
            if (m.alive(at) && quality(m.tet(at).v) < below) {
                (void)exchangeOne(at);
            }
        }
        return true;
    }

    bool exchangeOne(std::int32_t t)
    {
        const TetraNodes v = m.tet(t).v;
        for (std::size_t i = 0; i < 4; ++i) {
            for (std::size_t j = i + 1; j < 4; ++j) {
                m.ring(t, v[i], v[j], m_ring);
                if (!m_ring.closed || m_ring.link.size() > 8) {
                    continue;
                }
                double least = kInfinity;
                for (const std::int32_t u : m_ring.tets) {
                    least = std::min(least, quality(m.tet(u).v));
                }
                if (m.removeEdge(m_ring, v[i], v[j], least + 1e-6)) {
                    return true;
                }
            }
        }
        for (int i = 0; i < 4; ++i) {
            const std::int32_t other = m.tet(t).n[ix(i)];
            if (other < 0) {
                continue;
            }
            const double least = std::min(quality(v), quality(m.tet(other / 4).v));
            if (m.openFace((4 * t) + i, least + 1e-6)) {
                return true;
            }
        }
        return false;
    }

    // The worst shape around the node with it at p.
    [[nodiscard]] double worstAt(std::int32_t node, const Vec3& p) const
    {
        double least = kInfinity;
        for (const auto& [a, b, c] : m_faces) {
            least = std::min(least, tetraQuality(x(a), x(b), x(c), p));
        }
        const std::int32_t pyramid = r.pyramidOf[ix(node)];
        if (pyramid >= 0) {
            const PyramidNodes& y = r.pyramids[ix(pyramid)];
            least = std::min(least, pyramidQuality({x(y[0]), x(y[1]), x(y[2]), x(y[3]), p}));
        }
        return least;
    }

    // The faces around the node, each with (face, node) positive.
    void look(std::int32_t node)
    {
        m.star(node, m_star);
        m_faces.clear();
        for (const std::int32_t t : m_star) {
            const TetraNodes& v = m.tet(t).v;
            for (std::size_t i = 0; i < 4; ++i) {
                if (v[i] == node) {
                    const auto& f = kTetraFace[i];
                    m_faces.push_back({v[ix(f[0])], v[ix(f[1])], v[ix(f[2])]});
                }
            }
        }
    }

    bool place(std::int32_t node, const Vec3& p)
    {
        for (const auto& [a, b, c] : m_faces) {
            if (!(orient3d(x(a), x(b), x(c), p) > 0.0)) {
                return false;
            }
        }
        m.points[ix(node)] = p;
        return true;
    }

    bool moveAll(bool hard)
    {
        const auto count = static_cast<std::int32_t>(m.points.size());
        for (std::int32_t node = r.firstFree; node < count; ++node) {
            if (stopped(ix(node))) {
                return false;
            }
            if (m.tetOf(node) >= 0) {
                move(node, hard);
            }
        }
        return true;
    }

    bool movePoor()
    {
        std::vector<std::int32_t> nodes;
        for (const Tetra& t : m.tets()) {
            if (t.v[0] >= 0 && quality(t.v) < kPoor) {
                nodes.insert(nodes.end(), t.v.begin(), t.v.end());
            }
        }
        for (const PyramidNodes& p : r.pyramids) {
            if (pyramidQuality({x(p[0]), x(p[1]), x(p[2]), x(p[3]), x(p[4])}) < kPoor) {
                nodes.push_back(p[4]);
            }
        }
        std::ranges::sort(nodes);
        const auto rest = std::ranges::unique(nodes);
        nodes.erase(rest.begin(), rest.end());
        for (std::size_t k = 0; k < nodes.size(); ++k) {
            if (stopped(k)) {
                return false;
            }
            if (nodes[k] >= r.firstFree) {
                move(nodes[k], true);
            }
        }
        return true;
    }

    void move(std::int32_t node, bool hard)
    {
        look(node);
        const Vec3 start = x(node);
        double best = worstAt(node, start);
        Vec3 at = start;
        Vec3 mean = Vec3::Zero();
        double reach = 0.0;
        for (const auto& [a, b, c] : m_faces) {
            mean += x(a) + x(b) + x(c);
            reach += (x(a) - start).norm() + (x(b) - start).norm() + (x(c) - start).norm();
        }
        const double n = 3.0 * static_cast<double>(m_faces.size());
        mean /= n;
        reach /= n;
        const auto attempt = [&](const Vec3& p) {
            const double w = worstAt(node, p);
            if (w > best + 1e-9) {
                best = w;
                at = p;
                return true;
            }
            return false;
        };
        for (const double f : {1.0, 0.5, 0.25}) {
            if (attempt(start + (f * (mean - start)))) {
                break;
            }
        }
        if (hard) {
            // A search along fourteen directions, closer and closer.
            static const std::vector<Vec3> kWays = [] {
                std::vector<Vec3> ways;
                for (int i = -1; i <= 1; ++i) {
                    for (int j = -1; j <= 1; ++j) {
                        for (int k = -1; k <= 1; ++k) {
                            if (i != 0 || j != 0 || k != 0) {
                                ways.push_back(Vec3(i, j, k).normalized());
                            }
                        }
                    }
                }
                return ways;
            }();
            for (double step = 0.3 * reach; step > 0.002 * reach; step *= 0.5) {
                for (int again = 0; again < 4; ++again) {
                    const Vec3 from = at;
                    bool better = false;
                    for (const Vec3& way : kWays) {
                        better = attempt(from + (step * way)) || better;
                    }
                    if (!better) {
                        break;
                    }
                }
            }
        }
        if (at != start) {
            (void)place(node, at);
        }
    }

    TetraRefiner& r;
    TetraComplex& m;
    EdgeRing m_ring;
    std::vector<std::int32_t> m_star;
    std::vector<std::array<std::int32_t, 3>> m_faces;
};

} // namespace

double pyramidQuality(const std::array<Vec3, 5>& x) noexcept
{
    double least = kInfinity;
    for (std::size_t k = 0; k < 4; ++k) {
        const Vec3 u = x[(k + 1) % 4] - x[k];
        const Vec3 v = x[(k + 3) % 4] - x[k];
        const Vec3 w = x[4] - x[k];
        const double lengths = u.norm() * v.norm() * w.norm();
        const double q = lengths > 0.0 ? std::numbers::sqrt2 * u.cross(v).dot(w) / lengths : -1.0;
        least = std::min(least, q);
    }
    return least;
}

void TetraRefiner::sizeSkin(std::span<const std::array<std::int32_t, 3>> triangles)
{
    sizes.assign(complex.points.size(), 0.0);
    std::vector<int> count(sizes.size(), 0);
    for (const auto& t : triangles) {
        for (std::size_t k = 0; k < 3; ++k) {
            const std::int32_t a = t[k];
            const std::int32_t b = t[(k + 1) % 3];
            const double length = (complex.points[ix(a)] - complex.points[ix(b)]).norm();
            for (const std::int32_t node : {a, b}) {
                sizes[ix(node)] += length;
                ++count[ix(node)];
            }
        }
    }
    for (std::size_t k = 0; k < sizes.size(); ++k) {
        sizes[k] = count[k] > 0 ? std::min(size, sizes[k] / count[k]) : size;
    }
    // The nodes the recovery left inside: from the skin nearest to them.
    std::vector<std::int32_t> star;
    for (std::int32_t node = firstFree; ix(node) < sizes.size(); ++node) {
        complex.star(node, star);
        for (const std::int32_t t : star) {
            for (const std::int32_t v : complex.tet(t).v) {
                if (v < firstFree) {
                    sizes[ix(node)] = std::min(
                        sizes[ix(node)],
                        sizes[ix(v)] +
                            (kGrade * (complex.points[ix(v)] - complex.points[ix(node)]).norm()));
                }
            }
        }
    }
    pyramidOf.assign(sizes.size(), -1);
}

bool TetraRefiner::placePyramids(std::span<const std::array<std::int32_t, 4>> quads)
{
    EdgeRing ring;
    std::vector<TetraNodes> made;
    for (std::size_t q = 0; q < quads.size(); ++q) {
        if (q % 256 == 0 && stop.stop_requested()) {
            return true;
        }
        auto [a, b, c, d] = quads[q];
        std::int32_t face = complex.findFace(a, b, c);
        if (face < 0) {
            return false;
        }
        if (complex.tet(face / 4).v[ix(face % 4)] == d) {
            // One flat tetrahedron has both triangles: out with it, and the
            // quad is split by its other diagonal.
            const std::array<std::int32_t, 1> flat{face / 4};
            const Tetra t = complex.tet(flat[0]);
            for (std::size_t i = 0; i < 4; ++i) {
                if ((t.v[i] == a || t.v[i] == c) && t.n[i] < 0) {
                    return false;
                }
            }
            complex.replace(flat, {});
            const std::int32_t was = a;
            a = b;
            b = c;
            c = d;
            d = was;
            face = complex.findFace(a, b, c);
            if (face < 0) {
                return false;
            }
        }
        complex.ring(face / 4, a, c, ring);
        const auto apex = static_cast<std::int32_t>(complex.points.size());
        const std::array<Vec3, 4> x{complex.points[ix(a)], complex.points[ix(b)],
                                    complex.points[ix(c)], complex.points[ix(d)]};
        made.clear();
        for (std::size_t i = 0; i < ring.tets.size(); ++i) {
            const std::int32_t u = ring.link[i];
            const std::int32_t w = ring.link[(i + 1) % ring.link.size()];
            made.push_back({apex, c, u, w});
            made.push_back({a, apex, u, w});
        }
        // From outside a, b, c, d turn counterclockwise: inside is the other way.
        const Vec3 inward = -(x[2] - x[0]).cross(x[3] - x[1]).normalized();
        const double edge = 0.25 * ((x[1] - x[0]).norm() + (x[2] - x[1]).norm() +
                                    (x[3] - x[2]).norm() + (x[0] - x[3]).norm());
        complex.points.push_back(x[0]);
        double best = 0.0;
        Vec3 at = x[0];
        for (const Vec3& base :
             {Vec3(0.25 * (x[0] + x[1] + x[2] + x[3])), Vec3(0.5 * (x[0] + x[2]))}) {
            double step = 0.6 * edge;
            for (int k = 0; k < 60 && (best <= 0.0 || k < 6); ++k, step *= 0.75) {
                const Vec3 p = base + (step * inward);
                complex.points.back() = p;
                double worst = pyramidQuality({x[0], x[3], x[2], x[1], p});
                for (const TetraNodes& v : made) {
                    if (!(worst > best)) {
                        break;
                    }
                    worst = complex.positive(v)
                                ? std::min(worst, tetraQuality(complex.points[ix(v[0])],
                                                               complex.points[ix(v[1])],
                                                               complex.points[ix(v[2])],
                                                               complex.points[ix(v[3])]))
                                : 0.0;
                }
                if (worst > best) {
                    best = worst;
                    at = p;
                }
            }
        }
        if (!(best > 0.0)) {
            complex.points.pop_back();
            return false;
        }
        complex.points.back() = at;
        complex.replace(ring.tets, made);
        pyramids.push_back({a, d, c, b, apex});
        double least = size;
        for (const std::int32_t node : {a, b, c, d}) {
            least = std::min(least, sizes[ix(node)]);
        }
        sizes.push_back(least);
        pyramidOf.push_back(static_cast<std::int32_t>(pyramids.size() - 1));
    }
    return true;
}

bool TetraRefiner::refine()
{
    struct Large
    {
        double ratio = 0.0;
        std::int32_t tet = -1;
        std::uint32_t version = 0;
        bool operator<(const Large& o) const
        {
            return ratio != o.ratio ? ratio < o.ratio : tet > o.tet;
        }
    };
    std::priority_queue<Large> queue;
    std::vector<std::uint32_t> version(complex.tets().size(), 0);
    const auto consider = [&](std::int32_t t) {
        const TetraNodes& v = complex.tet(t).v;
        const Vec3& a = complex.points[ix(v[0])];
        const double radius = (centreOf(a, complex.points[ix(v[1])], complex.points[ix(v[2])],
                                        complex.points[ix(v[3])]) -
                               a)
                                  .norm();
        double mean = 0.0;
        for (const std::int32_t node : v) {
            mean += 0.25 * sizes[ix(node)];
        }
        const double ratio = radius / mean;
        if (ratio > kLargest) {
            queue.push({.ratio = std::min(ratio, 1e30), .tet = t, .version = version[ix(t)]});
        }
    };
    double volume = 0.0;
    for (std::size_t t = 0; t < complex.tets().size(); ++t) {
        if (complex.alive(static_cast<std::int32_t>(t))) {
            consider(static_cast<std::int32_t>(t));
            volume += complex.volume6(complex.tets()[t].v) / 6.0;
        }
    }
    const double expected = std::max(1.0, volume / (0.12 * size * size * size));
    for (std::size_t step = 0; !queue.empty(); ++step) {
        if (step % 256 == 0) {
            if (stop.stop_requested()) {
                return false;
            }
            if (report && step % 4096 == 0) {
                report(std::min(1.0, static_cast<double>(complex.count()) / expected));
            }
        }
        const Large large = queue.top();
        queue.pop();
        if (version[ix(large.tet)] != large.version || !complex.alive(large.tet)) {
            continue;
        }
        const TetraNodes v = complex.tet(large.tet).v;
        const std::array<Vec3, 4> x{complex.points[ix(v[0])], complex.points[ix(v[1])],
                                    complex.points[ix(v[2])], complex.points[ix(v[3])]};
        const Vec3 middle = 0.25 * (x[0] + x[1] + x[2] + x[3]);
        const Vec3 centre = centreOf(x[0], x[1], x[2], x[3]);
        // The centre of the sphere, or on the way to it.
        for (const double f : {1.0, 0.5, 0.0}) {
            const Vec3 p = middle + (f * (centre - middle));
            if (!p.allFinite()) {
                continue;
            }
            const std::int32_t at = complex.locate(p, large.tet);
            if (at < 0) {
                continue;
            }
            double h = size;
            for (const std::int32_t node : complex.tet(at).v) {
                h = std::min(h, sizes[ix(node)] + (kGrade * (complex.points[ix(node)] - p).norm()));
            }
            if (!complex.findCavity(p, at)) {
                continue;
            }
            bool far = true;
            for (std::size_t k = 0; k < complex.shell().size() && far; ++k) {
                const auto& s = complex.shell()[k];
                const Vec3& a = complex.points[ix(s[0])];
                const Vec3& b = complex.points[ix(s[1])];
                const Vec3& c = complex.points[ix(s[2])];
                const double near = kNearNode * h;
                far = (a - p).squaredNorm() >= near * near &&
                      (b - p).squaredNorm() >= near * near && (c - p).squaredNorm() >= near * near;
                if (far && complex.shellFixed()[k] != 0) {
                    const Vec3 normal = (b - a).cross(c - a);
                    far = normal.dot(p - a) >= kNearSkin * h * normal.norm();
                }
            }
            if (!far) {
                continue;
            }
            const auto node = static_cast<std::int32_t>(complex.points.size());
            complex.points.push_back(p);
            sizes.push_back(h);
            pyramidOf.push_back(-1);
            complex.fillCavity(node);
            version.resize(complex.tets().size(), 0);
            for (const std::int32_t t : complex.made()) {
                ++version[ix(t)];
            }
            for (const std::int32_t t : complex.made()) {
                consider(t);
            }
            break;
        }
    }
    return true;
}

bool TetraRefiner::improve()
{
    return Improver(*this).run();
}

double TetraRefiner::worst() const
{
    double least = 1.0;
    for (const Tetra& t : complex.tets()) {
        if (t.v[0] >= 0) {
            least = std::min(least,
                             tetraQuality(complex.points[ix(t.v[0])], complex.points[ix(t.v[1])],
                                          complex.points[ix(t.v[2])], complex.points[ix(t.v[3])]));
        }
    }
    for (const PyramidNodes& p : pyramids) {
        least = std::min(least, pyramidQuality({complex.points[ix(p[0])], complex.points[ix(p[1])],
                                                complex.points[ix(p[2])], complex.points[ix(p[3])],
                                                complex.points[ix(p[4])]}));
    }
    return least;
}

} // namespace fem::mesher::detail
