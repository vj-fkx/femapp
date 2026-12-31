// Feature 027 (design §5.5): the mesh of one face in its parameters,
// measured on the surface. The steps:
//  1. the border in (u, v) through the curves of the edges on the face; a
//     seam gives two copies (in u, v) of the same node, a pole as many
//     copies along its line in (u, v) as the ring of elements around it
//     needs, all the pole node;
//  2. u and v scaled by the mean of sqrt(E) and sqrt(G), so that the
//     (x, y) = (su (u - u0), sv (v - v0)) of the triangulation is nearly
//     isometric;
//  3. the constrained Delaunay triangulation of 022 refined in the metric
//     of the face (RefineOptions::metric, the first fundamental form);
//  4. Lawson flips by the angles in 3D (only when both new triangles stay
//     counterclockwise in (x, y)), and a refinement pass in 3D for what the
//     metric left (circumcentres of the 3D triangles, put in (x, y) by
//     their barycentric coordinates);
//  5. the triangles with two corners at a pole removed (its fan stays);
//  6. Quad: the triangles paired and everything split into quads as in 022
//     §5.7, with the quality and the middles in 3D;
//  7. the smoothing in (x, y), the quality in 3D, never worse;
//  8. Structured: the transfinite grid of 021 in (x, y), falling back to
//     Free with the reason;
//  9. the check: every element counterclockwise in (u, v) and its normal on
//     the side of du x dv; the elements reversed when the face is.
// REQ-027-14 to 20, NFR-027-02, 03.

#include "detail/surface_face.hpp"

#include "detail/cdt.hpp"
#include "detail/predicates.hpp"

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <ranges>
#include <span>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

namespace fem::mesher::detail {

namespace {

using geom::Vec3;
using Matrix2 = Eigen::Matrix2d;
using Tri = std::array<std::int32_t, 3>;
using Elem = std::array<std::int32_t, 4>; // [3] == -1 for a triangle

constexpr std::int32_t kNone = -1;
constexpr double kPi = std::numbers::pi;
constexpr double kDegrees = 180.0 / kPi;
// REQ-027-15: 20 degrees, with a margin for the 3D pass.
constexpr double kTargetAngle = 20.5 / kDegrees;
constexpr double kAcuteCorner = kPi / 3.0;
// REQ-027-19 (021 kCornerAngle): a corner turns by 30 degrees or more.
constexpr double kCornerTurn = kPi / 6.0;
constexpr double kSizeSlack = 1.3;
// The qualities (quality()) of a triangle of 20.5 degrees and of a quad of
// 12 .. 168 degrees.
constexpr double kTriBound = 20.5 / 60.0;
constexpr double kQuadBound = 1.0 - (78.0 / 90.0);
constexpr double kQuadMinQuality = 0.3;
constexpr int kFlipSweeps = 64;
constexpr int kRefineRounds = 4;
constexpr int kSmoothPasses = 5;
constexpr int kScaleSamples = 9;
constexpr int kRingSamples = 32;
constexpr int kMaxPoleCopies = 256;
constexpr std::size_t kCheckEvery = 1024;
// Gauss-Newton steps toward the nearest point of the face from a nearby
// guess: the middles and centres of the quads, the smoothing.
constexpr int kNearSteps = 3;
// The parallel steps (the smoothing by colour, the qualities, the new nodes
// of the quads) run in parallel from this many items.
constexpr std::size_t kParallelItems = 512;
constexpr std::size_t kGrain = 256;
// A smoothing move under this fraction of the sides around is settled.
constexpr double kSettle = 1e-2;

constexpr std::size_t ix(std::int32_t i) noexcept
{
    return static_cast<std::size_t>(i);
}

constexpr std::size_t next3(std::size_t k) noexcept
{
    return k == 2 ? 0 : k + 1;
}

constexpr std::size_t prev3(std::size_t k) noexcept
{
    return k == 0 ? 2 : k - 1;
}

std::uint64_t pairKey(std::int32_t a, std::int32_t b)
{
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(a)) << 32U) |
           static_cast<std::uint32_t>(b);
}

std::uint64_t undirectedKey(std::int32_t a, std::int32_t b)
{
    return pairKey(std::min(a, b), std::max(a, b));
}

// The angle between u and v in [0, pi]; 0 when one is null.
double angleBetween(const Vec3& u, const Vec3& v)
{
    return std::atan2(u.cross(v).norm(), u.dot(v));
}

int cornerCount(const Elem& e)
{
    return e[3] < 0 ? 3 : 4;
}

SurfaceFaceFailure failureOf(CdtError error)
{
    switch (error) {
    case CdtError::TooManyPoints:
        return SurfaceFaceFailure::TooManyPoints;
    case CdtError::Cancelled:
        return SurfaceFaceFailure::Cancelled;
    case CdtError::Degenerate:
    case CdtError::CrossingConstraints:
        break;
    }
    return SurfaceFaceFailure::Degenerate;
}

struct Node
{
    Vec3 p = Vec3::Zero();
    std::int32_t global = kNone;
    std::int32_t edge = kNone; // a new node on an edge
    double t = 0.0;
    bool pole = false;
    bool frozen = false;   // on a frozen use or a constraint
    bool boundary = false; // on the border or a constraint: not smoothed
};

struct Vert
{
    Vec2 x = Vec2::Zero(); // scaled parameters
    std::int32_t node = kNone;
    bool acute = false; // a corner of the border under 60 degrees in 3D
};

// A run of the triangulation: one use of an edge, or a constraint chain.
struct Run
{
    std::int32_t edge = kNone; // kNone: a constraint
    bool frozen = true;        // for the triangulation
    bool callerFrozen = true;  // by the caller (or a constraint)
    bool seam = false;         // the edge is used twice by the face
    bool degenerate = false;
    std::shared_ptr<const geom::FaceCurve2d> pcurve;
    std::vector<std::int32_t> verts; // the verts used, in order
    std::vector<double> at;          // their parameters
};

// A constrained edge a -> b (in the order of its run).
struct Seg
{
    std::int32_t run = kNone;
    double atA = 0.0;
    double atB = 0.0;
};

// An odd node of a Quad use: the middle of the coarse piece between two
// used nodes (design §5.7.1 of 022).
struct OddMiddle
{
    std::int32_t node = kNone;
    Vec2 x = Vec2::Zero();
};

// One side of a structured face: verts, their 3D arc-length fractions, and
// whether it is a pole (all its verts the same node).
struct Side
{
    std::vector<std::int32_t> verts;
    std::vector<double> fractions;
    bool pole = false;
};

class FaceMesher
{
public:
    explicit FaceMesher(const SurfaceFaceInput& input)
        : m_in(input)
        , m_face(*input.face)
        , m_surf(*input.face->surface)
    {}

    tl::expected<SurfaceFaceMesh, SurfaceFaceFailure> run()
    {
        if (m_in.loops.size() != m_face.loops.size() || m_face.loops.empty()) {
            return tl::unexpected(SurfaceFaceFailure::Degenerate);
        }
        for (std::size_t l = 0; l < m_face.loops.size(); ++l) {
            if (m_in.loops[l].size() != m_face.loops[l].size()) {
                return tl::unexpected(SurfaceFaceFailure::Degenerate);
            }
        }
        if (stopped()) {
            return tl::unexpected(SurfaceFaceFailure::Cancelled);
        }
        setScale();
        m_quad = m_in.element == geom::RegionElement::Quad;
        std::optional<StructuredFallback> fellBack;
        if (m_in.method == geom::RegionMethod::Structured) {
            if (!buildBorder(false)) {
                return tl::unexpected(SurfaceFaceFailure::Degenerate);
            }
            const auto reason = structured();
            if (!reason) {
                return finish(geom::RegionMethod::Structured, std::nullopt);
            }
            fellBack = reason;
            reset();
        }
        if (!buildBorder(m_quad)) {
            return tl::unexpected(SurfaceFaceFailure::Degenerate);
        }
        if (const auto error = freeMesh()) {
            return tl::unexpected(*error);
        }
        return finish(geom::RegionMethod::Free, fellBack);
    }

private:
    // --- The surface in scaled parameters -----------------------------------

    [[nodiscard]] bool stopped() const { return m_in.stop.stop_requested(); }

    void setScale()
    {
        const auto d = m_surf.domain();
        m_u0 = d[0];
        m_v0 = d[2];
        double su = 0.0;
        double sv = 0.0;
        int count = 0;
        for (int i = 0; i < kScaleSamples; ++i) {
            for (int j = 0; j < kScaleSamples; ++j) {
                const double u = d[0] + (d[1] - d[0]) * (i + 0.5) / kScaleSamples;
                const double v = d[2] + (d[3] - d[2]) * (j + 0.5) / kScaleSamples;
                const geom::SurfacePoint sp = m_surf.at(Vec2(u, v));
                if (sp.du.allFinite() && sp.dv.allFinite()) {
                    su += sp.du.norm();
                    sv += sp.dv.norm();
                    ++count;
                }
            }
        }
        m_su = count > 0 && su > 0.0 ? su / count : 1.0;
        m_sv = count > 0 && sv > 0.0 ? sv / count : 1.0;
        const auto period = m_surf.period();
        m_period = {period[0].value_or(0.0), period[1].value_or(0.0)};
    }

    [[nodiscard]] Vec2 toUv(const Vec2& x) const
    {
        return {m_u0 + (x.x() / m_su), m_v0 + (x.y() / m_sv)};
    }

    [[nodiscard]] Vec2 toX(const Vec2& uv) const
    {
        return {(uv.x() - m_u0) * m_su, (uv.y() - m_v0) * m_sv};
    }

    [[nodiscard]] geom::SurfacePoint at(const Vec2& x) const { return m_surf.at(toUv(x)); }

    [[nodiscard]] Vec3 point(const Vec2& x) const { return m_surf.point(toUv(x)); }

    // du x dv at x (not reversed): the side of the elements counterclockwise
    // in (u, v).
    [[nodiscard]] Vec3 uvNormal(const Vec2& x) const
    {
        const geom::SurfacePoint sp = at(x);
        return sp.du.cross(sp.dv);
    }

    // The first fundamental form in (x, y), kept positive definite at poles.
    [[nodiscard]] Matrix2 metric(const Vec2& x) const
    {
        const geom::SurfacePoint sp = at(x);
        const Vec3 du = sp.du / m_su;
        const Vec3 dv = sp.dv / m_sv;
        Matrix2 m;
        m << du.dot(du), du.dot(dv), du.dot(dv), dv.dot(dv);
        const double floor = 1e-8 * std::max(m.trace(), 1e-300);
        m(0, 0) += floor;
        m(1, 1) += floor;
        return m;
    }

    [[nodiscard]] double sizeAt(const Vec3& p) const
    {
        if (!m_in.size) {
            return std::numeric_limits<double>::infinity();
        }
        const double h = m_in.size(p);
        return (h > 0.0 ? h : std::numeric_limits<double>::infinity()) * (m_quad ? 2.0 : 1.0);
    }

    // uv shifted by whole periods to the copy nearest `near`.
    [[nodiscard]] Vec2 unwrap(Vec2 uv, const Vec2& near) const
    {
        for (int k = 0; k < 2; ++k) {
            const double period = m_period.at(static_cast<std::size_t>(k));
            if (period > 0.0) {
                uv[k] += period * std::round((near[k] - uv[k]) / period);
            }
        }
        return uv;
    }

    // The scaled parameters of the point of the face nearest to `target`, by
    // at most `steps` Gauss-Newton steps from x (a nearby guess, so no
    // global search and no period shift); nothing when a step fails.
    [[nodiscard]] std::optional<Vec2> nearX(const Vec3& target, Vec2 x, int steps) const
    {
        for (int k = 0; k < steps; ++k) {
            const geom::SurfacePoint sp = at(x);
            const Vec3 ju = sp.du / m_su;
            const Vec3 jv = sp.dv / m_sv;
            const double a = ju.dot(ju);
            const double b = ju.dot(jv);
            const double c = jv.dot(jv);
            const double det = (a * c) - (b * b);
            if (!(det > 1e-24 * (a + c) * (a + c))) {
                return std::nullopt;
            }
            const Vec3 r = target - sp.point;
            const double ru = ju.dot(r);
            const double rv = jv.dot(r);
            const Vec2 step(((c * ru) - (b * rv)) / det, ((a * rv) - (b * ru)) / det);
            if (!step.allFinite()) {
                return std::nullopt;
            }
            x += step;
            if (step.squaredNorm() <= 1e-28 * (1.0 + x.squaredNorm())) {
                break;
            }
        }
        return x;
    }

    // --- Nodes and verts ----------------------------------------------------

    void reset()
    {
        m_nodes.clear();
        m_verts.clear();
        m_nodeOfGlobal.clear();
        m_vertsOfNode.clear();
        m_runs.clear();
        m_loopVerts.clear();
        m_odd.clear();
        m_middles.clear();
        m_middleVerts.clear();
        m_tv.clear();
        m_tn.clear();
        m_alive.clear();
        m_ver.clear();
        m_done.clear();
        m_free.clear();
        m_vt.clear();
        m_segs.clear();
        m_segOf.clear();
        m_elems.clear();
        m_triOfElem.clear();
    }

    std::int32_t addNode(const Node& node)
    {
        m_nodes.push_back(node);
        m_vertsOfNode.emplace_back();
        return static_cast<std::int32_t>(m_nodes.size() - 1);
    }

    std::int32_t nodeOfGlobal(const FaceNode& n, bool frozen)
    {
        if (const auto found = m_nodeOfGlobal.find(n.node); found != m_nodeOfGlobal.end()) {
            Node& node = m_nodes[ix(found->second)];
            node.frozen = node.frozen || frozen;
            return found->second;
        }
        const std::int32_t id = addNode(Node{.p = n.point,
                                             .global = n.node,
                                             .edge = kNone,
                                             .t = n.t,
                                             .pole = false,
                                             .frozen = frozen,
                                             .boundary = true});
        m_nodeOfGlobal.emplace(n.node, id);
        return id;
    }

    std::int32_t addVert(const Vec2& x, std::int32_t node)
    {
        m_verts.push_back(Vert{.x = x, .node = node, .acute = false});
        const auto id = static_cast<std::int32_t>(m_verts.size() - 1);
        m_vertsOfNode[ix(node)].push_back(id);
        m_vt.push_back(kNone);
        return id;
    }

    // The vert of `node` at x: an existing copy within the tolerance, or a
    // new one (seams: two copies of one node).
    std::int32_t vertFor(std::int32_t node, const Vec2& x)
    {
        for (const std::int32_t v : m_vertsOfNode[ix(node)]) {
            if ((m_verts[ix(v)].x - x).norm() <= m_tolX) {
                return v;
            }
        }
        return addVert(x, node);
    }

    [[nodiscard]] const Vec3& vertPoint(std::int32_t vert) const
    {
        return m_nodes[ix(m_verts[ix(vert)].node)].p;
    }

    [[nodiscard]] const Vec2& vertUv(std::int32_t vert) const { return m_verts[ix(vert)].x; }

    [[nodiscard]] std::int32_t nodeOf(std::int32_t vert) const { return m_verts[ix(vert)].node; }

    [[nodiscard]] bool isPole(std::int32_t vert) const { return m_nodes[ix(nodeOf(vert))].pole; }

    // --- 1. The border ------------------------------------------------------

    // The nodes of use j of loop l in the direction of the use.
    [[nodiscard]] std::vector<FaceNode> useNodes(std::size_t l, std::size_t j) const
    {
        std::vector<FaceNode> nodes = m_in.loops[l][j].nodes;
        if (m_face.loops[l][j].reversed) {
            std::ranges::reverse(nodes);
        }
        return nodes;
    }

    // The parameters at the start and the end of a use (degenerate edges).
    [[nodiscard]] std::pair<double, double> useEnds(const geom::FaceEdgeUse& use) const
    {
        const geom::TopoEdge& e = m_in.edges[ix(use.edge)];
        return use.reversed ? std::pair{e.last, e.first} : std::pair{e.first, e.last};
    }

    // Design §5.5 step 1. `quad`: the even nodes of even uses, the odd ones
    // kept as middles.
    bool buildBorder(bool quad)
    {
        m_tolX = std::max(m_in.tolerance * 1e-3, 1e-12);
        // The orientation of the outer loop in (x, y) (interior on the left
        // when counterclockwise).
        double area = 0.0;
        {
            std::vector<Vec2> polygon;
            for (std::size_t j = 0; j < m_face.loops[0].size(); ++j) {
                const geom::FaceEdgeUse& use = m_face.loops[0][j];
                if (!use.pcurve || use.edge < 0 || ix(use.edge) >= m_in.edges.size()) {
                    return false;
                }
                if (m_in.edges[ix(use.edge)].degenerate) {
                    const auto [t0, t1] = useEnds(use);
                    polygon.push_back(toX(use.pcurve->uv(t0)));
                    polygon.push_back(toX(use.pcurve->uv(t1)));
                    continue;
                }
                for (const FaceNode& n : useNodes(0, j)) {
                    polygon.push_back(toX(use.pcurve->uv(n.t)));
                }
            }
            for (std::size_t i = 0; i < polygon.size(); ++i) {
                const Vec2& a = polygon[i];
                const Vec2& b = polygon[(i + 1) % polygon.size()];
                area += (a.x() * b.y()) - (a.y() * b.x());
            }
        }
        if (!(std::abs(area) > 0.0) || !std::isfinite(area)) {
            return false;
        }
        m_ccw = area > 0.0;

        m_loopVerts.assign(m_face.loops.size(), {});
        for (std::size_t l = 0; l < m_face.loops.size(); ++l) {
            for (std::size_t j = 0; j < m_face.loops[l].size(); ++j) {
                const geom::FaceEdgeUse& use = m_face.loops[l][j];
                if (!use.pcurve || use.edge < 0 || ix(use.edge) >= m_in.edges.size()) {
                    return false;
                }
                const geom::TopoEdge& edge = m_in.edges[ix(use.edge)];
                const FaceEdgeNodes& given = m_in.loops[l][j];
                if (given.nodes.empty()) {
                    return false;
                }
                Run run;
                run.edge = use.edge;
                // A seam (an edge used twice by the face) is frozen: its two
                // copies must keep the same nodes.
                const bool twice =
                    std::ranges::count_if(m_face.loops,
                                          [&](const auto& other) {
                                              return std::ranges::count_if(
                                                         other, [&](const geom::FaceEdgeUse& u) {
                                                             return u.edge == use.edge;
                                                         }) > 0;
                                          }) > 1 ||
                    std::ranges::count_if(m_face.loops[l], [&](const geom::FaceEdgeUse& u) {
                        return u.edge == use.edge;
                    }) > 1;
                run.callerFrozen = given.frozen || edge.degenerate || !edge.curve;
                run.seam = twice;
                run.frozen = run.callerFrozen || twice;
                run.degenerate = edge.degenerate;
                run.pcurve = use.pcurve;
                if (edge.degenerate) {
                    poleRun(run, use, given.nodes.front());
                } else {
                    const std::vector<FaceNode> nodes = useNodes(l, j);
                    if (nodes.size() < 2) {
                        return false;
                    }
                    const std::size_t pieces = nodes.size() - 1;
                    const bool even = quad && pieces >= 2 && pieces % 2 == 0;
                    const auto r = static_cast<std::int32_t>(m_runs.size());
                    std::vector<std::int32_t> all;
                    std::vector<Vec2> xs;
                    for (const FaceNode& n : nodes) {
                        all.push_back(nodeOfGlobal(n, run.callerFrozen));
                        xs.push_back(toX(use.pcurve->uv(n.t)));
                    }
                    for (std::size_t k = 0; k < nodes.size(); ++k) {
                        if (even && k % 2 == 1) {
                            // REQ-027-18: the fixed middle of a coarse piece.
                            m_odd.emplace(std::tuple{r, std::min(all[k - 1], all[k + 1]),
                                                     std::max(all[k - 1], all[k + 1])},
                                          OddMiddle{.node = all[k], .x = xs[k]});
                            continue;
                        }
                        run.verts.push_back(vertFor(all[k], xs[k]));
                        run.at.push_back(nodes[k].t);
                    }
                }
                for (const std::int32_t v : run.verts) {
                    if (m_loopVerts[l].empty() || m_loopVerts[l].back() != v) {
                        m_loopVerts[l].push_back(v);
                    }
                }
                m_runs.push_back(std::move(run));
            }
            if (m_loopVerts[l].size() > 1 && m_loopVerts[l].front() == m_loopVerts[l].back()) {
                m_loopVerts[l].pop_back();
            }
        }
        // REQ-027-23: the constraint chains, projected on the face.
        for (const std::vector<FaceNode>& chain : m_in.constraints) {
            if (chain.size() < 2) {
                continue;
            }
            Run run;
            run.frozen = true;
            run.callerFrozen = true;
            Vec2 near = toX(Vec2(0.5 * (m_surf.domain()[0] + m_surf.domain()[1]),
                                 0.5 * (m_surf.domain()[2] + m_surf.domain()[3])));
            std::vector<std::int32_t> nodes;
            std::vector<Vec2> xs;
            for (std::size_t k = 0; k < chain.size(); ++k) {
                const auto found = m_nodeOfGlobal.find(chain[k].node);
                std::optional<Vec2> x;
                if (found != m_nodeOfGlobal.end() && !m_vertsOfNode[ix(found->second)].empty()) {
                    // On the border: its copy nearest to the chain.
                    double best = std::numeric_limits<double>::infinity();
                    for (const std::int32_t v : m_vertsOfNode[ix(found->second)]) {
                        const double d = (vertUv(v) - near).norm();
                        if (k == 0 || d < best) {
                            best = d;
                            x = vertUv(v);
                        }
                    }
                } else {
                    const Vec2 hintUv = toUv(near);
                    const std::optional<Vec2> uv = m_surf.project(chain[k].point, &hintUv);
                    if (uv) {
                        x = toX(k == 0 ? *uv : unwrap(*uv, hintUv));
                    }
                }
                if (!x) {
                    return false;
                }
                near = *x;
                const std::int32_t node = nodeOfGlobal(chain[k], true);
                xs.push_back(*x);
                nodes.push_back(node);
            }
            const bool even = quad && (chain.size() - 1) >= 2 && (chain.size() - 1) % 2 == 0;
            const auto r = static_cast<std::int32_t>(m_runs.size());
            for (std::size_t k = 0; k < nodes.size(); ++k) {
                if (even && k % 2 == 1) {
                    m_odd.emplace(std::tuple{r, std::min(nodes[k - 1], nodes[k + 1]),
                                             std::max(nodes[k - 1], nodes[k + 1])},
                                  OddMiddle{.node = nodes[k], .x = xs[k]});
                    continue;
                }
                run.verts.push_back(vertFor(nodes[k], xs[k]));
                run.at.push_back(static_cast<double>(k));
            }
            m_runs.push_back(std::move(run));
        }
        markAcute();
        return true;
    }

    // A pole: copies of the pole node along its line in (x, y), as many as
    // the ring of elements at one size from it needs (REQ-027-17).
    void poleRun(Run& run, const geom::FaceEdgeUse& use, const FaceNode& pole)
    {
        const std::int32_t node = nodeOfGlobal(pole, true);
        m_nodes[ix(node)].pole = true;
        const auto [t0, t1] = useEnds(use);
        const Vec2 a = toX(use.pcurve->uv(t0));
        const Vec2 b = toX(use.pcurve->uv(t1));
        const Vec2 d = b - a;
        int copies = 1;
        const double h = sizeAt(pole.point);
        if (d.norm() > m_tolX && std::isfinite(h)) {
            Vec2 inward = m_ccw ? Vec2(-d.y(), d.x()) : Vec2(d.y(), -d.x());
            inward.normalize();
            const Vec2 mid = 0.5 * (a + b);
            const double extent = std::max(d.norm(), 1e-12) * 4.0;
            double s = h * 1e-3;
            while (s < extent && (point(mid + (s * inward)) - pole.point).norm() < h) {
                s *= 1.5;
            }
            s = std::min(s, extent);
            double ring = 0.0;
            Vec3 last = point(a + (s * inward));
            for (int i = 1; i <= kRingSamples; ++i) {
                const Vec3 p =
                    point(a + (d * (static_cast<double>(i) / kRingSamples)) + (s * inward));
                ring += (p - last).norm();
                last = p;
            }
            copies = std::clamp(static_cast<int>(std::lround(ring / h)), 1, kMaxPoleCopies);
        }
        for (int i = 0; i <= copies; ++i) {
            const double t = t0 + ((t1 - t0) * i / copies);
            const Vec2 x = i == 0 ? a : (i == copies ? b : toX(use.pcurve->uv(t)));
            run.verts.push_back(vertFor(node, x));
            run.at.push_back(t);
        }
    }

    // The interior angle in 3D at vert v of the border between its
    // neighbours along the loop (interior on the left of the loop in (u, v)
    // when the outer loop is counterclockwise).
    [[nodiscard]] double interiorAngle(std::int32_t prev, std::int32_t v, std::int32_t next) const
    {
        Vec3 n = uvNormal(vertUv(v));
        if (!(n.norm() > 0.0)) {
            return kPi;
        }
        n.normalize();
        Vec3 d1 = vertPoint(next) - vertPoint(v);
        Vec3 d2 = vertPoint(prev) - vertPoint(v);
        d1 -= n * d1.dot(n);
        d2 -= n * d2.dot(n);
        double angle = std::atan2(d1.cross(d2).dot(n), d1.dot(d2));
        if (!m_ccw) {
            angle = -angle;
        }
        if (angle < 0.0) {
            angle += 2.0 * kPi;
        }
        return angle;
    }

    void markAcute()
    {
        for (const auto& loop : m_loopVerts) {
            const std::size_t n = loop.size();
            if (n < 3) {
                continue;
            }
            for (std::size_t i = 0; i < n; ++i) {
                const std::int32_t prev = loop[(i + n - 1) % n];
                const std::int32_t v = loop[i];
                const std::int32_t next = loop[(i + 1) % n];
                if (isPole(v) || nodeOf(prev) == nodeOf(v) || nodeOf(next) == nodeOf(v)) {
                    continue;
                }
                if (interiorAngle(prev, v, next) < kAcuteCorner) {
                    m_verts[ix(v)].acute = true;
                }
            }
        }
    }

    // --- 3. The triangulation -----------------------------------------------

    std::optional<SurfaceFaceFailure> freeMesh()
    {
        CdtInput cdt;
        cdt.tolerance = m_tolX;
        cdt.points.reserve(m_verts.size());
        for (const Vert& v : m_verts) {
            cdt.points.push_back(v.x);
        }
        for (const Run& run : m_runs) {
            CdtRun r;
            r.points = run.verts;
            r.at = run.at;
            r.closed = false;
            r.loop = run.edge >= 0;
            r.frozen = run.frozen;
            r.degenerate = run.degenerate;
            if (!run.frozen && run.pcurve) {
                r.curve = [this, pcurve = run.pcurve](double t) { return toX(pcurve->uv(t)); };
            }
            cdt.runs.push_back(std::move(r));
        }
        RefineOptions refine;
        refine.stop = m_in.stop;
        refine.maxPoints = m_in.maxPoints;
        refine.minSize = m_in.tolerance;
        if (m_in.size) {
            refine.size = [this](const Vec2& x) { return sizeAt(point(x)); };
        }
        refine.metric = [this](const Vec2& x) { return metric(x); };
        auto triangulated = triangulate(cdt, &refine);
        if (!triangulated) {
            return failureOf(triangulated.error());
        }
        const PlanarMesh& mesh = *triangulated;

        // The points of the triangulation as verts.
        std::vector<std::int32_t> vertOf(mesh.points.size(), kNone);
        for (std::size_t i = 0; i < mesh.points.size(); ++i) {
            if (mesh.inputPoint[i] >= 0) {
                vertOf[i] = mesh.inputPoint[i];
                continue;
            }
            const RunPlace& place = mesh.place[i];
            Node node;
            if (place.run >= 0) {
                const Run& run = m_runs[ix(place.run)];
                const geom::TopoEdge& edge = m_in.edges[ix(run.edge)];
                node.p = edge.curve->point(place.at);
                node.edge = run.edge;
                node.t = place.at;
                node.boundary = true;
            } else {
                node.p = point(mesh.points[i]);
            }
            vertOf[i] = addVert(mesh.points[i], addNode(node));
        }
        for (const RunEdge& e : mesh.constrained) {
            addSeg(vertOf[ix(e.a)], vertOf[ix(e.b)], Seg{.run = e.run, .atA = e.atA, .atB = e.atB});
        }
        std::vector<Tri> created;
        created.reserve(mesh.elements.size());
        for (const auto& e : mesh.elements) {
            created.push_back({vertOf[ix(e[0])], vertOf[ix(e[1])], vertOf[ix(e[2])]});
        }
        buildTriangles(created);
        if (stopped()) {
            return SurfaceFaceFailure::Cancelled;
        }

        // 4. The flips and the refinement in 3D.
        flipAll();
        for (int round = 0; round < kRefineRounds; ++round) {
            if (const auto error = refine3d()) {
                return error;
            }
            if (flipAll() == 0) {
                break;
            }
        }

        // 5. The poles: the triangles with two corners there go.
        for (std::size_t t = 0; t < m_tv.size(); ++t) {
            if (m_alive[t] == 0) {
                continue;
            }
            const Tri& v = m_tv[t];
            const auto atPole = [&](std::int32_t a, std::int32_t b) {
                return nodeOf(a) == nodeOf(b) && isPole(a);
            };
            if (atPole(v[0], v[1]) || atPole(v[1], v[2]) || atPole(v[2], v[0])) {
                continue;
            }
            m_elems.push_back({v[0], v[1], v[2], kNone});
            m_triOfElem.push_back(static_cast<std::int32_t>(t));
        }

        // 6. The quads.
        if (m_quad) {
            recombineAndSplit3d();
        }
        if (stopped()) {
            return SurfaceFaceFailure::Cancelled;
        }
        // 7. The smoothing.
        smooth3d();
        return std::nullopt;
    }

    // --- Triangles ----------------------------------------------------------

    void addSeg(std::int32_t a, std::int32_t b, const Seg& seg)
    {
        m_segs.push_back(seg);
        m_segOf[pairKey(a, b)] = static_cast<std::int32_t>(m_segs.size() - 1);
    }

    // The constrained edge a -> b or b -> a, and whether it runs a -> b.
    [[nodiscard]] std::int32_t segOf(std::int32_t a, std::int32_t b, bool* forward = nullptr) const
    {
        if (const auto found = m_segOf.find(pairKey(a, b)); found != m_segOf.end()) {
            if (forward != nullptr) {
                *forward = true;
            }
            return found->second;
        }
        if (const auto found = m_segOf.find(pairKey(b, a)); found != m_segOf.end()) {
            if (forward != nullptr) {
                *forward = false;
            }
            return found->second;
        }
        return kNone;
    }

    std::int32_t newTri(const Tri& v)
    {
        std::int32_t t = kNone;
        if (!m_free.empty()) {
            t = m_free.back();
            m_free.pop_back();
            m_tv[ix(t)] = v;
            m_tn[ix(t)] = {kNone, kNone, kNone};
            m_alive[ix(t)] = 1;
            ++m_ver[ix(t)];
            m_done[ix(t)] = 0;
        } else {
            t = static_cast<std::int32_t>(m_tv.size());
            m_tv.push_back(v);
            m_tn.push_back({kNone, kNone, kNone});
            m_alive.push_back(1);
            m_ver.push_back(0);
            m_done.push_back(0);
        }
        for (const std::int32_t p : v) {
            m_vt[ix(p)] = t;
        }
        return t;
    }

    // The edge of t opposite its corner k.
    [[nodiscard]] std::pair<std::int32_t, std::int32_t> edgeOf(std::int32_t t, std::size_t k) const
    {
        const Tri& v = m_tv[ix(t)];
        return {v[next3(k)], v[prev3(k)]};
    }

    [[nodiscard]] std::size_t cornerOf(std::int32_t t, std::int32_t p) const
    {
        const Tri& v = m_tv[ix(t)];
        for (std::size_t k = 0; k < 3; ++k) {
            if (v[k] == p) {
                return k;
            }
        }
        return 3;
    }

    // The corner of t opposite its directed edge a -> b, or 3.
    [[nodiscard]] std::size_t edgeIndex(std::int32_t t, std::int32_t a, std::int32_t b) const
    {
        const Tri& v = m_tv[ix(t)];
        for (std::size_t k = 0; k < 3; ++k) {
            if (v[next3(k)] == a && v[prev3(k)] == b) {
                return k;
            }
        }
        return 3;
    }

    void buildTriangles(const std::vector<Tri>& tris)
    {
        m_tv.reserve(tris.size());
        m_tn.reserve(tris.size());
        m_alive.reserve(tris.size());
        m_ver.reserve(tris.size());
        m_done.reserve(tris.size());
        for (const Tri& v : tris) {
            newTri(v);
        }
        // The directed edges a -> b by their first vert a (in the order of
        // the triangles): the neighbour across a -> b holds b -> a (the last
        // one, if ever two did).
        const std::size_t n = m_verts.size();
        std::vector<std::uint32_t> start(n + 1, 0);
        for (const Tri& v : m_tv) {
            for (const std::int32_t a : v) {
                ++start[ix(a) + 1];
            }
        }
        for (std::size_t i = 0; i < n; ++i) {
            start[i + 1] += start[i];
        }
        std::vector<std::pair<std::int32_t, std::int32_t>> out(start[n]); // (b, triangle)
        {
            std::vector<std::uint32_t> fill(start.begin(), start.end() - 1);
            for (std::size_t t = 0; t < m_tv.size(); ++t) {
                for (std::size_t k = 0; k < 3; ++k) {
                    const auto [a, b] = edgeOf(static_cast<std::int32_t>(t), k);
                    out[fill[ix(a)]++] = {b, static_cast<std::int32_t>(t)};
                }
            }
        }
        for (std::size_t t = 0; t < m_tv.size(); ++t) {
            for (std::size_t k = 0; k < 3; ++k) {
                const auto [a, b] = edgeOf(static_cast<std::int32_t>(t), k);
                std::int32_t across = kNone;
                for (std::uint32_t i = start[ix(b) + 1]; i > start[ix(b)]; --i) {
                    if (out[i - 1].first == a) {
                        across = out[i - 1].second;
                        break;
                    }
                }
                m_tn[t][k] = across;
            }
        }
    }

    // Replaces the triangles `removed` by `created` over the same region,
    // linking the neighbours. Returns the new triangles.
    std::vector<std::int32_t> replace(const std::vector<std::int32_t>& removed,
                                      const std::vector<Tri>& created)
    {
        struct Outer
        {
            std::int32_t a;
            std::int32_t b;
            std::int32_t tri;
        };
        std::vector<Outer> outer;
        for (const std::int32_t r : removed) {
            for (std::size_t k = 0; k < 3; ++k) {
                const std::int32_t x = m_tn[ix(r)][k];
                if (std::ranges::find(removed, x) == removed.end()) {
                    const auto [a, b] = edgeOf(r, k);
                    outer.push_back({.a = a, .b = b, .tri = x});
                }
            }
        }
        for (const std::int32_t r : removed) {
            m_alive[ix(r)] = 0;
            ++m_ver[ix(r)];
            m_free.push_back(r);
        }
        std::vector<std::int32_t> made;
        made.reserve(created.size());
        for (const Tri& v : created) {
            made.push_back(newTri(v));
        }
        for (const std::int32_t n : made) {
            for (std::size_t k = 0; k < 3; ++k) {
                const auto [a, b] = edgeOf(n, k);
                std::int32_t across = kNone;
                bool inside = false;
                for (const std::int32_t o : made) {
                    if (o != n && edgeIndex(o, b, a) != 3) {
                        across = o;
                        inside = true;
                        break;
                    }
                }
                if (!inside) {
                    for (const Outer& o : outer) {
                        if (o.a == a && o.b == b) {
                            across = o.tri;
                            break;
                        }
                    }
                    if (across >= 0) {
                        const std::size_t j = edgeIndex(across, b, a);
                        if (j != 3) {
                            m_tn[ix(across)][j] = n;
                        }
                    }
                }
                m_tn[ix(n)][k] = across;
            }
        }
        return made;
    }

    // The 3D angle at corner k of t.
    [[nodiscard]] double angle3(std::int32_t t, std::size_t k) const
    {
        const Tri& v = m_tv[ix(t)];
        return angleBetween(vertPoint(v[next3(k)]) - vertPoint(v[k]),
                            vertPoint(v[prev3(k)]) - vertPoint(v[k]));
    }

    [[nodiscard]] bool ccw(std::int32_t a, std::int32_t b, std::int32_t c) const
    {
        return orient2d(vertUv(a), vertUv(b), vertUv(c)) > 0.0;
    }

    // Design §5.5 step 4: the edge opposite corner k of t is flipped when the
    // two 3D angles facing it sum over pi, the new triangles stay
    // counterclockwise in (x, y) and none has two copies of one node.
    [[nodiscard]] bool shouldFlip(std::int32_t t, std::size_t k) const
    {
        const std::int32_t u = m_tn[ix(t)][k];
        if (u < 0) {
            return false;
        }
        const auto [b, c] = edgeOf(t, k);
        const std::size_t j = edgeIndex(u, c, b);
        if (j == 3) {
            return false;
        }
        const std::int32_t a = m_tv[ix(t)][k];
        const std::int32_t d = m_tv[ix(u)][j];
        // The angles alpha at a and beta at d sum over pi when
        // sin(alpha + beta) < 0: |e1 x e2| (f1 . f2) + (e1 . e2) |f1 x f2|,
        // over the product of the lengths (both angles in [0, pi]).
        const Vec3& pb = vertPoint(b);
        const Vec3& pc = vertPoint(c);
        const Vec3 e1 = pb - vertPoint(a);
        const Vec3 e2 = pc - vertPoint(a);
        const Vec3 f1 = pc - vertPoint(d);
        const Vec3 f2 = pb - vertPoint(d);
        const double s1 = e1.cross(e2).norm();
        const double s2 = f1.cross(f2).norm();
        const double sum = (s1 * f1.dot(f2)) + (e1.dot(e2) * s2);
        if (!(sum < -1e-10 * std::sqrt(e1.squaredNorm() * e2.squaredNorm() * f1.squaredNorm() *
                                       f2.squaredNorm()))) {
            return false;
        }
        return nodeOf(a) != nodeOf(d) && ccw(a, b, d) && ccw(a, d, c) && segOf(b, c) < 0;
    }

    // Flips the edge opposite corner k of t; returns the two new triangles.
    std::array<std::int32_t, 2> flip(std::int32_t t, std::size_t k)
    {
        const std::int32_t u = m_tn[ix(t)][k];
        const auto [b, c] = edgeOf(t, k);
        const std::int32_t a = m_tv[ix(t)][k];
        const std::int32_t d = m_tv[ix(u)][edgeIndex(u, c, b)];
        const auto made = replace({t, u}, {Tri{a, b, d}, Tri{a, d, c}});
        return {made[0], made[1]};
    }

    // The flips until none applies; returns how many.
    // One sweep over the triangles, then only the triangles the flips made
    // (a flip changes no other edge).
    std::size_t flipAll()
    {
        std::size_t flips = 0;
        std::vector<std::int32_t> stack;
        const std::size_t limit = static_cast<std::size_t>(kFlipSweeps) * m_tv.size();
        const auto settle = [&] {
            while (!stack.empty() && flips < limit) {
                const std::int32_t t = stack.back();
                stack.pop_back();
                for (std::size_t k = 0; k < 3; ++k) {
                    if (m_alive[ix(t)] != 0 && shouldFlip(t, k)) {
                        const auto made = flip(t, k);
                        stack.push_back(made[1]);
                        stack.push_back(made[0]);
                        ++flips;
                        break;
                    }
                }
            }
        };
        for (std::size_t t = 0; t < m_tv.size(); ++t) {
            for (std::size_t k = 0; k < 3; ++k) {
                if (m_alive[t] != 0 && shouldFlip(static_cast<std::int32_t>(t), k)) {
                    const auto made = flip(static_cast<std::int32_t>(t), k);
                    stack.push_back(made[1]);
                    stack.push_back(made[0]);
                    ++flips;
                    settle();
                }
            }
        }
        return flips;
    }

    // The triangles around vert p.
    [[nodiscard]] std::vector<std::int32_t> around(std::int32_t p) const
    {
        std::vector<std::int32_t> found;
        std::int32_t start = m_vt[ix(p)];
        if (start < 0 || m_alive[ix(start)] == 0 || cornerOf(start, p) == 3) {
            start = kNone;
            for (std::size_t t = 0; t < m_tv.size(); ++t) {
                if (m_alive[t] != 0 && cornerOf(static_cast<std::int32_t>(t), p) != 3) {
                    start = static_cast<std::int32_t>(t);
                    break;
                }
            }
        }
        if (start < 0) {
            return found;
        }
        std::vector<std::int32_t> stack{start};
        while (!stack.empty()) {
            const std::int32_t t = stack.back();
            stack.pop_back();
            if (std::ranges::find(found, t) != found.end()) {
                continue;
            }
            found.push_back(t);
            const std::size_t k = cornerOf(t, p);
            for (const std::size_t e : {next3(k), prev3(k)}) {
                const std::int32_t x = m_tn[ix(t)][e];
                if (x >= 0 && m_alive[ix(x)] != 0 && cornerOf(x, p) != 3 &&
                    std::ranges::find(found, x) == found.end()) {
                    stack.push_back(x);
                }
            }
        }
        return found;
    }

    // Lawson's flips around a new vert p.
    void legalizeAround(std::int32_t p)
    {
        std::vector<std::int32_t> stack = around(p);
        std::size_t guard = 0;
        while (!stack.empty() && ++guard < 100'000) {
            const std::int32_t t = stack.back();
            stack.pop_back();
            if (m_alive[ix(t)] == 0) {
                continue;
            }
            const std::size_t k = cornerOf(t, p);
            if (k == 3 || !shouldFlip(t, k)) {
                continue;
            }
            const auto made = flip(t, k);
            stack.push_back(made[0]);
            stack.push_back(made[1]);
        }
    }

    // --- 4. The refinement in 3D --------------------------------------------

    // A triangle the angle rule does not bind (REQ-027-15): at a pole or at
    // a corner of the border under 60 degrees.
    [[nodiscard]] bool exempt(std::int32_t t) const
    {
        for (const std::int32_t v : m_tv[ix(t)]) {
            if (isPole(v) || m_verts[ix(v)].acute) {
                return true;
            }
        }
        return false;
    }

    struct Located
    {
        std::int32_t tri = kNone;
        std::int32_t a = kNone; // the constrained edge crossed, a -> b
        std::int32_t b = kNone;
    };

    // A visibility walk to x from t, stopped by a constrained edge.
    [[nodiscard]] Located locate(std::int32_t t, const Vec2& x) const
    {
        for (std::size_t step = 0; step < 4 * m_tv.size() + 16; ++step) {
            bool moved = false;
            for (std::size_t s = 0; s < 3; ++s) {
                const std::size_t k = (s + step) % 3;
                const auto [a, b] = edgeOf(t, k);
                if (orient2d(vertUv(a), vertUv(b), x) < 0.0) {
                    const std::int32_t n = m_tn[ix(t)][k];
                    if (segOf(a, b) >= 0 || n < 0) {
                        return {.tri = kNone, .a = a, .b = b};
                    }
                    t = n;
                    moved = true;
                    break;
                }
            }
            if (!moved) {
                return {.tri = t, .a = kNone, .b = kNone};
            }
        }
        return {};
    }

    // The other copy of a seam piece: the constrained edge of another use
    // of the same edge over the same parameters, as {a, b, seg}.
    [[nodiscard]] std::optional<std::array<std::int32_t, 3>> twinOf(std::int32_t s) const
    {
        const Seg& seg = m_segs[ix(s)];
        const std::int32_t edge = m_runs[ix(seg.run)].edge;
        const double lo = std::min(seg.atA, seg.atB);
        const double hi = std::max(seg.atA, seg.atB);
        for (const auto& [key, other] : m_segOf) {
            const Seg& o = m_segs[ix(other)];
            if (other == s || o.run == seg.run || m_runs[ix(o.run)].edge != edge ||
                std::min(o.atA, o.atB) != lo || std::max(o.atA, o.atB) != hi) {
                continue;
            }
            return std::array{static_cast<std::int32_t>(key >> 32U),
                              static_cast<std::int32_t>(key & 0xFFFFFFFFU), other};
        }
        return std::nullopt;
    }

    // A piece of a use the caller did not freeze, not a pole; a seam piece
    // only with its other copy (both are split together).
    [[nodiscard]] bool splittable(std::int32_t a, std::int32_t b) const
    {
        const std::int32_t s = segOf(a, b);
        if (s < 0) {
            return false;
        }
        const Run& run = m_runs[ix(m_segs[ix(s)].run)];
        if (run.callerFrozen || run.degenerate || run.edge < 0 ||
            !((vertPoint(a) - vertPoint(b)).norm() > 100.0 * m_in.tolerance)) {
            return false;
        }
        return !run.seam || twinOf(s).has_value();
    }

    // Splits the constrained edge a -> b (seg s, in its run's order) at
    // vert m.
    void splitCopy(std::int32_t a, std::int32_t b, std::int32_t s, std::int32_t m)
    {
        const Seg seg = m_segs[ix(s)];
        const double tm = m_nodes[ix(nodeOf(m))].t;
        m_segOf.erase(pairKey(a, b));
        addSeg(a, m, Seg{.run = seg.run, .atA = seg.atA, .atB = tm});
        addSeg(m, b, Seg{.run = seg.run, .atA = tm, .atB = seg.atB});
        std::vector<std::int32_t> removed;
        std::vector<Tri> created;
        for (const auto& [p, q] : {std::pair{a, b}, std::pair{b, a}}) {
            for (std::size_t t = 0; t < m_tv.size(); ++t) {
                if (m_alive[t] == 0) {
                    continue;
                }
                const std::size_t k = edgeIndex(static_cast<std::int32_t>(t), p, q);
                if (k != 3) {
                    const std::int32_t apex = m_tv[t][k];
                    removed.push_back(static_cast<std::int32_t>(t));
                    created.push_back({apex, p, m});
                    created.push_back({apex, m, q});
                    break;
                }
            }
        }
        replace(removed, created);
        legalizeAround(m);
    }

    // Splits the constrained edge a - b (and its seam copy) at the middle of
    // its parameter, on the edge's curve; returns the new verts.
    std::vector<std::int32_t> splitSeg(std::int32_t a, std::int32_t b)
    {
        bool forward = true;
        const std::int32_t s = segOf(a, b, &forward);
        const Seg seg = m_segs[ix(s)];
        if (!forward) {
            std::swap(a, b);
        }
        const Run& run = m_runs[ix(seg.run)];
        const std::optional<std::array<std::int32_t, 3>> twin = run.seam ? twinOf(s) : std::nullopt;
        const double tm = 0.5 * (seg.atA + seg.atB);
        const geom::TopoEdge& edge = m_in.edges[ix(run.edge)];
        const std::int32_t node = addNode(Node{.p = edge.curve->point(tm),
                                               .global = kNone,
                                               .edge = run.edge,
                                               .t = tm,
                                               .pole = false,
                                               .frozen = false,
                                               .boundary = true});
        const std::int32_t m = addVert(toX(run.pcurve->uv(tm)), node);
        splitCopy(a, b, s, m);
        std::vector<std::int32_t> made{m};
        if (twin) {
            const Run& other = m_runs[ix(m_segs[ix((*twin)[2])].run)];
            const std::int32_t m2 = addVert(toX(other.pcurve->uv(tm)), node);
            splitCopy((*twin)[0], (*twin)[1], (*twin)[2], m2);
            made.push_back(m2);
        }
        return made;
    }

    std::optional<SurfaceFaceFailure> refine3d()
    {
        std::deque<std::pair<std::int32_t, std::uint32_t>> queue;
        for (std::size_t t = 0; t < m_tv.size(); ++t) {
            if (m_alive[t] != 0) {
                queue.emplace_back(static_cast<std::int32_t>(t), m_ver[t]);
            }
        }
        const auto queueAround = [&](std::int32_t p) {
            for (const std::int32_t t : around(p)) {
                queue.emplace_back(t, m_ver[ix(t)]);
            }
        };
        std::size_t ops = 0;
        while (!queue.empty()) {
            if (++ops % kCheckEvery == 0 && stopped()) {
                return SurfaceFaceFailure::Cancelled;
            }
            if (m_verts.size() > m_in.maxPoints) {
                return SurfaceFaceFailure::TooManyPoints;
            }
            const auto [t, version] = queue.front();
            queue.pop_front();
            if (m_alive[ix(t)] == 0 || m_ver[ix(t)] != version || m_done[ix(t)] != 0 || exempt(t)) {
                continue;
            }
            const Tri v = m_tv[ix(t)];
            const Vec3 pa = vertPoint(v[0]);
            const Vec3 ea = vertPoint(v[1]) - pa;
            const Vec3 eb = vertPoint(v[2]) - pa;
            double least = kPi;
            for (std::size_t k = 0; k < 3; ++k) {
                least = std::min(least, angle3(t, k));
            }
            const double aa = ea.dot(ea);
            const double ab = ea.dot(eb);
            const double bb = eb.dot(eb);
            const double det = (aa * bb) - (ab * ab);
            if (!(det > 0.0)) {
                m_done[ix(t)] = 1;
                continue;
            }
            const double s = 0.5 * (bb * aa - ab * bb) / det;
            const double r = 0.5 * (aa * bb - ab * aa) / det;
            const double radius = (s * ea + r * eb).norm();
            const Vec3 centroid = pa + ((ea + eb) / 3.0);
            const bool big =
                radius > kSizeSlack * sizeAt(centroid) / std::numbers::sqrt3 && radius > 0.0;
            if (!(least < kTargetAngle) && !big) {
                continue;
            }
            const Vec2 x = ((1.0 - s - r) * vertUv(v[0])) + (s * vertUv(v[1])) + (r * vertUv(v[2]));
            if (!x.allFinite()) {
                m_done[ix(t)] = 1;
                continue;
            }
            const Located where = locate(t, x);
            if (where.tri < 0) {
                if (where.a >= 0 && splittable(where.a, where.b)) {
                    for (const std::int32_t m : splitSeg(where.a, where.b)) {
                        queueAround(m);
                    }
                    if (m_alive[ix(t)] != 0) {
                        queue.emplace_back(t, m_ver[ix(t)]);
                    }
                } else {
                    m_done[ix(t)] = 1;
                }
                continue;
            }
            // Ruppert: a point inside the diametral sphere of a constrained
            // edge nearby splits that edge instead (frozen: nothing).
            const Vec3 p = point(x);
            bool frozenHit = false;
            std::pair<std::int32_t, std::int32_t> hit{kNone, kNone};
            std::vector<std::int32_t> near{where.tri};
            for (const std::int32_t n : m_tn[ix(where.tri)]) {
                if (n >= 0) {
                    near.push_back(n);
                }
            }
            for (const std::int32_t n : near) {
                for (std::size_t k = 0; k < 3 && hit.first < 0; ++k) {
                    const auto [a, b] = edgeOf(n, k);
                    if (segOf(a, b) < 0 || (vertPoint(a) - p).dot(vertPoint(b) - p) >= 0.0) {
                        continue;
                    }
                    if (splittable(a, b)) {
                        hit = {a, b};
                    } else {
                        frozenHit = true;
                    }
                }
            }
            if (hit.first >= 0) {
                for (const std::int32_t m : splitSeg(hit.first, hit.second)) {
                    queueAround(m);
                }
                if (m_alive[ix(t)] != 0) {
                    queue.emplace_back(t, m_ver[ix(t)]);
                }
                continue;
            }
            if (frozenHit) {
                m_done[ix(t)] = 1;
                continue;
            }
            const std::int32_t inserted = insertAt(where.tri, x, p);
            if (inserted < 0) {
                m_done[ix(t)] = 1;
                continue;
            }
            queueAround(inserted);
        }
        return std::nullopt;
    }

    // Inserts a new node at x (point p) in triangle t, or on one of its
    // edges; returns the vert, or kNone.
    std::int32_t insertAt(std::int32_t t, const Vec2& x, const Vec3& p)
    {
        const Tri v = m_tv[ix(t)];
        std::array<double, 3> side{};
        for (std::size_t k = 0; k < 3; ++k) {
            side[k] = orient2d(vertUv(v[next3(k)]), vertUv(v[prev3(k)]), x);
        }
        for (const std::int32_t c : v) {
            if ((vertUv(c) - x).norm() <= m_tolX) {
                return kNone;
            }
        }
        std::size_t onEdge = 3;
        for (std::size_t k = 0; k < 3; ++k) {
            if (side[k] < 0.0) {
                return kNone;
            }
            if (side[k] == 0.0) {
                onEdge = k;
            }
        }
        const std::int32_t node = addNode(Node{.p = p});
        const std::int32_t m = addVert(x, node);
        if (onEdge == 3) {
            replace({t}, {Tri{v[0], v[1], m}, Tri{v[1], v[2], m}, Tri{v[2], v[0], m}});
        } else {
            const auto [a, b] = edgeOf(t, onEdge);
            if (segOf(a, b) >= 0) {
                return kNone; // not reached: the walk stops there
            }
            const std::int32_t apex = v[onEdge];
            std::vector<std::int32_t> removed{t};
            std::vector<Tri> created{Tri{apex, a, m}, Tri{apex, m, b}};
            const std::int32_t u = m_tn[ix(t)][onEdge];
            if (u >= 0) {
                const std::size_t j = edgeIndex(u, b, a);
                const std::int32_t other = m_tv[ix(u)][j];
                removed.push_back(u);
                created.push_back(Tri{other, b, m});
                created.push_back(Tri{other, m, a});
            }
            replace(removed, created);
        }
        legalizeAround(m);
        return m;
    }

    // --- 6. Quads -----------------------------------------------------------

    // The face normal (du x dv, unit) at the mean of the verts.
    [[nodiscard]] Vec3 normalOf(std::span<const std::int32_t> verts) const
    {
        Vec2 x = Vec2::Zero();
        for (const std::int32_t v : verts) {
            x += vertUv(v);
        }
        x /= static_cast<double>(verts.size());
        const Vec3 n = uvNormal(x);
        return n.norm() > 0.0 ? Vec3(n.normalized()) : Vec3::Zero();
    }

    // The quality in [0, 1] of an element in 3D (design §5.5 step 6, 7): a
    // triangle its least angle over 60 degrees, a quad 1 - max |angle - 90|
    // / 90; negative when it turns against the face normal or is not
    // counterclockwise in (x, y).
    [[nodiscard]] double quality(const Elem& e) const
    {
        const int n = cornerCount(e);
        const std::span<const std::int32_t> verts(e.data(), static_cast<std::size_t>(n));
        const Vec3 normal = normalOf(verts);
        double worst = 0.0;
        double least = kPi;
        for (int k = 0; k < n; ++k) {
            const std::int32_t prev = e[static_cast<std::size_t>((k + n - 1) % n)];
            const std::int32_t here = e[static_cast<std::size_t>(k)];
            const std::int32_t next = e[static_cast<std::size_t>((k + 1) % n)];
            if (orient2d(vertUv(prev), vertUv(here), vertUv(next)) <= 0.0) {
                return -1.0;
            }
            const Vec3 u = vertPoint(next) - vertPoint(here);
            const Vec3 w = vertPoint(prev) - vertPoint(here);
            if (!(w.cross(u).dot(normal) < 0.0) && n == 3) {
                return -1.0;
            }
            if (n == 4 && !((vertPoint(here) - vertPoint(prev)).cross(u).dot(normal) > 0.0)) {
                return -1.0;
            }
            const double angle = angleBetween(u, w);
            least = std::min(least, angle);
            worst = std::max(worst, std::abs(angle - (kPi / 2.0)));
        }
        if (n == 3) {
            return least / (kPi / 3.0);
        }
        return std::max(0.0, 1.0 - (worst / (kPi / 2.0)));
    }

    // A new node of the quads whose place on the face is found later (in
    // parallel): the point nearest `target` from xm, when nearer than
    // `limit`, else at xm.
    struct NearJob
    {
        std::int32_t vert = kNone;
        Vec2 xm = Vec2::Zero();
        Vec3 target = Vec3::Zero();
        double limit = 0.0;
    };

    // A middle through other verts of nodes that already have one (across a
    // seam): resolved once the jobs are done.
    struct SeamMiddle
    {
        std::int32_t node = kNone;
        Vec2 xm = Vec2::Zero();
        std::uint64_t vertKey = 0;
    };

    void placeJobs(const std::vector<NearJob>& jobs)
    {
        forEach(jobs.size(), [&](std::size_t i) {
            const NearJob& job = jobs[i];
            Vec2 x = job.xm;
            Vec3 p = point(job.xm);
            if (const std::optional<Vec2> near = nearX(job.target, job.xm, kNearSteps)) {
                const Vec3 q = point(*near);
                if ((q - job.target).norm() < job.limit) {
                    x = *near;
                    p = q;
                }
            }
            m_verts[ix(job.vert)].x = x;
            m_nodes[ix(nodeOf(job.vert))].p = p;
        });
    }

    // The middle of the side a - b of an element (design §5.5 step 6): the
    // odd node of a Quad use, the edge's curve at the middle parameter, or
    // the surface point nearest the 3D middle (a job). Returns the vert, or
    // -2 - i for seams[i].
    std::int32_t middleVert(std::int32_t a, std::int32_t b, std::vector<NearJob>& jobs,
                            std::vector<SeamMiddle>& seams)
    {
        const std::int32_t na = nodeOf(a);
        const std::int32_t nb = nodeOf(b);
        const Vec2 xm = 0.5 * (vertUv(a) + vertUv(b));
        bool forward = true;
        const std::int32_t s = segOf(a, b, &forward);
        if (s >= 0) {
            const Seg& seg = m_segs[ix(s)];
            const auto odd = m_odd.find(std::tuple{seg.run, std::min(na, nb), std::max(na, nb)});
            if (odd != m_odd.end()) {
                return vertFor(odd->second.node, odd->second.x);
            }
            const Run& run = m_runs[ix(seg.run)];
            if (run.edge >= 0 && run.pcurve && !run.degenerate) {
                const double tm = 0.5 * (seg.atA + seg.atB);
                const Vec2 x = toX(run.pcurve->uv(tm));
                const auto key = undirectedKey(na, nb);
                std::int32_t node = kNone;
                if (const auto found = m_middles.find(key); found != m_middles.end()) {
                    node = found->second;
                } else {
                    node = addNode(Node{.p = m_in.edges[ix(run.edge)].curve->point(tm),
                                        .global = kNone,
                                        .edge = run.edge,
                                        .t = tm,
                                        .pole = false,
                                        .frozen = false,
                                        .boundary = true});
                    m_middles.emplace(key, node);
                }
                return vertFor(node, x);
            }
        }
        const auto key = undirectedKey(na, nb);
        const auto vertKey = undirectedKey(a, b);
        if (const auto found = m_middleVerts.find(vertKey); found != m_middleVerts.end()) {
            return found->second;
        }
        if (const auto found = m_middles.find(key); found != m_middles.end()) {
            seams.push_back({.node = found->second, .xm = xm, .vertKey = vertKey});
            return -2 - static_cast<std::int32_t>(seams.size() - 1);
        }
        const std::int32_t node = addNode(Node{.boundary = s >= 0});
        m_nodes[ix(node)].frozen = s >= 0;
        m_middles.emplace(key, node);
        const std::int32_t v = addVert(xm, node);
        m_middleVerts.emplace(vertKey, v);
        jobs.push_back({.vert = v,
                        .xm = xm,
                        .target = 0.5 * (vertPoint(a) + vertPoint(b)),
                        .limit = (vertPoint(a) - vertPoint(b)).norm()});
        return v;
    }

    std::int32_t centreVert(const Elem& e, std::vector<NearJob>& jobs)
    {
        const int n = cornerCount(e);
        Vec2 xm = Vec2::Zero();
        Vec3 target = Vec3::Zero();
        for (int k = 0; k < n; ++k) {
            xm += vertUv(e[static_cast<std::size_t>(k)]);
            target += vertPoint(e[static_cast<std::size_t>(k)]);
        }
        xm /= n;
        target /= n;
        const std::int32_t v = addVert(xm, addNode(Node{}));
        jobs.push_back(
            {.vert = v,
             .xm = xm,
             .target = target,
             .limit = (vertPoint(e[0]) - vertPoint(e[static_cast<std::size_t>(n / 2)])).norm()});
        return v;
    }

    // REQ-027-18 (022 §5.7.2, 5.7.3): the triangles paired across free edges
    // by their quality in 3D, then every element split into quads.
    void recombineAndSplit3d()
    {
        struct Candidate
        {
            double quality;
            std::uint64_t key;
            std::int32_t first;
            std::int32_t second;
            Elem quad;
        };
        // The pairs across the free sides, from the neighbours of step 4.
        std::vector<std::int32_t> elemOfTri(m_tv.size(), kNone);
        for (std::size_t t = 0; t < m_elems.size(); ++t) {
            elemOfTri[ix(m_triOfElem[t])] = static_cast<std::int32_t>(t);
        }
        std::vector<Candidate> pairs;
        for (std::size_t t = 0; t < m_elems.size(); ++t) {
            const Elem& t1 = m_elems[t];
            const std::int32_t tri = m_triOfElem[t];
            for (std::size_t k = 0; k < 3; ++k) {
                const std::int32_t u = m_tn[ix(tri)][(k + 2) % 3];
                if (u < 0 || m_alive[ix(u)] == 0 ||
                    elemOfTri[ix(u)] <= static_cast<std::int32_t>(t)) {
                    continue;
                }
                const std::int32_t a = t1[k];
                const std::int32_t b = t1[(k + 1) % 3];
                const std::int32_t c = t1[(k + 2) % 3];
                const std::size_t j = edgeIndex(u, b, a);
                if (j == 3 || segOf(a, b) >= 0) {
                    continue;
                }
                const std::int32_t d = m_tv[ix(u)][j];
                pairs.push_back({.quality = 0.0,
                                 .key = undirectedKey(a, b),
                                 .first = static_cast<std::int32_t>(t),
                                 .second = elemOfTri[ix(u)],
                                 .quad = Elem{a, d, b, c}});
            }
        }
        forEach(pairs.size(), [&](std::size_t i) { pairs[i].quality = quality(pairs[i].quad); });
        std::vector<Candidate> candidates;
        for (const Candidate& c : pairs) {
            if (c.quality >= kQuadMinQuality && c.quality > 0.0) {
                candidates.push_back(c);
            }
        }
        std::ranges::sort(candidates, [](const Candidate& x, const Candidate& y) {
            if (x.quality != y.quality) {
                return x.quality > y.quality;
            }
            return x.key < y.key;
        });
        std::vector<char> paired(m_elems.size(), 0);
        std::vector<Elem> coarse;
        coarse.reserve(m_elems.size());
        for (const Candidate& c : candidates) {
            if (paired[ix(c.first)] != 0 || paired[ix(c.second)] != 0) {
                continue;
            }
            paired[ix(c.first)] = 1;
            paired[ix(c.second)] = 1;
            coarse.push_back(c.quad);
        }
        for (std::size_t t = 0; t < m_elems.size(); ++t) {
            if (paired[t] == 0) {
                coarse.push_back(m_elems[t]);
            }
        }
        std::vector<Elem> fine;
        fine.reserve(coarse.size() * 4);
        std::vector<NearJob> jobs;
        jobs.reserve(coarse.size() * 3);
        std::vector<SeamMiddle> seams;
        m_nodes.reserve(m_nodes.size() + (coarse.size() * 3));
        m_verts.reserve(m_verts.size() + (coarse.size() * 3));
        m_vertsOfNode.reserve(m_vertsOfNode.size() + (coarse.size() * 3));
        for (const Elem& e : coarse) {
            const int n = cornerCount(e);
            std::array<std::int32_t, 4> mid{kNone, kNone, kNone, kNone};
            for (int k = 0; k < n; ++k) {
                mid[static_cast<std::size_t>(k)] =
                    middleVert(e[static_cast<std::size_t>(k)],
                               e[static_cast<std::size_t>((k + 1) % n)], jobs, seams);
            }
            const std::int32_t c = centreVert(e, jobs);
            for (int k = 0; k < n; ++k) {
                fine.push_back({e[static_cast<std::size_t>(k)], mid[static_cast<std::size_t>(k)], c,
                                mid[static_cast<std::size_t>((k + n - 1) % n)]});
            }
        }
        placeJobs(jobs);
        if (!seams.empty()) {
            std::vector<std::int32_t> seamVert(seams.size(), kNone);
            for (std::size_t i = 0; i < seams.size(); ++i) {
                const SeamMiddle& m = seams[i];
                if (const auto found = m_middleVerts.find(m.vertKey);
                    found != m_middleVerts.end()) {
                    seamVert[i] = found->second;
                    continue;
                }
                const std::optional<Vec2> x = nearX(m_nodes[ix(m.node)].p, m.xm, kNearSteps);
                seamVert[i] = vertFor(m.node, x.value_or(m.xm));
                m_middleVerts.emplace(m.vertKey, seamVert[i]);
            }
            for (Elem& e : fine) {
                for (std::int32_t& v : e) {
                    if (v <= -2) {
                        v = seamVert[ix(-2 - v)];
                    }
                }
            }
        }
        m_elems = std::move(fine);
    }

    // --- 7. Smoothing -------------------------------------------------------

    // REQ-027-18 (022 §5.8): each free node moves to the surface point
    // nearest the mean of its neighbours (in 3D), kept only when the worst
    // element around does not get worse. The verts go by colours (no two of
    // a colour share an element), so that those of a colour move at once,
    // in parallel, with the same result on any number of threads; after the
    // first pass, a vert is tried again only when a corner of its elements
    // moved since its last try.
    void smooth3d()
    {
        const std::size_t n = m_verts.size();
        // The elements of each vert, in their order (CSR).
        std::vector<std::uint32_t> elemStart(n + 1, 0);
        for (const Elem& el : m_elems) {
            for (int k = 0; k < cornerCount(el); ++k) {
                ++elemStart[ix(el[static_cast<std::size_t>(k)]) + 1];
            }
        }
        for (std::size_t i = 0; i < n; ++i) {
            elemStart[i + 1] += elemStart[i];
        }
        std::vector<std::int32_t> elemList(elemStart[n]);
        {
            std::vector<std::uint32_t> fill(elemStart.begin(), elemStart.end() - 1);
            for (std::size_t e = 0; e < m_elems.size(); ++e) {
                const Elem& el = m_elems[e];
                for (int k = 0; k < cornerCount(el); ++k) {
                    elemList[fill[ix(el[static_cast<std::size_t>(k)])]++] =
                        static_cast<std::int32_t>(e);
                }
            }
        }
        const auto elemsOf = [&](std::size_t v) {
            return std::span<const std::int32_t>(elemList.data() + elemStart[v],
                                                 elemStart[v + 1] - elemStart[v]);
        };
        // The neighbours along the sides, in the order they first come: at
        // most two per element, from 2 * elemStart[v].
        std::vector<std::int32_t> nextList(2 * static_cast<std::size_t>(elemStart[n]));
        std::vector<std::uint32_t> nextCount(n, 0);
        const auto nextOf = [&](std::size_t v) {
            return std::span<const std::int32_t>(
                nextList.data() + (2 * static_cast<std::size_t>(elemStart[v])), nextCount[v]);
        };
        forEach(n, [&](std::size_t v) {
            const auto first = nextList.begin() + (2 * static_cast<std::ptrdiff_t>(elemStart[v]));
            std::uint32_t count = 0;
            for (const std::int32_t e : elemsOf(v)) {
                const Elem& el = m_elems[ix(e)];
                const int c = cornerCount(el);
                for (int k = 0; k < c; ++k) {
                    if (ix(el[static_cast<std::size_t>(k)]) != v) {
                        continue;
                    }
                    for (const int d : {1, c - 1}) {
                        const std::int32_t w = el[static_cast<std::size_t>((k + d) % c)];
                        if (std::find(first, first + count, w) == first + count) {
                            *(first + count) = w;
                            ++count;
                        }
                    }
                }
            }
            nextCount[v] = count;
        });
        // The verts that may move, by colour (greedy, in their order).
        std::vector<char> movable(n, 0);
        forEach(n, [&](std::size_t v) {
            const Node& node = m_nodes[ix(m_verts[v].node)];
            movable[v] =
                static_cast<char>(!node.boundary && !node.frozen && !node.pole && node.global < 0 &&
                                  m_vertsOfNode[ix(m_verts[v].node)].size() == 1 &&
                                  nextCount[v] != 0 && elemStart[v + 1] != elemStart[v]);
        });
        std::vector<std::int32_t> colour(n, kNone);
        std::vector<std::size_t> takenBy;
        std::vector<std::vector<std::int32_t>> byColour;
        for (std::size_t v = 0; v < n; ++v) {
            if (movable[v] == 0) {
                continue;
            }
            for (const std::int32_t e : elemsOf(v)) {
                const Elem& el = m_elems[ix(e)];
                for (int k = 0; k < cornerCount(el); ++k) {
                    const std::int32_t c = colour[ix(el[static_cast<std::size_t>(k)])];
                    if (c >= 0) {
                        takenBy[ix(c)] = v + 1;
                    }
                }
            }
            std::size_t c = 0;
            while (c < takenBy.size() && takenBy[c] == v + 1) {
                ++c;
            }
            if (c == takenBy.size()) {
                takenBy.push_back(0);
                byColour.emplace_back();
            }
            colour[v] = static_cast<std::int32_t>(c);
            byColour[c].push_back(static_cast<std::int32_t>(v));
        }
        std::vector<double> q(m_elems.size());
        forEach(m_elems.size(), [&](std::size_t e) { q[e] = quality(m_elems[e]); });
        // The pass of the last move of each vert.
        std::vector<int> lastMove(n, -1);
        const auto tryMove = [&](std::size_t v, int pass) {
            if (pass > 0) {
                bool changed = false;
                for (const std::int32_t e : elemsOf(v)) {
                    const Elem& el = m_elems[ix(e)];
                    for (int k = 0; k < cornerCount(el) && !changed; ++k) {
                        changed = lastMove[ix(el[static_cast<std::size_t>(k)])] >= pass - 1;
                    }
                }
                if (!changed) {
                    return;
                }
            }
            Vec3 target = Vec3::Zero();
            Vec2 xMean = Vec2::Zero();
            double spread = 0.0;
            for (const std::int32_t w : nextOf(v)) {
                target += vertPoint(w);
                xMean += vertUv(w);
                spread += (vertPoint(w) - vertPoint(static_cast<std::int32_t>(v))).squaredNorm();
            }
            const auto count = static_cast<double>(nextCount[v]);
            target /= count;
            xMean /= count;
            const Vec2 x = nearX(target, m_verts[v].x, 1).value_or(xMean);
            double before = std::numeric_limits<double>::infinity();
            for (const std::int32_t e : elemsOf(v)) {
                before = std::min(before, q[ix(e)]);
            }
            Node& node = m_nodes[ix(m_verts[v].node)];
            const Vec2 oldX = m_verts[v].x;
            const Vec3 oldP = node.p;
            m_verts[v].x = x;
            node.p = point(x);
            const std::span<const std::int32_t> elems = elemsOf(v);
            thread_local std::vector<double> moved;
            moved.clear();
            double after = std::numeric_limits<double>::infinity();
            // No element drops under the bounds of REQ-027-15, 18 either,
            // unless it was already there.
            bool kept = true;
            for (const std::int32_t e : elems) {
                moved.push_back(quality(m_elems[ix(e)]));
                after = std::min(after, moved.back());
                const double bound = cornerCount(m_elems[ix(e)]) == 3 ? kTriBound : kQuadBound;
                kept = kept && moved.back() >= std::min(q[ix(e)], bound);
            }
            if (after < 0.0 || after < before || !kept) {
                m_verts[v].x = oldX;
                node.p = oldP;
                return;
            }
            for (std::size_t k = 0; k < elems.size(); ++k) {
                q[ix(elems[k])] = moved[k];
            }
            // A move under kSettle of the sides wakes no neighbour.
            if ((node.p - oldP).squaredNorm() > kSettle * kSettle * spread / count) {
                lastMove[v] = pass;
            }
        };
        for (int pass = 0; pass < kSmoothPasses; ++pass) {
            for (const std::vector<std::int32_t>& verts : byColour) {
                forEach(verts.size(), [&](std::size_t i) { tryMove(ix(verts[i]), pass); });
            }
        }
    }

    // work(i) for i in [0, count), in parallel when count is large (work
    // that writes only its own slots).
    template <typename Work>
    void forEach(std::size_t count, const Work& work) const
    {
        if (count < kParallelItems || m_in.threads == 1) {
            for (std::size_t i = 0; i < count; ++i) {
                work(i);
            }
            return;
        }
        tbb::parallel_for(tbb::blocked_range<std::size_t>(0, count, kGrain),
                          [&](const tbb::blocked_range<std::size_t>& range) {
                              for (std::size_t i = range.begin(); i != range.end(); ++i) {
                                  work(i);
                              }
                          });
    }

    // --- 8. Structured ------------------------------------------------------

    // REQ-027-19: the transfinite grid of 021 in (x, y), or why not.
    std::optional<StructuredFallback> structured()
    {
        if (m_face.loops.size() != 1 || !m_in.constraints.empty()) {
            return StructuredFallback::Holes;
        }
        // The border in order, counterclockwise in (x, y): a pole use is a
        // side of its two end copies.
        std::vector<std::int32_t> loop;
        std::vector<char> forced; // a corner by itself (the ends of a pole)
        for (const Run& run : m_runs) {
            if (run.edge < 0) {
                continue;
            }
            std::vector<std::int32_t> verts = run.verts;
            if (run.degenerate) {
                verts = {run.verts.front(), run.verts.back()};
            }
            for (const std::int32_t vert : verts) {
                if (!loop.empty() && loop.back() == vert) {
                    forced.back() = static_cast<char>(forced.back() | (run.degenerate ? 1 : 0));
                    continue;
                }
                loop.push_back(vert);
                forced.push_back(run.degenerate ? 1 : 0);
            }
        }
        if (loop.size() > 1 && loop.front() == loop.back()) {
            forced.front() = static_cast<char>(forced.front() | forced.back());
            loop.pop_back();
            forced.pop_back();
        }
        if (!m_ccw) {
            std::ranges::reverse(loop);
            std::ranges::reverse(forced);
        }
        const std::size_t n = loop.size();
        if (n < 3) {
            return StructuredFallback::TooFewCorners;
        }
        std::vector<std::size_t> corners;
        std::vector<double> angles(n, kPi);
        for (std::size_t i = 0; i < n; ++i) {
            const std::int32_t prev = loop[(i + n - 1) % n];
            const std::int32_t v = loop[i];
            const std::int32_t next = loop[(i + 1) % n];
            if (forced[i] != 0) {
                corners.push_back(i);
                continue;
            }
            // m_ccw is folded in: the loop now runs counterclockwise.
            const bool keep = m_ccw;
            m_ccw = true;
            angles[i] = interiorAngle(prev, v, next);
            m_ccw = keep;
            if (kPi - angles[i] >= kCornerTurn) {
                corners.push_back(i);
            }
        }
        if (corners.size() < 3) {
            return StructuredFallback::TooFewCorners;
        }
        if (corners.size() > 4) {
            return StructuredFallback::TooManyCorners;
        }
        // Three sides: the apex (the sharpest corner) starts side 0.
        std::size_t first = 0;
        if (corners.size() == 3) {
            for (std::size_t c = 1; c < 3; ++c) {
                if (angles[corners[c]] < angles[corners[first]]) {
                    first = c;
                }
            }
        }
        std::vector<Side> sides;
        for (std::size_t c = 0; c < corners.size(); ++c) {
            const std::size_t from = corners[(first + c) % corners.size()];
            const std::size_t to = corners[(first + c + 1) % corners.size()];
            Side side;
            for (std::size_t i = from;; i = (i + 1) % n) {
                side.verts.push_back(loop[i]);
                if (i == to) {
                    break;
                }
            }
            side.pole = std::ranges::all_of(side.verts, [&](std::int32_t v) {
                return nodeOf(v) == nodeOf(side.verts.front());
            });
            setFractions(side);
            sides.push_back(std::move(side));
        }
        Side bottom = sides[0];
        Side right = sides[1];
        Side top = reversed(sides[2]);
        Side left;
        if (sides.size() == 4) {
            left = reversed(sides[3]);
        } else {
            left.pole = true;
            left.verts = {bottom.verts.front(), bottom.verts.front()};
            left.fractions = {0.0, 1.0};
        }
        if ((bottom.pole && top.pole) || (left.pole && right.pole)) {
            return StructuredFallback::Poles;
        }
        if (bottom.pole) {
            spread(bottom, top);
        } else if (top.pole) {
            spread(top, bottom);
        }
        if (left.pole) {
            spread(left, right, sides.size() == 3);
        } else if (right.pole) {
            spread(right, left);
        }
        if (bottom.verts.size() != top.verts.size() || left.verts.size() != right.verts.size() ||
            bottom.verts.size() < 2 || left.verts.size() < 2) {
            return StructuredFallback::UnequalSides;
        }
        return grid(bottom, right, top, left) ? std::nullopt
                                              : std::optional(StructuredFallback::Inverted);
    }

    void setFractions(Side& side) const
    {
        side.fractions.assign(side.verts.size(), 0.0);
        double total = 0.0;
        for (std::size_t k = 1; k < side.verts.size(); ++k) {
            total += (vertPoint(side.verts[k]) - vertPoint(side.verts[k - 1])).norm();
            side.fractions[k] = total;
        }
        for (std::size_t k = 0; k < side.verts.size(); ++k) {
            side.fractions[k] =
                total > 0.0 ? side.fractions[k] / total
                            : static_cast<double>(k) / static_cast<double>(side.verts.size() - 1);
        }
    }

    [[nodiscard]] static Side reversed(const Side& side)
    {
        Side r;
        r.verts.assign(side.verts.rbegin(), side.verts.rend());
        r.fractions.reserve(side.fractions.size());
        for (const double fraction : std::views::reverse(side.fractions)) {
            r.fractions.push_back(1.0 - fraction);
        }
        r.pole = side.pole;
        return r;
    }

    // A pole side takes the divisions of the opposite side: copies of the
    // pole along its line in (x, y) (or one vert, the apex of a three-sided
    // face).
    void spread(Side& pole, const Side& opposite, bool apex = false)
    {
        const std::int32_t a = pole.verts.front();
        const std::int32_t b = pole.verts.back();
        pole.fractions = opposite.fractions;
        pole.verts.assign(opposite.verts.size(), a);
        for (std::size_t k = 1; k < pole.verts.size(); ++k) {
            if (apex) {
                continue;
            }
            if (k + 1 == pole.verts.size()) {
                pole.verts[k] = b;
                continue;
            }
            const double f = pole.fractions[k];
            pole.verts[k] = vertFor(nodeOf(a), ((1.0 - f) * vertUv(a)) + (f * vertUv(b)));
        }
    }

    // REQ-021-13 (Thompson, Handbook of Grid Generation, ch. 3): the
    // discrete transfinite interpolation in (x, y), the nodes on the face;
    // the elements, checked (REQ-027-20).
    bool grid(const Side& bottom, const Side& right, const Side& top, const Side& left)
    {
        const std::size_t n1 = bottom.verts.size() - 1;
        const std::size_t n2 = right.verts.size() - 1;
        const std::size_t width = n1 + 1;
        std::vector<std::int32_t> g(width * (n2 + 1), kNone);
        const auto at = [&](std::size_t i, std::size_t j) -> std::int32_t& {
            return g[i + (j * width)];
        };
        for (std::size_t i = 0; i <= n1; ++i) {
            at(i, 0) = bottom.verts[i];
            at(i, n2) = top.verts[i];
        }
        for (std::size_t j = 0; j <= n2; ++j) {
            at(0, j) = left.verts[j];
            at(n1, j) = right.verts[j];
        }
        const Vec2 c00 = vertUv(at(0, 0));
        const Vec2 c10 = vertUv(at(n1, 0));
        const Vec2 c01 = vertUv(at(0, n2));
        const Vec2 c11 = vertUv(at(n1, n2));
        for (std::size_t j = 1; j < n2; ++j) {
            for (std::size_t i = 1; i < n1; ++i) {
                const double sB = bottom.fractions[i];
                const double sT = top.fractions[i];
                const double sL = left.fractions[j];
                const double sR = right.fractions[j];
                const double denominator = 1.0 - ((sT - sB) * (sR - sL));
                const double u = (((1.0 - sL) * sB) + (sL * sT)) / denominator;
                const double v = (((1.0 - sB) * sL) + (sB * sR)) / denominator;
                const Vec2 x = ((1.0 - u) * vertUv(left.verts[j])) + (u * vertUv(right.verts[j])) +
                               ((1.0 - v) * vertUv(bottom.verts[i])) + (v * vertUv(top.verts[i])) -
                               (((1.0 - u) * (1.0 - v) * c00) + (u * (1.0 - v) * c10) +
                                ((1.0 - u) * v * c01) + (u * v * c11));
                at(i, j) = addVert(x, addNode(Node{.p = point(x)}));
            }
        }
        m_elems.clear();
        for (std::size_t j = 0; j < n2; ++j) {
            for (std::size_t i = 0; i < n1; ++i) {
                const std::array<std::int32_t, 4> c{at(i, j), at(i + 1, j), at(i + 1, j + 1),
                                                    at(i, j + 1)};
                // Corners on one node (a pole or the apex) once.
                std::vector<std::int32_t> distinct;
                for (const std::int32_t v : c) {
                    if (std::ranges::none_of(
                            distinct, [&](std::int32_t w) { return nodeOf(w) == nodeOf(v); })) {
                        distinct.push_back(v);
                    }
                }
                if (distinct.size() < 3) {
                    return false;
                }
                if (distinct.size() == 3) {
                    m_elems.push_back({distinct[0], distinct[1], distinct[2], kNone});
                } else if (m_quad) {
                    m_elems.push_back({c[0], c[1], c[2], c[3]});
                } else if ((vertPoint(c[2]) - vertPoint(c[0])).norm() <=
                           (vertPoint(c[3]) - vertPoint(c[1])).norm() * (1 + 1e-12)) {
                    m_elems.push_back({c[0], c[1], c[2], kNone});
                    m_elems.push_back({c[0], c[2], c[3], kNone});
                } else {
                    m_elems.push_back({c[0], c[1], c[3], kNone});
                    m_elems.push_back({c[1], c[2], c[3], kNone});
                }
            }
        }
        return std::ranges::all_of(m_elems, [&](const Elem& e) { return quality(e) >= 0.0; });
    }

    // --- 9. The result ------------------------------------------------------

    tl::expected<SurfaceFaceMesh, SurfaceFaceFailure>
    finish(geom::RegionMethod method, std::optional<StructuredFallback> fellBack)
    {
        SurfaceFaceMesh out;
        out.method = method;
        out.fellBack = fellBack;
        std::vector<std::int32_t> refOf(m_nodes.size(), 0);
        std::vector<char> used(m_nodes.size(), 0);
        for (const Elem& e : m_elems) {
            for (int k = 0; k < cornerCount(e); ++k) {
                used[ix(nodeOf(e[static_cast<std::size_t>(k)]))] = 1;
            }
        }
        // The uv of each new node: its first vert.
        for (std::size_t n = 0; n < m_nodes.size(); ++n) {
            const Node& node = m_nodes[n];
            if (node.global >= 0) {
                refOf[n] = node.global;
                continue;
            }
            if (used[n] == 0 || m_vertsOfNode[n].empty()) {
                continue;
            }
            refOf[n] = newNodeRef(out.nodes.size());
            out.nodes.push_back(SurfaceFaceNode{.point = node.p,
                                                .uv = toUv(vertUv(m_vertsOfNode[n].front())),
                                                .edge = node.edge,
                                                .t = node.t});
        }
        // REQ-027-20: counterclockwise in (u, v), the normal along du x dv;
        // the least angle of each element (in parallel, the same result).
        std::vector<double> leastOf(m_elems.size());
        forEach(m_elems.size(), [&](std::size_t i) {
            const Elem& e = m_elems[i];
            if (quality(e) < 0.0) {
                leastOf[i] = -1.0;
                return;
            }
            double least = 180.0;
            const int n = cornerCount(e);
            for (int k = 0; k < n; ++k) {
                const std::int32_t prev = e[static_cast<std::size_t>((k + n - 1) % n)];
                const std::int32_t here = e[static_cast<std::size_t>(k)];
                const std::int32_t next = e[static_cast<std::size_t>((k + 1) % n)];
                least = std::min(least, kDegrees * angleBetween(vertPoint(next) - vertPoint(here),
                                                                vertPoint(prev) - vertPoint(here)));
            }
            leastOf[i] = least;
        });
        double least = 180.0;
        out.types.reserve(m_elems.size());
        out.connectivity.reserve(4 * m_elems.size());
        for (std::size_t i = 0; i < m_elems.size(); ++i) {
            const Elem& e = m_elems[i];
            if (leastOf[i] < 0.0) {
                return tl::unexpected(SurfaceFaceFailure::Inverted);
            }
            least = std::min(least, leastOf[i]);
            const int n = cornerCount(e);
            out.types.push_back(n == 3 ? core::ElementType::Tri3 : core::ElementType::Quad4);
            if (m_face.reversed) {
                out.connectivity.push_back(refOf[ix(nodeOf(e[0]))]);
                for (int k = n - 1; k >= 1; --k) {
                    out.connectivity.push_back(refOf[ix(nodeOf(e[static_cast<std::size_t>(k)]))]);
                }
            } else {
                for (int k = 0; k < n; ++k) {
                    out.connectivity.push_back(refOf[ix(nodeOf(e[static_cast<std::size_t>(k)]))]);
                }
            }
        }
        if (m_elems.empty()) {
            return tl::unexpected(SurfaceFaceFailure::Degenerate);
        }
        out.minAngle = least;
        return out;
    }

    // --- Data ---------------------------------------------------------------

    const SurfaceFaceInput& m_in;
    const geom::TopoFace& m_face;
    const geom::FaceSurface& m_surf;
    double m_u0 = 0.0;
    double m_v0 = 0.0;
    double m_su = 1.0;
    double m_sv = 1.0;
    std::array<double, 2> m_period{};
    double m_tolX = 1e-12;
    bool m_ccw = true;
    bool m_quad = false;

    std::vector<Node> m_nodes;
    std::vector<Vert> m_verts;
    std::unordered_map<std::int32_t, std::int32_t> m_nodeOfGlobal;
    std::vector<std::vector<std::int32_t>> m_vertsOfNode;
    std::vector<Run> m_runs;
    std::vector<std::vector<std::int32_t>> m_loopVerts;
    std::map<std::tuple<std::int32_t, std::int32_t, std::int32_t>, OddMiddle> m_odd;
    std::unordered_map<std::uint64_t, std::int32_t> m_middles;
    std::unordered_map<std::uint64_t, std::int32_t> m_middleVerts; // by the verts a, b

    std::vector<Tri> m_tv;
    std::vector<Tri> m_tn;
    std::vector<char> m_alive;
    std::vector<std::uint32_t> m_ver;
    std::vector<char> m_done;
    std::vector<std::int32_t> m_free;
    std::vector<std::int32_t> m_vt;
    std::vector<Seg> m_segs;
    std::unordered_map<std::uint64_t, std::int32_t> m_segOf;

    std::vector<Elem> m_elems;
    std::vector<std::int32_t> m_triOfElem; // the triangle of each element of step 5
};

} // namespace

tl::expected<SurfaceFaceMesh, SurfaceFaceFailure> meshFace(const SurfaceFaceInput& input)
{
    if (input.face == nullptr || !input.face->surface) {
        return tl::unexpected(SurfaceFaceFailure::Degenerate);
    }
    FaceMesher mesher(input);
    return mesher.run();
}

} // namespace fem::mesher::detail
