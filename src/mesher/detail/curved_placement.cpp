// Feature 029, T06 (design §5.1; REQ-029-01 to 04, 08, 09, 11): the targets
// of the higher-order nodes of an elevated mesh on the geometry.

#include "detail/curved_placement.hpp"

#include "detail/order_elevator.hpp"

#include <fem/core/element_type.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/sweep.hpp>

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <tuple>
#include <utility>
#include <vector>

namespace fem::mesher::detail {

namespace {

using core::ElementIndex;
using core::NodeIndex;
using geom::Vec2;
using geom::Vec3;

constexpr std::size_t kGrain = 512;

struct Target
{
    Vec3 position = Vec3::Zero();
    geom::EntityId item{};
    bool chord = false; // held at the middle of its chord
};

// The mid-edge node of the edge (a, b), and the elements that have it
// (elements[first, first + count)).
struct EdgeJob
{
    NodeIndex mid = 0;
    NodeIndex a = 0;
    NodeIndex b = 0;
    std::size_t first = 0;
    std::size_t count = 0;
};

// A face node of a 3D element or the centre of a Quad9, with the corners of
// the face (a cycle) and the elements that have it.
struct CentreJob
{
    NodeIndex node = 0;
    std::array<NodeIndex, 4> corners{};
    std::size_t first = 0;
    std::size_t count = 0;
};

struct Jobs
{
    std::vector<EdgeJob> edges;
    std::vector<CentreJob> centres;
    std::vector<ElementIndex> elements; // of both
};

// fe(mid, element, k) for the k-th mid-edge node of every 2D and 3D
// quadratic element, fc(node, element, k) for its k-th face node (3D) or
// its centre (Quad9, k = 0); the elements in [begin, end).
template <typename FE, typename FC>
void forEachUse(const core::Mesh& mesh, ElementIndex begin, ElementIndex end, const FE& fe,
                const FC& fc)
{
    for (ElementIndex e = begin; e < end; ++e) {
        const core::ElementType type = mesh.elementType(e);
        const core::ElementTypeInfo& info = core::elementTypeInfo(type);
        const auto linear = linearTypeOf(type);
        if (info.order != 2 || info.dimension < 2 || !linear) {
            continue;
        }
        const auto nodes = mesh.elementNodes(e);
        const auto edges = elevationEdges(*linear);
        const auto vertices = static_cast<std::size_t>(info.vertexCount);
        if (nodes.size() < vertices + edges.size()) {
            continue;
        }
        for (std::size_t k = 0; k < edges.size(); ++k) {
            fe(nodes[vertices + k], e, k);
        }
        const std::size_t afterEdges = vertices + edges.size();
        if (info.dimension == 2 && info.family == core::ElementFamily::Quadrilateral &&
            nodes.size() > afterEdges) {
            fc(nodes[afterEdges], e, std::size_t{0});
        } else if (info.dimension == 3) {
            const auto faces = elevationFaces(*linear);
            if (nodes.size() >= afterEdges + faces.size() && nodes.size() > afterEdges) {
                for (std::size_t k = 0; k < faces.size(); ++k) {
                    fc(nodes[afterEdges + k], e, k);
                }
            }
        }
    }
}

// The corners of the k-th mid-edge node of e, and of its k-th face node.
std::pair<NodeIndex, NodeIndex> edgeCorners(const core::Mesh& mesh, ElementIndex e, std::size_t k)
{
    const auto nodes = mesh.elementNodes(e);
    const auto edges = elevationEdges(*linearTypeOf(mesh.elementType(e)));
    return {nodes[edges[k][0]], nodes[edges[k][1]]};
}

std::array<NodeIndex, 4> faceCorners(const core::Mesh& mesh, ElementIndex e, std::size_t k)
{
    const auto nodes = mesh.elementNodes(e);
    const core::ElementType type = mesh.elementType(e);
    if (core::elementTypeInfo(type).dimension == 2) {
        return {nodes[0], nodes[1], nodes[2], nodes[3]};
    }
    const auto& f = elevationFaces(*linearTypeOf(type))[k];
    return {nodes[f[0]], nodes[f[1]], nodes[f[2]], nodes[f[3]]};
}

// The jobs in node order, the elements of each in element order, the
// corners of a node from its first element (a counting sort in parallel:
// the uses counted per node, written, then each node's sorted).
Jobs jobsOf(const core::Mesh& mesh, tbb::task_arena& arena)
{
    const auto nodeCount = static_cast<std::size_t>(mesh.nodeCount());
    const ElementIndex elementCount = mesh.elementCount();
    const auto inParallel = [&](const auto& fe, const auto& fc) {
        arena.execute([&] {
            tbb::parallel_for(tbb::blocked_range<ElementIndex>(0, elementCount, kGrain),
                              [&](const tbb::blocked_range<ElementIndex>& range) {
                                  forEachUse(mesh, range.begin(), range.end(), fe, fc);
                              });
        });
    };
    // Per node: its edge uses, its face uses.
    std::vector<std::atomic<std::int32_t>> edgeUses(nodeCount);
    std::vector<std::atomic<std::int32_t>> faceUses(nodeCount);
    inParallel(
        [&](NodeIndex n, ElementIndex, std::size_t) {
            edgeUses[static_cast<std::size_t>(n)].fetch_add(1, std::memory_order_relaxed);
        },
        [&](NodeIndex n, ElementIndex, std::size_t) {
            faceUses[static_cast<std::size_t>(n)].fetch_add(1, std::memory_order_relaxed);
        });
    Jobs jobs;
    std::size_t edgeTotal = 0;
    std::size_t faceTotal = 0;
    for (std::size_t n = 0; n < nodeCount; ++n) {
        const auto ec = static_cast<std::size_t>(edgeUses[n].load(std::memory_order_relaxed));
        const auto fc = static_cast<std::size_t>(faceUses[n].load(std::memory_order_relaxed));
        if (ec > 0) {
            jobs.edges.push_back(
                {.mid = static_cast<NodeIndex>(n), .first = edgeTotal, .count = ec});
            edgeTotal += ec;
        } else if (fc > 0) {
            jobs.centres.push_back({.node = static_cast<NodeIndex>(n), .count = fc});
            faceTotal += fc;
        }
    }
    // Where each node writes next (the face uses after all the edge uses).
    std::vector<std::atomic<std::size_t>> next(nodeCount);
    for (const EdgeJob& job : jobs.edges) {
        next[static_cast<std::size_t>(job.mid)].store(job.first, std::memory_order_relaxed);
    }
    std::size_t at = edgeTotal;
    for (CentreJob& job : jobs.centres) {
        job.first = at;
        next[static_cast<std::size_t>(job.node)].store(at, std::memory_order_relaxed);
        at += job.count;
    }
    // (element, k) of every use, written in any order, then sorted per node.
    std::vector<std::uint64_t> uses(edgeTotal + faceTotal);
    const auto write = [&](NodeIndex n, ElementIndex e, std::size_t k) {
        const std::size_t to =
            next[static_cast<std::size_t>(n)].fetch_add(1, std::memory_order_relaxed);
        uses[to] = (static_cast<std::uint64_t>(e) << 8U) | static_cast<std::uint64_t>(k);
    };
    inParallel(write, write);
    jobs.elements.resize(uses.size());
    const auto finish = [&](std::size_t first, std::size_t count) {
        const auto begin = uses.begin() + static_cast<std::ptrdiff_t>(first);
        std::sort(begin, begin + static_cast<std::ptrdiff_t>(count));
        for (std::size_t i = first; i < first + count; ++i) {
            jobs.elements[i] = static_cast<ElementIndex>(uses[i] >> 8U);
        }
        return std::make_pair(static_cast<ElementIndex>(uses[first] >> 8U),
                              static_cast<std::size_t>(uses[first] & 0xFFU));
    };
    arena.execute([&] {
        tbb::parallel_for(tbb::blocked_range<std::size_t>(0, jobs.edges.size(), kGrain),
                          [&](const tbb::blocked_range<std::size_t>& range) {
                              for (std::size_t j = range.begin(); j != range.end(); ++j) {
                                  EdgeJob& job = jobs.edges[j];
                                  const auto [e, k] = finish(job.first, job.count);
                                  std::tie(job.a, job.b) = edgeCorners(mesh, e, k);
                              }
                          });
        tbb::parallel_for(tbb::blocked_range<std::size_t>(0, jobs.centres.size(), kGrain),
                          [&](const tbb::blocked_range<std::size_t>& range) {
                              for (std::size_t j = range.begin(); j != range.end(); ++j) {
                                  CentreJob& job = jobs.centres[j];
                                  const auto [e, k] = finish(job.first, job.count);
                                  job.corners = faceCorners(mesh, e, k);
                              }
                          });
    });
    return jobs;
}

// A curve and the range of its parameters where it may close on itself.
struct CurveRange
{
    const geom::Curve* curve = nullptr;
    bool closed = false;
    double r0 = 0.0;
    double r1 = 1.0;
};

CurveRange wholeCurve(const geom::Curve& curve)
{
    const geom::Interval d = curve.domain();
    return {.curve = &curve, .closed = curve.closed(), .r0 = d.t0, .r1 = d.t1};
}

CurveRange edgeCurve(const geom::TopoEdge& edge, double tolerance)
{
    const double r0 = std::min(edge.first, edge.last);
    const double r1 = std::max(edge.first, edge.last);
    const bool closed =
        r1 > r0 && (edge.curve->point(r0) - edge.curve->point(r1)).norm() <= tolerance;
    return {.curve = edge.curve.get(), .closed = closed, .r0 = r0, .r1 = r1};
}

Vec3 midOn(const CurveRange& c, double ta, double tb, const Vec3& chordMiddle)
{
    return c.curve->point(arcMidParameter(*c.curve, ta, tb, c.closed, c.r0, c.r1, chordMiddle));
}

// The fractions of two corners of a sweep made comparable: a corner on the
// axis takes the other's; across the seam of a full turn, the nearer turn.
void alignFractions(const geom::SweepShape& shape, SweepCorner& a, SweepCorner& b)
{
    double& fa = a.coordinates.fraction;
    double& fb = b.coordinates.fraction;
    if (a.onAxis && !b.onAxis) {
        fa = fb;
    } else if (b.onAxis && !a.onAxis) {
        fb = fa;
    }
    if (shape.fullTurn()) {
        if (fb - fa > 0.5) {
            fb -= 1.0;
        } else if (fa - fb > 0.5) {
            fa -= 1.0;
        }
    }
}

class Placer
{
public:
    Placer(const GeometryLookup& lookup, const core::Mesh& mesh, const LineMeshMap& map,
           const Jobs& jobs)
        : m_lookup(lookup)
        , m_mesh(mesh)
        , m_map(map)
        , m_jobs(jobs)
        , m_tolerance(lookup.tolerance())
    {
        // The sweeps with a section curve that is not a line.
        for (const SweepSource& source : lookup.sweeps()) {
            m_curvedSection.push_back(
                std::ranges::any_of(source.section.curves,
                                    [](const auto& c) {
                                        return c != nullptr && c->kind() != geom::CurveKind::Line;
                                    })
                    ? 1
                    : 0);
        }
    }

    [[nodiscard]] std::optional<Target> edge(const EdgeJob& job) const
    {
        const Vec3 xa = m_mesh.nodeCoordinates(job.a);
        const Vec3 xb = m_mesh.nodeCoordinates(job.b);
        const Vec3 chordMiddle = 0.5 * (xa + xb);
        if (auto t = border(job, chordMiddle)) {
            return t;
        }
        // The shell faces of the edge's elements, in the order of the elements.
        std::vector<int> faces;
        for (const ElementIndex e : elementsOf(job.first, job.count)) {
            const int f = m_lookup.shellFaceOf(e);
            if (f >= 0 && std::ranges::find(faces, f) == faces.end()) {
                faces.push_back(f);
            }
        }
        if (auto t = shellBoundary(job, faces, chordMiddle)) {
            return t;
        }
        if (auto t = swept(job)) {
            return t;
        }
        return shellInterior(job, faces);
    }

    [[nodiscard]] std::optional<Target> centre(const CentreJob& job) const
    {
        const auto elements = elementsOf(job.first, job.count);
        const ElementIndex first = elements.front();
        if (core::elementTypeInfo(m_mesh.elementType(first)).dimension == 2) {
            const int f = m_lookup.shellFaceOf(first);
            if (f < 0) {
                return std::nullopt;
            }
            const ShellFaceSource& source = m_lookup.shellFaces()[static_cast<std::size_t>(f)];
            std::array<Vec2, 4> uvs;
            for (std::size_t k = 0; k < 4; ++k) {
                const auto uv = m_lookup.faceUv(f, job.corners[k]);
                if (!uv) {
                    return std::nullopt;
                }
                uvs[k] = *uv;
            }
            return Target{.position = source.surface->point(meanUv(uvs, source.surface->period())),
                          .item = source.entity};
        }
        for (const ElementIndex e : elements) {
            const int s = m_lookup.sweepOf(e);
            if (s < 0) {
                continue;
            }
            const auto curve = m_lookup.wallCurve(s, job.corners);
            if (!curve) {
                continue;
            }
            return onWall(s, *curve, job.corners);
        }
        return std::nullopt;
    }

private:
    [[nodiscard]] std::span<const ElementIndex> elementsOf(std::size_t first,
                                                           std::size_t count) const
    {
        return std::span<const ElementIndex>(m_jobs.elements).subspan(first, count);
    }

    // 1. A region border.
    [[nodiscard]] std::optional<Target> border(const EdgeJob& job, const Vec3& chordMiddle) const
    {
        if (static_cast<std::size_t>(job.mid) >= m_map.borders.size()) {
            return std::nullopt;
        }
        const auto& borders = m_map.borders;
        for (const BorderOrigin& b : borders[static_cast<std::size_t>(job.mid)]) {
            const LookupCurves* curves = m_lookup.regionCurves(b.region);
            const geom::Curve* curve = curves == nullptr ? nullptr : curves->curve(b.loop, b.edge);
            if (curve == nullptr) {
                continue;
            }
            const auto parameterOf = [&](NodeIndex n) -> std::optional<double> {
                const auto& list = borders[static_cast<std::size_t>(n)];
                const auto it = std::ranges::find(list, b);
                if (it == list.end()) {
                    return std::nullopt;
                }
                return m_lookup.borderParameter(n, static_cast<std::size_t>(it - list.begin()));
            };
            const auto ta = parameterOf(job.a);
            const auto tb = parameterOf(job.b);
            if (ta && tb) {
                return Target{.position = midOn(wholeCurve(*curve), *ta, *tb, chordMiddle),
                              .item = b.region};
            }
        }
        return std::nullopt;
    }

    // 2. The boundary of a shell face: on one of its elements, or between faces.
    [[nodiscard]] std::optional<Target>
    shellBoundary(const EdgeJob& job, const std::vector<int>& faces, const Vec3& chordMiddle) const
    {
        const auto elements = elementsOf(job.first, job.count);
        for (const int f : faces) {
            const auto uses = std::ranges::count_if(
                elements, [&](ElementIndex e) { return m_lookup.shellFaceOf(e) == f; });
            if (uses != 1 && faces.size() < 2) {
                continue;
            }
            const ShellFaceSource& source = m_lookup.shellFaces()[static_cast<std::size_t>(f)];
            const auto onA = m_lookup.shellEdgeParameters(f, job.a);
            const auto onB = m_lookup.shellEdgeParameters(f, job.b);
            for (const CurveParameter& pa : onA) {
                const auto pb = std::ranges::find(onB, pa.curve, &CurveParameter::curve);
                if (pb == onB.end()) {
                    continue;
                }
                const geom::TopoEdge& topo =
                    source.topology->edges[static_cast<std::size_t>(pa.curve)];
                const double tol = std::max(m_tolerance, 10.0 * source.topology->tolerance);
                return Target{.position = midOn(edgeCurve(topo, tol), pa.t, pb->t, chordMiddle),
                              .item = source.entity};
            }
        }
        return std::nullopt;
    }

    // 3. A swept element.
    [[nodiscard]] std::optional<Target> swept(const EdgeJob& job) const
    {
        int s = -1;
        for (const ElementIndex e : elementsOf(job.first, job.count)) {
            s = m_lookup.sweepOf(e);
            if (s >= 0) {
                break;
            }
        }
        if (s < 0) {
            return std::nullopt;
        }
        const SweepSource& source = m_lookup.sweeps()[static_cast<std::size_t>(s)];
        const geom::SweepShape& shape = source.shape;
        auto ca = m_lookup.sweepCorner(s, job.a);
        auto cb = m_lookup.sweepCorner(s, job.b);
        if (!ca || !cb) {
            return std::nullopt;
        }
        alignFractions(shape, *ca, *cb);
        const double fa = ca->coordinates.fraction;
        const double fb = cb->coordinates.fraction;
        const Vec3& pa = ca->coordinates.section;
        const Vec3& pb = cb->coordinates.section;
        const double height = shape.height();
        const double fractionTolerance = height > 0.0 ? m_tolerance / height : 0.0;
        const auto wall = m_lookup.wallCurve(s, job.a, job.b);
        const auto wallParameters = [&]() -> std::optional<std::pair<double, double>> {
            if (!wall) {
                return std::nullopt;
            }
            const auto ta = m_lookup.sectionParameter(s, *wall, job.a);
            const auto tb = m_lookup.sectionParameter(s, *wall, job.b);
            if (!ta || !tb) {
                return std::nullopt;
            }
            return std::make_pair(*ta, *tb);
        };
        if (std::abs(fa - fb) <= fractionTolerance) {
            // In the layer off the walls: a rigid copy of an edge inside the
            // section, exact at the chord, unless the layer touches a curved
            // wall in an element of the edge (then smoothed, design §5.1).
            if (!wall) {
                if (layerTouchesCurvedWall(job, s, fa, fractionTolerance)) {
                    return std::nullopt;
                }
                return Target{.position = m_mesh.nodeCoordinates(job.mid),
                              .item = source.entity,
                              .chord = true};
            }
            // In the layer: on a wall, along its section curve.
            const auto t = wallParameters();
            if (!t) {
                return std::nullopt;
            }
            const CurveRange c =
                wholeCurve(*source.section.curves[static_cast<std::size_t>(*wall)]);
            const Vec3 q = midOn(c, t->first, t->second, 0.5 * (pa + pb));
            return Target{.position = geom::sweepPoint(shape, q, fa), .item = source.entity};
        }
        if ((pa - pb).norm() <= m_tolerance) {
            // Along the sweep (also inside the solid).
            return Target{.position = geom::sweepPoint(shape, pa, wrapped(shape, 0.5 * (fa + fb))),
                          .item = source.entity};
        }
        // Across a wall: the mean arc length and fraction.
        const auto t = wallParameters();
        if (!t) {
            return std::nullopt;
        }
        const geom::Curve& curve = *source.section.curves[static_cast<std::size_t>(*wall)];
        const CurveRange c = wholeCurve(curve);
        const std::array<double, 2> ts{t->first, t->second};
        const Vec3 q = curve.point(meanArcParameter(curve, ts, c.closed, c.r0, c.r1));
        return Target{.position = geom::sweepPoint(shape, q, wrapped(shape, 0.5 * (fa + fb))),
                      .item = source.entity};
    }

    // Whether an element of the edge (all of sweep s) has an edge in the
    // layer at `fraction` on a wall whose section curve is not a line; true
    // when that cannot be told (another sweep, a corner off the chart, a
    // corner on the axis).
    [[nodiscard]] bool layerTouchesCurvedWall(const EdgeJob& job, int s, double fraction,
                                              double fractionTolerance) const
    {
        const auto elements = elementsOf(job.first, job.count);
        if (std::ranges::any_of(elements,
                                [&](ElementIndex e) { return m_lookup.sweepOf(e) != s; })) {
            return true;
        }
        if (m_curvedSection[static_cast<std::size_t>(s)] == 0) {
            return false;
        }
        const SweepSource& source = m_lookup.sweeps()[static_cast<std::size_t>(s)];
        const bool fullTurn = source.shape.fullTurn();
        const auto inLayer = [&](NodeIndex n) {
            const auto c = m_lookup.sweepCorner(s, n);
            if (!c || c->onAxis) {
                return true;
            }
            double d = c->coordinates.fraction - fraction;
            if (fullTurn) {
                d -= std::round(d);
            }
            return std::abs(d) <= fractionTolerance;
        };
        for (const ElementIndex e : elements) {
            const auto linear = linearTypeOf(m_mesh.elementType(e));
            if (!linear) {
                return true;
            }
            const auto nodes = m_mesh.elementNodes(e);
            for (const auto& edge : elevationEdges(*linear)) {
                const NodeIndex u = nodes[edge[0]];
                const NodeIndex v = nodes[edge[1]];
                const auto wall = m_lookup.wallCurve(s, u, v);
                if (!wall) {
                    continue;
                }
                const geom::Curve* curve =
                    source.section.curves[static_cast<std::size_t>(*wall)].get();
                if (curve != nullptr && curve->kind() == geom::CurveKind::Line) {
                    continue;
                }
                if (inLayer(u) && inLayer(v)) {
                    return true;
                }
            }
        }
        return false;
    }

    // 4. Inside a shell face.
    [[nodiscard]] std::optional<Target> shellInterior(const EdgeJob& job,
                                                      const std::vector<int>& faces) const
    {
        for (const int f : faces) {
            const auto uva = m_lookup.faceUv(f, job.a);
            const auto uvb = m_lookup.faceUv(f, job.b);
            if (!uva || !uvb) {
                continue;
            }
            const ShellFaceSource& source = m_lookup.shellFaces()[static_cast<std::size_t>(f)];
            const std::array<Vec2, 2> uvs{*uva, *uvb};
            return Target{.position = source.surface->point(meanUv(uvs, source.surface->period())),
                          .item = source.entity};
        }
        return std::nullopt;
    }

    // A face node on a wall: the mean arc length and fraction of its corners.
    [[nodiscard]] std::optional<Target> onWall(int s, int wall,
                                               const std::array<NodeIndex, 4>& corners) const
    {
        const SweepSource& source = m_lookup.sweeps()[static_cast<std::size_t>(s)];
        const geom::SweepShape& shape = source.shape;
        std::array<double, 4> ts{};
        std::array<SweepCorner, 4> charts{};
        for (std::size_t k = 0; k < 4; ++k) {
            const auto t = m_lookup.sectionParameter(s, wall, corners[k]);
            const auto c = m_lookup.sweepCorner(s, corners[k]);
            if (!t || !c) {
                return std::nullopt;
            }
            ts[k] = *t;
            charts[k] = *c;
        }
        // The fractions of the corners off the axis, near the first of them.
        double sum = 0.0;
        int count = 0;
        double reference = 0.0;
        for (const SweepCorner& c : charts) {
            if (c.onAxis) {
                continue;
            }
            double f = c.coordinates.fraction;
            if (count == 0) {
                reference = f;
            } else if (shape.fullTurn()) {
                f -= std::round(f - reference);
            }
            sum += f;
            ++count;
        }
        if (count == 0) {
            return std::nullopt;
        }
        const geom::Curve& curve = *source.section.curves[static_cast<std::size_t>(wall)];
        const CurveRange c = wholeCurve(curve);
        const Vec3 q = curve.point(meanArcParameter(curve, ts, c.closed, c.r0, c.r1));
        return Target{.position = geom::sweepPoint(shape, q, wrapped(shape, sum / count)),
                      .item = source.entity};
    }

    // A fraction of a full turn put back in [0, 1).
    [[nodiscard]] static double wrapped(const geom::SweepShape& shape, double fraction)
    {
        return shape.fullTurn() && fraction < 0.0 ? fraction + 1.0 : fraction;
    }

    const GeometryLookup& m_lookup;
    const core::Mesh& m_mesh;
    const LineMeshMap& m_map;
    const Jobs& m_jobs;
    double m_tolerance = 0.0;
    std::vector<std::uint8_t> m_curvedSection; // by sweep
};

} // namespace

double arcMidParameter(const geom::Curve& curve, double ta, double tb, bool closed, double r0,
                       double r1, const geom::Vec3& chordMiddle)
{
    const double lo = std::min(ta, tb);
    const double hi = std::max(ta, tb);
    const double inner = geom::length(curve, lo, hi);
    const double first = geom::parameterAtLength(curve, lo, 0.5 * inner);
    if (!closed) {
        return first;
    }
    // The other arc: from hi to r1, then from r0 to lo.
    const double toEnd = geom::length(curve, hi, r1);
    const double outer = toEnd + geom::length(curve, r0, lo);
    const double half = 0.5 * outer;
    const double second = half <= toEnd ? geom::parameterAtLength(curve, hi, half)
                                        : geom::parameterAtLength(curve, r0, half - toEnd);
    return (curve.point(second) - chordMiddle).norm() < (curve.point(first) - chordMiddle).norm()
               ? second
               : first;
}

double meanArcParameter(const geom::Curve& curve, std::span<const double> ts, bool closed,
                        double r0, double r1)
{
    if (ts.empty()) {
        return r0;
    }
    const double total = closed ? geom::length(curve, r0, r1) : 0.0;
    double sum = 0.0;
    double reference = 0.0;
    for (std::size_t k = 0; k < ts.size(); ++k) {
        double s = geom::length(curve, r0, ts[k]);
        if (k == 0) {
            reference = s;
        } else if (closed && total > 0.0) {
            s -= total * std::round((s - reference) / total);
        }
        sum += s;
    }
    double mean = sum / static_cast<double>(ts.size());
    if (closed && total > 0.0) {
        mean -= total * std::floor(mean / total);
    }
    return geom::parameterAtLength(curve, r0, mean);
}

geom::Vec2 meanUv(std::span<const geom::Vec2> uvs,
                  const std::array<std::optional<double>, 2>& period)
{
    if (uvs.empty()) {
        return Vec2::Zero();
    }
    Vec2 sum = Vec2::Zero();
    for (const Vec2& uv : uvs) {
        Vec2 d = uv - uvs.front();
        for (int i = 0; i < 2; ++i) {
            const auto& p = period[static_cast<std::size_t>(i)];
            if (p && *p > 0.0) {
                d[i] -= *p * std::round(d[i] / *p);
            }
        }
        sum += d;
    }
    return uvs.front() + (sum / static_cast<double>(uvs.size()));
}

PlacementTargets placementTargets(const geom::Drawing& drawing, const core::Mesh& mesh,
                                  const LineMeshMap& map, const std::stop_token& stop, int threads)
{
    if (!GeometryLookup::mapCovers(mesh, map)) {
        return {};
    }
    const GeometryLookup lookup(drawing, mesh, map, stop, threads);
    if (lookup.cancelled()) {
        return PlacementTargets{.cancelled = true};
    }
    return placementTargets(lookup, mesh, map, stop, threads);
}

PlacementTargets placementTargets(const GeometryLookup& lookup, const core::Mesh& mesh,
                                  const LineMeshMap& map, const std::stop_token& stop, int threads)
{
    if (!GeometryLookup::mapCovers(mesh, map)) {
        return {};
    }
    if (lookup.cancelled() || stop.stop_requested()) {
        return PlacementTargets{.cancelled = true};
    }
    tbb::task_arena arena(threads > 0 ? threads : tbb::task_arena::automatic);
    const Jobs jobs = jobsOf(mesh, arena);
    const Placer placer(lookup, mesh, map, jobs);
    std::vector<std::optional<Target>> edgeTargets(jobs.edges.size());
    std::vector<std::optional<Target>> centreTargets(jobs.centres.size());
    arena.execute([&] {
        tbb::parallel_for(
            tbb::blocked_range<std::size_t>(0, jobs.edges.size() + jobs.centres.size(), kGrain),
            [&](const tbb::blocked_range<std::size_t>& range) {
                if (stop.stop_requested()) {
                    return;
                }
                for (std::size_t i = range.begin(); i != range.end(); ++i) {
                    if (i < jobs.edges.size()) {
                        edgeTargets[i] = placer.edge(jobs.edges[i]);
                    } else {
                        const std::size_t c = i - jobs.edges.size();
                        centreTargets[c] = placer.centre(jobs.centres[c]);
                    }
                }
            });
    });
    if (stop.stop_requested()) {
        return PlacementTargets{.cancelled = true};
    }
    std::vector<std::pair<NodeIndex, const Target*>> found;
    for (std::size_t i = 0; i < jobs.edges.size(); ++i) {
        if (edgeTargets[i]) {
            found.emplace_back(jobs.edges[i].mid, &*edgeTargets[i]);
        }
    }
    for (std::size_t i = 0; i < jobs.centres.size(); ++i) {
        if (centreTargets[i]) {
            found.emplace_back(jobs.centres[i].node, &*centreTargets[i]);
        }
    }
    std::ranges::sort(found, {}, &std::pair<NodeIndex, const Target*>::first);
    PlacementTargets out;
    out.node.reserve(found.size());
    out.position.reserve(found.size());
    out.item.reserve(found.size());
    out.chord.reserve(found.size());
    for (const auto& [node, target] : found) {
        out.node.push_back(node);
        out.position.push_back(target->position);
        out.item.push_back(target->item);
        out.chord.push_back(target->chord ? 1 : 0);
    }
    return out;
}

} // namespace fem::mesher::detail
