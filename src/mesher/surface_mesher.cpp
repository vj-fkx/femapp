#include "detail/quality_kernels.hpp"
#include "detail/size_field.hpp"
#include "detail/surface_edges.hpp"
#include "detail/surface_face.hpp"

#include <fem/geom/box_tree.hpp>
#include <fem/mesher/surface_mesher.hpp>

#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace fem::mesher {

namespace {

using geom::Vec2;
using geom::Vec3;

constexpr double kInfinity = std::numeric_limits<double>::infinity();
constexpr int kGrid = 16;      // design §5.6: the samples of a face, per direction
constexpr double kGrade = 0.3; // REQ-027-16
constexpr int kProbeGrid = 6;  // the inside samples of a face for the comparisons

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

geom::Box emptyBox()
{
    return {.min = Vec3::Constant(kInfinity), .max = Vec3::Constant(-kInfinity)};
}

bool stopped(const MeshProgress& progress)
{
    return progress.stop.stop_requested();
}

// R_min * pi / 8 at a point of a face (design §5.6), from the principal
// curvatures; infinity where it is flat or singular.
double curvatureLimit(const geom::FaceSurface& surface, const Vec2& uv)
{
    geom::SurfacePoint sp = surface.at(uv);
    const Vec3 cross = sp.du.cross(sp.dv);
    const double area = cross.norm();
    if (!(area > 1e-14 * (sp.du.squaredNorm() + sp.dv.squaredNorm())) || area <= 0.0) {
        return kInfinity;
    }
    if (sp.duu.isZero(0.0) && sp.duv.isZero(0.0) && sp.dvv.isZero(0.0)) {
        // No second derivatives given: from the first ones nearby.
        const std::array<double, 4> d = surface.domain();
        const double su = 1e-5 * std::max(1e-9, std::abs(d[1] - d[0]));
        const double sv = 1e-5 * std::max(1e-9, std::abs(d[3] - d[2]));
        const geom::SurfacePoint up = surface.at(uv + Vec2(su, 0.0));
        const geom::SurfacePoint um = surface.at(uv - Vec2(su, 0.0));
        const geom::SurfacePoint vp = surface.at(uv + Vec2(0.0, sv));
        const geom::SurfacePoint vm = surface.at(uv - Vec2(0.0, sv));
        sp.duu = (up.du - um.du) / (2.0 * su);
        sp.duv = (vp.du - vm.du) / (2.0 * sv);
        sp.dvv = (vp.dv - vm.dv) / (2.0 * sv);
    }
    const Vec3 n = cross / area;
    const double e = sp.du.dot(sp.du);
    const double f = sp.du.dot(sp.dv);
    const double g = sp.dv.dot(sp.dv);
    const double l = sp.duu.dot(n);
    const double m = sp.duv.dot(n);
    const double nn = sp.dvv.dot(n);
    const double det = (e * g) - (f * f);
    if (!(det > 0.0)) {
        return kInfinity;
    }
    const double k = ((l * nn) - (m * m)) / det;
    const double h = ((e * nn) - (2.0 * f * m) + (g * l)) / (2.0 * det);
    const double kmax = std::abs(h) + std::sqrt(std::max(0.0, (h * h) - k));
    if (!(kmax > 0.0) || !std::isfinite(kmax)) {
        return kInfinity;
    }
    return std::numbers::pi / (8.0 * kmax);
}

// R * pi / 8 at b from the circle through a, b, c.
double chordCurvatureLimit(const Vec3& a, const Vec3& b, const Vec3& c)
{
    const Vec3 u = a - b;
    const Vec3 v = c - b;
    const double cross = u.cross(v).norm();
    const double product = u.norm() * v.norm() * (u - v).norm();
    if (!(cross > 1e-12 * product) || product <= 0.0) {
        return kInfinity;
    }
    return product / (2.0 * cross) * std::numbers::pi / 8.0;
}

// The trimmed domain of a face in (u, v): its loops as polygons.
struct FaceDomain
{
    std::vector<std::vector<Vec2>> loops;
    std::array<double, 4> bounds{};
    std::array<std::optional<double>, 2> period{};

    [[nodiscard]] Vec2 wrapped(Vec2 uv) const
    {
        for (int d = 0; d < 2; ++d) {
            const auto& p = period[ix(d)];
            if (!p || !(*p > 0.0)) {
                continue;
            }
            const auto at = static_cast<std::int64_t>(d);
            const double lo = bounds[ix(2 * at)];
            const double hi = bounds[ix((2 * at) + 1)];
            double x = uv[d];
            // Into [lo, lo + P), unless it is already in [lo, hi].
            if (x < lo - 1e-12 || x > hi + 1e-12) {
                x = lo + std::fmod(x - lo, *p);
                if (x < lo) {
                    x += *p;
                }
            }
            uv[d] = x;
        }
        return uv;
    }

    [[nodiscard]] bool inside(const Vec2& point) const
    {
        const Vec2 q = wrapped(point);
        bool in = false;
        for (const auto& loop : loops) {
            const std::size_t n = loop.size();
            for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
                const Vec2& a = loop[i];
                const Vec2& b = loop[j];
                if ((a.y() > q.y()) != (b.y() > q.y()) &&
                    q.x() < ((b.x() - a.x()) * (q.y() - a.y()) / (b.y() - a.y())) + a.x()) {
                    in = !in;
                }
            }
        }
        return in;
    }
};

FaceDomain domainOf(const geom::TopoFace& face, std::span<const geom::TopoEdge> edges)
{
    FaceDomain out;
    out.bounds = face.surface->domain();
    out.period = face.surface->period();
    for (const auto& loop : face.loops) {
        std::vector<Vec2> polygon;
        for (const geom::FaceEdgeUse& use : loop) {
            if (!use.pcurve || use.edge < 0 || ix(use.edge) >= edges.size()) {
                continue;
            }
            const geom::TopoEdge& e = edges[ix(use.edge)];
            constexpr int kSamples = 24;
            for (int k = 0; k < kSamples; ++k) {
                const double f = static_cast<double>(k) / kSamples;
                const double t = use.reversed ? e.last + (f * (e.first - e.last))
                                              : e.first + (f * (e.last - e.first));
                polygon.push_back(use.pcurve->uv(t));
            }
        }
        if (polygon.size() >= 3) {
            out.loops.push_back(std::move(polygon));
        }
    }
    return out;
}

// A face seen from outside: its domain, the samples of its border and of
// its inside, its box.
struct FaceProbe
{
    const geom::TopoFace* face = nullptr;
    std::span<const geom::TopoEdge> edges;
    FaceDomain domain;
    std::vector<int> edgeIds;                 // the edges it uses, without repeats
    std::vector<detail::CurveSamples> curves; // per edgeIds entry (empty curve: a pole)
    std::vector<Vec3> border;
    std::vector<Vec3> inside;
    geom::Box box = emptyBox();
};

FaceProbe probeOf(const geom::TopoFace& face, std::span<const geom::TopoEdge> edges)
{
    FaceProbe probe;
    probe.face = &face;
    probe.edges = edges;
    probe.domain = domainOf(face, edges);
    for (const auto& loop : face.loops) {
        for (const geom::FaceEdgeUse& use : loop) {
            if (use.edge < 0 || ix(use.edge) >= edges.size() ||
                std::ranges::find(probe.edgeIds, use.edge) != probe.edgeIds.end()) {
                continue;
            }
            probe.edgeIds.push_back(use.edge);
            const geom::TopoEdge& e = edges[ix(use.edge)];
            if (e.degenerate || !e.curve) {
                probe.curves.emplace_back();
                probe.box = joined(probe.box, pointBox(e.point));
                continue;
            }
            probe.curves.push_back(detail::sampleCurve(*e.curve, std::min(e.first, e.last),
                                                       std::max(e.first, e.last), 16));
            probe.box = joined(probe.box, probe.curves.back().box);
            for (const double f : {0.2, 0.5, 0.8}) {
                probe.border.push_back(e.curve->point(e.first + (f * (e.last - e.first))));
            }
        }
    }
    const std::array<double, 4> d = probe.domain.bounds;
    for (int i = 0; i < kProbeGrid; ++i) {
        for (int j = 0; j < kProbeGrid; ++j) {
            const Vec2 uv(d[0] + ((d[1] - d[0]) * (i + 0.5) / kProbeGrid),
                          d[2] + ((d[3] - d[2]) * (j + 0.5) / kProbeGrid));
            if (probe.domain.inside(uv)) {
                const Vec3 p = face.surface->point(uv);
                probe.inside.push_back(p);
                probe.box = joined(probe.box, pointBox(p));
            }
        }
    }
    return probe;
}

// The distance from p to the border of the face.
double borderDistance(const FaceProbe& probe, const Vec3& p)
{
    double best = kInfinity;
    for (std::size_t k = 0; k < probe.curves.size(); ++k) {
        if (probe.curves[k].curve == nullptr) {
            best = std::min(best, (probe.edges[ix(probe.edgeIds[k])].point - p).norm());
        } else {
            best = std::min(best, detail::nearestOn(probe.curves[k], p).distance);
        }
    }
    return best;
}

// Whether p lies on the face (within tol, inside its trimmed domain or on
// its border); `hint` is updated with the parameters found.
bool onFace(const FaceProbe& probe, const Vec3& p, double tol, std::optional<Vec2>& hint)
{
    const geom::Box b = geom::grown(probe.box, tol);
    if ((p.array() < b.min.array()).any() || (p.array() > b.max.array()).any()) {
        return false;
    }
    const Vec2* h = hint ? &*hint : nullptr;
    std::optional<Vec2> uv = probe.face->surface->project(p, h);
    if (!uv || (probe.face->surface->point(*uv) - p).norm() > tol) {
        // Again without the hint.
        uv = probe.face->surface->project(p, nullptr);
        if (!uv || (probe.face->surface->point(*uv) - p).norm() > tol) {
            return false;
        }
    }
    hint = uv;
    return probe.domain.inside(*uv) || borderDistance(probe, p) <= tol;
}

// REQ-027-24 (design §5.7, as sameFace of 026): the border samples of each
// on the border of the other, and the inside samples on the other face.
bool sameFace(const FaceProbe& a, const FaceProbe& b, double tol)
{
    if (!geom::overlaps(geom::grown(a.box, tol), b.box)) {
        return false;
    }
    for (const Vec3& p : a.border) {
        if (borderDistance(b, p) > tol) {
            return false;
        }
    }
    for (const Vec3& p : b.border) {
        if (borderDistance(a, p) > tol) {
            return false;
        }
    }
    std::optional<Vec2> hint;
    for (const Vec3& p : a.inside) {
        if (!onFace(b, p, tol, hint) || borderDistance(b, p) <= tol) {
            return false;
        }
    }
    hint.reset();
    for (const Vec3& p : b.inside) {
        if (!onFace(a, p, tol, hint) || borderDistance(a, p) <= tol) {
            return false;
        }
    }
    return true;
}

// The normal of the face at the point nearest to p (du x dv, turned when the
// face is reversed).
std::optional<Vec3> faceNormal(const geom::TopoFace& face, const Vec3& p)
{
    const std::optional<Vec2> uv = face.surface->project(p, nullptr);
    if (!uv) {
        return std::nullopt;
    }
    const geom::SurfacePoint sp = face.surface->at(*uv);
    Vec3 n = sp.du.cross(sp.dv);
    if (face.reversed) {
        n = -n;
    }
    return n;
}

// The least angle of an element, in degrees.
double minAngleOf(std::span<const Vec3> corners)
{
    const std::size_t n = corners.size();
    double least = 180.0;
    for (std::size_t k = 0; k < n; ++k) {
        const Vec3 a = corners[(k + n - 1) % n] - corners[k];
        const Vec3 b = corners[(k + 1) % n] - corners[k];
        const double angle = std::atan2(a.cross(b).norm(), a.dot(b)) * 180.0 / std::numbers::pi;
        least = std::min(least, angle);
    }
    return least;
}

// Samples smaller than the item size whose bound no other sample beats.
std::vector<detail::SizeSample> pruned(std::vector<detail::SizeSample> samples, double size)
{
    std::erase_if(samples, [&](const detail::SizeSample& s) {
        return !(s.size < size) || !(s.size > 0.0) || !std::isfinite(s.size);
    });
    std::ranges::sort(samples, {}, &detail::SizeSample::size);
    std::vector<detail::SizeSample> kept;
    for (const detail::SizeSample& s : samples) {
        const bool dominated = std::ranges::any_of(kept, [&](const detail::SizeSample& k) {
            return k.size + (kGrade * (s.point - k.point).norm()) <= s.size;
        });
        if (!dominated) {
            kept.push_back(s);
        }
        if (kept.size() > 4096) {
            break;
        }
    }
    return kept;
}

// Design §5.6: the size field of one face.
detail::SizeField faceSizeField(const geom::TopoFace& face, std::span<const geom::TopoEdge> edges,
                                const FaceDomain& domain, double size, double tol)
{
    std::vector<detail::SizeSample> samples;
    const geom::FaceSurface& surface = *face.surface;
    const std::array<double, 4> d = domain.bounds;
    for (int i = 0; i < kGrid; ++i) {
        for (int j = 0; j < kGrid; ++j) {
            const Vec2 uv(d[0] + ((d[1] - d[0]) * (i + 0.5) / kGrid),
                          d[2] + ((d[3] - d[2]) * (j + 0.5) / kGrid));
            if (!domain.inside(uv)) {
                continue;
            }
            const double h = curvatureLimit(surface, uv);
            if (h < size) {
                samples.push_back({.point = surface.point(uv), .size = h});
            }
        }
    }
    // The edges: the curvature of the face and of the curve there, and the
    // proximity of the edges that do not touch.
    struct EdgeSamples
    {
        int edge = -1;
        std::vector<Vec3> points;
        Vec3 start = Vec3::Zero();
        Vec3 end = Vec3::Zero();
    };
    std::vector<EdgeSamples> sampled;
    for (const auto& loop : face.loops) {
        for (const geom::FaceEdgeUse& use : loop) {
            if (use.edge < 0 || ix(use.edge) >= edges.size() || !use.pcurve) {
                continue;
            }
            const geom::TopoEdge& e = edges[ix(use.edge)];
            if (e.degenerate || !e.curve) {
                continue;
            }
            const bool seen = std::ranges::any_of(
                sampled, [&](const EdgeSamples& s) { return s.edge == use.edge; });
            EdgeSamples s;
            s.edge = use.edge;
            s.start = e.curve->point(e.first);
            s.end = e.curve->point(e.last);
            double length = 0.0;
            {
                Vec3 previous = s.start;
                for (int k = 1; k <= 8; ++k) {
                    const Vec3 p = e.curve->point(e.first + ((e.last - e.first) * k / 8.0));
                    length += (p - previous).norm();
                    previous = p;
                }
            }
            const int count = std::clamp(static_cast<int>(std::ceil(2.0 * length / size)), 4, 64);
            std::vector<Vec2> uvs;
            for (int k = 0; k <= count; ++k) {
                const double t = e.first + ((e.last - e.first) * k / count);
                s.points.push_back(e.curve->point(t));
                uvs.push_back(use.pcurve->uv(t));
            }
            for (std::size_t k = 0; k < s.points.size(); ++k) {
                double h = curvatureLimit(surface, uvs[k]);
                if (s.points.size() >= 3) {
                    const std::size_t b = std::clamp<std::size_t>(k, 1, s.points.size() - 2);
                    h = std::min(
                        h, chordCurvatureLimit(s.points[b - 1], s.points[b], s.points[b + 1]));
                }
                if (h < size) {
                    samples.push_back({.point = s.points[k], .size = h});
                }
            }
            if (!seen) {
                sampled.push_back(std::move(s));
            }
        }
    }
    const auto touch = [&](const EdgeSamples& a, const EdgeSamples& b) {
        for (const Vec3& p : {a.start, a.end}) {
            for (const Vec3& q : {b.start, b.end}) {
                if ((p - q).norm() <= tol) {
                    return true;
                }
            }
        }
        return false;
    };
    for (std::size_t a = 0; a < sampled.size(); ++a) {
        for (std::size_t b = a + 1; b < sampled.size(); ++b) {
            if (touch(sampled[a], sampled[b])) {
                continue;
            }
            for (const Vec3& p : sampled[a].points) {
                double nearest = kInfinity;
                for (const Vec3& q : sampled[b].points) {
                    nearest = std::min(nearest, (p - q).norm());
                }
                if (nearest / 2.0 < size && nearest > tol) {
                    samples.push_back({.point = p, .size = nearest / 2.0});
                }
            }
            for (const Vec3& q : sampled[b].points) {
                double nearest = kInfinity;
                for (const Vec3& p : sampled[a].points) {
                    nearest = std::min(nearest, (p - q).norm());
                }
                if (nearest / 2.0 < size && nearest > tol) {
                    samples.push_back({.point = q, .size = nearest / 2.0});
                }
            }
        }
    }
    return {size, pruned(std::move(samples), size), kGrade};
}

// The box of a shell, from its edges and its faces.
geom::Box shellBox(const geom::ShellTopology& shell)
{
    geom::Box box = emptyBox();
    for (const geom::TopoEdge& e : shell.edges) {
        if (e.degenerate || !e.curve) {
            box = joined(box, pointBox(e.point));
            continue;
        }
        for (int k = 0; k <= 8; ++k) {
            box = joined(box, pointBox(e.curve->point(e.first + ((e.last - e.first) * k / 8.0))));
        }
    }
    for (const geom::TopoFace& f : shell.faces) {
        const std::array<double, 4> d = f.surface->domain();
        for (int i = 0; i <= 4; ++i) {
            for (int j = 0; j <= 4; ++j) {
                const Vec2 uv(d[0] + ((d[1] - d[0]) * i / 4.0), d[2] + ((d[3] - d[2]) * j / 4.0));
                if (shell.edges.empty()) {
                    box = joined(box, pointBox(f.surface->point(uv)));
                }
            }
        }
    }
    return box;
}

SurfaceFailure failureOf(detail::SurfaceFaceFailure f)
{
    switch (f) {
    case detail::SurfaceFaceFailure::Inverted:
        return SurfaceFailure::Inverted;
    case detail::SurfaceFaceFailure::TooManyPoints:
        return SurfaceFailure::TooManyPoints;
    case detail::SurfaceFaceFailure::Degenerate:
    case detail::SurfaceFaceFailure::Cancelled:
        break;
    }
    return SurfaceFailure::Degenerate;
}

SurfaceFallback fallbackOf(detail::StructuredFallback f)
{
    switch (f) {
    case detail::StructuredFallback::Holes:
        return SurfaceFallback::Holes;
    case detail::StructuredFallback::TooFewCorners:
        return SurfaceFallback::TooFewCorners;
    case detail::StructuredFallback::TooManyCorners:
        return SurfaceFallback::TooManyCorners;
    case detail::StructuredFallback::UnequalSides:
        return SurfaceFallback::UnequalSides;
    case detail::StructuredFallback::Poles:
        return SurfaceFallback::Poles;
    case detail::StructuredFallback::Inverted:
        break;
    }
    return SurfaceFallback::Inverted;
}

// One face to mesh, and what came of it.
struct FaceTask
{
    std::size_t item = 0;
    int face = -1;
    // NOLINTBEGIN(readability-redundant-member-init): GCC warns without the {}
    std::optional<std::size_t> swept{}; // into fixed.sweptFaces: taken from it
    std::optional<std::size_t> same{};  // REQ-037-04: the task it has the elements of
    bool shared = false;                // another task has its elements
    std::int32_t firstNode = -1;        // of its own nodes, once they are placed
    std::vector<std::vector<detail::FaceNode>> constraints{};
    // NOLINTEND(readability-redundant-member-init)
    tl::expected<detail::SurfaceFaceMesh, detail::SurfaceFaceFailure> result =
        tl::unexpected(detail::SurfaceFaceFailure::Cancelled);
};

class SurfaceMesher
{
public:
    SurfaceMesher(std::span<const SurfaceItem> items, const SurfaceFixed& fixed,
                  const SurfaceOptions& options, const MeshProgress& progress)
        : m_items(items)
        , m_fixed(fixed)
        , m_options(options)
        , m_progress(progress)
        , m_fixedCount(static_cast<std::int32_t>(fixed.nodes.size()))
    {
        m_tol = options.tolerance > 0.0 ? options.tolerance : 1e-9;
        for (const SurfaceItem& item : items) {
            if (item.shell != nullptr) {
                m_tol = std::max(m_tol, item.shell->tolerance);
            }
        }
    }

    tl::expected<SurfaceMesh, SurfaceError> run()
    {
        prepare();
        if (stopped(m_progress)) {
            return tl::unexpected(SurfaceError{});
        }
        if (!divide()) {
            return tl::unexpected(SurfaceError{});
        }
        tieBars();
        tieSwept();
        tieSame();
        if (stopped(m_progress)) {
            return tl::unexpected(SurfaceError{});
        }
        meshFaces();
        if (stopped(m_progress)) {
            return tl::unexpected(SurfaceError{});
        }
        return assemble();
    }

private:
    [[nodiscard]] bool usable(std::size_t i) const
    {
        return m_items[i].shell != nullptr && !m_items[i].shell->faces.empty();
    }

    // The sizes, probes and size fields of every face.
    void prepare()
    {
        const std::size_t n = m_items.size();
        m_size.assign(n, 1.0);
        m_probes.resize(n);
        m_fields.resize(n);
        m_firstTask.assign(n + 1, 0);
        for (std::size_t i = 0; i < n; ++i) {
            m_firstTask[i] = m_tasks.size();
            if (!usable(i)) {
                continue;
            }
            const SurfaceItem& item = m_items[i];
            if (item.size > 0.0 && std::isfinite(item.size)) {
                m_size[i] = item.size;
            } else {
                const geom::Box box = shellBox(*item.shell);
                const double diagonal = (box.max - box.min).norm();
                m_size[i] = std::isfinite(diagonal) && diagonal > 0.0 ? diagonal / 20.0 : 1.0;
            }
            for (std::size_t f = 0; f < item.shell->faces.size(); ++f) {
                m_tasks.push_back({.item = i, .face = static_cast<int>(f)});
            }
        }
        m_firstTask[n] = m_tasks.size();
        // The probes and the fields, in parallel by face.
        std::vector<std::optional<FaceProbe>> probes(m_tasks.size());
        std::vector<std::optional<detail::SizeField>> fields(m_tasks.size());
        parallel(m_tasks.size(), [&](std::size_t t) {
            const FaceTask& task = m_tasks[t];
            const geom::ShellTopology& shell = *m_items[task.item].shell;
            const geom::TopoFace& face = shell.faces[ix(task.face)];
            if (!face.surface) {
                return;
            }
            probes[t] = probeOf(face, shell.edges);
            fields[t] =
                faceSizeField(face, shell.edges, probes[t]->domain, m_size[task.item], m_tol);
        });
        for (std::size_t t = 0; t < m_tasks.size(); ++t) {
            m_probes[m_tasks[t].item].push_back(std::move(probes[t]));
            m_fields[m_tasks[t].item].push_back(std::move(fields[t]));
        }
    }

    // Runs work(k) for k in [0, count) on the threads of the options.
    template <typename Work>
    void parallel(std::size_t count, const Work& work) const
    {
        if (count == 0) {
            return;
        }
        const int threads = m_options.threads > 0 ? m_options.threads : tbb::task_arena::automatic;
        if (threads == 1) {
            for (std::size_t k = 0; k < count && !stopped(m_progress); ++k) {
                work(k);
            }
            return;
        }
        tbb::task_arena arena(threads);
        if (count == 1) {
            // One face: its own parallel steps run on this arena.
            arena.execute([&] {
                if (!stopped(m_progress)) {
                    work(0);
                }
            });
            return;
        }
        arena.execute([&] {
            tbb::parallel_for(std::size_t{0}, count, [&](std::size_t k) {
                if (!stopped(m_progress)) {
                    work(k);
                }
            });
        });
    }

    // Design §5.4: the edges of all the items, the fixed nodes on them.
    bool divide()
    {
        std::vector<detail::EdgeItem> edgeItems;
        edgeItems.reserve(m_items.size());
        for (std::size_t i = 0; i < m_items.size(); ++i) {
            edgeItems.push_back({.shell = usable(i) ? m_items[i].shell : nullptr,
                                 .even = m_items[i].element == geom::RegionElement::Quad});
        }
        std::vector<std::int32_t> candidates;
        std::vector<std::array<std::int32_t, 2>> segments;
        const auto valid = [&](std::int32_t n) { return n >= 0 && n < m_fixedCount; };
        for (const auto& chain : m_fixed.bars) {
            for (std::size_t k = 0; k < chain.size(); ++k) {
                if (valid(chain[k])) {
                    candidates.push_back(chain[k]);
                }
                if (k > 0 && valid(chain[k - 1]) && valid(chain[k])) {
                    segments.push_back({chain[k - 1], chain[k]});
                }
            }
        }
        for (const SweptFace& face : m_fixed.sweptFaces) {
            for (const auto& element : face.elements) {
                const int count = element[3] < 0 ? 3 : 4;
                for (int k = 0; k < count; ++k) {
                    const std::int32_t a = element[ix(k)];
                    const std::int32_t b = element[ix((k + 1) % count)];
                    if (valid(a)) {
                        candidates.push_back(a);
                    }
                    if (valid(a) && valid(b)) {
                        segments.push_back({a, b});
                    }
                }
            }
        }
        if (candidates.empty()) {
            // A sentinel, so that no node of `fixed` counts (all when empty).
            candidates.push_back(-1);
        }
        const detail::EdgeRegistryInput input{
            .items = edgeItems,
            .fixedNodes = m_fixed.nodes,
            .fixedCandidates = candidates,
            .fixedSegments = segments,
            .size =
                [this](std::size_t item, int face, const Vec3& x) {
                    const auto& field = m_fields[item][ix(face)];
                    return field ? field->at(x) : m_size[item];
                },
            .tolerance = m_tol,
            .stop = m_progress.stop,
        };
        auto division = detail::divideEdges(input);
        if (!division) {
            return false;
        }
        m_division = std::move(*division);
        return true;
    }

    // Design §5.7: the bars on a face are chains of constraints in it; a bar
    // that is not on the faces in its whole length but touches one is told.
    void tieBars()
    {
        if (m_fixed.bars.empty() || m_tasks.empty()) {
            return;
        }
        std::vector<geom::Box> boxes;
        boxes.reserve(m_tasks.size());
        for (const FaceTask& task : m_tasks) {
            const auto& probe = m_probes[task.item][ix(task.face)];
            boxes.push_back(probe ? geom::grown(probe->box, m_tol) : emptyBox());
        }
        const geom::BoxTree tree(boxes);
        std::vector<std::int32_t> found;
        for (std::size_t b = 0; b < m_fixed.bars.size(); ++b) {
            const auto& chain = m_fixed.bars[b];
            if (chain.size() < 2 || std::ranges::any_of(chain, [&](std::int32_t n) {
                    return n < 0 || n >= m_fixedCount;
                })) {
                continue;
            }
            geom::Box box = emptyBox();
            for (const std::int32_t n : chain) {
                box = joined(box, pointBox(m_fixed.nodes[ix(n)]));
            }
            tree.query(geom::grown(box, m_tol), found);
            std::vector<bool> covered(chain.size(), false);
            std::vector<std::size_t> touched; // the tasks the bar comes near
            for (const std::int32_t t : found) {
                FaceTask& task = m_tasks[ix(t)];
                // NOLINTNEXTLINE(bugprone-unchecked-optional-access): a probed face.
                const FaceProbe& probe = *m_probes[task.item][ix(task.face)];
                std::vector<bool> on(chain.size(), false);
                std::vector<bool> edge(chain.size(), false);
                std::optional<Vec2> hint;
                for (std::size_t k = 0; k < chain.size(); ++k) {
                    const Vec3& p = m_fixed.nodes[ix(chain[k])];
                    on[k] = onFace(probe, p, m_tol, hint);
                    edge[k] = on[k] && borderDistance(probe, p) <= m_tol;
                    covered[k] = covered[k] || on[k];
                }
                // The runs of segments on the face, off its border.
                std::vector<detail::FaceNode> run;
                const auto flush = [&] {
                    if (run.size() >= 2) {
                        task.constraints.push_back(run);
                    }
                    run.clear();
                };
                bool any = false;
                for (std::size_t k = 0; k + 1 < chain.size(); ++k) {
                    const bool inside = on[k] && on[k + 1] && !(edge[k] && edge[k + 1]);
                    if (!inside) {
                        flush();
                        continue;
                    }
                    any = true;
                    if (run.empty()) {
                        run.push_back({.node = chain[k], .point = m_fixed.nodes[ix(chain[k])]});
                    }
                    run.push_back({.node = chain[k + 1], .point = m_fixed.nodes[ix(chain[k + 1])]});
                }
                flush();
                if (any || std::ranges::any_of(on, [](bool x) { return x; }) ||
                    crosses(probe, chain)) {
                    touched.push_back(ix(t));
                }
            }
            if (std::ranges::all_of(covered, [](bool x) { return x; })) {
                continue;
            }
            // REQ-027-23: the bar only crosses; once per item.
            std::vector<std::size_t> items;
            for (const std::size_t t : touched) {
                const std::size_t item = m_tasks[t].item;
                if (std::ranges::find(items, item) != items.end()) {
                    continue;
                }
                items.push_back(item);
                const std::size_t k =
                    static_cast<std::size_t>(std::ranges::find(covered, false) - covered.begin());
                m_warnings.push_back(
                    {.kind = SurfaceWarning::Kind::BarCrossing,
                     .first = m_items[item].id,
                     .second =
                         b < m_fixed.barEntities.size() ? m_fixed.barEntities[b] : geom::EntityId{},
                     .point = m_fixed.nodes[ix(chain[std::min(k, chain.size() - 1)])]});
            }
        }
    }

    // Whether a sample of a bar's pieces lies on the face.
    [[nodiscard]] bool crosses(const FaceProbe& probe, const std::vector<std::int32_t>& chain) const
    {
        std::optional<Vec2> hint;
        for (std::size_t k = 0; k + 1 < chain.size(); ++k) {
            const Vec3& a = m_fixed.nodes[ix(chain[k])];
            const Vec3& b = m_fixed.nodes[ix(chain[k + 1])];
            for (int s = 1; s < 8; ++s) {
                if (onFace(probe, a + ((b - a) * s / 8.0), m_tol, hint)) {
                    return true;
                }
            }
        }
        return false;
    }

    // Design §5.7: the faces equal to a face of a swept solid take its mesh.
    void tieSwept()
    {
        if (m_fixed.sweptFaces.empty()) {
            return;
        }
        std::vector<std::optional<FaceProbe>> swept(m_fixed.sweptFaces.size());
        std::vector<geom::Box> boxes(m_fixed.sweptFaces.size(), emptyBox());
        for (std::size_t s = 0; s < swept.size(); ++s) {
            const SweptFace& face = m_fixed.sweptFaces[s];
            if (face.face != nullptr && face.face->surface && !face.elements.empty()) {
                const FaceProbe& probe = swept[s].emplace(probeOf(*face.face, face.edges));
                boxes[s] = geom::grown(probe.box, m_tol);
            }
        }
        const geom::BoxTree tree(boxes);
        std::vector<std::int32_t> found;
        for (FaceTask& task : m_tasks) {
            const auto& probe = m_probes[task.item][ix(task.face)];
            if (!probe) {
                continue;
            }
            tree.query(probe->box, found);
            for (const std::int32_t s : found) {
                const auto& other = swept[ix(s)];
                if (other && sameFace(*probe, *other, m_tol)) {
                    task.swept = ix(s);
                    break;
                }
            }
        }
    }

    // REQ-037-04: a face equal to one of a volume is meshed once, by the first
    // volume that has it.
    void tieSame()
    {
        std::vector<std::size_t> volumes;
        std::vector<geom::Box> boxes;
        for (std::size_t t = 0; t < m_tasks.size(); ++t) {
            const FaceTask& task = m_tasks[t];
            const auto& probe = m_probes[task.item][ix(task.face)];
            if (m_items[task.item].volume && !task.swept && probe) {
                volumes.push_back(t);
                boxes.push_back(geom::grown(probe->box, m_tol));
            }
        }
        if (volumes.empty() || m_items.size() < 2) {
            return;
        }
        const geom::BoxTree tree(boxes);
        parallel(m_tasks.size(), [&](std::size_t t) {
            FaceTask& task = m_tasks[t];
            const auto& probe = m_probes[task.item][ix(task.face)];
            if (task.swept || !probe) {
                return;
            }
            std::vector<std::int32_t> found;
            tree.query(probe->box, found);
            std::ranges::sort(found);
            for (const std::int32_t v : found) {
                const std::size_t other = volumes[ix(v)];
                if (m_items[task.item].volume && other >= t) {
                    break;
                }
                const FaceTask& o = m_tasks[other];
                if (o.item != task.item && sameFace(*probe, *m_probes[o.item][ix(o.face)], m_tol)) {
                    task.same = other;
                    break;
                }
            }
        });
        // The first of a chain is meshed.
        for (FaceTask& task : m_tasks) {
            while (task.same && m_tasks[*task.same].same) {
                task.same = m_tasks[*task.same].same;
            }
            if (task.same) {
                m_tasks[*task.same].shared = true;
            }
        }
    }

    void meshFaces()
    {
        std::atomic<int> done{0};
        const auto total = static_cast<int>(m_tasks.size());
        if (m_progress.stage) {
            m_progress.stage(MeshStage::Surfaces, 0, total);
        }
        parallel(m_tasks.size(), [&](std::size_t t) {
            FaceTask& task = m_tasks[t];
            if (!task.swept && !task.same) {
                task.result = meshOne(task);
            }
            const int now = ++done;
            if (m_progress.stage) {
                m_progress.stage(MeshStage::Surfaces, now, total);
            }
            if (m_progress.report) {
                m_progress.report(0.05 + (0.9 * now / std::max(1, total)));
            }
        });
    }

    tl::expected<detail::SurfaceFaceMesh, detail::SurfaceFaceFailure>
    meshOne(const FaceTask& task) const
    {
        const SurfaceItem& item = m_items[task.item];
        const geom::ShellTopology& shell = *item.shell;
        const geom::TopoFace& face = shell.faces[ix(task.face)];
        if (!face.surface) {
            return tl::unexpected(detail::SurfaceFaceFailure::Degenerate);
        }
        detail::SurfaceFaceInput input;
        input.face = &face;
        input.edges = shell.edges;
        const auto& edgeNodes = m_division.edges[task.item];
        for (const auto& loop : face.loops) {
            std::vector<detail::FaceEdgeNodes> uses;
            uses.reserve(loop.size());
            for (const geom::FaceEdgeUse& use : loop) {
                if (use.edge < 0 || ix(use.edge) >= edgeNodes.size()) {
                    return tl::unexpected(detail::SurfaceFaceFailure::Degenerate);
                }
                uses.push_back(edgeNodes[ix(use.edge)]);
            }
            input.loops.push_back(std::move(uses));
        }
        input.constraints = task.constraints;
        if (const auto& field = m_fields[task.item][ix(task.face)]) {
            input.size = [f = *field](const Vec3& x) { return f.at(x); };
        }
        input.element = item.element;
        input.method = item.method;
        input.tolerance = m_tol;
        input.stop = m_progress.stop;
        input.threads = m_options.threads;
        return detail::meshFace(input);
    }

    tl::expected<SurfaceMesh, SurfaceError> assemble()
    {
        SurfaceMesh out;
        // The nodes: the ones of the edges, then the faces' own.
        std::vector<Vec3> nodes = std::move(m_division.nodes);
        std::vector<std::int32_t> connectivity;
        std::vector<core::ElementType> types;
        std::vector<std::size_t> offsets{0};
        for (std::size_t i = 0; i < m_items.size(); ++i) {
            const SurfaceItem& item = m_items[i];
            if (!usable(i)) {
                out.leftOut.push_back({.id = item.id, .face = -1, .reason = SurfaceFailure::Empty});
                out.firstElement.push_back(static_cast<std::int32_t>(types.size()));
                continue;
            }
            // REQ-027-20: an item with a face that failed is left out whole.
            std::optional<SurfaceLeftOut> failed;
            for (std::size_t t = m_firstTask[i]; t < m_firstTask[i + 1] && !failed; ++t) {
                const FaceTask& task = m_tasks[t];
                if (task.swept) {
                    continue;
                }
                const auto& result = task.same ? m_tasks[*task.same].result : task.result;
                if (!result) {
                    if (result.error() == detail::SurfaceFaceFailure::Cancelled) {
                        return tl::unexpected(SurfaceError{});
                    }
                    failed = SurfaceLeftOut{
                        .id = item.id, .face = task.face, .reason = failureOf(result.error())};
                }
            }
            if (failed) {
                out.leftOut.push_back(*failed);
                out.firstElement.push_back(static_cast<std::int32_t>(types.size()));
                continue;
            }
            SurfaceSummary summary;
            summary.id = item.id;
            summary.minAngle = 180.0;
            summary.minQuality = 1.0;
            bool allStructured = true;
            // REQ-035-06: the nodes the faces added on each edge, with its t.
            std::vector<std::vector<std::pair<double, std::int32_t>>> split(
                item.shell->edges.size());
            for (std::size_t t = m_firstTask[i]; t < m_firstTask[i + 1]; ++t) {
                FaceTask& task = m_tasks[t];
                SurfaceFaceElements faceElements{.item = i, .face = task.face, .elements = {}};
                const auto addElement = [&](core::ElementType type,
                                            std::span<const std::int32_t> refs) {
                    faceElements.elements.push_back(static_cast<std::int32_t>(types.size()));
                    types.push_back(type);
                    connectivity.insert(connectivity.end(), refs.begin(), refs.end());
                    offsets.push_back(connectivity.size());
                    ++summary.elementsByType[static_cast<std::size_t>(type)];
                    // REQ-027-26: the least scaled Jacobian (023), about the
                    // element's own normal.
                    std::array<detail::QVec3, 4> corners{};
                    for (std::size_t k = 0; k < refs.size(); ++k) {
                        const std::int32_t r = refs[k];
                        corners.at(k) =
                            r < m_fixedCount ? m_fixed.nodes[ix(r)] : nodes[ix(r - m_fixedCount)];
                    }
                    const double q =
                        detail::cornerQuality(core::elementTypeInfo(type).family,
                                              std::span(corners).first(refs.size()), nullptr)
                            .scaledJacobian;
                    summary.minQuality = q >= summary.minQuality ? summary.minQuality : q;
                };
                // The nodes of a meshed task after those so far, once.
                const auto place = [&](FaceTask& of) {
                    if (of.firstNode < 0) {
                        of.firstNode = m_fixedCount + static_cast<std::int32_t>(nodes.size());
                        for (const detail::SurfaceFaceNode& n : of.result->nodes) {
                            nodes.push_back(n.point);
                        }
                    }
                };
                const auto globalOf = [](const FaceTask& of, std::int32_t r) {
                    return r >= 0 ? r
                                  : of.firstNode + static_cast<std::int32_t>(detail::newNodeOf(r));
                };
                if (task.swept || task.same) {
                    allStructured = false;
                    summary.sweptFaces += task.swept ? 1 : 0;
                    const geom::TopoFace& face = m_items[i].shell->faces[ix(task.face)];
                    std::vector<std::array<std::int32_t, 4>> taken;
                    if (task.same) {
                        FaceTask& of = m_tasks[*task.same];
                        place(of);
                        std::size_t at = 0;
                        for (const core::ElementType type : of.result->types) {
                            const std::size_t count = type == core::ElementType::Tri3 ? 3 : 4;
                            std::array<std::int32_t, 4> refs{-1, -1, -1, -1};
                            for (std::size_t k = 0; k < count; ++k) {
                                refs[k] = globalOf(of, of.result->connectivity[at + k]);
                            }
                            at += count;
                            taken.push_back(refs);
                        }
                    }
                    for (const auto& element :
                         task.swept ? m_fixed.sweptFaces[*task.swept].elements : taken) {
                        const std::size_t count = element[3] < 0 ? 3 : 4;
                        std::array<std::int32_t, 4> refs = element;
                        std::array<Vec3, 4> corners{};
                        Vec3 centre = Vec3::Zero();
                        for (std::size_t k = 0; k < count; ++k) {
                            corners[k] = refs[k] < m_fixedCount ? m_fixed.nodes[ix(refs[k])]
                                                                : nodes[ix(refs[k] - m_fixedCount)];
                            centre += corners[k] / static_cast<double>(count);
                        }
                        const Vec3 normal =
                            (corners[1] - corners[0]).cross(corners[count - 1] - corners[0]);
                        const std::optional<Vec3> n = faceNormal(face, centre);
                        if (n && normal.dot(*n) < 0.0) {
                            const auto end = static_cast<std::ptrdiff_t>(count);
                            std::reverse(refs.begin() + 1, refs.begin() + end);
                            std::reverse(corners.begin() + 1, corners.begin() + end);
                        }
                        summary.minAngle = std::min(summary.minAngle,
                                                    minAngleOf(std::span(corners.data(), count)));
                        addElement(count == 3 ? core::ElementType::Tri3 : core::ElementType::Quad4,
                                   std::span(refs.data(), count));
                    }
                } else {
                    detail::SurfaceFaceMesh& mesh = *task.result;
                    place(task);
                    for (std::size_t k = 0; k < mesh.nodes.size(); ++k) {
                        const detail::SurfaceFaceNode& n = mesh.nodes[k];
                        if (n.edge >= 0 && ix(n.edge) < split.size()) {
                            split[ix(n.edge)].emplace_back(n.t, task.firstNode +
                                                                    static_cast<std::int32_t>(k));
                        }
                    }
                    summary.minAngle = std::min(summary.minAngle, mesh.minAngle);
                    allStructured = allStructured && mesh.method == geom::RegionMethod::Structured;
                    if (mesh.fellBack) {
                        summary.fellBack.emplace_back(task.face, fallbackOf(*mesh.fellBack));
                    }
                    std::size_t at = 0;
                    std::array<std::int32_t, 4> refs{};
                    for (const core::ElementType type : mesh.types) {
                        const std::size_t count = type == core::ElementType::Tri3 ? 3 : 4;
                        for (std::size_t k = 0; k < count; ++k) {
                            refs[k] = globalOf(task, mesh.connectivity[at + k]);
                        }
                        at += count;
                        addElement(type, std::span(refs.data(), count));
                    }
                    if (!task.shared) {
                        mesh = {};
                    }
                }
                out.faces.push_back(std::move(faceElements));
            }
            addEdges(i, split, out);
            summary.method =
                allStructured ? geom::RegionMethod::Structured : geom::RegionMethod::Free;
            if (summary.minAngle > 179.0) {
                summary.minAngle = 0.0;
            }
            out.summaries.push_back(std::move(summary));
            out.firstElement.push_back(static_cast<std::int32_t>(types.size()));
        }
        // No new node left alone (the edges of an item left out).
        std::vector<std::int32_t> renumber(nodes.size(), -1);
        for (const std::int32_t n : connectivity) {
            if (n >= m_fixedCount) {
                renumber[ix(n - m_fixedCount)] = 0;
            }
        }
        std::int32_t next = 0;
        for (std::size_t k = 0; k < nodes.size(); ++k) {
            if (renumber[k] == 0) {
                renumber[k] = next++;
                out.nodes.push_back(nodes[k]);
            }
        }
        for (std::int32_t& n : connectivity) {
            if (n >= m_fixedCount) {
                n = m_fixedCount + renumber[ix(n - m_fixedCount)];
            }
        }
        for (SurfaceEdgeNodes& edge : out.edges) {
            std::erase_if(edge.nodes, [&](std::int32_t n) {
                return n >= m_fixedCount && renumber[ix(n - m_fixedCount)] < 0;
            });
            for (std::int32_t& n : edge.nodes) {
                if (n >= m_fixedCount) {
                    n = m_fixedCount + renumber[ix(n - m_fixedCount)];
                }
            }
        }
        out.types = std::move(types);
        out.connectivity = std::move(connectivity);
        out.offsets = std::move(offsets);
        out.warnings = std::move(m_warnings);
        return out;
    }

    // REQ-035-06: the edges of item i, the nodes of the division and the ones
    // that its faces added in between, in the order of t.
    void addEdges(std::size_t i,
                  const std::vector<std::vector<std::pair<double, std::int32_t>>>& split,
                  SurfaceMesh& out) const
    {
        const std::vector<geom::TopoEdge>& edges = m_items[i].shell->edges;
        const auto& divided = m_division.edges[i];
        for (std::size_t e = 0; e < edges.size() && e < divided.size(); ++e) {
            if (edges[e].degenerate || edges[e].faces.empty() || divided[e].nodes.size() < 2) {
                continue;
            }
            std::vector<std::pair<double, std::int32_t>> along;
            along.reserve(divided[e].nodes.size() + split[e].size());
            for (const detail::FaceNode& n : divided[e].nodes) {
                along.emplace_back(n.t, n.node);
            }
            if (!split[e].empty()) {
                // Strictly between two nodes of the division: the ends stay.
                along.insert(along.end(), split[e].begin(), split[e].end());
                const bool rising = divided[e].nodes.back().t >= divided[e].nodes.front().t;
                std::ranges::stable_sort(along, [rising](const auto& a, const auto& b) {
                    return rising ? a.first < b.first : a.first > b.first;
                });
            }
            SurfaceEdgeNodes edge{.item = i, .edge = static_cast<int>(e), .nodes = {}};
            edge.nodes.reserve(along.size());
            for (const auto& [t, node] : along) {
                if (edge.nodes.empty() || edge.nodes.back() != node) {
                    edge.nodes.push_back(node);
                }
            }
            out.edges.push_back(std::move(edge));
        }
    }

    std::span<const SurfaceItem> m_items;
    const SurfaceFixed& m_fixed;
    const SurfaceOptions& m_options;
    const MeshProgress& m_progress;
    std::int32_t m_fixedCount = 0;
    double m_tol = 1e-9;
    std::vector<double> m_size;                                          // per item
    std::vector<std::vector<std::optional<FaceProbe>>> m_probes;         // per item, per face
    std::vector<std::vector<std::optional<detail::SizeField>>> m_fields; // per item, per face
    std::vector<FaceTask> m_tasks;
    std::vector<std::size_t> m_firstTask; // per item, one more
    detail::EdgeDivision m_division;
    std::vector<SurfaceWarning> m_warnings;
};

} // namespace

tl::expected<SurfaceMesh, SurfaceError> meshSurfaces(std::span<const SurfaceItem> items,
                                                     const SurfaceFixed& fixed,
                                                     const SurfaceOptions& options,
                                                     const MeshProgress& progress)
{
    if (progress.report) {
        progress.report(0.0);
    }
    auto out = SurfaceMesher(items, fixed, options, progress).run();
    if (out && progress.report) {
        progress.report(1.0);
    }
    return out;
}

} // namespace fem::mesher
