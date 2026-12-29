// Feature 029, T05 (design §1, §5.1; REQ-029-01 to 03): the three sources
// of geometry of the higher-order nodes and the cache per corner node.

#include "detail/geometry_lookup.hpp"

#include <fem/core/mesh_surface.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/region.hpp>

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/parallel_sort.h>
#include <tbb/task_arena.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <variant>

namespace fem::mesher::detail {

namespace {

using core::ElementType;
using core::NodeIndex;
using geom::Vec2;
using geom::Vec3;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr std::size_t kGrain = 256;

tbb::task_arena arenaFor(int threads)
{
    // NOLINTNEXTLINE(modernize-return-braced-init-list): the constructor is explicit.
    return tbb::task_arena(threads > 0 ? threads : tbb::task_arena::automatic);
}

// fn(i) for i in [0, count), in parallel, skipped once `stop` is requested.
template <typename Fn>
void forEach(tbb::task_arena& arena, std::size_t count, const std::stop_token& stop, Fn&& fn)
{
    if (count == 0) {
        return;
    }
    arena.execute([&] {
        tbb::parallel_for(tbb::blocked_range<std::size_t>(0, count, kGrain),
                          [&](const tbb::blocked_range<std::size_t>& range) {
                              if (stop.stop_requested()) {
                                  return;
                              }
                              for (std::size_t i = range.begin(); i != range.end(); ++i) {
                                  fn(i);
                              }
                          });
    });
}

Vec3 position(const core::Mesh& mesh, NodeIndex node)
{
    return mesh.nodeCoordinates(node);
}

bool inBox(const geom::Box& box, const Vec3& p, double margin)
{
    return (p.array() >= box.min.array() - margin).all() &&
           (p.array() <= box.max.array() + margin).all();
}

LookupCurves curvesOf(const geom::RegionEntity& region)
{
    LookupCurves out;
    out.curves = geom::regionCurves(region);
    int start = 0;
    for (const geom::RegionLoop& loop : region.loops) {
        out.loopStart.push_back(start);
        start += static_cast<int>(loop.size());
    }
    return out;
}

// The vertex count of a 2D or 3D element, 0 for the others.
int cornerCount(ElementType type)
{
    const core::ElementTypeInfo& info = core::elementTypeInfo(type);
    return info.dimension >= 2 ? info.vertexCount : 0;
}

// The slot of a node of a face: in an array over all the nodes for a face
// with many elements, else in a hash map.
class NodeSlots
{
public:
    NodeSlots(std::size_t elements, std::size_t nodeCount)
    {
        if (elements * 64 >= nodeCount) {
            m_dense.assign(nodeCount, -1);
        }
    }

    [[nodiscard]] std::int32_t find(NodeIndex n) const
    {
        if (!m_dense.empty()) {
            return m_dense[static_cast<std::size_t>(n)];
        }
        const auto it = m_sparse.find(n);
        return it == m_sparse.end() ? -1 : it->second;
    }

    void insert(NodeIndex n, std::int32_t slot)
    {
        if (!m_dense.empty()) {
            m_dense[static_cast<std::size_t>(n)] = slot;
        } else {
            m_sparse.emplace(n, slot);
        }
    }

private:
    std::vector<std::int32_t> m_dense;
    std::unordered_map<NodeIndex, std::int32_t> m_sparse;
};

template <typename T, typename Key>
const T* findKey(const std::vector<T>& sorted, const Key& key)
{
    const auto it = std::ranges::lower_bound(sorted, key, {}, &T::key);
    return it != sorted.end() && it->key == key ? &*it : nullptr;
}

// The corners of an element on a face.
struct Corners
{
    std::array<NodeIndex, 4> nodes{};
    int count = 0;
};

} // namespace

std::optional<core::ElementType> linearTypeOf(core::ElementType type) noexcept
{
    switch (core::elementTypeInfo(type).family) {
    case core::ElementFamily::Triangle:
        return ElementType::Tri3;
    case core::ElementFamily::Quadrilateral:
        return ElementType::Quad4;
    case core::ElementFamily::Tetrahedron:
        return ElementType::Tet4;
    case core::ElementFamily::Hexahedron:
        return ElementType::Hex8;
    case core::ElementFamily::Wedge:
        return ElementType::Wedge6;
    case core::ElementFamily::Pyramid:
        return ElementType::Pyramid5;
    default:
        return std::nullopt;
    }
}

int LookupCurves::flatIndex(int loop, int edge) const noexcept
{
    if (loop < 0 || edge < 0 || static_cast<std::size_t>(loop) >= loopStart.size()) {
        return -1;
    }
    const auto l = static_cast<std::size_t>(loop);
    const int end = l + 1 < loopStart.size() ? loopStart[l + 1] : static_cast<int>(curves.size());
    const int index = loopStart[l] + edge;
    return index < end ? index : -1;
}

const geom::Curve* LookupCurves::curve(int loop, int edge) const noexcept
{
    const int index = flatIndex(loop, edge);
    return index < 0 ? nullptr : curves[static_cast<std::size_t>(index)].get();
}

bool GeometryLookup::mapCovers(const core::Mesh& mesh, const LineMeshMap& map) noexcept
{
    return map.elements.size() == static_cast<std::size_t>(mesh.elementCount()) &&
           map.nodes.size() == static_cast<std::size_t>(mesh.nodeCount()) && mesh.nodeCount() > 0;
}

GeometryLookup::GeometryLookup(const geom::Drawing& drawing, const core::Mesh& mesh,
                               const LineMeshMap& map, const std::stop_token& stop, int threads)
{
    if (!mapCovers(mesh, map)) {
        return;
    }
    const core::BoundingBox box = mesh.boundingBox();
    const double size = box.empty ? 0.0 : (box.max - box.min).norm();
    m_tolerance = std::max(100.0 * drawing.tolerance(), 1e-7 * size);

    m_corner.assign(static_cast<std::size_t>(mesh.nodeCount()), false);
    for (core::ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        const int corners = cornerCount(mesh.elementType(e));
        const auto nodes = mesh.elementNodes(e);
        for (int k = 0; k < corners; ++k) {
            m_corner[static_cast<std::size_t>(nodes[static_cast<std::size_t>(k)])] = true;
        }
    }

    m_threads = threads;
    buildRegions(drawing, mesh, map, stop);
    if (!stop.stop_requested()) {
        buildShells(drawing, mesh, map, stop);
    }
    if (!stop.stop_requested()) {
        buildSweeps(drawing, mesh, map, stop);
    }
    m_cancelled = stop.stop_requested();
}

bool GeometryLookup::isCorner(core::NodeIndex node) const noexcept
{
    return node >= 0 && static_cast<std::size_t>(node) < m_corner.size() &&
           m_corner[static_cast<std::size_t>(node)];
}

// ---------------------------------------------------------------------------
// (1) Region borders

void GeometryLookup::buildRegions(const geom::Drawing& drawing, const core::Mesh& mesh,
                                  const LineMeshMap& map, const std::stop_token& stop)
{
    const auto nodeCount = static_cast<std::size_t>(mesh.nodeCount());
    if (map.borders.size() != nodeCount) {
        return;
    }
    for (std::size_t n = 0; n < nodeCount; ++n) {
        for (const BorderOrigin& b : map.borders[n]) {
            m_regionIds.push_back(b.region);
        }
    }
    std::ranges::sort(m_regionIds);
    const auto [first, last] = std::ranges::unique(m_regionIds);
    m_regionIds.erase(first, last);
    m_regionCurves.resize(m_regionIds.size());
    for (std::size_t r = 0; r < m_regionIds.size(); ++r) {
        const geom::Entity* entity = drawing.find(m_regionIds[r]);
        if (entity == nullptr) {
            continue;
        }
        if (const auto* region = std::get_if<geom::RegionEntity>(&entity->shape)) {
            m_regionCurves[r] = curvesOf(*region);
        }
    }

    m_borderOffsets.assign(nodeCount + 1, 0);
    for (std::size_t n = 0; n < nodeCount; ++n) {
        m_borderOffsets[n + 1] = m_borderOffsets[n] + map.borders[n].size();
    }
    m_borderParameters.assign(m_borderOffsets.back(), kNaN);
    tbb::task_arena arena = arenaFor(m_threads);
    forEach(arena, nodeCount, stop, [&](std::size_t n) {
        if (!m_corner[n] || map.borders[n].empty()) {
            return;
        }
        const Vec3 p = position(mesh, static_cast<NodeIndex>(n));
        for (std::size_t k = 0; k < map.borders[n].size(); ++k) {
            const BorderOrigin& b = map.borders[n][k];
            const LookupCurves* curves = regionCurves(b.region);
            const geom::Curve* curve = curves == nullptr ? nullptr : curves->curve(b.loop, b.edge);
            if (curve == nullptr) {
                continue;
            }
            const geom::CurveProjection hit = geom::closestPoint(*curve, p, m_tolerance);
            if (hit.distance <= m_tolerance) {
                m_borderParameters[m_borderOffsets[n] + k] = hit.t;
            }
        }
    });
}

const LookupCurves* GeometryLookup::regionCurves(geom::EntityId region) const noexcept
{
    const auto it = std::ranges::lower_bound(m_regionIds, region);
    if (it == m_regionIds.end() || *it != region) {
        return nullptr;
    }
    const LookupCurves& curves =
        m_regionCurves[static_cast<std::size_t>(std::distance(m_regionIds.begin(), it))];
    return curves.curves.empty() ? nullptr : &curves;
}

std::optional<double> GeometryLookup::borderParameter(core::NodeIndex node,
                                                      std::size_t border) const noexcept
{
    if (node < 0 || static_cast<std::size_t>(node) + 1 >= m_borderOffsets.size()) {
        return std::nullopt;
    }
    const auto n = static_cast<std::size_t>(node);
    const std::size_t at = m_borderOffsets[n] + border;
    if (at >= m_borderOffsets[n + 1] || std::isnan(m_borderParameters[at])) {
        return std::nullopt;
    }
    return m_borderParameters[at];
}

// ---------------------------------------------------------------------------
// (2) Shell faces

void GeometryLookup::buildShells(const geom::Drawing& drawing, const core::Mesh& mesh,
                                 const LineMeshMap& map, const std::stop_token& stop)
{
    m_elementShell.assign(static_cast<std::size_t>(mesh.elementCount()), -1);
    // The faces of the surfaces, then those of the solids of tetrahedra.
    std::vector<std::vector<Corners>> polygons(map.surfaceFaces.size());
    m_shellFaces.resize(map.surfaceFaces.size());
    for (std::size_t f = 0; f < map.surfaceFaces.size(); ++f) {
        m_shellFaces[f].entity = map.surfaceFaces[f].entity;
        m_shellFaces[f].face = map.surfaceFaces[f].face;
        polygons[f].reserve(map.surfaceFaces[f].elements.size());
        for (const core::ElementIndex e : map.surfaceFaces[f].elements) {
            if (e < 0 || e >= mesh.elementCount()) {
                continue;
            }
            const auto nodes = mesh.elementNodes(e);
            Corners polygon{.count = std::min(cornerCount(mesh.elementType(e)), 4)};
            std::copy_n(nodes.begin(), polygon.count, polygon.nodes.begin());
            polygons[f].push_back(polygon);
        }
    }
    for (const SolidFaceOrigin& origin : map.solidFaces) {
        std::vector<Corners> faces;
        for (const core::FaceRef& ref : origin.faces) {
            if (ref.element < 0 || ref.element >= mesh.elementCount()) {
                continue;
            }
            const auto family = core::elementTypeInfo(mesh.elementType(ref.element)).family;
            const auto locals = core::elementFaces(family);
            if (map.elements[static_cast<std::size_t>(ref.element)].segment != kTetrahedraSegment ||
                ref.face >= locals.size()) {
                continue;
            }
            const auto nodes = mesh.elementNodes(ref.element);
            Corners polygon{.count = static_cast<int>(locals[ref.face].vertexCount)};
            for (std::size_t k = 0; k < locals[ref.face].vertexCount; ++k) {
                polygon.nodes[k] = nodes[locals[ref.face].vertices[k]];
            }
            faces.push_back(polygon);
        }
        if (faces.empty()) {
            continue;
        }
        const auto f = static_cast<std::int32_t>(m_shellFaces.size());
        ShellFaceSource& source = m_shellFaces.emplace_back();
        source.entity = origin.solid;
        source.face = origin.face;
        for (const Corners& c : faces) {
            for (std::size_t k = 0; k < static_cast<std::size_t>(c.count); ++k) {
                const NodeIndex a = c.nodes[k];
                const NodeIndex b = c.nodes[(k + 1) % static_cast<std::size_t>(c.count)];
                m_solidEdges.push_back({.nodes = {std::min(a, b), std::max(a, b)}, .face = f});
            }
        }
        polygons.push_back(std::move(faces));
    }
    tbb::parallel_sort(m_solidEdges.begin(), m_solidEdges.end()); // values: the same order
    for (std::size_t f = 0; f < m_shellFaces.size(); ++f) {
        ShellFaceSource& source = m_shellFaces[f];
        const geom::Entity* entity = drawing.find(source.entity);
        if (entity == nullptr) {
            continue;
        }
        if (const auto* surface = std::get_if<geom::SurfaceEntity>(&entity->shape)) {
            source.topology = &geom::shellTopology(*surface);
        } else if (const auto* solid = std::get_if<geom::SolidEntity>(&entity->shape)) {
            source.topology = &geom::shellTopology(*solid);
        }
        if (source.topology == nullptr || source.face < 0 ||
            static_cast<std::size_t>(source.face) >= source.topology->faces.size()) {
            continue;
        }
        const geom::TopoFace& face = source.topology->faces[static_cast<std::size_t>(source.face)];
        source.surface = face.surface.get();
        for (const auto& loop : face.loops) {
            for (const geom::FaceEdgeUse& use : loop) {
                if (use.edge < 0 ||
                    static_cast<std::size_t>(use.edge) >= source.topology->edges.size()) {
                    continue;
                }
                const geom::TopoEdge& edge =
                    source.topology->edges[static_cast<std::size_t>(use.edge)];
                if (!edge.degenerate && edge.curve) {
                    source.edges.push_back(use.edge);
                }
            }
        }
        std::ranges::sort(source.edges);
        const auto [first, last] = std::ranges::unique(source.edges);
        source.edges.erase(first, last);
        if (f >= map.surfaceFaces.size()) {
            continue;
        }
        for (const core::ElementIndex e : map.surfaceFaces[f].elements) {
            if (e >= 0 && e < mesh.elementCount() &&
                m_elementShell[static_cast<std::size_t>(e)] < 0) {
                m_elementShell[static_cast<std::size_t>(e)] = static_cast<std::int32_t>(f);
            }
        }
    }

    // Per face (in parallel over the faces, in order inside one): the (u, v)
    // of its corners, and the parameters of its boundary corners on its edges.
    struct FaceCache
    {
        std::vector<UvEntry> uv;
        std::vector<std::pair<NodeIndex, CurveParameter>> parameters;
    };
    std::vector<FaceCache> caches(m_shellFaces.size());
    tbb::task_arena arena = arenaFor(m_threads);
    arena.execute([&] {
        tbb::parallel_for(std::size_t{0}, m_shellFaces.size(), [&](std::size_t f) {
            if (stop.stop_requested()) {
                return;
            }
            const ShellFaceSource& source = m_shellFaces[f];
            if (source.surface == nullptr) {
                return;
            }
            const double tol = std::max(m_tolerance, 10.0 * source.topology->tolerance);
            const auto key = static_cast<std::int32_t>(f);
            FaceCache& cache = caches[f];
            std::vector<std::pair<NodeIndex, NodeIndex>> edges;
            // The corners in the order they are first met (element by
            // element), each projected hinted by the first valid (u, v)
            // among its candidates: the corners of its element met before,
            // then those new in its element before it. The candidates come
            // earlier: by levels (one more than the deepest candidate) the
            // corners project in parallel with the same hints as one by one.
            NodeSlots seen(polygons[f].size(),
                           static_cast<std::size_t>(mesh.nodeCount())); // into cache.uv
            std::vector<std::int32_t> candidateStart{0};
            std::vector<std::int32_t> candidates;
            std::vector<std::int32_t> level;
            std::vector<std::int32_t> before; // the corners of an element met before it
            for (const Corners& polygon : polygons[f]) {
                const auto& nodes = polygon.nodes;
                const int corners = polygon.count;
                before.clear();
                for (int k = 0; k < corners; ++k) {
                    const std::int32_t slot = seen.find(nodes[static_cast<std::size_t>(k)]);
                    if (slot >= 0) {
                        before.push_back(slot);
                    }
                }
                for (int k = 0; k < corners; ++k) {
                    const NodeIndex n = nodes[static_cast<std::size_t>(k)];
                    const NodeIndex next = nodes[static_cast<std::size_t>((k + 1) % corners)];
                    edges.emplace_back(std::min(n, next), std::max(n, next));
                    if (seen.find(n) >= 0) {
                        continue;
                    }
                    const auto index = static_cast<std::int32_t>(cache.uv.size());
                    std::int32_t depth = 0;
                    for (const std::int32_t c : before) {
                        candidates.push_back(c);
                        depth = std::max(depth, level[static_cast<std::size_t>(c)] + 1);
                    }
                    candidateStart.push_back(static_cast<std::int32_t>(candidates.size()));
                    level.push_back(depth);
                    seen.insert(n, index);
                    cache.uv.push_back(UvEntry{.key = {.source = key, .node = n}});
                    before.push_back(index);
                }
            }
            // The corners by level.
            const std::int32_t levels = level.empty() ? 0 : *std::ranges::max_element(level) + 1;
            std::vector<std::int32_t> levelStart(static_cast<std::size_t>(levels) + 1, 0);
            for (const std::int32_t l : level) {
                ++levelStart[static_cast<std::size_t>(l) + 1];
            }
            for (std::size_t l = 0; l < static_cast<std::size_t>(levels); ++l) {
                levelStart[l + 1] += levelStart[l];
            }
            std::vector<std::int32_t> byLevel(level.size());
            {
                std::vector<std::int32_t> fill(levelStart.begin(), levelStart.end() - 1);
                for (std::size_t i = 0; i < level.size(); ++i) {
                    byLevel[static_cast<std::size_t>(fill[static_cast<std::size_t>(level[i])]++)] =
                        static_cast<std::int32_t>(i);
                }
            }
            const auto projectOne = [&](std::size_t i) {
                UvEntry& entry = cache.uv[i];
                std::optional<Vec2> hint;
                for (auto c = static_cast<std::size_t>(candidateStart[i]);
                     c < static_cast<std::size_t>(candidateStart[i + 1]) && !hint; ++c) {
                    const UvEntry& other = cache.uv[static_cast<std::size_t>(candidates[c])];
                    if (other.valid) {
                        hint = other.uv;
                    }
                }
                const Vec3 p = position(mesh, entry.key.node);
                const auto onFace = [&](const std::optional<Vec2>& uv) {
                    return uv && (source.surface->point(*uv) - p).norm() <= tol;
                };
                std::optional<Vec2> uv = source.surface->project(p, hint ? &*hint : nullptr);
                if (!onFace(uv) && hint) {
                    // Near a seam or a pole the hinted search may fail.
                    uv = source.surface->project(p, nullptr);
                }
                if (onFace(uv)) {
                    entry.uv = *uv;
                    entry.valid = true;
                }
            };
            for (std::size_t l = 0; l < static_cast<std::size_t>(levels); ++l) {
                if (stop.stop_requested()) {
                    return;
                }
                const auto from = static_cast<std::size_t>(levelStart[l]);
                const auto to = static_cast<std::size_t>(levelStart[l + 1]);
                if (to - from < kGrain) {
                    for (std::size_t i = from; i < to; ++i) {
                        projectOne(static_cast<std::size_t>(byLevel[i]));
                    }
                    continue;
                }
                tbb::parallel_for(tbb::blocked_range<std::size_t>(from, to, kGrain / 4),
                                  [&](const tbb::blocked_range<std::size_t>& range) {
                                      for (std::size_t i = range.begin(); i != range.end(); ++i) {
                                          projectOne(static_cast<std::size_t>(byLevel[i]));
                                      }
                                  });
            }
            // (The keys and the edges are values: sorted in parallel, the
            // same order.)
            tbb::parallel_sort(cache.uv.begin(), cache.uv.end(),
                               [](const UvEntry& a, const UvEntry& b) { return a.key < b.key; });
            // The boundary of the face: the edges of one of its elements.
            tbb::parallel_sort(edges.begin(), edges.end());
            std::vector<NodeIndex> boundary;
            for (std::size_t i = 0; i < edges.size();) {
                std::size_t j = i + 1;
                while (j < edges.size() && edges[j] == edges[i]) {
                    ++j;
                }
                if (j - i == 1) {
                    boundary.push_back(edges[i].first);
                    boundary.push_back(edges[i].second);
                }
                i = j;
            }
            std::ranges::sort(boundary);
            const auto [first, last] = std::ranges::unique(boundary);
            boundary.erase(first, last);
            std::vector<std::vector<std::pair<NodeIndex, CurveParameter>>> found(boundary.size());
            tbb::parallel_for(std::size_t{0}, boundary.size(), [&](std::size_t b) {
                const NodeIndex n = boundary[b];
                const Vec3 p = position(mesh, n);
                for (const int edgeIndex : source.edges) {
                    const geom::TopoEdge& edge =
                        source.topology->edges[static_cast<std::size_t>(edgeIndex)];
                    if (!inBox(edge.curve->box(), p, tol)) {
                        continue;
                    }
                    const geom::CurveProjection hit = geom::closestPoint(*edge.curve, p, tol);
                    const double lo = std::min(edge.first, edge.last);
                    const double hi = std::max(edge.first, edge.last);
                    const double slack = 1e-9 * std::max(1.0, hi - lo);
                    if (hit.distance <= tol && hit.t >= lo - slack && hit.t <= hi + slack) {
                        found[b].emplace_back(n, CurveParameter{.curve = edgeIndex, .t = hit.t});
                    }
                }
            });
            for (const auto& list : found) {
                cache.parameters.insert(cache.parameters.end(), list.begin(), list.end());
            }
        });
    });
    for (std::size_t f = 0; f < caches.size(); ++f) {
        m_uv.insert(m_uv.end(), caches[f].uv.begin(), caches[f].uv.end());
        auto& parameters = caches[f].parameters; // in node order, edges in order
        for (std::size_t i = 0; i < parameters.size();) {
            ParametersEntry entry{
                .key = {.source = static_cast<std::int32_t>(f), .node = parameters[i].first},
                .first = m_shellParameters.size()};
            for (; i < parameters.size() && parameters[i].first == entry.key.node; ++i) {
                m_shellParameters.push_back(parameters[i].second);
            }
            entry.count = m_shellParameters.size() - entry.first;
            m_shellParameterIndex.push_back(entry);
        }
    }
    // Per node, its (u, v) entries (one per face it is in), in face order.
    m_nodeUvStart.assign(static_cast<std::size_t>(mesh.nodeCount()) + 1, 0);
    for (const UvEntry& entry : m_uv) {
        ++m_nodeUvStart[static_cast<std::size_t>(entry.key.node) + 1];
    }
    for (std::size_t n = 0; n + 1 < m_nodeUvStart.size(); ++n) {
        m_nodeUvStart[n + 1] += m_nodeUvStart[n];
    }
    m_nodeUv.resize(m_uv.size());
    std::vector<std::int32_t> fill(m_nodeUvStart.begin(), m_nodeUvStart.end() - 1);
    for (std::size_t i = 0; i < m_uv.size(); ++i) {
        m_nodeUv[static_cast<std::size_t>(fill[static_cast<std::size_t>(m_uv[i].key.node)]++)] =
            static_cast<std::int32_t>(i);
    }
}

void GeometryLookup::solidFacesOf(core::NodeIndex a, core::NodeIndex b, std::vector<int>& out) const
{
    out.clear();
    const std::array<NodeIndex, 2> key{std::min(a, b), std::max(a, b)};
    for (auto it = std::ranges::lower_bound(m_solidEdges, key, {}, &SolidEdge::nodes);
         it != m_solidEdges.end() && it->nodes == key; ++it) {
        out.push_back(it->face);
    }
}

int GeometryLookup::shellFaceOf(core::ElementIndex element) const noexcept
{
    return element >= 0 && static_cast<std::size_t>(element) < m_elementShell.size()
               ? m_elementShell[static_cast<std::size_t>(element)]
               : -1;
}

std::optional<geom::Vec2> GeometryLookup::faceUv(int shellFace, core::NodeIndex node) const noexcept
{
    if (node < 0 || static_cast<std::size_t>(node) + 1 >= m_nodeUvStart.size()) {
        return std::nullopt;
    }
    const auto n = static_cast<std::size_t>(node);
    for (auto i = static_cast<std::size_t>(m_nodeUvStart[n]);
         i < static_cast<std::size_t>(m_nodeUvStart[n + 1]); ++i) {
        const UvEntry& entry = m_uv[static_cast<std::size_t>(m_nodeUv[i])];
        if (entry.key.source == shellFace) {
            return entry.valid ? std::optional<Vec2>(entry.uv) : std::nullopt;
        }
    }
    return std::nullopt;
}

std::span<const CurveParameter> GeometryLookup::shellEdgeParameters(int shellFace,
                                                                    core::NodeIndex node) const
{
    const ParametersEntry* entry =
        findKey(m_shellParameterIndex, NodeKey{.source = shellFace, .node = node});
    if (entry == nullptr) {
        return {};
    }
    return std::span<const CurveParameter>(m_shellParameters).subspan(entry->first, entry->count);
}

// ---------------------------------------------------------------------------
// (3) Sweeps

void GeometryLookup::buildSweeps(const geom::Drawing& drawing, const core::Mesh& mesh,
                                 const LineMeshMap& map, const std::stop_token& stop)
{
    const auto elementCount = static_cast<std::size_t>(mesh.elementCount());
    m_elementSweep.assign(elementCount, -1);
    // The (entity, segment) of the 3D elements of the swept items, in order.
    // (Consecutive elements mostly share one: those dropped before sorting.)
    std::vector<std::pair<geom::EntityId, int>> keys;
    for (std::size_t e = 0; e < elementCount; ++e) {
        if (core::elementTypeInfo(mesh.elementType(static_cast<core::ElementIndex>(e))).dimension ==
            3) {
            const std::pair<geom::EntityId, int> key(map.elements[e].entity,
                                                     map.elements[e].segment);
            if (keys.empty() || keys.back() != key) {
                keys.push_back(key);
            }
        }
    }
    std::ranges::sort(keys);
    const auto [first, last] = std::ranges::unique(keys);
    keys.erase(first, last);
    std::vector<std::int32_t> sourceOfKey(keys.size(), -1);
    const double drawingTolerance = drawing.tolerance();
    for (std::size_t k = 0; k < keys.size(); ++k) {
        const auto& [id, segment] = keys[k];
        const geom::Entity* entity = drawing.find(id);
        if (entity == nullptr) {
            continue;
        }
        std::optional<geom::SweepShape> shape;
        if (const auto* solid = std::get_if<geom::SolidEntity>(&entity->shape)) {
            if (solid->mesh.kind == geom::SolidMeshKind::Sweep) {
                auto modes = geom::allowedSweeps(*solid);
                if (modes && segment >= 0 && static_cast<std::size_t>(segment) < modes->size()) {
                    shape = std::move((*modes)[static_cast<std::size_t>(segment)]);
                }
            }
        } else if (const auto* region = std::get_if<geom::RegionEntity>(&entity->shape)) {
            if (region->mesh.sweep && segment == 0) {
                auto mode = geom::regionSweep(*region, drawingTolerance);
                if (mode) {
                    shape = std::move(*mode);
                }
            }
        }
        if (!shape) {
            continue;
        }
        sourceOfKey[k] = static_cast<std::int32_t>(m_sweeps.size());
        SweepSource& source = m_sweeps.emplace_back();
        source.entity = id;
        source.segment = segment;
        source.shape = std::move(*shape);
        source.section = curvesOf(source.shape.section);
        source.height = source.shape.height();
    }
    // The (sweep, corner) pairs; a node met again in the sweep it was last
    // met in is dropped before sorting.
    std::vector<NodeKey> cornerKeys;
    std::vector<std::int32_t> lastSweep(static_cast<std::size_t>(mesh.nodeCount()), -1);
    std::pair<geom::EntityId, int> lastKey{};
    std::int32_t lastSource = -1;
    bool haveLast = false;
    for (std::size_t e = 0; e < elementCount; ++e) {
        const auto element = static_cast<core::ElementIndex>(e);
        if (core::elementTypeInfo(mesh.elementType(element)).dimension != 3) {
            continue;
        }
        const auto key = std::make_pair(map.elements[e].entity, map.elements[e].segment);
        if (!haveLast || key != lastKey) {
            const auto it = std::ranges::lower_bound(keys, key);
            lastSource = sourceOfKey[static_cast<std::size_t>(it - keys.begin())];
            lastKey = key;
            haveLast = true;
        }
        const std::int32_t s = lastSource;
        m_elementSweep[e] = s;
        if (s < 0) {
            continue;
        }
        const auto nodes = mesh.elementNodes(element);
        const int corners = cornerCount(mesh.elementType(element));
        for (int k = 0; k < corners; ++k) {
            const NodeIndex n = nodes[static_cast<std::size_t>(k)];
            std::int32_t& seen = lastSweep[static_cast<std::size_t>(n)];
            if (seen != s) {
                seen = s;
                cornerKeys.push_back({.source = s, .node = n});
            }
        }
    }
    tbb::parallel_sort(cornerKeys.begin(), cornerKeys.end()); // values: the same order
    {
        const auto [from, to] = std::ranges::unique(cornerKeys);
        cornerKeys.erase(from, to);
    }
    // Per node, its entries (one per sweep it is in), in sweep order.
    m_nodeCornerStart.assign(static_cast<std::size_t>(mesh.nodeCount()) + 1, 0);
    for (const NodeKey& key : cornerKeys) {
        ++m_nodeCornerStart[static_cast<std::size_t>(key.node) + 1];
    }
    for (std::size_t n = 0; n + 1 < m_nodeCornerStart.size(); ++n) {
        m_nodeCornerStart[n + 1] += m_nodeCornerStart[n];
    }
    m_nodeCorners.resize(cornerKeys.size());
    {
        std::vector<std::int32_t> fill(m_nodeCornerStart.begin(), m_nodeCornerStart.end() - 1);
        for (std::size_t i = 0; i < cornerKeys.size(); ++i) {
            m_nodeCorners[static_cast<std::size_t>(
                fill[static_cast<std::size_t>(cornerKeys[i].node)]++)] =
                static_cast<std::int32_t>(i);
        }
    }
    m_sweepCorners.resize(cornerKeys.size());
    tbb::task_arena arena = arenaFor(m_threads);
    forEach(arena, cornerKeys.size(), stop, [&](std::size_t i) {
        CornerEntry& entry = m_sweepCorners[i];
        entry.key = cornerKeys[i];
        const geom::SweepShape& shape = m_sweeps[static_cast<std::size_t>(entry.key.source)].shape;
        const Vec3 p = position(mesh, entry.key.node);
        const auto chart = geom::sweepChart(shape, p, 0.0, m_tolerance);
        if (!chart) {
            return;
        }
        entry.corner.coordinates = *chart;
        if (shape.kind == geom::SweepKind::Revolution) {
            const Vec3 offset = p - shape.axisPoint;
            const Vec3 radial = offset - (offset.dot(shape.axisDirection) * shape.axisDirection);
            entry.corner.onAxis = radial.norm() <= m_tolerance;
        }
        entry.valid = true;
    });
    if (stop.stop_requested()) {
        return;
    }

    // The element faces on the walls: their edges, their quadrilaterals and
    // the corners to put on the section curves.
    for (const SolidFaceOrigin& origin : map.solidFaces) {
        for (const core::FaceRef& ref : origin.faces) {
            if (ref.element < 0 || static_cast<std::size_t>(ref.element) >= elementCount) {
                continue;
            }
            const std::int32_t s = m_elementSweep[static_cast<std::size_t>(ref.element)];
            if (s < 0 || m_sweeps[static_cast<std::size_t>(s)].entity != origin.solid) {
                continue;
            }
            const SweepSource& source = m_sweeps[static_cast<std::size_t>(s)];
            int curve = -1;
            for (std::size_t l = 0; l < source.shape.walls.size() && curve < 0; ++l) {
                for (std::size_t k = 0; k < source.shape.walls[l].size() && curve < 0; ++k) {
                    for (const geom::SweepWall::Part& part : source.shape.walls[l][k].parts) {
                        if (part.face == origin.face) {
                            curve =
                                source.section.flatIndex(static_cast<int>(l), static_cast<int>(k));
                            break;
                        }
                    }
                }
            }
            if (curve < 0) {
                continue;
            }
            const ElementType type = mesh.elementType(ref.element);
            const auto faces = core::elementFaces(core::elementTypeInfo(type).family);
            if (ref.face >= faces.size()) {
                continue;
            }
            const core::LocalFace& local = faces[ref.face];
            const auto nodes = mesh.elementNodes(ref.element);
            std::array<NodeIndex, 4> corners{};
            for (std::size_t k = 0; k < local.vertexCount; ++k) {
                corners[k] = nodes[local.vertices[k]];
                m_sections.push_back({.sweep = s, .curve = curve, .node = corners[k]});
            }
            for (std::size_t k = 0; k < local.vertexCount; ++k) {
                const NodeIndex a = corners[k];
                const NodeIndex b = corners[(k + 1) % local.vertexCount];
                m_wallEdges.push_back(
                    {.sweep = s, .nodes = {std::min(a, b), std::max(a, b)}, .curve = curve});
            }
            if (local.vertexCount == 4) {
                std::array<NodeIndex, 4> sorted = corners;
                std::ranges::sort(sorted);
                m_wallFaces.push_back({.sweep = s, .nodes = sorted, .curve = curve});
            }
        }
    }
    // (Values: sorted in parallel, the same order.)
    const auto sortUnique = [&arena](auto& v) {
        arena.execute([&] { tbb::parallel_sort(v.begin(), v.end()); });
        const auto [from, to] = std::ranges::unique(v);
        v.erase(from, to);
    };
    sortUnique(m_wallEdges);
    sortUnique(m_wallFaces);
    // The nodes of the wall edges: an edge with a node off them is on none.
    m_wallNode.assign(static_cast<std::size_t>(mesh.nodeCount()), 0);
    for (const WallEdge& edge : m_wallEdges) {
        m_wallNode[static_cast<std::size_t>(edge.nodes[0])] = 1;
        m_wallNode[static_cast<std::size_t>(edge.nodes[1])] = 1;
    }
    const auto sectionKey = [](const SectionEntry& x) {
        return std::make_tuple(x.sweep, x.curve, x.node);
    };
    // (Entries with one key are equal: sorted in parallel, the same order.)
    arena.execute([&] {
        tbb::parallel_sort(m_sections.begin(), m_sections.end(),
                           [&](const SectionEntry& x, const SectionEntry& y) {
                               return sectionKey(x) < sectionKey(y);
                           });
    });
    {
        const auto [from, to] = std::ranges::unique(m_sections, {}, sectionKey);
        m_sections.erase(from, to);
    }
    forEach(arena, m_sections.size(), stop, [&](std::size_t i) {
        SectionEntry& entry = m_sections[i];
        const auto corner = sweepCorner(entry.sweep, entry.node);
        if (!corner) {
            return;
        }
        const SweepSource& source = m_sweeps[static_cast<std::size_t>(entry.sweep)];
        const geom::Curve& curve = *source.section.curves[static_cast<std::size_t>(entry.curve)];
        const Vec3& p = corner->coordinates.section;
        const geom::CurveProjection hit = geom::closestPoint(curve, p, m_tolerance);
        if (hit.distance <= m_tolerance) {
            entry.t = hit.t;
            entry.valid = true;
        }
    });
}

int GeometryLookup::sweepOf(core::ElementIndex element) const noexcept
{
    return element >= 0 && static_cast<std::size_t>(element) < m_elementSweep.size()
               ? m_elementSweep[static_cast<std::size_t>(element)]
               : -1;
}

std::optional<SweepCorner> GeometryLookup::sweepCorner(int sweep,
                                                       core::NodeIndex node) const noexcept
{
    if (node < 0 || static_cast<std::size_t>(node) + 1 >= m_nodeCornerStart.size()) {
        return std::nullopt;
    }
    const auto n = static_cast<std::size_t>(node);
    for (auto i = static_cast<std::size_t>(m_nodeCornerStart[n]);
         i < static_cast<std::size_t>(m_nodeCornerStart[n + 1]); ++i) {
        const CornerEntry& entry = m_sweepCorners[static_cast<std::size_t>(m_nodeCorners[i])];
        if (entry.key.source == sweep) {
            return entry.valid ? std::optional<SweepCorner>(entry.corner) : std::nullopt;
        }
    }
    return std::nullopt;
}

std::optional<int> GeometryLookup::wallCurve(int sweep, core::NodeIndex a,
                                             core::NodeIndex b) const noexcept
{
    const auto onWalls = [&](core::NodeIndex n) {
        return n >= 0 && static_cast<std::size_t>(n) < m_wallNode.size() &&
               m_wallNode[static_cast<std::size_t>(n)] != 0;
    };
    if (!onWalls(a) || !onWalls(b)) {
        return std::nullopt;
    }
    const WallEdge key{.sweep = sweep, .nodes = {std::min(a, b), std::max(a, b)}, .curve = -1};
    // Every wall the edge is on (two at a corner of the section, along the
    // sweep): the first that has both corners on its curve.
    for (auto it = std::ranges::lower_bound(m_wallEdges, key);
         it != m_wallEdges.end() && it->sweep == sweep && it->nodes == key.nodes; ++it) {
        if (sectionParameter(sweep, it->curve, a) && sectionParameter(sweep, it->curve, b)) {
            return it->curve;
        }
    }
    return std::nullopt;
}

std::optional<int> GeometryLookup::wallCurve(int sweep,
                                             std::array<core::NodeIndex, 4> corners) const noexcept
{
    std::ranges::sort(corners);
    const WallFace key{.sweep = sweep, .nodes = corners, .curve = -1};
    const auto it = std::ranges::lower_bound(m_wallFaces, key);
    if (it != m_wallFaces.end() && it->sweep == sweep && it->nodes == corners) {
        return it->curve;
    }
    return std::nullopt;
}

std::optional<double> GeometryLookup::sectionParameter(int sweep, int curve,
                                                       core::NodeIndex node) const noexcept
{
    const auto key = std::make_tuple(sweep, curve, node);
    const auto it = std::ranges::lower_bound(m_sections, key, {}, [](const SectionEntry& x) {
        return std::make_tuple(x.sweep, x.curve, x.node);
    });
    if (it == m_sections.end() || it->sweep != sweep || it->curve != curve || it->node != node ||
        !it->valid) {
        return std::nullopt;
    }
    return it->t;
}

} // namespace fem::mesher::detail
