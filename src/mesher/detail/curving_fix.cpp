// Feature 029, T07 (design §5.2 to 5.4; REQ-029-05 to 07, 09): the
// smoothing of the inner higher-order nodes, the check of the curved
// elements, their fix by a local search and the fall back to the chord.

#include "detail/curving_fix.hpp"

#include "detail/order_elevator.hpp"

#include <fem/core/element_integration.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/shape_functions.hpp>

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <limits>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>

namespace fem::mesher::detail {

namespace {

using core::ElementIndex;
using core::ElementType;
using core::NodeIndex;
using geom::Vec3;

constexpr double kLeastScaledJacobian = 0.2; // design §5.3
constexpr int kSmoothingIterations = 10;     // design §5.2
constexpr int kSearchRounds = 3;             // design §5.3
constexpr int kSearchHalvings = 5;           // design §5.3
constexpr std::size_t kGrain = 1024;
constexpr double kUnknown = std::numeric_limits<double>::quiet_NaN();

enum class NodeKind : std::uint8_t { Vertex, Mid, Centre };

// The linear type a quadratic 2D or 3D type comes from; none for the others.
std::optional<ElementType> linearOf(ElementType type) noexcept
{
    switch (type) {
    case ElementType::Tri6:
        return ElementType::Tri3;
    case ElementType::Quad8:
    case ElementType::Quad9:
        return ElementType::Quad4;
    case ElementType::Tet10:
        return ElementType::Tet4;
    case ElementType::Hex20:
    case ElementType::Hex27:
        return ElementType::Hex8;
    case ElementType::Wedge15:
    case ElementType::Wedge18:
        return ElementType::Wedge6;
    case ElementType::Pyramid13:
    case ElementType::Pyramid14:
        return ElementType::Pyramid5;
    default:
        return std::nullopt;
    }
}

// The unit normal of the polygon of `corners` (Newell's); zero when
// degenerate.
Vec3 polygonNormal(std::span<const Vec3> corners)
{
    Vec3 sum = Vec3::Zero();
    for (std::size_t i = 0; i < corners.size(); ++i) {
        sum += corners[i].cross(corners[(i + 1) % corners.size()]);
    }
    const double norm = sum.norm();
    return norm > 0.0 ? Vec3(sum / norm) : Vec3::Zero();
}

// The derivatives of the shape functions of a type at the points where
// curvedScaledJacobian measures det J (the natural coordinates of its nodes,
// then the points of its full rule), from core::evaluateShape once per type
// and point: the same numbers as evaluating them every time.
struct ShapeTable
{
    int count = 0;     // nodes
    int dimension = 0; // 2 or 3
    int points = 0;
    std::vector<std::array<double, 3>> dn; // [point * count + node]
};

const ShapeTable& shapeTable(ElementType type)
{
    static std::array<std::once_flag, core::kElementTypeCount> once;
    static std::array<ShapeTable, core::kElementTypeCount> tables;
    const auto index = static_cast<std::size_t>(type);
    std::call_once(once.at(index), [&] {
        const auto& info = core::elementTypeInfo(type);
        ShapeTable table;
        table.count = info.nodeCount;
        table.dimension = info.dimension;
        core::ShapeValues values;
        const auto add = [&](const std::array<double, 3>& xi) {
            core::evaluateShape(type, xi, values);
            for (int i = 0; i < values.count; ++i) {
                table.dn.push_back(values.dn.at(static_cast<std::size_t>(i)));
            }
            table.count = values.count;
            ++table.points;
        };
        for (const auto& xi : core::referenceNodeCoordinates(type)) {
            add(xi);
        }
        for (const auto& point : core::integrationRule(type, core::Integration::Full)) {
            add(point.xi);
        }
        tables.at(index) = std::move(table);
    });
    return tables.at(index);
}

// The unit normal about which the det J of an area element is measured
// (that of the polygon of its corners); +z for a volume element; zero for a
// degenerate area element.
Vec3 measureNormal(ElementType type, std::span<const Vec3> nodes)
{
    const auto& info = core::elementTypeInfo(type);
    if (info.dimension == 2) {
        return polygonNormal(nodes.first(static_cast<std::size_t>(info.vertexCount)));
    }
    return Vec3::UnitZ();
}

// curvedScaledJacobian, the same number; but once it is known to be below
// `cutoff` it stops and returns a value below `cutoff` that is not below
// the scaled Jacobian (its least det J over the greatest so far, or 0 once
// a det J is not positive): every comparison with `cutoff` comes out as
// with the whole evaluation.
double scaledJacobianAbove(ElementType type, std::span<const Vec3> nodes, double cutoff)
{
    const ShapeTable& table = shapeTable(type);
    const Vec3 normal = measureNormal(type, nodes);
    if (table.dimension == 2 && normal.isZero(0.0)) {
        return 0.0;
    }
    double least = std::numeric_limits<double>::infinity();
    double greatest = -std::numeric_limits<double>::infinity();
    const auto count = static_cast<std::size_t>(table.count);
    const std::array<double, 3>* dn = table.dn.data();
    for (int p = 0; p < table.points; ++p, dn += count) {
        std::array<Vec3, 3> columns = {Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};
        if (table.dimension == 2) {
            for (std::size_t i = 0; i < count; ++i) {
                columns[0] += dn[i][0] * nodes[i];
                columns[1] += dn[i][1] * nodes[i];
            }
        } else {
            for (std::size_t i = 0; i < count; ++i) {
                columns[0] += dn[i][0] * nodes[i];
                columns[1] += dn[i][1] * nodes[i];
                columns[2] += dn[i][2] * nodes[i];
            }
        }
        const double det = table.dimension == 2 ? columns[0].cross(columns[1]).dot(normal)
                                                : columns[0].dot(columns[1].cross(columns[2]));
        least = std::min(least, det);
        greatest = std::max(greatest, det);
        // Least only falls and greatest only grows: the ratio so far bounds
        // the final one from above (division is monotone); a det J not
        // positive makes the final one at most 0.
        const double bound = least > 0.0 ? std::min(1.0, least / greatest) : 0.0;
        if (bound < cutoff) {
            return bound;
        }
    }
    if (!(greatest > 0.0)) {
        return least < 0.0 ? -1.0 : 0.0;
    }
    return std::min(1.0, least / greatest);
}

// A face or element centre without a target: weight times the sum of the
// displacements of its mid nodes (the corners do not move).
struct Stencil
{
    NodeIndex centre = 0;
    int count = 0;
    std::array<NodeIndex, 12> mids{};
    double weight = 0.0;
};

// Everything the stages share: the elements to check, the nodes and their
// elements, the targets, the centres to interpolate.
class Curving
{
public:
    Curving(const core::Mesh& mesh, const PlacementTargets& targets, std::stop_token stop,
            int threads)
        : m_mesh(mesh)
        , m_stop(std::move(stop))
        , m_arena(threads > 0 ? threads : tbb::task_arena::automatic)
    {
        const auto nodeCount = static_cast<std::size_t>(mesh.nodeCount());
        m_kind.assign(nodeCount, NodeKind::Vertex);
        m_target.assign(nodeCount, -1);
        for (std::size_t k = 0; k < targets.node.size(); ++k) {
            const NodeIndex n = targets.node[k];
            if (n < 0 || static_cast<std::size_t>(n) >= nodeCount) {
                throw std::invalid_argument("curving: a target names no node");
            }
            m_target[static_cast<std::size_t>(n)] = static_cast<std::int32_t>(k);
        }
        m_original.resize(nodeCount);
        m_arena.execute([&] {
            tbb::parallel_for(tbb::blocked_range<std::size_t>(0, nodeCount, kGrain),
                              [&](const tbb::blocked_range<std::size_t>& range) {
                                  for (std::size_t n = range.begin(); n != range.end(); ++n) {
                                      m_original[n] =
                                          mesh.nodeCoordinates(static_cast<NodeIndex>(n));
                                  }
                              });
        });
        // The elements of a quadratic type, and the kind of their nodes.
        for (const core::ElementBlock& block : mesh.blocks()) {
            const auto linear = linearOf(block.type);
            if (!linear) {
                continue;
            }
            const auto& info = core::elementTypeInfo(block.type);
            const auto vertices = static_cast<std::size_t>(info.vertexCount);
            const std::size_t mids = vertices + elevationEdges(*linear).size();
            const auto width = static_cast<std::size_t>(info.nodeCount);
            for (int e = 0; e < block.elementCount(); ++e) {
                m_elements.push_back(block.firstElement + e);
                const NodeIndex* nodes =
                    block.connectivity.data() + (static_cast<std::size_t>(e) * width);
                for (std::size_t i = vertices; i < width; ++i) {
                    m_kind[static_cast<std::size_t>(nodes[i])] =
                        i < mids ? NodeKind::Mid : NodeKind::Centre;
                }
            }
        }
        // The node -> element lists, in element order: counted and written
        // in parallel, each list then sorted.
        {
            std::vector<std::atomic<std::int32_t>> counts(nodeCount + 1);
            parallel(m_elements.size(), [&](std::size_t k) {
                for (const NodeIndex n : mesh.elementNodes(m_elements[k])) {
                    counts[static_cast<std::size_t>(n) + 1].fetch_add(1, std::memory_order_relaxed);
                }
            });
            m_nodeStart.assign(nodeCount + 1, 0);
            for (std::size_t n = 0; n < nodeCount; ++n) {
                m_nodeStart[n + 1] = m_nodeStart[n] + counts[n + 1].load(std::memory_order_relaxed);
                counts[n].store(m_nodeStart[n], std::memory_order_relaxed);
            }
            m_nodeElements.resize(static_cast<std::size_t>(m_nodeStart.back()));
            parallel(m_elements.size(), [&](std::size_t k) {
                const ElementIndex e = m_elements[k];
                for (const NodeIndex n : mesh.elementNodes(e)) {
                    const std::int32_t at =
                        counts[static_cast<std::size_t>(n)].fetch_add(1, std::memory_order_relaxed);
                    m_nodeElements[static_cast<std::size_t>(at)] = e;
                }
            });
            parallel(nodeCount, [&](std::size_t n) {
                std::sort(m_nodeElements.begin() + m_nodeStart[n],
                          m_nodeElements.begin() + m_nodeStart[n + 1]);
            });
        }
        // Which targets are off the chord, and their items (for the report).
        m_curved.resize(targets.node.size());
        m_items = targets.item;
        m_items.resize(targets.node.size());
        m_chord.assign(targets.node.size(), 0);
        for (std::size_t k = 0; k < targets.node.size(); ++k) {
            const auto n = static_cast<std::size_t>(targets.node[k]);
            m_curved[k] = targets.position[k] != m_original[n] ? 1 : 0;
            m_chord[k] = k < targets.chord.size() ? targets.chord[k] : 0;
        }
        buildStencils();
    }

    [[nodiscard]] bool stopped() const noexcept
    {
        return m_cancelled.load(std::memory_order_relaxed) || m_stop.stop_requested();
    }

    // Design §5.1, 5.2: the displacements; false when stopped.
    bool smooth(std::vector<Vec3>& delta, const PlacementTargets& targets)
    {
        const std::size_t nodeCount = m_original.size();
        delta.assign(nodeCount, Vec3::Zero());
        for (std::size_t k = 0; k < targets.node.size(); ++k) {
            const auto n = static_cast<std::size_t>(targets.node[k]);
            delta[n] = targets.position[k] - m_original[n];
        }
        if (stopped()) {
            return false;
        }
        // The band: the elements with a moving node, then those that share a
        // node with them.
        const auto elementCount = static_cast<std::size_t>(m_mesh.elementCount());
        std::vector<std::uint8_t> first(elementCount, 0);
        std::vector<std::uint8_t> touched(nodeCount, 0);
        std::vector<std::uint8_t> band(elementCount, 0);
        parallel(m_elements.size(), [&](std::size_t k) {
            const ElementIndex e = m_elements[k];
            for (const NodeIndex n : m_mesh.elementNodes(e)) {
                const auto node = static_cast<std::size_t>(n);
                if (m_target[node] >= 0 && !delta[node].isZero(0.0)) {
                    first[static_cast<std::size_t>(e)] = 1;
                    return;
                }
            }
        });
        parallel(nodeCount, [&](std::size_t n) {
            for (const ElementIndex e : elementsOf(static_cast<NodeIndex>(n))) {
                if (first[static_cast<std::size_t>(e)] != 0) {
                    touched[n] = 1;
                    return;
                }
            }
        });
        parallel(m_elements.size(), [&](std::size_t k) {
            const ElementIndex e = m_elements[k];
            for (const NodeIndex n : m_mesh.elementNodes(e)) {
                if (touched[static_cast<std::size_t>(n)] != 0) {
                    band[static_cast<std::size_t>(e)] = 1;
                    return;
                }
            }
        });
        if (stopped()) {
            return false;
        }
        // The mid-edge nodes without a target in the band, and the
        // higher-order nodes of their elements (neither the node itself nor
        // the centres interpolated).
        std::vector<NodeIndex> free;
        for (std::size_t n = 0; n < nodeCount; ++n) {
            if (m_kind[n] != NodeKind::Mid || m_target[n] >= 0) {
                continue;
            }
            const auto elements = elementsOf(static_cast<NodeIndex>(n));
            if (std::ranges::any_of(elements, [&](ElementIndex e) {
                    return band[static_cast<std::size_t>(e)] != 0;
                })) {
                free.push_back(static_cast<NodeIndex>(n));
            }
        }
        // Their neighbours, sorted, in one array: counted, then written.
        const auto neighboursOf = [&](std::size_t k, std::vector<NodeIndex>& list) {
            list.clear();
            for (const ElementIndex e : elementsOf(free[k])) {
                for (const NodeIndex n : m_mesh.elementNodes(e)) {
                    const auto node = static_cast<std::size_t>(n);
                    const bool higher = m_kind[node] == NodeKind::Mid ||
                                        (m_kind[node] == NodeKind::Centre && m_target[node] >= 0);
                    if (higher && n != free[k]) {
                        list.push_back(n);
                    }
                }
            }
            std::ranges::sort(list);
            const auto [first, last] = std::ranges::unique(list);
            list.erase(first, last);
        };
        std::vector<std::int64_t> start(free.size() + 1, 0);
        parallelChunks(free.size(), [&](std::size_t begin, std::size_t end) {
            std::vector<NodeIndex> list;
            for (std::size_t k = begin; k < end; ++k) {
                neighboursOf(k, list);
                start[k + 1] = static_cast<std::int64_t>(list.size());
            }
        });
        for (std::size_t k = 0; k < free.size(); ++k) {
            start[k + 1] += start[k];
        }
        std::vector<NodeIndex> neighbours(static_cast<std::size_t>(start.back()));
        parallelChunks(free.size(), [&](std::size_t begin, std::size_t end) {
            std::vector<NodeIndex> list;
            for (std::size_t k = begin; k < end; ++k) {
                neighboursOf(k, list);
                std::ranges::copy(list, neighbours.begin() + start[k]);
            }
        });
        if (stopped()) {
            return false;
        }
        // Jacobi: every new value from the old ones only.
        std::vector<Vec3> next(free.size(), Vec3::Zero());
        for (int iteration = 0; iteration < kSmoothingIterations; ++iteration) {
            parallel(free.size(), [&](std::size_t k) {
                const auto begin = static_cast<std::size_t>(start[k]);
                const auto end = static_cast<std::size_t>(start[k + 1]);
                Vec3 sum = Vec3::Zero();
                for (std::size_t i = begin; i < end; ++i) {
                    sum += delta[static_cast<std::size_t>(neighbours[i])];
                }
                next[k] = begin == end ? delta[static_cast<std::size_t>(free[k])]
                                       : Vec3(sum / static_cast<double>(end - begin));
            });
            parallel(free.size(),
                     [&](std::size_t k) { delta[static_cast<std::size_t>(free[k])] = next[k]; });
            if (stopped()) {
                return false;
            }
        }
        parallel(m_stencils.size(), [&](std::size_t s) { interpolate(m_stencils[s], delta); });
        return !stopped();
    }

    // Design §5.3: the check, the fix and the fall back to the chord; false
    // when stopped.
    bool fix(std::vector<Vec3>& delta, CurvingReport& report)
    {
        const auto elementCount = static_cast<std::size_t>(m_mesh.elementCount());
        // The required value of an element only when it is needed: one at
        // its chord passes (its scaled Jacobian is that of the chord), one
        // with at least 0.2 passes whatever its chord.
        m_required.assign(elementCount, kUnknown);
        std::vector<std::uint8_t> failing(elementCount, 0);
        parallel(m_elements.size(), [&](std::size_t k) {
            const ElementIndex e = m_elements[k];
            const auto nodes = m_mesh.elementNodes(e);
            if (std::ranges::all_of(nodes, [&](NodeIndex n) {
                    return delta[static_cast<std::size_t>(n)].isZero(0.0);
                })) {
                return;
            }
            if (quality(e, delta, kLeastScaledJacobian) >= kLeastScaledJacobian) {
                return;
            }
            failing[static_cast<std::size_t>(e)] = passes(e, delta) ? 0 : 1;
        });
        if (stopped()) {
            return false;
        }
        std::set<ElementIndex> pending;
        for (const ElementIndex e : m_elements) {
            if (failing[static_cast<std::size_t>(e)] != 0) {
                pending.insert(e);
            }
        }
        m_locked.assign(m_original.size(), 0);
        std::vector<std::uint8_t> reverted(m_original.size(), 0);
        while (!pending.empty()) {
            if (stopped()) {
                return false;
            }
            const ElementIndex e = *pending.begin();
            pending.erase(pending.begin());
            if (passes(e, delta)) {
                continue;
            }
            search(e, delta);
            if (passes(e, delta)) {
                continue;
            }
            backToChord(e, delta, reverted, pending, report);
        }
        std::int32_t targets = 0;
        for (std::size_t n = 0; n < m_target.size(); ++n) {
            // A node held at its chord is not one moved onto the geometry.
            if (m_target[n] >= 0 && reverted[n] == 0 &&
                m_chord[static_cast<std::size_t>(m_target[n])] == 0) {
                ++targets;
            }
        }
        report.onGeometry = targets;
        return true;
    }

    // The mesh with the nodes moved by `delta`.
    [[nodiscard]] core::Mesh rebuilt(const std::vector<Vec3>& delta)
    {
        const std::size_t nodeCount = m_original.size();
        std::vector<double> xs(nodeCount);
        std::vector<double> ys(nodeCount);
        std::vector<double> zs(nodeCount);
        for (std::size_t n = 0; n < nodeCount; ++n) {
            const Vec3 p = m_original[n] + delta[n];
            xs[n] = p.x();
            ys[n] = p.y();
            zs[n] = p.z();
        }
        core::MeshBuilder builder;
        std::optional<core::Mesh> out;
        m_arena.execute([&] {
            // The nodes in runs of consecutive ids.
            std::size_t start = 0;
            while (start < nodeCount) {
                std::size_t end = start + 1;
                while (end < nodeCount && m_mesh.nodeId(static_cast<NodeIndex>(end)) ==
                                              m_mesh.nodeId(static_cast<NodeIndex>(end - 1)) + 1) {
                    ++end;
                }
                const std::size_t size = end - start;
                check(builder.addNodes(m_mesh.nodeId(static_cast<NodeIndex>(start)),
                                       std::span<const double>(xs).subspan(start, size),
                                       std::span<const double>(ys).subspan(start, size),
                                       std::span<const double>(zs).subspan(start, size)));
                start = end;
            }
            std::vector<core::ElementHandle> firsts;
            const auto blocks = m_mesh.blocks();
            for (const core::ElementBlock& block : blocks) {
                std::vector<core::ExternalId> ids(static_cast<std::size_t>(block.elementCount()));
                for (std::size_t k = 0; k < ids.size(); ++k) {
                    ids[k] = m_mesh.elementId(block.firstElement + static_cast<ElementIndex>(k));
                }
                firsts.push_back(check(builder.addElements(block.type, ids, block.connectivity)));
            }
            for (const core::Group& g : m_mesh.groups()) {
                std::vector<core::ElementHandle> members(g.elements.size());
                for (std::size_t i = 0; i < members.size(); ++i) {
                    const ElementIndex e = g.elements[i];
                    const auto b = static_cast<std::size_t>(
                        std::ranges::upper_bound(blocks, e, {}, &core::ElementBlock::firstElement) -
                        blocks.begin() - 1);
                    members[i] = {.type = firsts[b].type,
                                  .local = firsts[b].local + (e - blocks[b].firstElement)};
                }
                check(builder.addGroup(g.name, g.dimension, std::move(members)));
            }
            out = check(builder.build());
        });
        if (!out) {
            throw std::logic_error("curving: the mesh was not built");
        }
        return std::move(*out);
    }

private:
    template <typename T>
    static T check(core::Expected<T> value)
    {
        // The mesh was valid and only its positions change: a refusal is a bug.
        if (!value) {
            throw std::logic_error("curving: " + value.error().message);
        }
        if constexpr (!std::is_void_v<T>) {
            return std::move(*value);
        }
    }

    // f(i) for i in [0, count), in parallel in the arena; skipped once
    // stopped.
    template <typename F>
    void parallel(std::size_t count, const F& f)
    {
        m_arena.execute([&] {
            tbb::parallel_for(tbb::blocked_range<std::size_t>(0, count, kGrain),
                              [&](const tbb::blocked_range<std::size_t>& range) {
                                  if (m_stop.stop_requested()) {
                                      m_cancelled.store(true, std::memory_order_relaxed);
                                      return;
                                  }
                                  for (std::size_t i = range.begin(); i != range.end(); ++i) {
                                      f(i);
                                  }
                              });
        });
    }

    // f(begin, end) over the chunks of [0, count), in parallel in the arena;
    // skipped once stopped.
    template <typename F>
    void parallelChunks(std::size_t count, const F& f)
    {
        m_arena.execute([&] {
            tbb::parallel_for(tbb::blocked_range<std::size_t>(0, count, kGrain),
                              [&](const tbb::blocked_range<std::size_t>& range) {
                                  if (m_stop.stop_requested()) {
                                      m_cancelled.store(true, std::memory_order_relaxed);
                                      return;
                                  }
                                  f(range.begin(), range.end());
                              });
        });
    }

    [[nodiscard]] std::span<const ElementIndex> elementsOf(NodeIndex n) const
    {
        const auto node = static_cast<std::size_t>(n);
        const auto begin = static_cast<std::size_t>(m_nodeStart[node]);
        const auto end = static_cast<std::size_t>(m_nodeStart[node + 1]);
        return std::span<const ElementIndex>(m_nodeElements).subspan(begin, end - begin);
    }

    // The centres without a target: each once, from the first element that
    // has it.
    void buildStencils()
    {
        std::vector<std::uint8_t> seen(m_original.size(), 0);
        const auto add = [&](NodeIndex centre, std::span<const NodeIndex> mids, double weight) {
            const auto c = static_cast<std::size_t>(centre);
            if (seen[c] != 0 || m_target[c] >= 0) {
                return;
            }
            seen[c] = 1;
            Stencil s{.centre = centre, .count = static_cast<int>(mids.size()), .weight = weight};
            std::ranges::copy(mids, s.mids.begin());
            m_stencils.push_back(s);
        };
        for (const ElementIndex e : m_elements) {
            const ElementType type = m_mesh.elementType(e);
            const auto nodes = m_mesh.elementNodes(e);
            const auto linear = linearOf(type);
            if (!linear) {
                continue;
            }
            const auto& info = core::elementTypeInfo(type);
            const auto vertices = static_cast<std::size_t>(info.vertexCount);
            const auto edges = elevationEdges(*linear);
            const std::size_t firstCentre = vertices + edges.size();
            if (nodes.size() <= firstCentre) {
                continue;
            }
            if (type == ElementType::Quad9) {
                add(nodes[8], nodes.subspan(vertices, 4), 0.5);
                continue;
            }
            const auto faces = elevationFaces(*linear);
            for (std::size_t k = 0; k < faces.size(); ++k) {
                std::array<NodeIndex, 4> mids{};
                for (std::size_t j = 0; j < 4; ++j) {
                    const std::uint8_t a = faces[k][j];
                    const std::uint8_t b = faces[k][(j + 1) % 4];
                    const auto edge = std::ranges::find_if(edges, [&](const auto& ab) {
                        return (ab[0] == a && ab[1] == b) || (ab[0] == b && ab[1] == a);
                    });
                    mids[j] = nodes[vertices + static_cast<std::size_t>(edge - edges.begin())];
                }
                add(nodes[firstCentre + k], mids, 0.5);
            }
            if (type == ElementType::Hex27) {
                add(nodes[26], nodes.subspan(vertices, 12), 0.25);
            }
        }
        // Which stencils each mid node is in.
        m_dependStart.assign(m_original.size() + 1, 0);
        for (const Stencil& s : m_stencils) {
            for (int i = 0; i < s.count; ++i) {
                ++m_dependStart[static_cast<std::size_t>(s.mids[static_cast<std::size_t>(i)]) + 1];
            }
        }
        for (std::size_t n = 0; n + 1 < m_dependStart.size(); ++n) {
            m_dependStart[n + 1] += m_dependStart[n];
        }
        m_depend.resize(static_cast<std::size_t>(m_dependStart.back()));
        std::vector<std::int32_t> fill(m_dependStart.begin(), m_dependStart.end() - 1);
        for (std::size_t k = 0; k < m_stencils.size(); ++k) {
            const Stencil& s = m_stencils[k];
            for (int i = 0; i < s.count; ++i) {
                const auto n = static_cast<std::size_t>(s.mids[static_cast<std::size_t>(i)]);
                m_depend[static_cast<std::size_t>(fill[n]++)] = static_cast<std::int32_t>(k);
            }
        }
    }

    static void interpolate(const Stencil& s, std::vector<Vec3>& delta)
    {
        Vec3 sum = Vec3::Zero();
        for (int i = 0; i < s.count; ++i) {
            sum += delta[static_cast<std::size_t>(s.mids[static_cast<std::size_t>(i)])];
        }
        delta[static_cast<std::size_t>(s.centre)] = s.weight * sum;
    }

    // The centres that follow the mid node n.
    void follow(NodeIndex n, std::vector<Vec3>& delta, std::vector<NodeIndex>* changed = nullptr)
    {
        const auto node = static_cast<std::size_t>(n);
        for (auto k = static_cast<std::size_t>(m_dependStart[node]);
             k < static_cast<std::size_t>(m_dependStart[node + 1]); ++k) {
            const Stencil& s = m_stencils[static_cast<std::size_t>(m_depend[k])];
            const Vec3 before = delta[static_cast<std::size_t>(s.centre)];
            interpolate(s, delta);
            if (changed != nullptr && delta[static_cast<std::size_t>(s.centre)] != before) {
                changed->push_back(s.centre);
            }
        }
    }

    // The curvedScaledJacobian of e moved by delta; below `cutoff`, only a
    // value below it (scaledJacobianAbove).
    [[nodiscard]] double quality(ElementIndex e, const std::vector<Vec3>& delta,
                                 double cutoff = -std::numeric_limits<double>::infinity()) const
    {
        const auto nodes = m_mesh.elementNodes(e);
        std::array<Vec3, core::kMaxNodes> x{};
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            const auto n = static_cast<std::size_t>(nodes[i]);
            x[i] = m_original[n] + delta[n];
        }
        return scaledJacobianAbove(m_mesh.elementType(e),
                                   std::span<const Vec3>(x.data(), nodes.size()), cutoff);
    }

    [[nodiscard]] bool passes(ElementIndex e, const std::vector<Vec3>& delta) const
    {
        const double least = required(e);
        return quality(e, delta, least) >= least;
    }

    // The least scaled Jacobian e must keep: 0.2, or that of its chord when
    // below; computed once, when first asked (each element by one thread).
    [[nodiscard]] double required(ElementIndex e) const
    {
        double& value = m_required[static_cast<std::size_t>(e)];
        if (std::isnan(value)) {
            const auto nodes = m_mesh.elementNodes(e);
            std::array<Vec3, core::kMaxNodes> x{};
            for (std::size_t i = 0; i < nodes.size(); ++i) {
                x[i] = m_original[static_cast<std::size_t>(nodes[i])];
            }
            const double chord = scaledJacobianAbove(m_mesh.elementType(e),
                                                     std::span<const Vec3>(x.data(), nodes.size()),
                                                     -std::numeric_limits<double>::infinity());
            value = std::min(kLeastScaledJacobian, chord);
        }
        return value;
    }

    // Design §5.3, 1: the pattern search on the free mid nodes of e.
    void search(ElementIndex e, std::vector<Vec3>& delta)
    {
        const ElementType type = m_mesh.elementType(e);
        const auto& info = core::elementTypeInfo(type);
        const auto linear = linearOf(type);
        if (!linear) {
            return;
        }
        const auto edges = elevationEdges(*linear);
        const auto nodes = m_mesh.elementNodes(e);
        const auto vertices = static_cast<std::size_t>(info.vertexCount);
        double h = std::numeric_limits<double>::infinity();
        for (const auto& ab : edges) {
            h = std::min(h, (m_original[static_cast<std::size_t>(nodes[ab[0]])] -
                             m_original[static_cast<std::size_t>(nodes[ab[1]])])
                                .norm());
        }
        std::vector<NodeIndex> movable;
        for (std::size_t k = 0; k < edges.size(); ++k) {
            const NodeIndex n = nodes[vertices + k];
            const auto node = static_cast<std::size_t>(n);
            // A node held at its chord may move here like one with no target.
            const std::int32_t t = m_target[node];
            if ((t < 0 || m_chord[static_cast<std::size_t>(t)] != 0) && m_locked[node] == 0) {
                movable.push_back(n);
            }
        }
        if (movable.empty() || !(h > 0.0)) {
            return;
        }
        // The directions: the axes; on an area element, their parts in its
        // plane (none out of it, so that a flat mesh stays flat).
        std::vector<Vec3> directions;
        const std::array<Vec3, 3> axes = {Vec3::UnitX(), Vec3::UnitY(), Vec3::UnitZ()};
        if (info.dimension == 2) {
            std::array<Vec3, 4> corners{};
            for (std::size_t i = 0; i < vertices; ++i) {
                corners.at(i) = m_original[static_cast<std::size_t>(nodes[i])];
            }
            const Vec3 normal = polygonNormal(std::span<const Vec3>(corners.data(), vertices));
            for (const Vec3& axis : axes) {
                const Vec3 t = axis - (axis.dot(normal) * normal);
                if (t.norm() > 0.1) {
                    directions.emplace_back(t.normalized());
                }
            }
        } else {
            directions.assign(axes.begin(), axes.end());
        }
        std::vector<double> sj;
        std::vector<std::uint8_t> pass;
        for (int round = 0; round < kSearchRounds; ++round) {
            for (const NodeIndex n : movable) {
                const auto affected = elementsOf(n);
                sj.resize(affected.size());
                pass.resize(affected.size());
                double worst = std::numeric_limits<double>::infinity();
                for (std::size_t a = 0; a < affected.size(); ++a) {
                    sj[a] = quality(affected[a], delta);
                    pass[a] = sj[a] >= required(affected[a]) ? 1 : 0;
                    worst = std::min(worst, sj[a]);
                }
                double step = h / 4.0;
                for (int halving = 0; halving <= kSearchHalvings; ++halving, step /= 2.0) {
                    for (const Vec3& direction : directions) {
                        for (const double sign : {1.0, -1.0}) {
                            const auto node = static_cast<std::size_t>(n);
                            const Vec3 before = delta[node];
                            delta[node] = before + (sign * step * direction);
                            follow(n, delta);
                            // Kept when no element that passed fails and the
                            // least of them is above worst: an element
                            // below its cutoff rejects the step at once.
                            const double above =
                                std::nextafter(worst, std::numeric_limits<double>::infinity());
                            double trial = std::numeric_limits<double>::infinity();
                            bool keeps = true;
                            for (std::size_t a = 0; a < affected.size() && keeps; ++a) {
                                const double cutoff =
                                    pass[a] != 0 ? std::max(above, required(affected[a])) : above;
                                sj[a] = quality(affected[a], delta, cutoff);
                                trial = std::min(trial, sj[a]);
                                keeps = sj[a] >= cutoff;
                            }
                            if (keeps && trial > worst) {
                                worst = trial;
                                for (std::size_t a = 0; a < affected.size(); ++a) {
                                    pass[a] = sj[a] >= required(affected[a]) ? 1 : 0;
                                }
                            } else {
                                delta[node] = before;
                                follow(n, delta);
                            }
                        }
                    }
                }
            }
            if (passes(e, delta)) {
                return;
            }
        }
    }

    // Design §5.3, 2: every higher-order node of e back to the chord.
    void backToChord(ElementIndex e, std::vector<Vec3>& delta, std::vector<std::uint8_t>& reverted,
                     std::set<ElementIndex>& pending, CurvingReport& report)
    {
        const auto& info = core::elementTypeInfo(m_mesh.elementType(e));
        const auto nodes = m_mesh.elementNodes(e);
        std::vector<NodeIndex> changed;
        for (auto i = static_cast<std::size_t>(info.vertexCount); i < nodes.size(); ++i) {
            const NodeIndex n = nodes[i];
            const auto node = static_cast<std::size_t>(n);
            if (!delta[node].isZero(0.0)) {
                changed.push_back(n);
            }
            delta[node] = Vec3::Zero();
            m_locked[node] = 1;
            const std::int32_t t = m_target[node];
            if (t >= 0 && reverted[node] == 0 && m_curved[static_cast<std::size_t>(t)] != 0) {
                reverted[node] = 1;
                const geom::EntityId item = m_items[static_cast<std::size_t>(t)];
                if (std::ranges::find(report.straightItems, item) == report.straightItems.end()) {
                    report.straightItems.push_back(item);
                }
                if (m_kind[node] == NodeKind::Mid) {
                    ++report.straightened;
                }
            }
        }
        const std::size_t moved = changed.size();
        for (std::size_t k = 0; k < moved; ++k) {
            follow(changed[k], delta, &changed);
        }
        std::vector<ElementIndex> neighbours;
        for (const NodeIndex n : changed) {
            const auto elements = elementsOf(n);
            neighbours.insert(neighbours.end(), elements.begin(), elements.end());
        }
        std::ranges::sort(neighbours);
        const auto [first, last] = std::ranges::unique(neighbours);
        neighbours.erase(first, last);
        for (const ElementIndex f : neighbours) {
            if (!passes(f, delta)) {
                pending.insert(f);
            }
        }
    }

private:
    const core::Mesh& m_mesh;
    std::stop_token m_stop;
    tbb::task_arena m_arena;
    std::atomic<bool> m_cancelled{false};
    std::vector<Vec3> m_original;
    std::vector<NodeKind> m_kind;
    std::vector<std::int32_t> m_target; // per node: its target, or -1
    std::vector<std::uint8_t> m_curved; // per target: off the chord
    std::vector<std::uint8_t> m_chord;  // per target: held at its chord (not reported)
    std::vector<geom::EntityId> m_items;
    std::vector<ElementIndex> m_elements; // of a quadratic type, in order
    std::vector<std::int32_t> m_nodeStart;
    std::vector<ElementIndex> m_nodeElements;
    std::vector<Stencil> m_stencils;
    std::vector<std::int32_t> m_dependStart;
    std::vector<std::int32_t> m_depend;
    // Per element: the least scaled Jacobian, NaN until asked.
    mutable std::vector<double> m_required;
    std::vector<std::uint8_t> m_locked;
};

} // namespace

double curvedScaledJacobian(core::ElementType type, std::span<const geom::Vec3> nodes)
{
    return scaledJacobianAbove(type, nodes, -std::numeric_limits<double>::infinity());
}

std::vector<geom::Vec3> smoothedDisplacements(const core::Mesh& mesh,
                                              const PlacementTargets& targets,
                                              const std::stop_token& stop, int threads)
{
    Curving curving(mesh, targets, stop, threads);
    std::vector<Vec3> delta;
    if (!curving.smooth(delta, targets)) {
        return {};
    }
    return delta;
}

CurvingReport applyCurving(core::Mesh& mesh, const PlacementTargets& targets,
                           const std::stop_token& stop, int threads)
{
    CurvingReport report;
    const auto cancelled = [] { return CurvingReport{.cancelled = true}; };
    if (stop.stop_requested() || targets.cancelled) {
        return cancelled();
    }
    Curving curving(mesh, targets, stop, threads);
    std::vector<Vec3> delta;
    if (!curving.smooth(delta, targets) || !curving.fix(delta, report) || stop.stop_requested()) {
        return cancelled();
    }
    if (std::ranges::any_of(delta, [](const Vec3& d) { return !d.isZero(0.0); })) {
        core::Mesh moved = curving.rebuilt(delta);
        if (stop.stop_requested()) {
            return cancelled();
        }
        mesh = std::move(moved);
    }
    return report;
}

CurvingReport curveToGeometry(const geom::Drawing& drawing, core::Mesh& mesh,
                              const LineMeshMap& map, const std::stop_token& stop, int threads)
{
    const PlacementTargets targets = placementTargets(drawing, mesh, map, stop, threads);
    if (targets.cancelled || stop.stop_requested()) {
        return CurvingReport{.cancelled = true};
    }
    return applyCurving(mesh, targets, stop, threads);
}

} // namespace fem::mesher::detail
