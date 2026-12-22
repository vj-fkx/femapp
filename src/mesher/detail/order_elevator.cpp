// Feature 028, T05 (design §5.5; REQ-028-14 to 16): the elevation of a
// linear mesh to quadratic elements.

#include "detail/order_elevator.hpp"

#include <fem/core/mesh_builder.hpp>

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <Eigen/Core>
#include <algorithm>
#include <atomic>
#include <cstddef>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace fem::mesher::detail {

namespace {

using core::ElementType;
using Edge = std::array<std::uint8_t, 2>;

// Gmsh's order of the mid-edge nodes (the node vertexCount + k is in the
// middle of edge k); test_order_elevator checks them against
// core::referenceNodeCoordinates.
constexpr std::array<Edge, 3> kTriEdges{{{0, 1}, {1, 2}, {2, 0}}};
constexpr std::array<Edge, 4> kQuadEdges{{{0, 1}, {1, 2}, {2, 3}, {3, 0}}};
constexpr std::array<Edge, 6> kTetEdges{{{0, 1}, {1, 2}, {2, 0}, {3, 0}, {3, 2}, {3, 1}}};
constexpr std::array<Edge, 12> kHexEdges{{{0, 1},
                                          {0, 3},
                                          {0, 4},
                                          {1, 2},
                                          {1, 5},
                                          {2, 3},
                                          {2, 6},
                                          {3, 7},
                                          {4, 5},
                                          {4, 7},
                                          {5, 6},
                                          {6, 7}}};
constexpr std::array<Edge, 9> kWedgeEdges{
    {{0, 1}, {0, 2}, {0, 3}, {1, 2}, {1, 4}, {2, 5}, {3, 4}, {3, 5}, {4, 5}}};
constexpr std::array<Edge, 8> kPyramidEdges{
    {{0, 1}, {0, 3}, {0, 4}, {1, 2}, {1, 4}, {2, 3}, {2, 4}, {3, 4}}};

constexpr std::size_t kGrain = 4096;

// One edge of one element, kept under its smaller node: the larger one and
// the slot (the element's first slot plus the local edge).
struct Entry
{
    core::NodeIndex hi = 0;
    std::uint32_t slot = 0;
};

struct BlockPlan
{
    const core::ElementBlock* block = nullptr;
    ElementType to = ElementType::Point1;
    std::span<const Edge> edges;
    std::size_t firstSlot = 0;
};

template <typename T>
T check(core::Expected<T> value)
{
    // The mesh was valid and the new nodes are fresh: a refusal is a bug.
    if (!value) {
        throw std::logic_error("order elevator: " + value.error().message);
    }
    if constexpr (!std::is_void_v<T>) {
        return std::move(*value);
    }
}

// The items of `a` that are in `b` too, in the order of `a`.
template <typename T>
std::vector<T> common(const std::vector<T>& a, const std::vector<T>& b)
{
    std::vector<T> out;
    for (const T& x : a) {
        if (std::ranges::find(b, x) != b.end()) {
            out.push_back(x);
        }
    }
    return out;
}

} // namespace

std::optional<core::ElementType> elevatedType(core::ElementType type) noexcept
{
    switch (type) {
    case ElementType::Tri3:
        return ElementType::Tri6;
    case ElementType::Quad4:
        return ElementType::Quad8;
    case ElementType::Tet4:
        return ElementType::Tet10;
    case ElementType::Hex8:
        return ElementType::Hex20;
    case ElementType::Wedge6:
        return ElementType::Wedge15;
    case ElementType::Pyramid5:
        return ElementType::Pyramid13;
    default:
        return std::nullopt;
    }
}

std::span<const std::array<std::uint8_t, 2>> elevationEdges(core::ElementType type) noexcept
{
    switch (type) {
    case ElementType::Tri3:
        return kTriEdges;
    case ElementType::Quad4:
        return kQuadEdges;
    case ElementType::Tet4:
        return kTetEdges;
    case ElementType::Hex8:
        return kHexEdges;
    case ElementType::Wedge6:
        return kWedgeEdges;
    case ElementType::Pyramid5:
        return kPyramidEdges;
    default:
        return {};
    }
}

// NOLINTNEXTLINE(readability-function-cognitive-complexity): one pass per step of §5.5.
ElevationReport elevateToQuadratic(core::Mesh& mesh, LineMeshMap& map, const std::stop_token& stop,
                                   int threads)
{
    const auto oldNodes = static_cast<std::size_t>(mesh.nodeCount());
    const auto elementCount = static_cast<std::size_t>(mesh.elementCount());

    // 1. The edges of every element to elevate, one slot each.
    std::vector<BlockPlan> plans;
    std::size_t slots = 0;
    for (const core::ElementBlock& block : mesh.blocks()) {
        const auto to = elevatedType(block.type);
        if (!to) {
            continue;
        }
        const auto edges = elevationEdges(block.type);
        plans.push_back({.block = &block, .to = *to, .edges = edges, .firstSlot = slots});
        slots += static_cast<std::size_t>(block.elementCount()) * edges.size();
    }
    if (plans.empty()) {
        return {};
    }
    if (slots > std::numeric_limits<std::uint32_t>::max()) {
        throw std::length_error("order elevator: too many element edges");
    }

    tbb::task_arena arena(threads > 0 ? threads : tbb::task_arena::automatic);
    // Calls f(smaller node, larger node, slot) for every edge of every
    // element to elevate, in parallel.
    const auto forEachEdge = [&](const auto& f) {
        for (const BlockPlan& plan : plans) {
            const core::ElementBlock& block = *plan.block;
            const auto vertices =
                static_cast<std::size_t>(core::elementTypeInfo(block.type).nodeCount);
            const std::size_t edgeCount = plan.edges.size();
            tbb::parallel_for(tbb::blocked_range<std::size_t>(
                                  0, static_cast<std::size_t>(block.elementCount()), kGrain),
                              [&](const tbb::blocked_range<std::size_t>& range) {
                                  for (std::size_t e = range.begin(); e != range.end(); ++e) {
                                      const core::NodeIndex* nodes =
                                          block.connectivity.data() + (e * vertices);
                                      const std::size_t first = plan.firstSlot + (e * edgeCount);
                                      for (std::size_t k = 0; k < edgeCount; ++k) {
                                          const core::NodeIndex a = nodes[plan.edges[k][0]];
                                          const core::NodeIndex b = nodes[plan.edges[k][1]];
                                          f(std::min(a, b), std::max(a, b),
                                            static_cast<std::uint32_t>(first + k));
                                      }
                                  }
                              });
        }
    };
    const auto relaxed = std::memory_order_relaxed;

    // 2. The unique edges, by their smaller node: a count, a prefix sum and a
    // scatter, O(E), then the few edges of each node sorted. The new nodes
    // are numbered in the order of (smaller, larger) node: the same for any
    // number of threads.
    // The entries of node n: [start[n], start[n + 1]).
    std::vector<std::uint32_t> start(oldNodes + 1, 0);
    std::vector<Entry> entries(slots);
    arena.execute([&] {
        forEachEdge([&](core::NodeIndex lo, core::NodeIndex /*hi*/, std::uint32_t /*slot*/) {
            std::atomic_ref(start[static_cast<std::size_t>(lo) + 1]).fetch_add(1, relaxed);
        });
    });
    if (stop.stop_requested()) {
        return {.midNodes = 0, .cancelled = true};
    }
    std::partial_sum(start.begin(), start.end(), start.begin());
    std::vector<std::uint32_t> cursor(start.begin(), start.end() - 1);
    arena.execute([&] {
        forEachEdge([&](core::NodeIndex lo, core::NodeIndex hi, std::uint32_t slot) {
            const std::uint32_t at =
                std::atomic_ref(cursor[static_cast<std::size_t>(lo)]).fetch_add(1, relaxed);
            entries[at] = {.hi = hi, .slot = slot};
        });
    });
    cursor = {};
    if (stop.stop_requested()) {
        return {.midNodes = 0, .cancelled = true};
    }
    // The count, then the first, of the unique edges of node n.
    std::vector<std::uint32_t> firstEdge(oldNodes + 1, 0);
    arena.execute([&] {
        tbb::parallel_for(tbb::blocked_range<std::size_t>(0, oldNodes, kGrain),
                          [&](const tbb::blocked_range<std::size_t>& range) {
                              for (std::size_t n = range.begin(); n != range.end(); ++n) {
                                  const auto from = entries.begin() + start[n];
                                  const auto to = entries.begin() + start[n + 1];
                                  std::sort(from, to, [](const Entry& x, const Entry& y) {
                                      return x.hi < y.hi || (x.hi == y.hi && x.slot < y.slot);
                                  });
                                  std::uint32_t unique = 0;
                                  for (auto it = from; it != to; ++it) {
                                      unique += (it == from || it->hi != (it - 1)->hi) ? 1U : 0U;
                                  }
                                  firstEdge[n + 1] = unique;
                              }
                          });
    });
    std::partial_sum(firstEdge.begin(), firstEdge.end(), firstEdge.begin());
    const std::size_t added = firstEdge[oldNodes];
    if (oldNodes + added > core::MeshBuilder::kMaxCount) {
        throw std::length_error("order elevator: too many nodes");
    }
    std::vector<core::NodeIndex> lows(added); // the ends of the unique edge u
    std::vector<core::NodeIndex> highs(added);
    std::vector<std::uint32_t> runs(added + 1); // its entries: [runs[u], runs[u + 1])
    std::vector<core::NodeIndex> slotNode(slots);
    runs[added] = static_cast<std::uint32_t>(slots);
    arena.execute([&] {
        tbb::parallel_for(tbb::blocked_range<std::size_t>(0, oldNodes, kGrain),
                          [&](const tbb::blocked_range<std::size_t>& range) {
                              for (std::size_t n = range.begin(); n != range.end(); ++n) {
                                  std::size_t u = firstEdge[n];
                                  for (std::uint32_t i = start[n]; i < start[n + 1]; ++i) {
                                      if (i == start[n] || entries[i].hi != entries[i - 1].hi) {
                                          lows[u] = static_cast<core::NodeIndex>(n);
                                          highs[u] = entries[i].hi;
                                          runs[u] = i;
                                          ++u;
                                      }
                                      slotNode[entries[i].slot] =
                                          static_cast<core::NodeIndex>(oldNodes + u - 1);
                                  }
                              }
                          });
    });
    if (stop.stop_requested()) {
        return {.midNodes = 0, .cancelled = true};
    }

    // 3. The new nodes, and their map in place (taken back if cancelled).
    std::vector<Eigen::Vector3d> positions(added);
    const bool mapNodes = map.nodes.size() == oldNodes;
    const bool mapBorders = map.borders.size() == oldNodes;
    const bool mapElements = map.elements.size() == elementCount;
    const auto cancel = [&]() -> ElevationReport {
        if (mapNodes) {
            map.nodes.resize(oldNodes);
        }
        if (mapBorders) {
            map.borders.resize(oldNodes);
        }
        return {.midNodes = 0, .cancelled = true};
    };
    if (mapNodes) {
        map.nodes.resize(oldNodes + added);
    }
    if (mapBorders) {
        map.borders.resize(oldNodes + added);
    }
    // The element of an entry's slot.
    const auto elementOf = [&](std::uint32_t slot) {
        const auto plan = std::ranges::find_if(plans, [slot](const BlockPlan& p) {
            return slot >= p.firstSlot &&
                   slot < p.firstSlot +
                              (static_cast<std::size_t>(p.block->elementCount()) * p.edges.size());
        });
        return plan->block->firstElement +
               static_cast<core::ElementIndex>((slot - plan->firstSlot) / plan->edges.size());
    };
    arena.execute([&] {
        tbb::parallel_for(
            tbb::blocked_range<std::size_t>(0, added, kGrain),
            [&](const tbb::blocked_range<std::size_t>& range) {
                for (std::size_t u = range.begin(); u != range.end(); ++u) {
                    const auto ia = static_cast<std::size_t>(lows[u]);
                    const auto ib = static_cast<std::size_t>(highs[u]);
                    positions[u] =
                        0.5 * (mesh.nodeCoordinates(lows[u]) + mesh.nodeCoordinates(highs[u]));
                    if (mapNodes) {
                        map.nodes[oldNodes + u].entities =
                            common(map.nodes[ia].entities, map.nodes[ib].entities);
                    }
                    if (!mapBorders || map.borders[ia].empty() || map.borders[ib].empty()) {
                        continue;
                    }
                    for (const BorderOrigin& border : common(map.borders[ia], map.borders[ib])) {
                        // The border of a region: the edge is a side of one
                        // of its 2D elements only (inside it, of two).
                        int sides = 0;
                        for (std::uint32_t i = runs[u]; i < runs[u + 1]; ++i) {
                            const core::ElementIndex e = elementOf(entries[i].slot);
                            if (core::elementTypeInfo(mesh.elementType(e)).dimension == 2 &&
                                mapElements &&
                                map.elements[static_cast<std::size_t>(e)].entity == border.region) {
                                ++sides;
                            }
                        }
                        if (sides == 1) {
                            map.borders[oldNodes + u].push_back(border);
                        }
                    }
                }
            });
    });
    if (stop.stop_requested()) {
        return cancel();
    }

    // 4. The mesh again: the old nodes, then the new ones; the elements of
    // each block in order, so that they keep their indices.
    core::MeshBuilder builder;
    builder.reserveNodes(oldNodes + added);
    std::vector<core::ExternalId> nodeIds(oldNodes + added);
    core::ExternalId lastId = 0;
    for (std::size_t n = 0; n < oldNodes; ++n) {
        const auto node = static_cast<core::NodeIndex>(n);
        nodeIds[n] = mesh.nodeId(node);
        lastId = std::max(lastId, nodeIds[n]);
        check(builder.addNode(nodeIds[n], mesh.nodeCoordinates(node)));
    }
    for (std::size_t u = 0; u < added; ++u) {
        nodeIds[oldNodes + u] = lastId + 1 + static_cast<core::ExternalId>(u);
        check(builder.addNode(nodeIds[oldNodes + u], positions[u]));
    }
    for (const core::ElementBlock& block : mesh.blocks()) {
        builder.reserveElements(elevatedType(block.type).value_or(block.type),
                                static_cast<std::size_t>(block.elementCount()));
    }
    std::vector<core::ElementHandle> handles(elementCount);
    std::vector<core::ExternalId> ids;
    for (const core::ElementBlock& block : mesh.blocks()) {
        const auto plan = std::ranges::find(plans, &block, &BlockPlan::block);
        const ElementType to = plan == plans.end() ? block.type : plan->to;
        for (int e = 0; e < block.elementCount(); ++e) {
            const core::ElementIndex index = block.firstElement + e;
            ids.clear();
            for (const core::NodeIndex n : mesh.elementNodes(index)) {
                ids.push_back(nodeIds[static_cast<std::size_t>(n)]);
            }
            if (plan != plans.end()) {
                const std::size_t first =
                    plan->firstSlot + (static_cast<std::size_t>(e) * plan->edges.size());
                for (std::size_t k = 0; k < plan->edges.size(); ++k) {
                    ids.push_back(nodeIds[static_cast<std::size_t>(slotNode[first + k])]);
                }
            }
            handles[static_cast<std::size_t>(index)] =
                check(builder.addElement(to, mesh.elementId(index), ids));
        }
    }
    for (const core::Group& g : mesh.groups()) {
        std::vector<core::ElementHandle> members;
        members.reserve(g.elements.size());
        for (const core::ElementIndex e : g.elements) {
            members.push_back(handles[static_cast<std::size_t>(e)]);
        }
        check(builder.addGroup(g.name, g.dimension, std::move(members)));
    }
    if (stop.stop_requested()) {
        return cancel();
    }
    core::Mesh elevated = check(builder.build());

    // 5. A linear type comes right before its quadratic one in ElementType,
    // and its elements are added first to the quadratic block: every element
    // keeps its index, and so do the faces of the map.
    for (const core::ElementBlock& block : elevated.blocks()) {
        for (int e = 0; e < block.elementCount(); ++e) {
            const auto index = static_cast<std::size_t>(block.firstElement + e);
            if (handles[index].type != block.type || handles[index].local != e) {
                throw std::logic_error("order elevator: an element changed its index");
            }
        }
    }
    mesh = std::move(elevated);
    return {.midNodes = static_cast<std::int32_t>(added), .cancelled = false};
}

} // namespace fem::mesher::detail
