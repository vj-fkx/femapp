// Feature 028, T05 (design §5.5; REQ-028-14 to 16): the elevation of a
// linear mesh to quadratic elements. Feature 029, T03 (design §5.5;
// REQ-029-10, 11): the Lagrange family, with face and centre nodes.

#include "detail/order_elevator.hpp"

#include <fem/core/mesh_builder.hpp>

#include <tbb/blocked_range.h>
#include <tbb/enumerable_thread_specific.h>
#include <tbb/parallel_for.h>
#include <tbb/parallel_sort.h>
#include <tbb/task_arena.h>
#include <tbb/task_group.h>

#include <Eigen/Core>
#include <algorithm>
#include <atomic>
#include <cstddef>
#include <exception>
#include <limits>
#include <memory>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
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

// REQ-029-11: Gmsh's order of the face-centre nodes of Hex27, Wedge18 and
// Pyramid14, each face a cycle of its corners; test_order_elevator checks
// them against core::referenceNodeCoordinates.
using Face = std::array<std::uint8_t, 4>;
constexpr std::array<Face, 6> kHexFaces{
    {{0, 3, 2, 1}, {0, 1, 5, 4}, {0, 4, 7, 3}, {1, 2, 6, 5}, {2, 3, 7, 6}, {4, 5, 6, 7}}};
constexpr std::array<Face, 3> kWedgeFaces{{{0, 1, 4, 3}, {0, 2, 5, 3}, {1, 2, 5, 4}}};
constexpr std::array<Face, 1> kPyramidFaces{{{0, 3, 2, 1}}};

constexpr std::size_t kGrain = 4096;

// A buffer of `size` trivial values, left uninitialized when allocated (as
// std::make_unique_for_overwrite would), so that the threads that fill it
// touch its pages first, not one thread zeroing them.
template <class T>
class UninitBuffer
{
    static_assert(std::is_trivially_default_constructible_v<T> &&
                  std::is_trivially_destructible_v<T>);

public:
    UninitBuffer() = default;
    explicit UninitBuffer(std::size_t size)
        : m_data(std::allocator<T>().allocate(size))
        , m_size(size)
    {}
    UninitBuffer(const UninitBuffer&) = delete;
    UninitBuffer& operator=(const UninitBuffer&) = delete;
    UninitBuffer(UninitBuffer&& other) noexcept
        : m_data(std::exchange(other.m_data, nullptr))
        , m_size(std::exchange(other.m_size, 0))
    {}
    UninitBuffer& operator=(UninitBuffer&& other) noexcept
    {
        if (this != &other) {
            reset();
            m_data = std::exchange(other.m_data, nullptr);
            m_size = std::exchange(other.m_size, 0);
        }
        return *this;
    }
    ~UninitBuffer() { reset(); }

    [[nodiscard]] T* get() const noexcept { return m_data; }
    T& operator[](std::size_t i) const noexcept { return m_data[i]; }
    void reset() noexcept
    {
        if (m_data != nullptr) {
            std::allocator<T>().deallocate(m_data, m_size);
            m_data = nullptr;
            m_size = 0;
        }
    }

private:
    T* m_data = nullptr;
    std::size_t m_size = 0;
};

// One edge of one element, kept under its smaller node: the larger one and
// the place of its mid node in the new connectivity (see BlockPlan).
// Left uninitialized when allocated (UninitBuffer), so that the threads that
// fill it touch its pages first, not one thread zeroing them.
struct Entry
{
    core::NodeIndex hi;  // NOLINT(cppcoreguidelines-pro-type-member-init)
    std::uint32_t place; // NOLINT(cppcoreguidelines-pro-type-member-init)
};

// REQ-029-11: one quadrilateral face of one element, by its corners in
// increasing order, and the place of its centre node in the new connectivity.
struct FaceEntry
{
    std::array<core::NodeIndex, 4> key{};
    std::uint32_t place = 0;

    friend bool operator<(const FaceEntry& x, const FaceEntry& y) noexcept
    {
        return x.key < y.key || (x.key == y.key && x.place < y.place);
    }
};

// An element block, linear or not, and what it becomes: its elements with
// the nodes in the new order and their ids, for MeshBuilder::addElements.
struct BlockPlan
{
    const core::ElementBlock* block = nullptr;
    ElementType to = ElementType::Point1;
    std::span<const Edge> edges; // empty for a block that is not elevated
    std::span<const Face> faces; // REQ-029-11: Lagrange only
    bool centre = false;         // REQ-029-11: a Quad9 or Hex27, its last node
    std::size_t firstFace = 0;   // the first of its FaceEntry
    std::size_t firstCentre = 0; // the first of its centre nodes
    // The new connectivity of the elevated blocks, one after the other: the
    // place of `nodes` in it.
    std::size_t firstPlace = 0;
    std::size_t vertices = 0; // the node count of the block's type
    std::size_t width = 0;    // the node count of `to`
    std::vector<core::NodeIndex> nodes;
    std::vector<core::ExternalId> ids;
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

// The items of `a` that are in `b` too, in the order of `a`, into the empty
// `out`, which allocates once (and not at all when there are none).
template <typename T>
void common(std::span<const T> a, std::span<const T> b, std::vector<T>& out)
{
    const auto inB = [&b](const T& x) { return std::ranges::find(b, x) != b.end(); };
    const auto count = static_cast<std::size_t>(std::ranges::count_if(a, inB));
    if (count == 0) {
        return;
    }
    out.reserve(count);
    for (const T& x : a) {
        if (inB(x)) {
            out.push_back(x);
        }
    }
}

// The lists of every node (NodeOrigin::entities or the borders) in one
// array: those of node n are items[offsets[n], offsets[n + 1]).
template <typename T>
struct FlatLists
{
    std::vector<std::size_t> offsets;
    std::vector<T> items;

    template <typename Lists>
    void fill(const std::vector<Lists>& lists, const auto& listOf)
    {
        offsets.resize(lists.size() + 1);
        offsets[0] = 0;
        for (std::size_t n = 0; n < lists.size(); ++n) {
            offsets[n + 1] = offsets[n] + listOf(lists[n]).size();
        }
        items.reserve(offsets.back());
        for (const Lists& list : lists) {
            const auto& from = listOf(list);
            items.insert(items.end(), from.begin(), from.end());
        }
    }

    [[nodiscard]] std::span<const T> operator[](std::size_t n) const
    {
        return std::span<const T>(items).subspan(offsets[n], offsets[n + 1] - offsets[n]);
    }
};

// A function run on a thread of its own, joined (and its exception thrown)
// by join(), or joined by the destructor.
class Helper
{
public:
    template <typename F>
    explicit Helper(F f)
        : m_thread([this, f = std::move(f)] {
            try {
                f();
            } catch (...) {
                m_error = std::current_exception();
            }
        })
    {}
    Helper(const Helper&) = delete;
    Helper& operator=(const Helper&) = delete;
    Helper(Helper&&) = delete;
    Helper& operator=(Helper&&) = delete;
    ~Helper() = default;

    void join()
    {
        if (m_thread.joinable()) {
            m_thread.join();
        }
        if (m_error) {
            std::rethrow_exception(std::exchange(m_error, nullptr));
        }
    }

private:
    std::exception_ptr m_error;
    std::jthread m_thread; // last: joined before m_error goes
};

} // namespace

std::optional<core::ElementType> elevatedType(core::ElementType type,
                                              geom::ElementFamily family) noexcept
{
    const bool lagrange = family == geom::ElementFamily::Lagrange;
    switch (type) {
    case ElementType::Tri3:
        return ElementType::Tri6;
    case ElementType::Quad4:
        return lagrange ? ElementType::Quad9 : ElementType::Quad8;
    case ElementType::Tet4:
        return ElementType::Tet10;
    case ElementType::Hex8:
        return lagrange ? ElementType::Hex27 : ElementType::Hex20;
    case ElementType::Wedge6:
        return lagrange ? ElementType::Wedge18 : ElementType::Wedge15;
    case ElementType::Pyramid5:
        return lagrange ? ElementType::Pyramid14 : ElementType::Pyramid13;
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

std::span<const std::array<std::uint8_t, 4>> elevationFaces(core::ElementType type) noexcept
{
    switch (type) {
    case ElementType::Hex8:
        return kHexFaces;
    case ElementType::Wedge6:
        return kWedgeFaces;
    case ElementType::Pyramid5:
        return kPyramidFaces;
    default:
        return {};
    }
}

namespace {

// REQ-029-11: the centre of the Quad8 with corners `c` (a cycle) and mid
// nodes at the middles of its sides: -1/4 of the corners plus 1/2 of the mid
// nodes, its interpolation at (0, 0).
Eigen::Vector3d quadCentre(const std::array<Eigen::Vector3d, 4>& c)
{
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    for (std::size_t k = 0; k < 4; ++k) {
        sum += (-0.25 * c.at(k)) + (0.5 * 0.5 * (c.at(k) + c.at((k + 1) % 4)));
    }
    return sum;
}

// REQ-029-11: the centre of the Hex20 with corners `c` and mid nodes at the
// middles of its edges: -1/4 of the corners plus 1/4 of the mid nodes, its
// interpolation at (0, 0, 0).
Eigen::Vector3d hexCentre(const std::array<Eigen::Vector3d, 8>& c)
{
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    for (const Eigen::Vector3d& corner : c) {
        sum -= 0.25 * corner;
    }
    for (const Edge& edge : kHexEdges) {
        sum += 0.25 * 0.5 * (c.at(edge[0]) + c.at(edge[1]));
    }
    return sum;
}

} // namespace

// NOLINTNEXTLINE(readability-function-cognitive-complexity): one pass per step of §5.5.
ElevationReport elevateToQuadratic(core::Mesh& mesh, LineMeshMap& map, geom::ElementFamily family,
                                   const std::stop_token& stop, int threads)
{
    const auto oldNodes = static_cast<std::size_t>(mesh.nodeCount());
    const auto elementCount = static_cast<std::size_t>(mesh.elementCount());

    // 1. Every block, and the edges of every element to elevate.
    std::vector<BlockPlan> plans;
    std::size_t slots = 0; // the edges
    std::size_t places = 0;
    bool any = false;
    const bool lagrange = family == geom::ElementFamily::Lagrange;
    std::size_t faceSlots = 0; // REQ-029-11: the FaceEntry
    std::size_t centres = 0;   // REQ-029-11: the Quad9 and Hex27
    for (const core::ElementBlock& block : mesh.blocks()) {
        const auto to = elevatedType(block.type, family);
        const auto edges = elevationEdges(block.type);
        const auto faces = lagrange ? elevationFaces(block.type) : std::span<const Face>{};
        const bool centre = to == ElementType::Quad9 || to == ElementType::Hex27;
        plans.push_back(
            {.block = &block,
             .to = to.value_or(block.type),
             .edges = edges,
             .faces = faces,
             .centre = centre,
             .firstFace = faceSlots,
             .firstCentre = centres,
             .firstPlace = places,
             .vertices = static_cast<std::size_t>(core::elementTypeInfo(block.type).nodeCount),
             .width =
                 static_cast<std::size_t>(core::elementTypeInfo(to.value_or(block.type)).nodeCount),
             .nodes = {},
             .ids = {}});
        slots += static_cast<std::size_t>(block.elementCount()) * edges.size();
        faceSlots += static_cast<std::size_t>(block.elementCount()) * faces.size();
        centres += centre ? static_cast<std::size_t>(block.elementCount()) : 0;
        if (to) {
            places += static_cast<std::size_t>(block.elementCount()) *
                      static_cast<std::size_t>(core::elementTypeInfo(*to).nodeCount);
        }
        any = any || to.has_value();
    }
    if (!any) {
        return {};
    }
    // A linear type is elevated into the first elements of its quadratic
    // block, which keeps every index only when no block comes in between.
    for (const BlockPlan& plan : plans) {
        if (plan.to != plan.block->type &&
            std::ranges::any_of(mesh.blocks(), [&plan](const core::ElementBlock& b) {
                return b.type > plan.block->type && b.type < plan.to;
            })) {
            throw std::invalid_argument("order elevator: the mesh has " +
                                        std::string(core::elementTypeInfo(plan.block->type).name) +
                                        " elements beside elements of a type between it and " +
                                        std::string(core::elementTypeInfo(plan.to).name));
        }
    }
    if (places > std::numeric_limits<std::uint32_t>::max()) {
        throw std::length_error("order elevator: too many element edges");
    }
    // The elevated plan of a place.
    const auto planOf = [&plans](std::uint32_t place) -> BlockPlan& {
        return *(std::ranges::upper_bound(plans, std::size_t{place}, {}, &BlockPlan::firstPlace) -
                 1);
    };

    tbb::task_arena arena(threads > 0 ? threads : tbb::task_arena::automatic);
    // Calls f(smaller node, larger node, place) for every edge of every
    // element to elevate, in parallel.
    const auto forEachEdge = [&](const auto& f) {
        for (const BlockPlan& plan : plans) {
            const core::ElementBlock& block = *plan.block;
            const std::size_t edgeCount = plan.edges.size();
            if (edgeCount == 0) {
                continue;
            }
            tbb::parallel_for(tbb::blocked_range<std::size_t>(
                                  0, static_cast<std::size_t>(block.elementCount()), kGrain),
                              [&](const tbb::blocked_range<std::size_t>& range) {
                                  for (std::size_t e = range.begin(); e != range.end(); ++e) {
                                      const core::NodeIndex* nodes =
                                          block.connectivity.data() + (e * plan.vertices);
                                      const std::size_t first =
                                          plan.firstPlace + (e * plan.width) + plan.vertices;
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

    // What the tasks below use: declared before them, so that it outlives
    // them.
    core::ExternalId lastId = 0; // the largest node id
    core::MeshBuilder builder;
    // The map of the old nodes as it was: the map grows (in place) while
    // step 3 reads it.
    const bool mapNodes = map.nodes.size() == oldNodes;
    const bool mapBorders = map.borders.size() == oldNodes;
    const bool mapElements = map.elements.size() == elementCount;
    FlatLists<geom::EntityId> oldEntities;
    FlatLists<BorderOrigin> oldBorders;
    // The middle of the unique edge u.
    UninitBuffer<double> xs;
    UninitBuffer<double> ys;
    UninitBuffer<double> zs;
    std::vector<core::ElementHandle> firsts; // of each block, in the new mesh
    std::optional<core::Mesh> elevated;
    // The work that needs one thread (allocations, copies, the builder) runs
    // in tasks of `building` beside the parallel passes. It is always waited
    // for, also when an exception leaves.
    tbb::task_group building;
    class Waiter
    {
    public:
        Waiter(tbb::task_arena& arena, tbb::task_group& group)
            : m_arena(&arena)
            , m_group(&group)
        {}
        Waiter(const Waiter&) = delete;
        Waiter& operator=(const Waiter&) = delete;
        Waiter(Waiter&&) = delete;
        Waiter& operator=(Waiter&&) = delete;
        ~Waiter()
        {
            // Only after an exception is there anything left to wait for;
            // that exception is the one reported.
            try {
                m_arena->execute([this] { m_group->wait(); });
            } catch (...) { // NOLINT(bugprone-empty-catch)
            }
        }

    private:
        tbb::task_arena* m_arena;
        tbb::task_group* m_group;
    } const waiter(arena, building);
    const auto waitAll = [&] { arena.execute([&] { building.wait(); }); };

    // Beside step 2: the connectivity of every block in its new order, the
    // nodes it had first (the mid nodes are written by step 2), and the ids.
    // The largest node id, for the ids of the new nodes.
    arena.execute([&] {
        for (BlockPlan& plan : plans) {
            building.run([&mesh, &plan] {
                const core::ElementBlock& block = *plan.block;
                const auto count = static_cast<std::size_t>(block.elementCount());
                plan.ids.resize(count);
                for (std::size_t e = 0; e < count; ++e) {
                    plan.ids[e] = mesh.elementId(block.firstElement + static_cast<int>(e));
                }
                if (plan.width == plan.vertices) {
                    plan.nodes = block.connectivity;
                    return;
                }
                plan.nodes.resize(count * plan.width);
                for (std::size_t e = 0; e < count; ++e) {
                    std::copy_n(block.connectivity.data() + (e * plan.vertices), plan.vertices,
                                plan.nodes.data() + (e * plan.width));
                }
            });
        }
        building.run([&] {
            for (std::size_t n = 0; n < oldNodes; ++n) {
                lastId = std::max(lastId, mesh.nodeId(static_cast<core::NodeIndex>(n)));
            }
        });
        if (mapNodes) {
            building.run([&] {
                oldEntities.fill(map.nodes,
                                 [](const NodeOrigin& o) -> const auto& { return o.entities; });
            });
        }
        if (mapBorders) {
            building.run([&] {
                oldBorders.fill(map.borders, [](const std::vector<BorderOrigin>& b) -> const auto& {
                    return b;
                });
            });
        }
    });

    // 2. The unique edges, by their smaller node: a count, a prefix sum and a
    // scatter, O(E), then the few edges of each node sorted. The new nodes
    // are numbered in the order of (smaller, larger) node: the same for any
    // number of threads.
    // The entries of node n: [start[n], start[n + 1]).
    std::vector<std::uint32_t> start(oldNodes + 1, 0);
    arena.execute([&] {
        forEachEdge([&](core::NodeIndex lo, core::NodeIndex /*hi*/, std::uint32_t /*place*/) {
            std::atomic_ref(start[static_cast<std::size_t>(lo) + 1]).fetch_add(1, relaxed);
        });
    });
    if (stop.stop_requested()) {
        waitAll();
        return {.midNodes = 0, .centreNodes = 0, .cancelled = true};
    }
    std::partial_sum(start.begin(), start.end(), start.begin());
    const UninitBuffer<Entry> entries(slots);
    {
        std::vector<std::uint32_t> cursor(start.begin(), start.end() - 1);
        arena.execute([&] {
            forEachEdge([&](core::NodeIndex lo, core::NodeIndex hi, std::uint32_t place) {
                const std::uint32_t at =
                    std::atomic_ref(cursor[static_cast<std::size_t>(lo)]).fetch_add(1, relaxed);
                entries[at] = {.hi = hi, .place = place};
            });
        });
    }
    if (stop.stop_requested()) {
        waitAll();
        return {.midNodes = 0, .centreNodes = 0, .cancelled = true};
    }
    // The count, then the first, of the unique edges of node n.
    std::vector<std::uint32_t> firstEdge(oldNodes + 1, 0);
    arena.execute([&] {
        tbb::parallel_for(tbb::blocked_range<std::size_t>(0, oldNodes, kGrain),
                          [&](const tbb::blocked_range<std::size_t>& range) {
                              for (std::size_t n = range.begin(); n != range.end(); ++n) {
                                  Entry* const from = entries.get() + start[n];
                                  Entry* const to = entries.get() + start[n + 1];
                                  std::sort(from, to, [](const Entry& x, const Entry& y) {
                                      return x.hi < y.hi || (x.hi == y.hi && x.place < y.place);
                                  });
                                  std::uint32_t unique = 0;
                                  for (const Entry* it = from; it != to; ++it) {
                                      unique += (it == from || it->hi != (it - 1)->hi) ? 1U : 0U;
                                  }
                                  firstEdge[n + 1] = unique;
                              }
                          });
    });
    std::partial_sum(firstEdge.begin(), firstEdge.end(), firstEdge.begin());
    const std::size_t added = firstEdge[oldNodes];

    // 2b. REQ-029-11 (Lagrange): the unique quadrilateral faces, by their
    // sorted corners, in a parallel sort of (corners, place): numbered in the
    // order of their corners, the same for any number of threads.
    std::vector<FaceEntry> faceEntries(faceSlots);
    std::vector<std::uint32_t> firstOfFace; // into faceEntries, one more than the faces
    if (faceSlots > 0) {
        arena.execute([&] {
            for (const BlockPlan& plan : plans) {
                const std::size_t faceCount = plan.faces.size();
                if (faceCount == 0) {
                    continue;
                }
                tbb::parallel_for(
                    tbb::blocked_range<std::size_t>(
                        0, static_cast<std::size_t>(plan.block->elementCount()), kGrain),
                    [&](const tbb::blocked_range<std::size_t>& range) {
                        for (std::size_t e = range.begin(); e != range.end(); ++e) {
                            const core::NodeIndex* nodes =
                                plan.block->connectivity.data() + (e * plan.vertices);
                            const std::size_t first = plan.firstPlace + (e * plan.width) +
                                                      plan.vertices + plan.edges.size();
                            for (std::size_t k = 0; k < faceCount; ++k) {
                                FaceEntry& entry =
                                    faceEntries[plan.firstFace + (e * faceCount) + k];
                                for (std::size_t c = 0; c < 4; ++c) {
                                    entry.key.at(c) = nodes[plan.faces[k].at(c)];
                                }
                                std::ranges::sort(entry.key);
                                entry.place = static_cast<std::uint32_t>(first + k);
                            }
                        }
                    });
            }
            tbb::parallel_sort(faceEntries.begin(), faceEntries.end());
        });
        firstOfFace.reserve(faceSlots + 1);
        for (std::size_t i = 0; i < faceSlots; ++i) {
            if (i == 0 || faceEntries[i].key != faceEntries[i - 1].key) {
                firstOfFace.push_back(static_cast<std::uint32_t>(i));
            }
        }
        firstOfFace.push_back(static_cast<std::uint32_t>(faceSlots));
    }
    const std::size_t faceNodes = firstOfFace.empty() ? 0 : firstOfFace.size() - 1;
    const std::size_t centreNodes = faceNodes + centres;
    const std::size_t total = added + centreNodes; // the new nodes
    if (oldNodes + total > core::MeshBuilder::kMaxCount) {
        waitAll();
        throw std::length_error("order elevator: too many nodes");
    }
    if (stop.stop_requested()) {
        waitAll();
        return {.midNodes = 0, .centreNodes = 0, .cancelled = true};
    }

    // Beside the rest of step 2, on threads of their own (a TBB wait would
    // run any task of the arena): the map grows (taken back if cancelled),
    // once its old lists were copied; the old nodes into the builder.
    arena.execute([&] { building.wait(); });
    Helper growNodes([&] {
        if (mapNodes) {
            map.nodes.resize(oldNodes + total);
        }
    });
    Helper growBorders([&] {
        if (mapBorders) {
            map.borders.resize(oldNodes + total);
        }
    });
    Helper oldNodesIn([&] {
        builder.reserveNodes(oldNodes + total);
        check(builder.addNodesOf(mesh));
    });
    const auto cancel = [&]() -> ElevationReport {
        waitAll();
        growNodes.join();
        growBorders.join();
        oldNodesIn.join();
        if (mapNodes) {
            map.nodes.resize(oldNodes);
        }
        if (mapBorders) {
            map.borders.resize(oldNodes);
        }
        return {.midNodes = 0, .centreNodes = 0, .cancelled = true};
    };

    // 3. Each unique edge, from its entries: its mid node into the
    // connectivity, its middle, and its map (aside, until the map has grown):
    // the NodeOrigin entities common to both ends; the BorderOrigin common to
    // both ends whose region has exactly one 2D element with the edge (an
    // edge inside a region never becomes a border).
    // The ends of the unique edge u, for its NodeOrigin once the map has grown.
    const UninitBuffer<core::NodeIndex> lows(added);
    const UninitBuffer<core::NodeIndex> highs(added);
    // (new node, border) by thread, each new node on one thread, in order.
    tbb::enumerable_thread_specific<std::vector<std::pair<std::size_t, BorderOrigin>>> borders;
    xs = UninitBuffer<double>(total);
    ys = UninitBuffer<double>(total);
    zs = UninitBuffer<double>(total);
    // The element of a place.
    const auto elementOf = [&](std::uint32_t place) {
        const BlockPlan& plan = planOf(place);
        return plan.block->firstElement +
               static_cast<core::ElementIndex>((place - plan.firstPlace) / plan.width);
    };
    arena.execute([&] {
        tbb::parallel_for(
            tbb::blocked_range<std::size_t>(0, oldNodes, kGrain),
            [&](const tbb::blocked_range<std::size_t>& range) {
                std::vector<BorderOrigin> both;
                for (std::size_t n = range.begin(); n != range.end(); ++n) {
                    std::size_t u = firstEdge[n];
                    for (std::uint32_t i = start[n]; i < start[n + 1]; ++u) {
                        const core::NodeIndex hi = entries[i].hi;
                        std::uint32_t end = i + 1;
                        while (end < start[n + 1] && entries[end].hi == hi) {
                            ++end;
                        }
                        const auto mid = static_cast<core::NodeIndex>(oldNodes + u);
                        for (std::uint32_t j = i; j < end; ++j) {
                            const std::uint32_t place = entries[j].place;
                            BlockPlan& plan = planOf(place);
                            plan.nodes[place - plan.firstPlace] = mid;
                        }
                        const Eigen::Vector3d middle =
                            0.5 * (mesh.nodeCoordinates(static_cast<core::NodeIndex>(n)) +
                                   mesh.nodeCoordinates(hi));
                        xs[u] = middle.x();
                        ys[u] = middle.y();
                        zs[u] = middle.z();
                        const auto ib = static_cast<std::size_t>(hi);
                        lows[u] = static_cast<core::NodeIndex>(n);
                        highs[u] = hi;
                        if (mapBorders && !oldBorders[n].empty() && !oldBorders[ib].empty()) {
                            both.clear();
                            common(oldBorders[n], oldBorders[ib], both);
                            for (const BorderOrigin& border : both) {
                                int sides = 0;
                                for (std::uint32_t j = i; j < end; ++j) {
                                    const core::ElementIndex e = elementOf(entries[j].place);
                                    if (core::elementTypeInfo(mesh.elementType(e)).dimension == 2 &&
                                        mapElements &&
                                        map.elements[static_cast<std::size_t>(e)].entity ==
                                            border.region) {
                                        ++sides;
                                    }
                                }
                                if (sides == 1) {
                                    borders.local().emplace_back(u, border);
                                }
                            }
                        }
                        i = end;
                    }
                }
            });
    });
    if (stop.stop_requested()) {
        return cancel();
    }

    // 3b. REQ-029-11 (Lagrange): the node of each unique face into the
    // connectivity of the elements that have it, at the Serendipity centre of
    // the face; then the centre node of each Quad9 and Hex27.
    const auto setPoint = [&](std::size_t u, const Eigen::Vector3d& p) {
        xs[u] = p.x();
        ys[u] = p.y();
        zs[u] = p.z();
    };
    if (faceNodes > 0) {
        arena.execute([&] {
            tbb::parallel_for(
                tbb::blocked_range<std::size_t>(0, faceNodes, kGrain),
                [&](const tbb::blocked_range<std::size_t>& range) {
                    for (std::size_t f = range.begin(); f != range.end(); ++f) {
                        const auto node = static_cast<core::NodeIndex>(oldNodes + added + f);
                        for (std::uint32_t i = firstOfFace[f]; i < firstOfFace[f + 1]; ++i) {
                            const std::uint32_t place = faceEntries[i].place;
                            BlockPlan& plan = planOf(place);
                            plan.nodes[place - plan.firstPlace] = node;
                        }
                        // The corners in their cycle, from the first element.
                        const std::uint32_t place = faceEntries[firstOfFace[f]].place;
                        const BlockPlan& plan = planOf(place);
                        const std::size_t local = place - plan.firstPlace;
                        const std::size_t e = local / plan.width;
                        const std::size_t k =
                            (local % plan.width) - plan.vertices - plan.edges.size();
                        const core::NodeIndex* nodes =
                            plan.block->connectivity.data() + (e * plan.vertices);
                        std::array<Eigen::Vector3d, 4> corners;
                        for (std::size_t c = 0; c < 4; ++c) {
                            corners.at(c) = mesh.nodeCoordinates(nodes[plan.faces[k].at(c)]);
                        }
                        setPoint(added + f, quadCentre(corners));
                    }
                });
        });
    }
    if (centres > 0) {
        arena.execute([&] {
            for (BlockPlan& plan : plans) {
                if (!plan.centre) {
                    continue;
                }
                tbb::parallel_for(
                    tbb::blocked_range<std::size_t>(
                        0, static_cast<std::size_t>(plan.block->elementCount()), kGrain),
                    [&](const tbb::blocked_range<std::size_t>& range) {
                        for (std::size_t e = range.begin(); e != range.end(); ++e) {
                            const std::size_t u = added + faceNodes + plan.firstCentre + e;
                            plan.nodes[(e * plan.width) + plan.width - 1] =
                                static_cast<core::NodeIndex>(oldNodes + u);
                            const core::NodeIndex* nodes =
                                plan.block->connectivity.data() + (e * plan.vertices);
                            if (plan.vertices == 4) {
                                std::array<Eigen::Vector3d, 4> corners;
                                for (std::size_t c = 0; c < 4; ++c) {
                                    corners.at(c) = mesh.nodeCoordinates(nodes[c]);
                                }
                                setPoint(u, quadCentre(corners));
                            } else {
                                std::array<Eigen::Vector3d, 8> corners;
                                for (std::size_t c = 0; c < 8; ++c) {
                                    corners.at(c) = mesh.nodeCoordinates(nodes[c]);
                                }
                                setPoint(u, hexCentre(corners));
                            }
                        }
                    });
            }
        });
    }
    if (stop.stop_requested()) {
        return cancel();
    }

    // 4. The mesh again, in bulk, beside the map: the old nodes, then the new
    // ones (ids after the largest one); the elements of each block in order,
    // so that they keep their indices; the groups.
    oldNodesIn.join();
    arena.execute([&] {
        building.run([&] {
            check(builder.addNodes(lastId + 1, std::span<const double>(xs.get(), total),
                                   std::span<const double>(ys.get(), total),
                                   std::span<const double>(zs.get(), total)));
            xs.reset();
            ys.reset();
            zs.reset();
            for (BlockPlan& plan : plans) {
                firsts.push_back(
                    check(builder.addElements(plan.to, plan.ids, std::move(plan.nodes))));
                plan.ids = {};
            }
            for (const core::Group& g : mesh.groups()) {
                std::vector<core::ElementHandle> members(g.elements.size());
                std::size_t b = 0;
                for (std::size_t i = 0; i < members.size(); ++i) {
                    const core::ElementIndex e = g.elements[i];
                    while (b + 1 < plans.size() && plans[b + 1].block->firstElement <= e) {
                        ++b;
                    }
                    members[i] = {.type = firsts[b].type,
                                  .local = firsts[b].local + (e - plans[b].block->firstElement)};
                }
                check(builder.addGroup(g.name, g.dimension, std::move(members)));
            }
            elevated = check(builder.build());
        });
    });
    growNodes.join();
    growBorders.join();

    // The map: the new items in (their entities allocated here, after the
    // growth, so that the two do not compete).
    if (mapNodes) {
        arena.execute([&] {
            tbb::parallel_for(tbb::blocked_range<std::size_t>(0, added, kGrain),
                              [&](const tbb::blocked_range<std::size_t>& range) {
                                  for (std::size_t u = range.begin(); u != range.end(); ++u) {
                                      common(oldEntities[static_cast<std::size_t>(lows[u])],
                                             oldEntities[static_cast<std::size_t>(highs[u])],
                                             map.nodes[oldNodes + u].entities);
                                  }
                              });
            // REQ-029-11: a face node, the entities common to its corners; a
            // centre node, its element's entity.
            tbb::parallel_for(tbb::blocked_range<std::size_t>(0, faceNodes, kGrain),
                              [&](const tbb::blocked_range<std::size_t>& range) {
                                  std::vector<geom::EntityId> two;
                                  std::vector<geom::EntityId> three;
                                  for (std::size_t f = range.begin(); f != range.end(); ++f) {
                                      const auto& key = faceEntries[firstOfFace[f]].key;
                                      two.clear();
                                      three.clear();
                                      common(oldEntities[static_cast<std::size_t>(key[0])],
                                             oldEntities[static_cast<std::size_t>(key[1])], two);
                                      common(std::span<const geom::EntityId>(two),
                                             oldEntities[static_cast<std::size_t>(key[2])], three);
                                      common(std::span<const geom::EntityId>(three),
                                             oldEntities[static_cast<std::size_t>(key[3])],
                                             map.nodes[oldNodes + added + f].entities);
                                  }
                              });
            if (mapElements) {
                for (const BlockPlan& plan : plans) {
                    if (!plan.centre) {
                        continue;
                    }
                    tbb::parallel_for(
                        tbb::blocked_range<std::size_t>(
                            0, static_cast<std::size_t>(plan.block->elementCount()), kGrain),
                        [&](const tbb::blocked_range<std::size_t>& range) {
                            for (std::size_t e = range.begin(); e != range.end(); ++e) {
                                const auto element = static_cast<std::size_t>(
                                    plan.block->firstElement + static_cast<core::ElementIndex>(e));
                                map.nodes[oldNodes + added + faceNodes + plan.firstCentre + e]
                                    .entities.push_back(map.elements[element].entity);
                            }
                        });
                }
            }
        });
    }
    for (const auto& local : borders) {
        for (const auto& [u, border] : local) {
            map.borders[oldNodes + u].push_back(border);
        }
    }
    waitAll();
    if (stop.stop_requested()) {
        return cancel();
    }

    // 5. A linear type comes right before its quadratic one in ElementType,
    // and its elements are added first to the quadratic block: every element
    // keeps its index, and so do the faces of the map.
    // Built by the task of step 4, which has been waited for.
    if (!elevated.has_value()) {
        throw std::logic_error("order elevator: the mesh was not built");
    }
    core::Mesh& built = *elevated;
    for (std::size_t b = 0; b < firsts.size(); ++b) {
        const auto block =
            std::ranges::find(built.blocks(), firsts[b].type, &core::ElementBlock::type);
        if (block == built.blocks().end() ||
            block->firstElement + firsts[b].local != plans[b].block->firstElement) {
            throw std::logic_error("order elevator: an element changed its index");
        }
    }
    // REQ-035-06: the mid node of each piece of the surface edges, in order.
    for (SurfaceEdgeOrigin& origin : map.surfaceEdges) {
        std::vector<core::NodeIndex> along;
        along.reserve(2 * origin.nodes.size());
        for (const core::NodeIndex node : origin.nodes) {
            if (!along.empty()) {
                const core::NodeIndex lo = std::min(along.back(), node);
                const core::NodeIndex hi = std::max(along.back(), node);
                const core::NodeIndex* const from =
                    highs.get() + firstEdge[static_cast<std::size_t>(lo)];
                const core::NodeIndex* const to =
                    highs.get() + firstEdge[static_cast<std::size_t>(lo) + 1];
                if (const auto* const at = std::lower_bound(from, to, hi); at != to && *at == hi) {
                    along.push_back(static_cast<core::NodeIndex>(
                        oldNodes + static_cast<std::size_t>(at - highs.get())));
                }
            }
            along.push_back(node);
        }
        origin.nodes = std::move(along);
    }
    mesh = std::move(built);
    return {.midNodes = static_cast<std::int32_t>(added),
            .centreNodes = static_cast<std::int32_t>(centreNodes),
            .cancelled = false};
}

} // namespace fem::mesher::detail
