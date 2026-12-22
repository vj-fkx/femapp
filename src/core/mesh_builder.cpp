#include <fem/core/mesh_builder.hpp>

#include <tbb/blocked_range.h>
#include <tbb/enumerable_thread_specific.h>
#include <tbb/parallel_for.h>
#include <tbb/parallel_invoke.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <utility>

namespace fem::core {

namespace {

// Relative tolerance for "the mesh lies in the XY plane".
constexpr double kPlanarTolerance = 1e-12;

std::size_t indexOf(ElementType type)
{
    return static_cast<std::size_t>(type);
}

std::string describe(ExternalId id, ElementType type)
{
    return "Element " + std::to_string(id) + " (" + std::string(elementTypeInfo(type).name) + ")";
}

bool liesInXYPlane(const Mesh& mesh)
{
    const BoundingBox box = mesh.boundingBox();
    if (box.isEmpty()) {
        return true;
    }
    const double size = (box.max - box.min).norm();
    const double limit = kPlanarTolerance * std::max(size, 1.0);
    return std::abs(box.min.z()) <= limit && std::abs(box.max.z()) <= limit;
}

} // namespace

void MeshBuilder::reserveNodes(std::size_t count)
{
    m_x.reserve(count);
    m_y.reserve(count);
    m_z.reserve(count);
}

void MeshBuilder::reserveElements(ElementType type, std::size_t count)
{
    const auto nodes = static_cast<std::size_t>(elementTypeInfo(type).nodeCount);
    m_blocks[indexOf(type)].connectivity.reserve(count * nodes);
}

Expected<NodeIndex> MeshBuilder::addNode(ExternalId id, const Eigen::Vector3d& position)
{
    if (m_nodesFinished) {
        return makeError("Node " + std::to_string(id) +
                         " was added after the first element; nodes must come first.");
    }
    if (m_x.size() >= kMaxCount) {
        return makeError("The mesh has more than " + std::to_string(kMaxCount) + " nodes.");
    }
    const auto index = static_cast<NodeIndex>(m_x.size());
    m_x.push_back(position.x());
    m_y.push_back(position.y());
    m_z.push_back(position.z());
    m_nodeIds.append(id);
    return index;
}

Expected<void> MeshBuilder::finishNodes()
{
    if (m_nodesFinished) {
        return {};
    }
    m_nodesFinished = true;
    if (const auto repeated = m_nodeIds.seal()) {
        return makeError("Node id " + std::to_string(*repeated) + " is used more than once.");
    }
    return {};
}

Expected<ElementHandle> MeshBuilder::addElement(ElementType type, ExternalId id,
                                                std::span<const ExternalId> nodeIds)
{
    if (const Expected<void> finished = finishNodes(); !finished) {
        return tl::unexpected(finished.error());
    }

    const ElementTypeInfo& info = elementTypeInfo(type);
    if (nodeIds.size() != static_cast<std::size_t>(info.nodeCount)) {
        return makeError(describe(id, type) + " has " + std::to_string(nodeIds.size()) +
                         " nodes; " + std::string(info.name) + " needs " +
                         std::to_string(info.nodeCount) + ".");
    }
    if (m_elementCount >= kMaxCount) {
        return makeError("The mesh has more than " + std::to_string(kMaxCount) + " elements.");
    }

    m_scratch.clear();
    for (const ExternalId nodeId : nodeIds) {
        const std::optional<NodeIndex> node = m_nodeIds.find(nodeId);
        if (!node) {
            return makeError(describe(id, type) + " references node " + std::to_string(nodeId) +
                             ", which does not exist.");
        }
        m_scratch.push_back(*node);
    }

    PendingBlock& block = m_blocks[indexOf(type)];
    block.connectivity.insert(block.connectivity.end(), m_scratch.begin(), m_scratch.end());

    // Repeated nodes: compare after sorting a copy.
    std::ranges::sort(m_scratch);
    const auto repeated = std::ranges::adjacent_find(m_scratch);
    if (repeated != m_scratch.end()) {
        block.connectivity.resize(block.connectivity.size() - nodeIds.size());
        return makeError(describe(id, type) + " uses node " +
                         std::to_string(m_nodeIds.idAt(*repeated)) + " more than once.");
    }

    const auto local = static_cast<std::int32_t>(block.ids.size());
    block.ids.append(id);
    ++m_elementCount;
    return ElementHandle{.type = type, .local = local};
}

Expected<NodeIndex> MeshBuilder::addNodesOf(const Mesh& mesh)
{
    if (m_nodesFinished) {
        return makeError("Nodes were added after the first element; nodes must come first.");
    }
    if (m_x.size() + mesh.m_x.size() > kMaxCount) {
        return makeError("The mesh has more than " + std::to_string(kMaxCount) + " nodes.");
    }
    const auto first = static_cast<NodeIndex>(m_x.size());
    m_x.insert(m_x.end(), mesh.m_x.begin(), mesh.m_x.end());
    m_y.insert(m_y.end(), mesh.m_y.begin(), mesh.m_y.end());
    m_z.insert(m_z.end(), mesh.m_z.begin(), mesh.m_z.end());
    m_nodeIds.appendAll(mesh.m_nodeIds);
    return first;
}

Expected<NodeIndex> MeshBuilder::addNodes(ExternalId firstId, std::span<const double> x,
                                          std::span<const double> y, std::span<const double> z)
{
    if (m_nodesFinished) {
        return makeError("Node " + std::to_string(firstId) +
                         " was added after the first element; nodes must come first.");
    }
    if (y.size() != x.size() || z.size() != x.size()) {
        return makeError("The coordinates of the nodes added at once differ in count.");
    }
    if (m_x.size() + x.size() > kMaxCount) {
        return makeError("The mesh has more than " + std::to_string(kMaxCount) + " nodes.");
    }
    const auto first = static_cast<NodeIndex>(m_x.size());
    tbb::parallel_invoke([&] { m_x.insert(m_x.end(), x.begin(), x.end()); },
                         [&] { m_y.insert(m_y.end(), y.begin(), y.end()); },
                         [&] { m_z.insert(m_z.end(), z.begin(), z.end()); });
    m_nodeIds.appendRun(firstId, x.size());
    return first;
}

Expected<ElementHandle> MeshBuilder::addElements(ElementType type, std::span<const ExternalId> ids,
                                                 std::vector<NodeIndex> nodes)
{
    if (const Expected<void> finished = finishNodes(); !finished) {
        return tl::unexpected(finished.error());
    }
    const ElementTypeInfo& info = elementTypeInfo(type);
    const auto n = static_cast<std::size_t>(info.nodeCount);
    if (nodes.size() != ids.size() * n) {
        return makeError(std::to_string(ids.size()) + " elements " + std::string(info.name) +
                         " need " + std::to_string(ids.size() * n) + " nodes, not " +
                         std::to_string(nodes.size()) + ".");
    }
    if (m_elementCount + ids.size() > kMaxCount) {
        return makeError("The mesh has more than " + std::to_string(kMaxCount) + " elements.");
    }

    // The first element with a missing or a repeated node, the same with any
    // number of threads.
    const auto nodeCount = static_cast<NodeIndex>(m_x.size());
    constexpr std::size_t kNone = std::numeric_limits<std::size_t>::max();
    std::atomic<std::size_t> firstBad = kNone;
    constexpr std::size_t kGrain = 4096;
    // A bit per node and thread: a node met twice in an element is a repeat,
    // in O(n) per element.
    const std::size_t words = (static_cast<std::size_t>(nodeCount) + 63) / 64;
    tbb::enumerable_thread_specific<std::vector<std::uint64_t>> seenBits;
    tbb::parallel_for(tbb::blocked_range<std::size_t>(0, ids.size(), kGrain),
                      [&](const tbb::blocked_range<std::size_t>& range) {
                          std::vector<std::uint64_t>& seen = seenBits.local();
                          if (seen.empty()) {
                              seen.assign(words, 0);
                          }
                          for (std::size_t e = range.begin(); e != range.end(); ++e) {
                              if (e >= firstBad.load(std::memory_order_relaxed)) {
                                  return;
                              }
                              const NodeIndex* element = nodes.data() + (e * n);
                              bool bad = false;
                              for (std::size_t i = 0; i < n; ++i) {
                                  bad = bad || element[i] < 0 || element[i] >= nodeCount;
                              }
                              if (!bad) {
                                  for (std::size_t i = 0; i < n; ++i) {
                                      const auto node = static_cast<std::size_t>(element[i]);
                                      const std::uint64_t bit = std::uint64_t{1} << (node % 64);
                                      bad = bad || (seen[node / 64] & bit) != 0;
                                      seen[node / 64] |= bit;
                                  }
                                  for (std::size_t i = 0; i < n; ++i) {
                                      const auto node = static_cast<std::size_t>(element[i]);
                                      seen[node / 64] &= ~(std::uint64_t{1} << (node % 64));
                                  }
                              }
                              if (bad) {
                                  std::size_t first = firstBad.load(std::memory_order_relaxed);
                                  while (e < first && !firstBad.compare_exchange_weak(first, e)) {
                                  }
                                  return;
                              }
                          }
                      });
    if (const std::size_t e = firstBad.load(); e != kNone) {
        const std::span<const NodeIndex> element(nodes.data() + (e * n), n);
        for (std::size_t i = 0; i < n; ++i) {
            if (element[i] < 0 || element[i] >= nodeCount) {
                return makeError(describe(ids[e], type) + " references node index " +
                                 std::to_string(element[i]) + ", which does not exist.");
            }
        }
        for (std::size_t i = 0; i < n; ++i) {
            if (std::ranges::count(element, element[i]) > 1) {
                return makeError(describe(ids[e], type) + " uses node " +
                                 std::to_string(m_nodeIds.idAt(element[i])) + " more than once.");
            }
        }
    }

    PendingBlock& block = m_blocks[indexOf(type)];
    if (block.connectivity.empty()) {
        block.connectivity = std::move(nodes);
    } else {
        block.connectivity.insert(block.connectivity.end(), nodes.begin(), nodes.end());
    }
    const auto local = static_cast<std::int32_t>(block.ids.size());
    for (std::size_t i = 0; i < ids.size();) { // by runs of consecutive ids
        std::size_t end = i + 1;
        while (end < ids.size() && ids[end] == ids[end - 1] + 1) {
            ++end;
        }
        block.ids.appendRun(ids[i], end - i);
        i = end;
    }
    m_elementCount += ids.size();
    return ElementHandle{.type = type, .local = local};
}

ExternalId MeshBuilder::pendingElementId(ElementHandle handle) const
{
    return m_blocks[indexOf(handle.type)].ids.idAt(handle.local);
}

Expected<void> MeshBuilder::addGroup(std::string name, int dimension,
                                     std::vector<ElementHandle> elements)
{
    const std::string label = "Group '" + name + "' (" + std::to_string(dimension) + "D)";
    if (dimension < 0 || dimension > 3) {
        return makeError(label + " has an invalid dimension.");
    }
    if (!m_groupKeys) {
        m_groupKeys = std::make_unique<std::unordered_set<std::string>>();
    }
    std::string key = std::to_string(dimension) + ':' + name;
    if (m_groupKeys->contains(key)) {
        return makeError("There is already a " + std::to_string(dimension) + "D group named '" +
                         name + "'.");
    }
    for (const ElementHandle handle : elements) {
        const PendingBlock& block = m_blocks[indexOf(handle.type)];
        if (handle.local < 0 || static_cast<std::size_t>(handle.local) >= block.ids.size()) {
            return makeError(label + " contains an element that does not exist.");
        }
        const int elementDimension = elementTypeInfo(handle.type).dimension;
        if (elementDimension != dimension) {
            return makeError(label + " contains element " +
                             std::to_string(pendingElementId(handle)) + ", which is " +
                             std::to_string(elementDimension) + "D.");
        }
    }
    m_groupKeys->insert(std::move(key));
    m_groups.push_back(PendingGroup{
        .name = std::move(name), .dimension = dimension, .elements = std::move(elements)});
    return {};
}

Expected<Mesh> MeshBuilder::build()
{
    MeshBuilder source = std::move(*this);
    *this = MeshBuilder();

    if (const Expected<void> finished = source.finishNodes(); !finished) {
        return tl::unexpected(finished.error());
    }

    Mesh mesh;
    mesh.m_x = std::move(source.m_x);
    mesh.m_y = std::move(source.m_y);
    mesh.m_z = std::move(source.m_z);
    mesh.m_x.shrink_to_fit();
    mesh.m_y.shrink_to_fit();
    mesh.m_z.shrink_to_fit();
    mesh.m_nodeIds = std::move(source.m_nodeIds);
    mesh.m_nodeIds.shrinkToFit();

    // Blocks in ElementType order; the global element index follows it.
    std::array<ElementIndex, kElementTypeCount> firstElement{};
    ElementIndex next = 0;
    for (const ElementType type : allElementTypes()) {
        PendingBlock& pending = source.m_blocks[indexOf(type)];
        firstElement[indexOf(type)] = next;
        if (pending.ids.size() == 0) {
            continue;
        }
        mesh.m_elementIds.appendAll(pending.ids);
        ElementBlock block;
        block.type = type;
        block.firstElement = next;
        block.connectivity = std::move(pending.connectivity);
        block.connectivity.shrink_to_fit();
        next += static_cast<ElementIndex>(pending.ids.size());
        mesh.m_blocks.push_back(std::move(block));
    }
    mesh.m_blocks.shrink_to_fit();
    mesh.m_elementCount = next;
    if (const auto repeated = mesh.m_elementIds.seal()) {
        return makeError("Element id " + std::to_string(*repeated) + " is used more than once.");
    }
    mesh.m_elementIds.shrinkToFit();

    for (PendingGroup& pending : source.m_groups) {
        Group group;
        group.name = std::move(pending.name);
        group.dimension = pending.dimension;
        group.elements.reserve(pending.elements.size());
        for (const ElementHandle handle : pending.elements) {
            group.elements.push_back(firstElement[indexOf(handle.type)] + handle.local);
        }
        if (!std::ranges::is_sorted(group.elements)) {
            std::ranges::sort(group.elements);
        }
        const auto duplicates = std::ranges::unique(group.elements);
        group.elements.erase(duplicates.begin(), duplicates.end());
        group.elements.shrink_to_fit();
        mesh.m_groups.push_back(std::move(group));
    }
    // REQ-010-25: the index of the groups by name, then by the order added.
    mesh.m_groupOrder.resize(mesh.m_groups.size());
    for (std::size_t i = 0; i < mesh.m_groupOrder.size(); ++i) {
        mesh.m_groupOrder[i] = static_cast<std::int32_t>(i);
    }
    std::ranges::stable_sort(mesh.m_groupOrder, {}, [&mesh](std::int32_t i) {
        return std::string_view(mesh.m_groups[static_cast<std::size_t>(i)].name);
    });

    mesh.m_liesInXYPlane = liesInXYPlane(mesh);
    return mesh;
}

} // namespace fem::core
