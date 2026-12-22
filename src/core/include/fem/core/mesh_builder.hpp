#pragma once

#include <fem/core/detail/id_ranges.hpp>
#include <fem/core/element_type.hpp>
#include <fem/core/expected.hpp>
#include <fem/core/mesh.hpp>

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <unordered_set>
#include <vector>

namespace fem::core {

// Element as known while building: its index inside the block of its type.
struct ElementHandle
{
    ElementType type = ElementType::Point1;
    std::int32_t local = 0;
};

// Builds a Mesh, checking every node, element and group on the way
// (REQ-003-09, 10, 14). Nodes come first: the first addElement() closes the
// node list.
class MeshBuilder
{
public:
    void reserveNodes(std::size_t count);
    void reserveElements(ElementType type, std::size_t count);

    [[nodiscard]] Expected<NodeIndex> addNode(ExternalId id, const Eigen::Vector3d& position);
    // Closes the node list and checks for repeated ids. Called by the first
    // addElement() if not called before.
    [[nodiscard]] Expected<void> finishNodes();

    [[nodiscard]] Expected<ElementHandle> addElement(ElementType type, ExternalId id,
                                                     std::span<const ExternalId> nodeIds);

    // Feature 028 (NFR-028-04): the bulk path, for a mesh made from another
    // one. The nodes of `mesh`, with their ids and positions, as addNode would
    // add them one by one; they get the indices first + their index in
    // `mesh`, where first is the index returned.
    [[nodiscard]] Expected<NodeIndex> addNodesOf(const Mesh& mesh);
    // x.size() nodes with the ids firstId, firstId + 1, ... at (x[i], y[i],
    // z[i]), as addNode would add them one by one; returns the index of the
    // first. The three spans have the same size.
    [[nodiscard]] Expected<NodeIndex> addNodes(ExternalId firstId, std::span<const double> x,
                                               std::span<const double> y,
                                               std::span<const double> z);
    // ids.size() elements of `type`, element i with the id ids[i] and the
    // nodes nodes[i * n, (i + 1) * n), n the node count of `type`, given by
    // node index (as addNode returns it), not by id. Checked like addElement
    // (each node exists, none twice in an element), in parallel in the
    // current TBB arena; a refusal names the first bad element and adds none.
    // Returns the handle of the first element; element i is local + i.
    [[nodiscard]] Expected<ElementHandle>
    addElements(ElementType type, std::span<const ExternalId> ids, std::vector<NodeIndex> nodes);

    [[nodiscard]] Expected<void> addGroup(std::string name, int dimension,
                                          std::vector<ElementHandle> elements);

    // Checks repeated element ids and assembles the mesh. The builder is left
    // empty either way.
    [[nodiscard]] Expected<Mesh> build();

    static constexpr std::size_t kMaxCount = 2147483647; // 2^31 - 1

private:
    struct PendingBlock
    {
        std::vector<NodeIndex> connectivity;
        detail::IdRanges ids;
    };

    struct PendingGroup
    {
        std::string name;
        int dimension = 0;
        std::vector<ElementHandle> elements;
    };

    [[nodiscard]] ExternalId pendingElementId(ElementHandle handle) const;

    std::vector<double> m_x;
    std::vector<double> m_y;
    std::vector<double> m_z;
    detail::IdRanges m_nodeIds;
    bool m_nodesFinished = false;
    std::array<PendingBlock, kElementTypeCount> m_blocks;
    std::size_t m_elementCount = 0;
    std::vector<PendingGroup> m_groups;
    // Feature 009 (NFR-009-01): dimension and name of each group, so that
    // a repeated group is found without a search (one group per entity of
    // a drawing makes 100 000 of them). Held by pointer, so that moving the
    // builder cannot throw.
    std::unique_ptr<std::unordered_set<std::string>> m_groupKeys;
    std::vector<NodeIndex> m_scratch;
};

} // namespace fem::core
