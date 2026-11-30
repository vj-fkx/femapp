#include "project_results.hpp"

#include "json_codec.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/mesher/line_mesher.hpp>

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace fem::io::detail {

namespace {

using Kind = CodecError::Kind;

std::optional<core::ElementType> elementTypeNamed(std::string_view name)
{
    for (const core::ElementType type : core::allElementTypes()) {
        if (core::elementTypeInfo(type).name == name) {
            return type;
        }
    }
    return std::nullopt;
}

template <BlobElement T>
Decoded<std::vector<T>> blobAt(const JsonReader& object, std::string_view key,
                               std::optional<std::size_t> count = std::nullopt)
{
    return object.at(key).and_then([count](const JsonReader& r) { return r.blob<T>(count); });
}

Json writeMap(const mesher::LineMeshMap& map)
{
    std::vector<std::uint64_t> entity;
    std::vector<std::int32_t> segment;
    entity.reserve(map.elements.size());
    segment.reserve(map.elements.size());
    for (const mesher::ElementOrigin& origin : map.elements) {
        entity.push_back(static_cast<std::uint64_t>(origin.entity));
        segment.push_back(origin.segment);
    }

    std::vector<std::uint64_t> offsets{0};
    std::vector<std::uint64_t> entities;
    std::vector<std::uint64_t> vertexEntity; // 0: no vertex
    std::vector<std::int32_t> vertex;
    offsets.reserve(map.nodes.size() + 1);
    vertexEntity.reserve(map.nodes.size());
    vertex.reserve(map.nodes.size());
    for (const mesher::NodeOrigin& origin : map.nodes) {
        for (const geom::EntityId id : origin.entities) {
            entities.push_back(static_cast<std::uint64_t>(id));
        }
        offsets.push_back(entities.size());
        vertexEntity.push_back(origin.vertex ? static_cast<std::uint64_t>(origin.vertex->first)
                                             : 0);
        vertex.push_back(origin.vertex ? origin.vertex->second : 0);
    }

    return {{"elements",
             {{"entity", writeBlob<std::uint64_t>(entity)},
              {"segment", writeBlob<std::int32_t>(segment)}}},
            {"nodes",
             {{"offsets", writeBlob<std::uint64_t>(offsets)},
              {"entities", writeBlob<std::uint64_t>(entities)},
              {"vertexEntity", writeBlob<std::uint64_t>(vertexEntity)},
              {"vertex", writeBlob<std::int32_t>(vertex)}}}};
}

Decoded<mesher::LineMeshMap> readMap(const JsonReader& value, const core::Mesh& mesh)
{
    const auto elementCount = static_cast<std::size_t>(mesh.elementCount());
    const auto nodeCount = static_cast<std::size_t>(mesh.nodeCount());
    mesher::LineMeshMap map;

    FEM_IO_ASSIGN(elements, value.at("elements"));
    FEM_IO_ASSIGN(entity, blobAt<std::uint64_t>(elements, "entity", elementCount));
    FEM_IO_ASSIGN(segment, blobAt<std::int32_t>(elements, "segment", elementCount));
    map.elements.reserve(elementCount);
    for (std::size_t i = 0; i < elementCount; ++i) {
        map.elements.push_back({.entity = geom::EntityId{entity[i]}, .segment = segment[i]});
    }

    FEM_IO_ASSIGN(nodes, value.at("nodes"));
    FEM_IO_ASSIGN(offsets, blobAt<std::uint64_t>(nodes, "offsets", nodeCount + 1));
    FEM_IO_ASSIGN(entities, blobAt<std::uint64_t>(nodes, "entities"));
    FEM_IO_ASSIGN(vertexEntity, blobAt<std::uint64_t>(nodes, "vertexEntity", nodeCount));
    FEM_IO_ASSIGN(vertex, blobAt<std::int32_t>(nodes, "vertex", nodeCount));
    if (offsets.front() != 0 || offsets.back() != entities.size()) {
        return tl::unexpected(
            nodes.errorAt("offsets", Kind::Inconsistent, "the offsets do not cover the entities"));
    }
    map.nodes.reserve(nodeCount);
    for (std::size_t i = 0; i < nodeCount; ++i) {
        if (offsets[i + 1] < offsets[i]) {
            return tl::unexpected(
                nodes.errorAt("offsets", Kind::Inconsistent, "the offsets go backwards"));
        }
        mesher::NodeOrigin origin;
        for (std::uint64_t k = offsets[i]; k < offsets[i + 1]; ++k) {
            origin.entities.push_back(geom::EntityId{entities[k]});
        }
        if (vertexEntity[i] != 0) {
            origin.vertex = std::pair{geom::EntityId{vertexEntity[i]}, vertex[i]};
        }
        map.nodes.push_back(std::move(origin));
    }
    return map;
}

} // namespace

std::size_t MeshTable::add(const std::shared_ptr<const core::Mesh>& mesh,
                           const std::shared_ptr<const mesher::LineMeshMap>& map)
{
    if (const auto index = find(mesh.get())) {
        return *index;
    }
    m_meshes.push_back({.mesh = mesh, .map = map});
    return m_meshes.size() - 1;
}

std::optional<std::size_t> MeshTable::find(const core::Mesh* mesh) const
{
    for (std::size_t i = 0; i < m_meshes.size(); ++i) {
        if (m_meshes[i].mesh.get() == mesh) {
            return i;
        }
    }
    return std::nullopt;
}

Json writeMesh(const core::Mesh& mesh, const mesher::LineMeshMap* map)
{
    const auto nodeCount = static_cast<std::size_t>(mesh.nodeCount());
    std::vector<std::int64_t> nodeIds(nodeCount);
    std::vector<double> xyz(3 * nodeCount);
    for (std::size_t i = 0; i < nodeCount; ++i) {
        const auto node = static_cast<core::NodeIndex>(i);
        nodeIds[i] = mesh.nodeId(node);
        const Eigen::Vector3d position = mesh.nodeCoordinates(node);
        xyz[3 * i] = position.x();
        xyz[3 * i + 1] = position.y();
        xyz[3 * i + 2] = position.z();
    }

    Json blocks = Json::array();
    for (const core::ElementBlock& block : mesh.blocks()) {
        std::vector<std::int64_t> ids(static_cast<std::size_t>(block.elementCount()));
        for (std::size_t k = 0; k < ids.size(); ++k) {
            ids[k] = mesh.elementId(block.firstElement + static_cast<core::ElementIndex>(k));
        }
        blocks.push_back({{"type", std::string(core::elementTypeInfo(block.type).name)},
                          {"ids", writeBlob<std::int64_t>(ids)},
                          {"nodes", writeBlob<std::int32_t>(block.connectivity)}});
    }

    Json groups = Json::array();
    for (const core::Group& group : mesh.groups()) {
        groups.push_back({{"name", group.name},
                          {"dimension", group.dimension},
                          {"elements", writeBlob<std::int32_t>(group.elements)}});
    }

    Json object{
        {"nodes", {{"ids", writeBlob<std::int64_t>(nodeIds)}, {"xyz", writeBlob<double>(xyz)}}},
        {"blocks", std::move(blocks)},
        {"groups", std::move(groups)}};
    if (map != nullptr) {
        object["map"] = writeMap(*map);
    }
    return object;
}

Decoded<SavedMesh> readMesh(const JsonReader& value)
{
    core::MeshBuilder builder;

    FEM_IO_ASSIGN(nodes, value.at("nodes"));
    FEM_IO_ASSIGN(nodeIds, blobAt<std::int64_t>(nodes, "ids"));
    if (nodeIds.size() > core::MeshBuilder::kMaxCount) {
        return tl::unexpected(nodes.errorAt("ids", Kind::Inconsistent, "too many nodes"));
    }
    FEM_IO_ASSIGN(xyz, blobAt<double>(nodes, "xyz", 3 * nodeIds.size()));
    builder.reserveNodes(nodeIds.size());
    for (std::size_t i = 0; i < nodeIds.size(); ++i) {
        const auto added = builder.addNode(
            nodeIds[i], Eigen::Vector3d(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]));
        if (!added) {
            return tl::unexpected(nodes.errorAt("ids", Kind::Inconsistent, added.error().message));
        }
    }
    if (const auto finished = builder.finishNodes(); !finished) {
        return tl::unexpected(nodes.errorAt("ids", Kind::Inconsistent, finished.error().message));
    }

    // The blocks in the order of their types, as the mesh keeps them, so
    // that the global element indices come back the same.
    FEM_IO_ASSIGN(blocksValue, value.at("blocks"));
    FEM_IO_ASSIGN(blocks, blocksValue.elements());
    std::vector<core::ElementHandle> handles; // by global element index
    std::optional<core::ElementType> previous;
    std::vector<core::ExternalId> elementNodes;
    for (const JsonReader& block : blocks) {
        FEM_IO_ASSIGN(typeName,
                      block.at("type").and_then([](const JsonReader& r) { return r.string(); }));
        const auto type = elementTypeNamed(typeName);
        if (!type) {
            return tl::unexpected(block.errorAt("type", Kind::WrongType,
                                                "unknown element type \"" + typeName + "\""));
        }
        if (previous && *type <= *previous) {
            return tl::unexpected(
                block.errorAt("type", Kind::Inconsistent, "the blocks are not in type order"));
        }
        previous = type;
        const auto perElement = static_cast<std::size_t>(core::elementTypeInfo(*type).nodeCount);
        FEM_IO_ASSIGN(ids, blobAt<std::int64_t>(block, "ids"));
        FEM_IO_ASSIGN(connectivity, blobAt<std::int32_t>(block, "nodes", ids.size() * perElement));
        builder.reserveElements(*type, ids.size());
        elementNodes.resize(perElement);
        for (std::size_t e = 0; e < ids.size(); ++e) {
            for (std::size_t k = 0; k < perElement; ++k) {
                const std::int32_t node = connectivity[e * perElement + k];
                if (node < 0 || static_cast<std::size_t>(node) >= nodeIds.size()) {
                    return tl::unexpected(
                        block.errorAt("nodes", Kind::Inconsistent,
                                      "node index " + std::to_string(node) + " outside the mesh"));
                }
                elementNodes[k] = nodeIds[static_cast<std::size_t>(node)];
            }
            const auto handle = builder.addElement(*type, ids[e], elementNodes);
            if (!handle) {
                return tl::unexpected(
                    block.errorAt("ids", Kind::Inconsistent, handle.error().message));
            }
            handles.push_back(*handle);
        }
    }

    FEM_IO_ASSIGN(groupsValue, value.at("groups"));
    FEM_IO_ASSIGN(groups, groupsValue.elements());
    for (const JsonReader& group : groups) {
        FEM_IO_ASSIGN(name,
                      group.at("name").and_then([](const JsonReader& r) { return r.string(); }));
        FEM_IO_ASSIGN(dimension, group.at("dimension").and_then([](const JsonReader& r) {
            return r.integer<int>();
        }));
        FEM_IO_ASSIGN(elements, blobAt<std::int32_t>(group, "elements"));
        std::vector<core::ElementHandle> members;
        members.reserve(elements.size());
        for (const std::int32_t element : elements) {
            if (element < 0 || static_cast<std::size_t>(element) >= handles.size()) {
                return tl::unexpected(group.errorAt("elements", Kind::Inconsistent,
                                                    "element index " + std::to_string(element) +
                                                        " outside the mesh"));
            }
            members.push_back(handles[static_cast<std::size_t>(element)]);
        }
        if (const auto added = builder.addGroup(std::move(name), dimension, std::move(members));
            !added) {
            return tl::unexpected(group.error(Kind::Inconsistent, added.error().message));
        }
    }

    auto built = builder.build();
    if (!built) {
        return tl::unexpected(value.errorAt("blocks", Kind::Inconsistent, built.error().message));
    }
    std::optional<mesher::LineMeshMap> map;
    if (value.has("map")) {
        FEM_IO_ASSIGN(mapValue, value.at("map"));
        FEM_IO_ASSIGN(read, readMap(mapValue, *built));
        map = std::move(read);
    }
    // Shared only once nothing else can fail.
    SavedMesh saved;
    saved.mesh = std::make_shared<const core::Mesh>(std::move(*built));
    if (map) {
        saved.map = std::make_shared<const mesher::LineMeshMap>(std::move(*map));
    }
    // Built before returning: the static analyser loses the shared pointers
    // of an aggregate converted on the return and reports a leak.
    Decoded<SavedMesh> result(std::move(saved));
    return result;
}

} // namespace fem::io::detail
