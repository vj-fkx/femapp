#include "project_results.hpp"

#include "blob_spill.hpp"
#include "json_codec.hpp"
#include "project_model.hpp"

#include <fem/core/beam_element.hpp>
#include <fem/core/beam_iso.hpp>
#include <fem/core/beam_loads.hpp>
#include <fem/core/beam_result.hpp>
#include <fem/core/element_type.hpp>
#include <fem/core/isoparametric.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/core/modal_analysis.hpp>
#include <fem/core/shape_functions.hpp>
#include <fem/core/shell.hpp>
#include <fem/core/stability_analysis.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/core/transient_analysis.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/mesher/line_mesher.hpp>
#include <fem/mesher/sweep_mesher.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/build.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <variant>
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

    Json object{{"elements",
                 {{"entity", writeBlob<std::uint64_t>(entity)},
                  {"segment", writeBlob<std::int32_t>(segment)}}},
                {"nodes",
                 {{"offsets", writeBlob<std::uint64_t>(offsets)},
                  {"entities", writeBlob<std::uint64_t>(entities)},
                  {"vertexEntity", writeBlob<std::uint64_t>(vertexEntity)},
                  {"vertex", writeBlob<std::int32_t>(vertex)}}}};

    // REQ-024-22 (design §5.6): the region borders, per node (one per node of
    // the map), absent for a map without them.
    if (!map.borders.empty()) {
        std::vector<std::uint64_t> borderOffsets{0};
        std::vector<std::uint64_t> region;
        std::vector<std::int32_t> side;
        std::vector<std::int32_t> loop;
        std::vector<std::int32_t> edge;
        borderOffsets.reserve(map.nodes.size() + 1);
        for (std::size_t i = 0; i < map.nodes.size(); ++i) {
            if (i < map.borders.size()) {
                for (const mesher::BorderOrigin& border : map.borders[i]) {
                    region.push_back(static_cast<std::uint64_t>(border.region));
                    side.push_back(border.side);
                    loop.push_back(border.loop);
                    edge.push_back(border.edge);
                }
            }
            borderOffsets.push_back(region.size());
        }
        object["borders"] = {{"offsets", writeBlob<std::uint64_t>(borderOffsets)},
                             {"region", writeBlob<std::uint64_t>(region)},
                             {"side", writeBlob<std::int32_t>(side)},
                             {"loop", writeBlob<std::int32_t>(loop)},
                             {"edge", writeBlob<std::int32_t>(edge)}};
    }

    // REQ-026-26: the element faces on the faces of the solids and swept
    // regions, and [[entity, mesher::SweepLeftOut], ...] of the ones left
    // out; each absent when empty.
    if (!map.solidFaces.empty()) {
        std::vector<std::uint64_t> solid;
        std::vector<std::int32_t> face;
        std::vector<std::uint64_t> faceOffsets{0};
        std::vector<std::int32_t> element;
        std::vector<std::uint8_t> localFace;
        for (const mesher::SolidFaceOrigin& origin : map.solidFaces) {
            solid.push_back(static_cast<std::uint64_t>(origin.solid));
            face.push_back(origin.face);
            for (const core::FaceRef& ref : origin.faces) {
                element.push_back(ref.element);
                localFace.push_back(ref.face);
            }
            faceOffsets.push_back(element.size());
        }
        object["solidFaces"] = {{"entity", writeBlob<std::uint64_t>(solid)},
                                {"face", writeBlob<std::int32_t>(face)},
                                {"offsets", writeBlob<std::uint64_t>(faceOffsets)},
                                {"element", writeBlob<std::int32_t>(element)},
                                {"localFace", writeBlob<std::uint8_t>(localFace)}};
    }
    if (!map.solidsLeftOut.empty()) {
        Json leftOut = Json::array();
        for (const auto& [id, reason] : map.solidsLeftOut) {
            leftOut.push_back(
                Json::array({static_cast<std::uint64_t>(id), static_cast<std::uint32_t>(reason)}));
        }
        object["solidsLeftOut"] = std::move(leftOut);
    }

    // REQ-027-29, 30 (version 11): the elements of each face of the surfaces
    // (and of the solids meshed as surfaces); absent when empty.
    if (!map.surfaceFaces.empty()) {
        std::vector<std::uint64_t> surfaceEntity;
        std::vector<std::int32_t> face;
        std::vector<std::uint64_t> surfaceOffsets{0};
        std::vector<std::int32_t> element;
        for (const mesher::SurfaceFaceOrigin& origin : map.surfaceFaces) {
            surfaceEntity.push_back(static_cast<std::uint64_t>(origin.entity));
            face.push_back(origin.face);
            element.insert(element.end(), origin.elements.begin(), origin.elements.end());
            surfaceOffsets.push_back(element.size());
        }
        object["surfaceFaces"] = {{"entity", writeBlob<std::uint64_t>(surfaceEntity)},
                                  {"face", writeBlob<std::int32_t>(face)},
                                  {"offsets", writeBlob<std::uint64_t>(surfaceOffsets)},
                                  {"element", writeBlob<std::int32_t>(element)}};
    }

    // REQ-035-14 (version 16): the nodes of each edge of the surfaces, in
    // order along it; absent when empty.
    if (!map.surfaceEdges.empty()) {
        std::vector<std::uint64_t> surfaceEntity;
        std::vector<std::int32_t> edge;
        std::vector<std::uint64_t> edgeOffsets{0};
        std::vector<std::int32_t> node;
        for (const mesher::SurfaceEdgeOrigin& origin : map.surfaceEdges) {
            surfaceEntity.push_back(static_cast<std::uint64_t>(origin.entity));
            edge.push_back(origin.edge);
            node.insert(node.end(), origin.nodes.begin(), origin.nodes.end());
            edgeOffsets.push_back(node.size());
        }
        object["surfaceEdges"] = {{"entity", writeBlob<std::uint64_t>(surfaceEntity)},
                                  {"edge", writeBlob<std::int32_t>(edge)},
                                  {"offsets", writeBlob<std::uint64_t>(edgeOffsets)},
                                  {"node", writeBlob<std::int32_t>(node)}};
    }
    return object;
}

// The "offsets" of `object` into a table of `total` rows: from 0 to `total`,
// never backwards, so that every range between two of them is in the table.
// Checked whole before any range is read.
Decoded<void> checkOffsets(const JsonReader& object, const std::vector<std::uint64_t>& offsets,
                           std::size_t total, std::string_view notCovered)
{
    if (offsets.front() != 0 || offsets.back() != total) {
        return tl::unexpected(
            object.errorAt("offsets", Kind::Inconsistent, std::string(notCovered)));
    }
    if (!std::ranges::is_sorted(offsets)) {
        return tl::unexpected(
            object.errorAt("offsets", Kind::Inconsistent, "the offsets go backwards"));
    }
    return {};
}

// The borders of `map` from "borders" (version 8); none before.
Decoded<void> readBorders(const JsonReader& value, std::size_t nodeCount, mesher::LineMeshMap& map)
{
    if (!value.has("borders")) {
        return {};
    }
    FEM_IO_ASSIGN(borders, value.at("borders"));
    FEM_IO_ASSIGN(offsets, blobAt<std::uint64_t>(borders, "offsets", nodeCount + 1));
    FEM_IO_ASSIGN(region, blobAt<std::uint64_t>(borders, "region"));
    const std::size_t count = region.size();
    FEM_IO_ASSIGN(side, blobAt<std::int32_t>(borders, "side", count));
    FEM_IO_ASSIGN(loop, blobAt<std::int32_t>(borders, "loop", count));
    FEM_IO_ASSIGN(edge, blobAt<std::int32_t>(borders, "edge", count));
    FEM_IO_TRY(checkOffsets(borders, offsets, count, "the offsets do not cover the borders"));
    map.borders.resize(nodeCount);
    for (std::size_t i = 0; i < nodeCount; ++i) {
        for (std::uint64_t k = offsets[i]; k < offsets[i + 1]; ++k) {
            map.borders[i].push_back({.region = geom::EntityId{region[k]},
                                      .side = side[k],
                                      .loop = loop[k],
                                      .edge = edge[k]});
        }
    }
    return {};
}

// The solid faces of `map` from "solidFaces" (version 10, REQ-026-26); none
// before. The elements are 3D ones of the mesh.
Decoded<void> readSolidFaces(const JsonReader& value, const core::Mesh& mesh,
                             mesher::LineMeshMap& map)
{
    if (!value.has("solidFaces")) {
        return {};
    }
    FEM_IO_ASSIGN(table, value.at("solidFaces"));
    FEM_IO_ASSIGN(entity, blobAt<std::uint64_t>(table, "entity"));
    const std::size_t count = entity.size();
    FEM_IO_ASSIGN(face, blobAt<std::int32_t>(table, "face", count));
    FEM_IO_ASSIGN(offsets, blobAt<std::uint64_t>(table, "offsets", count + 1));
    FEM_IO_ASSIGN(element, blobAt<std::int32_t>(table, "element"));
    FEM_IO_ASSIGN(localFace, blobAt<std::uint8_t>(table, "localFace", element.size()));
    FEM_IO_TRY(
        checkOffsets(table, offsets, element.size(), "the offsets do not cover the element faces"));
    map.solidFaces.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        if (entity[i] == 0) {
            return tl::unexpected(table.errorAt("entity", Kind::Inconsistent, "id 0 is not used"));
        }
        if (face[i] < 0) {
            return tl::unexpected(
                table.errorAt("face", Kind::Inconsistent, "a face must not be negative"));
        }
        mesher::SolidFaceOrigin origin{.solid = geom::EntityId{entity[i]}, .face = face[i]};
        for (std::uint64_t k = offsets[i]; k < offsets[i + 1]; ++k) {
            if (element[k] < 0 || element[k] >= mesh.elementCount()) {
                return tl::unexpected(table.errorAt("element", Kind::Inconsistent,
                                                    "element index " + std::to_string(element[k]) +
                                                        " outside the mesh"));
            }
            // Empty for the elements that are not 3D.
            const auto faces =
                core::elementFaces(core::elementTypeInfo(mesh.elementType(element[k])).family);
            if (faces.empty()) {
                return tl::unexpected(table.errorAt("element", Kind::Inconsistent,
                                                    "element index " + std::to_string(element[k]) +
                                                        " is not a 3D element"));
            }
            if (localFace[k] >= faces.size()) {
                return tl::unexpected(table.errorAt("localFace", Kind::Inconsistent,
                                                    "face " + std::to_string(localFace[k]) +
                                                        " outside the element index " +
                                                        std::to_string(element[k])));
            }
            origin.faces.push_back({.element = element[k], .face = localFace[k]});
        }
        map.solidFaces.push_back(std::move(origin));
    }
    return {};
}

// The surface faces of `map` from "surfaceFaces" (version 11, REQ-027-29);
// none before. The elements are 2D ones of the mesh.
Decoded<void> readSurfaceFaces(const JsonReader& value, const core::Mesh& mesh,
                               mesher::LineMeshMap& map)
{
    if (!value.has("surfaceFaces")) {
        return {};
    }
    FEM_IO_ASSIGN(table, value.at("surfaceFaces"));
    FEM_IO_ASSIGN(entity, blobAt<std::uint64_t>(table, "entity"));
    const std::size_t count = entity.size();
    FEM_IO_ASSIGN(face, blobAt<std::int32_t>(table, "face", count));
    FEM_IO_ASSIGN(offsets, blobAt<std::uint64_t>(table, "offsets", count + 1));
    FEM_IO_ASSIGN(element, blobAt<std::int32_t>(table, "element"));
    FEM_IO_TRY(
        checkOffsets(table, offsets, element.size(), "the offsets do not cover the elements"));
    map.surfaceFaces.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        if (entity[i] == 0) {
            return tl::unexpected(table.errorAt("entity", Kind::Inconsistent, "id 0 is not used"));
        }
        if (face[i] < 0) {
            return tl::unexpected(
                table.errorAt("face", Kind::Inconsistent, "a face must not be negative"));
        }
        mesher::SurfaceFaceOrigin origin{.entity = geom::EntityId{entity[i]}, .face = face[i]};
        for (std::uint64_t k = offsets[i]; k < offsets[i + 1]; ++k) {
            if (element[k] < 0 || element[k] >= mesh.elementCount()) {
                return tl::unexpected(table.errorAt("element", Kind::Inconsistent,
                                                    "element index " + std::to_string(element[k]) +
                                                        " outside the mesh"));
            }
            if (core::elementTypeInfo(mesh.elementType(element[k])).dimension != 2) {
                return tl::unexpected(table.errorAt("element", Kind::Inconsistent,
                                                    "element index " + std::to_string(element[k]) +
                                                        " is not a 2D element"));
            }
            origin.elements.push_back(element[k]);
        }
        map.surfaceFaces.push_back(std::move(origin));
    }
    return {};
}

// The surface edges of `map` from "surfaceEdges" (version 16, REQ-035-14);
// none before.
Decoded<void> readSurfaceEdges(const JsonReader& value, const core::Mesh& mesh,
                               mesher::LineMeshMap& map)
{
    if (!value.has("surfaceEdges")) {
        return {};
    }
    FEM_IO_ASSIGN(table, value.at("surfaceEdges"));
    FEM_IO_ASSIGN(entity, blobAt<std::uint64_t>(table, "entity"));
    const std::size_t count = entity.size();
    FEM_IO_ASSIGN(edge, blobAt<std::int32_t>(table, "edge", count));
    FEM_IO_ASSIGN(offsets, blobAt<std::uint64_t>(table, "offsets", count + 1));
    FEM_IO_ASSIGN(node, blobAt<std::int32_t>(table, "node"));
    FEM_IO_TRY(checkOffsets(table, offsets, node.size(), "the offsets do not cover the nodes"));
    map.surfaceEdges.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        if (entity[i] == 0) {
            return tl::unexpected(table.errorAt("entity", Kind::Inconsistent, "id 0 is not used"));
        }
        if (edge[i] < 0) {
            return tl::unexpected(
                table.errorAt("edge", Kind::Inconsistent, "an edge must not be negative"));
        }
        mesher::SurfaceEdgeOrigin origin{.entity = geom::EntityId{entity[i]}, .edge = edge[i]};
        for (std::uint64_t k = offsets[i]; k < offsets[i + 1]; ++k) {
            if (node[k] < 0 || node[k] >= mesh.nodeCount()) {
                return tl::unexpected(
                    table.errorAt("node", Kind::Inconsistent,
                                  "node index " + std::to_string(node[k]) + " outside the mesh"));
            }
            origin.nodes.push_back(node[k]);
        }
        map.surfaceEdges.push_back(std::move(origin));
    }
    return {};
}

// The ones left out, from "solidsLeftOut" (version 10); none before.
Decoded<void> readSolidsLeftOut(const JsonReader& value, mesher::LineMeshMap& map)
{
    if (!value.has("solidsLeftOut")) {
        return {};
    }
    FEM_IO_ASSIGN(table, value.at("solidsLeftOut"));
    FEM_IO_ASSIGN(entries, table.elements());
    for (const JsonReader& entry : entries) {
        FEM_IO_ASSIGN(count, entry.size());
        if (count != 2) {
            return tl::unexpected(entry.error(Kind::WrongType, "expected a solid and a reason"));
        }
        FEM_IO_ASSIGN(idValue, entry.at(std::size_t{0}));
        FEM_IO_ASSIGN(id, idValue.integer<std::uint64_t>());
        FEM_IO_ASSIGN(reasonValue, entry.at(std::size_t{1}));
        FEM_IO_ASSIGN(reason, reasonValue.integer<std::uint32_t>());
        // REQ-037-12 (version 18): TetrahedraFailed is the last.
        constexpr auto kLast = static_cast<std::uint32_t>(mesher::SweepLeftOut::TetrahedraFailed);
        if (id == 0 || reason > kLast) {
            return tl::unexpected(entry.error(
                Kind::Inconsistent, "a solid id and a reason from 0 to " + std::to_string(kLast)));
        }
        map.solidsLeftOut.emplace_back(geom::EntityId{id},
                                       static_cast<mesher::SweepLeftOut>(reason));
    }
    return {};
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
    FEM_IO_TRY(
        checkOffsets(nodes, offsets, entities.size(), "the offsets do not cover the entities"));
    map.nodes.reserve(nodeCount);
    for (std::size_t i = 0; i < nodeCount; ++i) {
        mesher::NodeOrigin origin;
        for (std::uint64_t k = offsets[i]; k < offsets[i + 1]; ++k) {
            origin.entities.push_back(geom::EntityId{entities[k]});
        }
        if (vertexEntity[i] != 0) {
            origin.vertex = std::pair{geom::EntityId{vertexEntity[i]}, vertex[i]};
        }
        map.nodes.push_back(std::move(origin));
    }
    FEM_IO_TRY(readBorders(value, nodeCount, map));
    FEM_IO_TRY(readSolidFaces(value, mesh, map));
    FEM_IO_TRY(readSolidsLeftOut(value, map));
    FEM_IO_TRY(readSurfaceFaces(value, mesh, map));
    FEM_IO_TRY(readSurfaceEdges(value, mesh, map));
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

// --- The results ------------------------------------------------------------------

template <>
struct EnumNames<setup::Severity>
{
    static constexpr std::array kNames{std::pair{setup::Severity::Error, "Error"},
                                       std::pair{setup::Severity::Warning, "Warning"}};
};

template <>
struct EnumNames<setup::IssueKind>
{
    static constexpr std::array kNames{
        std::pair{setup::IssueKind::NoMesh, "NoMesh"},
        std::pair{setup::IssueKind::MeshOutOfDate, "MeshOutOfDate"},
        std::pair{setup::IssueKind::MissingEntity, "MissingEntity"},
        std::pair{setup::IssueKind::EntityNotMeshed, "EntityNotMeshed"},
        std::pair{setup::IssueKind::MissingGroup, "MissingGroup"},
        std::pair{setup::IssueKind::StaleSelection, "StaleSelection"},
        std::pair{setup::IssueKind::MissingElement, "MissingElement"},
        std::pair{setup::IssueKind::MissingNode, "MissingNode"},
        std::pair{setup::IssueKind::UnknownMaterial, "UnknownMaterial"},
        std::pair{setup::IssueKind::UnknownSection, "UnknownSection"},
        std::pair{setup::IssueKind::UnknownLoad, "UnknownLoad"},
        std::pair{setup::IssueKind::SettlementNotHeld, "SettlementNotHeld"},
        std::pair{setup::IssueKind::TrussBuckling, "TrussBuckling"},
        std::pair{setup::IssueKind::UnknownEdge, "UnknownEdge"},
        std::pair{setup::IssueKind::UnmatchedFaces, "UnmatchedFaces"},
        std::pair{setup::IssueKind::StaleFaces, "StaleFaces"},
        std::pair{setup::IssueKind::SolidNotMeshed, "SolidNotMeshed"},
        std::pair{setup::IssueKind::UnknownSolidFace, "UnknownSolidFace"},
        std::pair{setup::IssueKind::IgnoredBySweep, "IgnoredBySweep"},
        std::pair{setup::IssueKind::IgnoredSurfaces, "IgnoredSurfaces"}, // REQ-027-28
        std::pair{setup::IssueKind::SurfaceTarget, "SurfaceTarget"},
        std::pair{setup::IssueKind::UnknownSurfaceEdge, "UnknownSurfaceEdge"}, // feature 035
        std::pair{setup::IssueKind::NoShell, "NoShell"},
        std::pair{setup::IssueKind::ShellEdgeTraction, "ShellEdgeTraction"},
        std::pair{setup::IssueKind::ShellEdgeSpringAxes, "ShellEdgeSpringAxes"},
        std::pair{setup::IssueKind::Core, "Core"}};
};

namespace {

template <class... Ts>
struct Overloaded : Ts...
{
    using Ts::operator()...;
};

Decoded<Eigen::Vector3d> readVector3(const JsonReader& value)
{
    FEM_IO_ASSIGN(count, value.size());
    if (count != 3) {
        return tl::unexpected(value.error(CodecError::Kind::WrongType, "expected 3 numbers"));
    }
    Eigen::Vector3d vector;
    for (std::size_t i = 0; i < 3; ++i) {
        FEM_IO_ASSIGN(element, value.at(i));
        FEM_IO_ASSIGN(number, element.number());
        vector(static_cast<Eigen::Index>(i)) = number;
    }
    return vector;
}

// The beams go in columns (design §5.3). The order of the values of each
// record below is part of format version 1: a change in the core data is a
// new version (ADR 0012).
//
// BeamData, 70 values: axial, torsional, bendingY, bendingZ, shearY, shearZ,
// axes (9, column-major), shearCentre (2), offsets (2 x 3), springs (2 x 6),
// foundation (4), fixedEndLoads (12), warpingStiffness, curvature (3),
// warpingSprings (2), endAxes (9), arcLength, polarRadius2, monosymmetryY,
// monosymmetryZ. Its reference and warpingContinuous go apart.
constexpr std::size_t kBeamDataValues = 70;
// A beam, 116 values: length, axes (9), BeamData (70), displacements (12),
// start and end forces (9 each: n, vy, vz, t, my, mz, b, tsv, tw), the
// scalars of SpanLoads (imposedStrain, curvatureY, curvatureZ), origin (3).
constexpr std::size_t kBeamValues = 116;
static_assert(kBeamValues == 1 + 9 + kBeamDataValues + 12 + 18 + 3 + 3);
// A beam, 4 flags: exact, planar, warpingContinuous (2).
constexpr std::size_t kBeamFlags = 4;
// SpanPiece: from, to, start (4), end (4), point (2).
constexpr std::size_t kPieceValues = 12;
// SpanPoint: at, force (3), moment (3), point (2).
constexpr std::size_t kPointValues = 9;
// SpanFixedPiece: from, to, start (3), end (3), point (2).
constexpr std::size_t kFixedPieceValues = 10;
// ReferenceProfile: loadFactor, start (6); then `count` values and `count`
// base points of 6 values each (n, vy, vz, t, my, mz).
constexpr std::size_t kReferenceScalars = 7;
constexpr std::size_t kReferencePointValues = 6;
// IsoBeamData, 77 values: BeamData (70), roll, reference (3, zero when
// absent), the scalars of IsoLoads (imposedStrain, curvatureY, curvatureZ).
constexpr std::size_t kIsoValues = 77;
// IsoBeamData, 3 flags: has a reference, warpingContinuous (2).
constexpr std::size_t kIsoFlags = 3;
// IsoLoads::Distributed: axes (0 global, 1 local), startValue (3),
// endValue (3), from, to, startTorque, endTorque, point (2).
constexpr std::size_t kIsoDistributedValues = 13;
// IsoLoads::Concentrated: axes, force (3), moment (3), at, point (2).
constexpr std::size_t kIsoConcentratedValues = 10;

class Packer
{
public:
    explicit Packer(std::vector<double>& out)
        : m_out(out)
    {}

    void add(double value) { m_out.push_back(value); }
    template <typename Derived>
    void add(const Eigen::MatrixBase<Derived>& matrix)
    {
        for (Eigen::Index j = 0; j < matrix.cols(); ++j) {
            for (Eigen::Index i = 0; i < matrix.rows(); ++i) {
                m_out.push_back(matrix(i, j));
            }
        }
    }
    void add(const core::BeamForces& f)
    {
        for (const double value : {f.n, f.vy, f.vz, f.t, f.my, f.mz, f.b, f.tsv, f.tw}) {
            m_out.push_back(value);
        }
    }
    void add(const core::ReferencePoint& p)
    {
        for (const double value : {p.n, p.vy, p.vz, p.t, p.my, p.mz}) {
            m_out.push_back(value);
        }
    }
    void add(const core::BeamData& b)
    {
        for (const double value :
             {b.axial, b.torsional, b.bendingY, b.bendingZ, b.shearY, b.shearZ}) {
            add(value);
        }
        add(b.axes);
        add(b.shearCentre);
        add(b.offsets[0]);
        add(b.offsets[1]);
        for (const auto& end : b.springs) {
            for (const double value : end) {
                add(value);
            }
        }
        add(b.foundation);
        add(b.fixedEndLoads);
        add(b.warpingStiffness);
        add(b.curvature);
        add(b.warpingSprings[0]);
        add(b.warpingSprings[1]);
        add(b.endAxes);
        add(b.arcLength);
        add(b.polarRadius2);
        add(b.monosymmetryY);
        add(b.monosymmetryZ);
    }

private:
    std::vector<double>& m_out;
};

// Reads the values in the order the Packer wrote them; the caller checks the
// size first.
class Unpacker
{
public:
    explicit Unpacker(std::span<const double> values)
        : m_values(values)
    {}

    double next() { return m_values[m_position++]; }
    template <typename Derived>
    void read(Eigen::MatrixBase<Derived>& matrix)
    {
        for (Eigen::Index j = 0; j < matrix.cols(); ++j) {
            for (Eigen::Index i = 0; i < matrix.rows(); ++i) {
                matrix(i, j) = next();
            }
        }
    }
    void read(core::BeamForces& f)
    {
        for (double* value : {&f.n, &f.vy, &f.vz, &f.t, &f.my, &f.mz, &f.b, &f.tsv, &f.tw}) {
            *value = next();
        }
    }
    void read(core::ReferencePoint& p)
    {
        for (double* value : {&p.n, &p.vy, &p.vz, &p.t, &p.my, &p.mz}) {
            *value = next();
        }
    }
    void read(core::BeamData& b)
    {
        for (double* value :
             {&b.axial, &b.torsional, &b.bendingY, &b.bendingZ, &b.shearY, &b.shearZ}) {
            *value = next();
        }
        read(b.axes);
        read(b.shearCentre);
        read(b.offsets[0]);
        read(b.offsets[1]);
        for (auto& end : b.springs) {
            for (double& value : end) {
                value = next();
            }
        }
        read(b.foundation);
        read(b.fixedEndLoads);
        b.warpingStiffness = next();
        read(b.curvature);
        b.warpingSprings[0] = next();
        b.warpingSprings[1] = next();
        read(b.endAxes);
        b.arcLength = next();
        b.polarRadius2 = next();
        b.monosymmetryY = next();
        b.monosymmetryZ = next();
    }

private:
    std::span<const double> m_values;
    std::size_t m_position = 0;
};

// A column of records of varying count: the offsets (one more than the
// rows) into the values.
struct VariableColumn
{
    std::vector<std::uint64_t> offsets{0};
    std::vector<double> values;

    void endRow() { offsets.push_back(values.size()); }
    [[nodiscard]] Json write() const
    {
        return {{"offsets", writeBlob<std::uint64_t>(offsets)},
                {"values", writeBlob<double>(values)}};
    }
};

// The rows of a variable column read back: the values of each.
class ReadColumn
{
public:
    // `rows` rows, each a whole number of records of `record` values and at
    // most `limit` values.
    static Decoded<ReadColumn> read(const JsonReader& object, std::string_view key,
                                    std::size_t rows, std::size_t record,
                                    std::optional<std::size_t> limit = std::nullopt)
    {
        FEM_IO_ASSIGN(value, object.at(key));
        FEM_IO_ASSIGN(offsets, blobAt<std::uint64_t>(value, "offsets", rows + 1));
        FEM_IO_ASSIGN(values, blobAt<double>(value, "values"));
        if (offsets.front() != 0 || offsets.back() != values.size()) {
            return tl::unexpected(value.errorAt("offsets", CodecError::Kind::Inconsistent,
                                                "the offsets do not cover the values"));
        }
        for (std::size_t i = 0; i < rows; ++i) {
            const bool backwards = offsets[i + 1] < offsets[i];
            const std::uint64_t size = backwards ? 0 : offsets[i + 1] - offsets[i];
            if (backwards || size % record != 0 || (limit && size > *limit)) {
                return tl::unexpected(
                    value.errorAt("offsets", CodecError::Kind::Inconsistent,
                                  "row " + std::to_string(i) + " has a wrong number of values"));
            }
        }
        ReadColumn column;
        column.m_offsets = std::move(offsets);
        column.m_values = std::move(values);
        return column;
    }

    [[nodiscard]] std::span<const double> row(std::size_t i) const
    {
        const auto first = static_cast<std::size_t>(m_offsets[i]);
        const auto last = static_cast<std::size_t>(m_offsets[i + 1]);
        return std::span<const double>(m_values).subspan(first, last - first);
    }

private:
    std::vector<std::uint64_t> m_offsets;
    std::vector<double> m_values;
};

Decoded<std::vector<std::uint8_t>> flagsAt(const JsonReader& object, std::string_view key,
                                           std::size_t count)
{
    FEM_IO_ASSIGN(flags, blobAt<std::uint8_t>(object, key, count));
    for (const std::uint8_t flag : flags) {
        if (flag > 1) {
            return tl::unexpected(
                object.errorAt(key, CodecError::Kind::Inconsistent, "a flag other than 0 or 1"));
        }
    }
    return flags;
}

// --- The reference states: a table, each once by pointer.

class ReferenceWriter
{
public:
    std::int32_t index(const std::shared_ptr<const core::ReferenceProfile>& profile)
    {
        if (!profile) {
            return -1;
        }
        const auto [found, added] =
            m_indices.try_emplace(profile.get(), static_cast<std::int32_t>(m_count.size()));
        if (added) {
            const core::ReferenceProfile& p = *profile;
            m_count.push_back(p.count);
            m_statics.push_back(p.statics ? 1 : 0);
            Packer scalars(m_scalars);
            scalars.add(p.loadFactor);
            scalars.add(p.start);
            Packer values(m_values);
            Packer base(m_base);
            for (std::size_t k = 0; k < static_cast<std::size_t>(p.count); ++k) {
                values.add(p.values.at(k));
                base.add(p.base.at(k));
            }
        }
        return found->second;
    }

    [[nodiscard]] Json write() const
    {
        return {{"count", writeBlob<std::int32_t>(m_count)},
                {"statics", writeBlob<std::uint8_t>(m_statics)},
                {"scalars", writeBlob<double>(m_scalars)},
                {"values", writeBlob<double>(m_values)},
                {"base", writeBlob<double>(m_base)}};
    }

private:
    std::unordered_map<const core::ReferenceProfile*, std::int32_t> m_indices;
    std::vector<std::int32_t> m_count;
    std::vector<std::uint8_t> m_statics;
    std::vector<double> m_scalars;
    std::vector<double> m_values;
    std::vector<double> m_base;
};

using References = std::vector<std::shared_ptr<const core::ReferenceProfile>>;

Decoded<References> readReferences(const JsonReader& value)
{
    FEM_IO_ASSIGN(count, blobAt<std::int32_t>(value, "count"));
    const std::size_t profiles = count.size();
    FEM_IO_ASSIGN(statics, flagsAt(value, "statics", profiles));
    FEM_IO_ASSIGN(scalars, blobAt<double>(value, "scalars", profiles * kReferenceScalars));
    std::size_t points = 0;
    for (const std::int32_t c : count) {
        if (c < 0 || c > 2 * core::kMaxReferenceParts) {
            return tl::unexpected(
                value.errorAt("count", CodecError::Kind::Inconsistent,
                              "a reference state of " + std::to_string(c) + " points"));
        }
        points += static_cast<std::size_t>(c);
    }
    FEM_IO_ASSIGN(values, blobAt<double>(value, "values", points * kReferencePointValues));
    FEM_IO_ASSIGN(base, blobAt<double>(value, "base", points * kReferencePointValues));

    References references;
    references.reserve(profiles);
    Unpacker scalarReader(scalars);
    Unpacker valueReader(values);
    Unpacker baseReader(base);
    for (std::size_t i = 0; i < profiles; ++i) {
        auto profile = std::make_shared<core::ReferenceProfile>();
        profile->count = count[i];
        profile->statics = statics[i] != 0;
        profile->loadFactor = scalarReader.next();
        scalarReader.read(profile->start);
        for (std::size_t k = 0; k < static_cast<std::size_t>(count[i]); ++k) {
            valueReader.read(profile->values.at(k));
            baseReader.read(profile->base.at(k));
        }
        references.push_back(std::move(profile));
    }
    return references;
}

Decoded<std::shared_ptr<const core::ReferenceProfile>> referenceAt(const References& references,
                                                                   std::int32_t index,
                                                                   const JsonReader& where,
                                                                   std::string_view key)
{
    if (index == -1) {
        return std::shared_ptr<const core::ReferenceProfile>{};
    }
    if (index < 0 || static_cast<std::size_t>(index) >= references.size()) {
        return tl::unexpected(
            where.errorAt(key, CodecError::Kind::Inconsistent,
                          "reference state " + std::to_string(index) + " is not in the table"));
    }
    return references[static_cast<std::size_t>(index)];
}

// --- The isoparametric beams: a table, each once by pointer.

class IsoWriter
{
public:
    explicit IsoWriter(ReferenceWriter& references)
        : m_references(references)
    {}

    std::int32_t index(const std::shared_ptr<const core::IsoBeamData>& iso)
    {
        if (!iso) {
            return -1;
        }
        const auto [found, added] =
            m_indices.try_emplace(iso.get(), static_cast<std::int32_t>(m_reference.size()));
        if (added) {
            const core::IsoBeamData& d = *iso;
            Packer values(m_values);
            values.add(d.beam);
            values.add(d.roll);
            values.add(d.reference.value_or(Eigen::Vector3d::Zero()));
            values.add(d.loads.imposedStrain);
            values.add(d.loads.curvatureY);
            values.add(d.loads.curvatureZ);
            m_flags.push_back(d.reference ? 1 : 0);
            m_flags.push_back(d.beam.warpingContinuous[0] ? 1 : 0);
            m_flags.push_back(d.beam.warpingContinuous[1] ? 1 : 0);
            m_reference.push_back(m_references.index(d.beam.reference));
            Packer distributed(m_distributed.values);
            for (const auto& load : d.loads.distributed) {
                distributed.add(load.axes == core::Axes::Local ? 1.0 : 0.0);
                distributed.add(load.startValue);
                distributed.add(load.endValue);
                for (const double value : {load.from, load.to, load.startTorque, load.endTorque}) {
                    distributed.add(value);
                }
                distributed.add(load.point);
            }
            m_distributed.endRow();
            Packer concentrated(m_concentrated.values);
            for (const auto& load : d.loads.concentrated) {
                concentrated.add(load.axes == core::Axes::Local ? 1.0 : 0.0);
                concentrated.add(load.force);
                concentrated.add(load.moment);
                concentrated.add(load.at);
                concentrated.add(load.point);
            }
            m_concentrated.endRow();
        }
        return found->second;
    }

    [[nodiscard]] Json write() const
    {
        return {{"values", writeBlob<double>(m_values)},
                {"flags", writeBlob<std::uint8_t>(m_flags)},
                {"reference", writeBlob<std::int32_t>(m_reference)},
                {"distributed", m_distributed.write()},
                {"concentrated", m_concentrated.write()}};
    }

private:
    ReferenceWriter& m_references;
    std::unordered_map<const core::IsoBeamData*, std::int32_t> m_indices;
    std::vector<double> m_values;
    std::vector<std::uint8_t> m_flags;
    std::vector<std::int32_t> m_reference;
    VariableColumn m_distributed;
    VariableColumn m_concentrated;
};

using IsoBeams = std::vector<std::shared_ptr<const core::IsoBeamData>>;

Decoded<core::Axes> axesFrom(double value, const JsonReader& where, std::string_view key)
{
    if (value == 0.0) {
        return core::Axes::Global;
    }
    if (value == 1.0) {
        return core::Axes::Local;
    }
    return tl::unexpected(
        where.errorAt(key, CodecError::Kind::Inconsistent, "axes other than 0 or 1"));
}

Decoded<IsoBeams> readIsoBeams(const JsonReader& value, const References& references)
{
    FEM_IO_ASSIGN(reference, blobAt<std::int32_t>(value, "reference"));
    const std::size_t count = reference.size();
    FEM_IO_ASSIGN(values, blobAt<double>(value, "values", count * kIsoValues));
    FEM_IO_ASSIGN(flags, flagsAt(value, "flags", count * kIsoFlags));
    FEM_IO_ASSIGN(distributed,
                  ReadColumn::read(value, "distributed", count, kIsoDistributedValues));
    FEM_IO_ASSIGN(concentrated,
                  ReadColumn::read(value, "concentrated", count, kIsoConcentratedValues));

    IsoBeams isoBeams;
    isoBeams.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        auto iso = std::make_shared<core::IsoBeamData>();
        Unpacker reader(std::span<const double>(values).subspan(i * kIsoValues, kIsoValues));
        reader.read(iso->beam);
        iso->roll = reader.next();
        Eigen::Vector3d axis;
        reader.read(axis);
        if (flags[i * kIsoFlags] != 0) {
            iso->reference = axis;
        }
        iso->loads.imposedStrain = reader.next();
        iso->loads.curvatureY = reader.next();
        iso->loads.curvatureZ = reader.next();
        iso->beam.warpingContinuous = {flags[i * kIsoFlags + 1] != 0,
                                       flags[i * kIsoFlags + 2] != 0};
        FEM_IO_ASSIGN(profile, referenceAt(references, reference[i], value, "reference"));
        iso->beam.reference = std::move(profile);

        const auto distributedRow = distributed.row(i);
        for (std::size_t k = 0; k < distributedRow.size(); k += kIsoDistributedValues) {
            Unpacker load(distributedRow.subspan(k, kIsoDistributedValues));
            core::IsoLoads::Distributed piece;
            FEM_IO_ASSIGN(axes, axesFrom(load.next(), value, "distributed"));
            piece.axes = axes;
            load.read(piece.startValue);
            load.read(piece.endValue);
            piece.from = load.next();
            piece.to = load.next();
            piece.startTorque = load.next();
            piece.endTorque = load.next();
            load.read(piece.point);
            iso->loads.distributed.push_back(piece);
        }
        const auto concentratedRow = concentrated.row(i);
        for (std::size_t k = 0; k < concentratedRow.size(); k += kIsoConcentratedValues) {
            Unpacker load(concentratedRow.subspan(k, kIsoConcentratedValues));
            core::IsoLoads::Concentrated point;
            FEM_IO_ASSIGN(axes, axesFrom(load.next(), value, "concentrated"));
            point.axes = axes;
            load.read(point.force);
            load.read(point.moment);
            point.at = load.next();
            load.read(point.point);
            iso->loads.concentrated.push_back(point);
        }
        isoBeams.push_back(std::move(iso));
    }
    return isoBeams;
}

// --- The beams of one result or mode.

using Beams = std::vector<std::optional<core::BeamResult>>;

Json writeBeams(const Beams& beams, ReferenceWriter& references, IsoWriter& isoBeams)
{
    std::vector<std::uint8_t> has;
    std::vector<double> values;
    std::vector<std::uint8_t> flags;
    std::vector<std::int32_t> reference;
    std::vector<std::int32_t> iso;
    std::vector<std::int32_t> nodeType;
    Json nodeTypes = Json::array();
    std::vector<core::ElementType> typesSeen;
    VariableColumn ends;
    VariableColumn junctions;
    VariableColumn pieces;
    VariableColumn points;
    VariableColumn fixedPieces;
    VariableColumn isoNodes;
    VariableColumn isoValues;

    has.reserve(beams.size());
    for (const auto& beam : beams) {
        has.push_back(beam ? 1 : 0);
        if (!beam) {
            continue;
        }
        const core::BeamResult::Data& d = beam->data();
        Packer packer(values);
        packer.add(d.length);
        packer.add(d.axes);
        packer.add(d.beam);
        packer.add(d.displacements);
        packer.add(d.start);
        packer.add(d.end);
        packer.add(d.loads.imposedStrain);
        packer.add(d.loads.curvatureY);
        packer.add(d.loads.curvatureZ);
        packer.add(d.origin);
        flags.push_back(d.exact ? 1 : 0);
        flags.push_back(d.planar ? 1 : 0);
        flags.push_back(d.beam.warpingContinuous[0] ? 1 : 0);
        flags.push_back(d.beam.warpingContinuous[1] ? 1 : 0);
        reference.push_back(references.index(d.beam.reference));
        iso.push_back(isoBeams.index(d.iso));

        Packer(ends.values).add(d.ends);
        ends.endRow();
        junctions.values.insert(junctions.values.end(), d.junctions.begin(), d.junctions.end());
        junctions.endRow();
        Packer piecePacker(pieces.values);
        for (const core::SpanPiece& piece : d.loads.pieces) {
            piecePacker.add(piece.from);
            piecePacker.add(piece.to);
            piecePacker.add(piece.start);
            piecePacker.add(piece.end);
            piecePacker.add(piece.point);
        }
        pieces.endRow();
        Packer pointPacker(points.values);
        for (const core::SpanPoint& point : d.loads.points) {
            pointPacker.add(point.at);
            pointPacker.add(point.force);
            pointPacker.add(point.moment);
            pointPacker.add(point.point);
        }
        points.endRow();
        Packer fixedPacker(fixedPieces.values);
        for (const core::SpanFixedPiece& piece : d.loads.fixedPieces) {
            fixedPacker.add(piece.from);
            fixedPacker.add(piece.to);
            fixedPacker.add(piece.start);
            fixedPacker.add(piece.end);
            fixedPacker.add(piece.point);
        }
        fixedPieces.endRow();

        // The nodes of an isoparametric beam: the type by name in a small
        // table, and the count coordinates.
        std::size_t typeIndex = 0;
        while (typeIndex < typesSeen.size() && typesSeen[typeIndex] != d.isoNodes.type) {
            ++typeIndex;
        }
        if (typeIndex == typesSeen.size()) {
            typesSeen.push_back(d.isoNodes.type);
            nodeTypes.push_back(std::string(core::elementTypeInfo(d.isoNodes.type).name));
        }
        nodeType.push_back(static_cast<std::int32_t>(typeIndex));
        Packer nodePacker(isoNodes.values);
        for (std::size_t k = 0; k < static_cast<std::size_t>(d.isoNodes.count); ++k) {
            nodePacker.add(d.isoNodes.x.at(k));
        }
        isoNodes.endRow();
        isoValues.values.insert(isoValues.values.end(), d.isoValues.begin(), d.isoValues.end());
        isoValues.endRow();
    }

    return {{"has", writeBlob<std::uint8_t>(has)},
            {"values", writeBlob<double>(values)},
            {"flags", writeBlob<std::uint8_t>(flags)},
            {"reference", writeBlob<std::int32_t>(reference)},
            {"iso", writeBlob<std::int32_t>(iso)},
            {"ends", ends.write()},
            {"junctions", junctions.write()},
            {"pieces", pieces.write()},
            {"points", points.write()},
            {"fixedPieces", fixedPieces.write()},
            {"isoNodeTypes", std::move(nodeTypes)},
            {"isoNodeType", writeBlob<std::int32_t>(nodeType)},
            {"isoNodes", isoNodes.write()},
            {"isoValues", isoValues.write()}};
}

struct Tables
{
    References references;
    IsoBeams isoBeams;
};

Decoded<Beams> readBeams(const JsonReader& value, std::size_t elementCount, const Tables& tables)
{
    FEM_IO_ASSIGN(has, flagsAt(value, "has", elementCount));
    std::size_t count = 0;
    for (const std::uint8_t flag : has) {
        count += flag;
    }
    FEM_IO_ASSIGN(values, blobAt<double>(value, "values", count * kBeamValues));
    FEM_IO_ASSIGN(flags, flagsAt(value, "flags", count * kBeamFlags));
    FEM_IO_ASSIGN(reference, blobAt<std::int32_t>(value, "reference", count));
    FEM_IO_ASSIGN(iso, blobAt<std::int32_t>(value, "iso", count));
    FEM_IO_ASSIGN(ends, ReadColumn::read(value, "ends", count, 1, core::kMaxStateDofs));
    FEM_IO_ASSIGN(junctions, ReadColumn::read(value, "junctions", count, 1));
    FEM_IO_ASSIGN(pieces, ReadColumn::read(value, "pieces", count, kPieceValues));
    FEM_IO_ASSIGN(points, ReadColumn::read(value, "points", count, kPointValues));
    FEM_IO_ASSIGN(fixedPieces, ReadColumn::read(value, "fixedPieces", count, kFixedPieceValues));
    FEM_IO_ASSIGN(isoNodes, ReadColumn::read(value, "isoNodes", count, 3, 3 * core::kMaxNodes));
    FEM_IO_ASSIGN(isoValues, ReadColumn::read(value, "isoValues", count, 1));
    FEM_IO_ASSIGN(typesValue, value.at("isoNodeTypes"));
    FEM_IO_ASSIGN(typeNames, typesValue.elements());
    std::vector<core::ElementType> types;
    for (const JsonReader& typeName : typeNames) {
        FEM_IO_ASSIGN(name, typeName.string());
        const auto type = elementTypeNamed(name);
        if (!type) {
            return tl::unexpected(typeName.error(CodecError::Kind::WrongType,
                                                 "unknown element type \"" + name + "\""));
        }
        types.push_back(*type);
    }
    FEM_IO_ASSIGN(nodeType, blobAt<std::int32_t>(value, "isoNodeType", count));

    Beams beams(elementCount);
    std::size_t row = 0;
    for (std::size_t element = 0; element < elementCount; ++element) {
        if (has[element] == 0) {
            continue;
        }
        core::BeamResult::Data d;
        Unpacker reader(std::span<const double>(values).subspan(row * kBeamValues, kBeamValues));
        d.length = reader.next();
        reader.read(d.axes);
        reader.read(d.beam);
        reader.read(d.displacements);
        reader.read(d.start);
        reader.read(d.end);
        d.loads.imposedStrain = reader.next();
        d.loads.curvatureY = reader.next();
        d.loads.curvatureZ = reader.next();
        reader.read(d.origin);
        d.exact = flags[row * kBeamFlags] != 0;
        d.planar = flags[row * kBeamFlags + 1] != 0;
        d.beam.warpingContinuous = {flags[row * kBeamFlags + 2] != 0,
                                    flags[row * kBeamFlags + 3] != 0};
        FEM_IO_ASSIGN(profile, referenceAt(tables.references, reference[row], value, "reference"));
        d.beam.reference = std::move(profile);
        const std::int32_t isoIndex = iso[row];
        if (isoIndex != -1) {
            if (isoIndex < 0 || static_cast<std::size_t>(isoIndex) >= tables.isoBeams.size()) {
                return tl::unexpected(value.errorAt(
                    "iso", CodecError::Kind::Inconsistent,
                    "isoparametric beam " + std::to_string(isoIndex) + " is not in the table"));
            }
            d.iso = tables.isoBeams[static_cast<std::size_t>(isoIndex)];
        }

        const auto endValues = ends.row(row);
        d.ends = core::StateBarVector::Map(endValues.data(),
                                           static_cast<Eigen::Index>(endValues.size()));
        const auto junctionValues = junctions.row(row);
        d.junctions.assign(junctionValues.begin(), junctionValues.end());
        const auto pieceValues = pieces.row(row);
        for (std::size_t k = 0; k < pieceValues.size(); k += kPieceValues) {
            Unpacker load(pieceValues.subspan(k, kPieceValues));
            core::SpanPiece piece;
            piece.from = load.next();
            piece.to = load.next();
            load.read(piece.start);
            load.read(piece.end);
            load.read(piece.point);
            d.loads.pieces.push_back(piece);
        }
        const auto pointValues = points.row(row);
        for (std::size_t k = 0; k < pointValues.size(); k += kPointValues) {
            Unpacker load(pointValues.subspan(k, kPointValues));
            core::SpanPoint point;
            point.at = load.next();
            load.read(point.force);
            load.read(point.moment);
            load.read(point.point);
            d.loads.points.push_back(point);
        }
        const auto fixedValues = fixedPieces.row(row);
        for (std::size_t k = 0; k < fixedValues.size(); k += kFixedPieceValues) {
            Unpacker load(fixedValues.subspan(k, kFixedPieceValues));
            core::SpanFixedPiece piece;
            piece.from = load.next();
            piece.to = load.next();
            load.read(piece.start);
            load.read(piece.end);
            load.read(piece.point);
            d.loads.fixedPieces.push_back(piece);
        }

        const std::int32_t typeIndex = nodeType[row];
        if (typeIndex < 0 || static_cast<std::size_t>(typeIndex) >= types.size()) {
            return tl::unexpected(value.errorAt("isoNodeType", CodecError::Kind::Inconsistent,
                                                "no element type " + std::to_string(typeIndex)));
        }
        d.isoNodes.type = types[static_cast<std::size_t>(typeIndex)];
        const auto nodeValues = isoNodes.row(row);
        d.isoNodes.count = static_cast<int>(nodeValues.size() / 3);
        Unpacker nodeReader(nodeValues);
        for (std::size_t k = 0; k < static_cast<std::size_t>(d.isoNodes.count); ++k) {
            nodeReader.read(d.isoNodes.x.at(k));
        }
        const auto isoValueRow = isoValues.row(row);
        d.isoValues.assign(isoValueRow.begin(), isoValueRow.end());

        beams[element].emplace(std::move(d));
        ++row;
    }
    return beams;
}

// --- Per node and per element vectors.

// The doubles that `append(values, item)` gives for each item; a large table is
// put away in pieces (REQ-038-14), never whole in memory twice.
template <typename Item, typename Append>
Json writeDoubles(const std::vector<Item>& items, std::size_t perItem, const Append& append)
{
    std::vector<double> values;
    if (std::endian::native != std::endian::little ||
        !blob::spills(items.size() * perItem * sizeof(double))) {
        values.reserve(items.size() * perItem);
        for (const Item& item : items) {
            append(values, item);
        }
        return writeBlob<double>(values);
    }
    const std::size_t most = BlobSpill::kPiece / (perItem * sizeof(double));
    values.reserve(most * perItem);
    std::size_t at = 0;
    return BlobSpill::current()->put(blobSubtype<double>(), [&] {
        values.clear();
        for (const std::size_t end = std::min(items.size(), at + most); at < end; ++at) {
            append(values, items[at]);
        }
        return std::span<const std::uint8_t>(reinterpret_cast<const std::uint8_t*>(values.data()),
                                             values.size() * sizeof(double));
    });
}

Json writeVectors3(const std::vector<Eigen::Vector3d>& vectors)
{
    return writeDoubles(vectors, 3, [](std::vector<double>& values, const Eigen::Vector3d& v) {
        values.insert(values.end(), {v.x(), v.y(), v.z()});
    });
}

// A vector of `count` entries (or none, for the optional ones).
Decoded<std::vector<double>> sizedAt(const JsonReader& object, std::string_view key,
                                     std::size_t count, std::size_t width, bool mayBeEmpty)
{
    FEM_IO_ASSIGN(values, blobAt<double>(object, key));
    if (values.size() != count * width && !(mayBeEmpty && values.empty())) {
        return tl::unexpected(object.errorAt(key, CodecError::Kind::Inconsistent,
                                             std::to_string(values.size() / width) +
                                                 " values for " + std::to_string(count) +
                                                 " entries of the mesh"));
    }
    return values;
}

Decoded<std::vector<Eigen::Vector3d>> vectors3At(const JsonReader& object, std::string_view key,
                                                 std::size_t count)
{
    FEM_IO_ASSIGN(values, sizedAt(object, key, count, 3, true));
    std::vector<Eigen::Vector3d> vectors;
    vectors.reserve(values.size() / 3);
    for (std::size_t i = 0; i + 2 < values.size(); i += 3) {
        vectors.emplace_back(values[i], values[i + 1], values[i + 2]);
    }
    return vectors;
}

// REQ-024-22 (design 024 §5.6): a 2D tensor as doubles xx, yy, xy, zz.
constexpr std::size_t kPlaneSize = 4;

void appendTensor(std::vector<double>& values, const core::PlaneTensor& t)
{
    values.insert(values.end(), {t.xx, t.yy, t.xy, t.zz});
}

core::PlaneTensor planeTensorAt(const double* values)
{
    return {.xx = values[0], .yy = values[1], .xy = values[2], .zz = values[3]};
}

// REQ-025-26 (design 025 §5.5): a 3D tensor as doubles xx, yy, zz, xy, yz,
// zx.
constexpr std::size_t kSolidSize = 6;

void appendTensor(std::vector<double>& values, const core::SolidTensor& t)
{
    values.insert(values.end(), {t.xx, t.yy, t.zz, t.xy, t.yz, t.zx});
}

core::SolidTensor solidTensorAt(const double* values)
{
    return {.xx = values[0],
            .yy = values[1],
            .zz = values[2],
            .xy = values[3],
            .yz = values[4],
            .zx = values[5]};
}

// REQ-035-14 (version 16): the forces of a shell, or its generalized strains,
// as doubles nxx, nyy, nxy, mxx, myy, mxy, vxz, vyz.
constexpr std::size_t kShellSize = 8;

void appendTensor(std::vector<double>& values, const core::ShellTensor& t)
{
    values.insert(values.end(), {t.nxx, t.nyy, t.nxy, t.mxx, t.myy, t.mxy, t.vxz, t.vyz});
}

core::ShellTensor shellTensorAt(const double* values)
{
    return {.nxx = values[0],
            .nyy = values[1],
            .nxy = values[2],
            .mxx = values[3],
            .myy = values[4],
            .mxy = values[5],
            .vxz = values[6],
            .vyz = values[7]};
}

// REQ-028-24 (version 12, ADR 0027): the values at the nodes of each
// element, as the table holds them: "offsets" (per element, its first node,
// and one more), "stress" and "strain" (per element node, in the local order
// of the element's nodes) and "centroid" (per element), each tensor as its
// doubles.
template <class Tensor>
Json writeTensorTable(const core::ElementTensors<Tensor>& table)
{
    const std::vector<std::uint64_t> offsets(table.offsets.begin(), table.offsets.end());
    const auto doublesOf = [](const std::vector<Tensor>& tensors) {
        return writeDoubles(
            tensors, sizeof(Tensor) / sizeof(double),
            [](std::vector<double>& values, const Tensor& t) { appendTensor(values, t); });
    };
    return {{"offsets", writeBlob<std::uint64_t>(offsets)},
            {"stress", doublesOf(table.stress)},
            {"strain", doublesOf(table.strain)},
            {"centroid", doublesOf(table.centroidStress)}};
}

// The table of `value`, over every element of `mesh`: each element has no
// values, or, if of `dimension`, one per node of its type.
template <class Tensor>
Decoded<core::ElementTensors<Tensor>>
readTensorTable(const JsonReader& value, const core::Mesh& mesh, int dimension, std::size_t size,
                Tensor (*tensorAt)(const double*))
{
    const auto elements = static_cast<std::size_t>(mesh.elementCount());
    FEM_IO_ASSIGN(offsets, blobAt<std::uint64_t>(value, "offsets", elements + 1));
    if (offsets.front() != 0) {
        return tl::unexpected(value.errorAt("offsets", Kind::Inconsistent, "must start at 0"));
    }
    for (std::size_t e = 0; e < elements; ++e) {
        const std::uint64_t first = offsets[e];
        const std::uint64_t next = offsets[e + 1];
        const core::ElementTypeInfo& info =
            core::elementTypeInfo(mesh.elementType(static_cast<core::ElementIndex>(e)));
        const auto nodes = static_cast<std::uint64_t>(info.nodeCount);
        if (next < first ||
            (next != first && (info.dimension != dimension || next - first != nodes))) {
            return tl::unexpected(value.errorAt("offsets", Kind::Inconsistent,
                                                "element " + std::to_string(e) +
                                                    " must have no values or one per node"));
        }
    }
    const std::uint64_t total = offsets.back();
    if (total > std::numeric_limits<std::uint32_t>::max()) {
        return tl::unexpected(value.errorAt("offsets", Kind::Inconsistent, "too many values"));
    }
    const auto count = static_cast<std::size_t>(total);
    FEM_IO_ASSIGN(stress, blobAt<double>(value, "stress", size * count));
    FEM_IO_ASSIGN(strain, blobAt<double>(value, "strain", size * count));
    FEM_IO_ASSIGN(centroid, blobAt<double>(value, "centroid", size * elements));
    core::ElementTensors<Tensor> table;
    table.offsets.reserve(offsets.size());
    for (const std::uint64_t offset : offsets) {
        table.offsets.push_back(static_cast<std::uint32_t>(offset));
    }
    const auto tensorsOf = [&](const std::vector<double>& values, std::size_t n) {
        std::vector<Tensor> tensors;
        tensors.reserve(n);
        for (std::size_t k = 0; k < n; ++k) {
            tensors.push_back(tensorAt(values.data() + (size * k)));
        }
        return tensors;
    };
    table.stress = tensorsOf(stress, count);
    table.strain = tensorsOf(strain, count);
    table.centroidStress = tensorsOf(centroid, elements);
    return table;
}

// The 2D results, the spring forces and the plane state: absent when empty
// (results of bars only, and those of version 7).
// Each is written only when it holds something: a model of bars, whose
// result has these vectors filled with zeros (or -1), gives the same file as
// before version 8.
void writePlaneResults(Json& object, const core::StaticResult& result)
{
    const auto nonZero = [](const std::vector<Eigen::Vector3d>& vectors) {
        return std::ranges::any_of(vectors,
                                   [](const Eigen::Vector3d& v) { return !v.isZero(0.0); });
    };
    if (result.planes.any()) {
        object["planes"] = writeTensorTable(result.planes);
    }
    if (std::ranges::any_of(result.planeGroup, [](std::int32_t g) { return g >= 0; })) {
        object["planeGroup"] = writeBlob<std::int32_t>(result.planeGroup);
    }
    if (nonZero(result.springForces)) {
        object["springForces"] = writeVectors3(result.springForces);
    }
    if (nonZero(result.springMoments)) {
        object["springMoments"] = writeVectors3(result.springMoments);
    }
    if (result.planeState) {
        object["planeState"] = writeEnum(*result.planeState);
    }
}

Decoded<void> readPlaneResults(const JsonReader& value, const core::Mesh& mesh,
                               core::StaticResult& result)
{
    const auto nodes = static_cast<std::size_t>(mesh.nodeCount());
    const auto elements = static_cast<std::size_t>(mesh.elementCount());
    if (value.has("planes")) {
        FEM_IO_ASSIGN(planes, value.at("planes"));
        FEM_IO_ASSIGN(table, readTensorTable(planes, mesh, 2, kPlaneSize, &planeTensorAt));
        result.planes = std::move(table);
    }
    if (value.has("planeGroup")) {
        FEM_IO_ASSIGN(group, blobAt<std::int32_t>(value, "planeGroup", elements));
        result.planeGroup = std::move(group);
    }
    if (value.has("springForces")) {
        FEM_IO_ASSIGN(forces, vectors3At(value, "springForces", nodes));
        result.springForces = std::move(forces);
    }
    if (value.has("springMoments")) {
        FEM_IO_ASSIGN(moments, vectors3At(value, "springMoments", nodes));
        result.springMoments = std::move(moments);
    }
    if (value.has("planeState")) {
        FEM_IO_ASSIGN(state, value.at("planeState"));
        FEM_IO_ASSIGN(planeState, state.enumeration<core::PlaneState>());
        result.planeState = planeState;
    }
    return {};
}

// The 3D results, their groups and the solver report: each only when it
// holds something, so that results without 3D elements (and those of
// version 8) give the same file as before version 9. The report goes with
// the 3D results only: every analysis fills it, and a model of bars must
// keep writing the file of version 8.
void writeSolidResults(Json& object, const core::StaticResult& result)
{
    const bool anySolid = result.solids.any();
    if (anySolid) {
        object["solids"] = writeTensorTable(result.solids);
    }
    if (std::ranges::any_of(result.solidGroup, [](std::int32_t g) { return g >= 0; })) {
        object["solidGroup"] = writeBlob<std::int32_t>(result.solidGroup);
    }
    const core::StaticResult::SolverReport& report = result.solver;
    if (anySolid && report.dofs > 0) {
        object["solver"] = {{"iterative", report.iterative},
                            {"dofs", report.dofs},
                            {"iterations", report.iterations},
                            {"residual", writeNumber(report.residual)},
                            {"assembly", writeNumber(report.assembly)},
                            {"factorization", writeNumber(report.factorization)},
                            {"solution", writeNumber(report.solution)},
                            {"recovery", writeNumber(report.recovery)}};
        // REQ-038-11 (version 19): each only when it says something.
        Json& solver = object["solver"];
        if (!report.device.empty()) {
            solver["device"] = report.device;
        }
        if (!report.fallback.empty()) {
            solver["fallback"] = report.fallback;
        }
        if (report.threads > 0) {
            solver["threads"] = report.threads;
        }
        if (report.factorBytes > 0) {
            solver["factorBytes"] = report.factorBytes;
        }
    }
}

Decoded<double> reportNumberAt(const JsonReader& object, std::string_view key)
{
    FEM_IO_ASSIGN(field, object.at(key));
    FEM_IO_ASSIGN(number, field.number());
    if (!std::isfinite(number) || number < 0.0) {
        return tl::unexpected(
            object.errorAt(key, Kind::Inconsistent, "a finite non-negative number"));
    }
    return number;
}

Decoded<void> readSolidResults(const JsonReader& value, const core::Mesh& mesh,
                               core::StaticResult& result)
{
    const auto elements = static_cast<std::size_t>(mesh.elementCount());
    if (value.has("solids")) {
        FEM_IO_ASSIGN(solids, value.at("solids"));
        FEM_IO_ASSIGN(table, readTensorTable(solids, mesh, 3, kSolidSize, &solidTensorAt));
        result.solids = std::move(table);
    }
    if (value.has("solidGroup")) {
        FEM_IO_ASSIGN(group, blobAt<std::int32_t>(value, "solidGroup", elements));
        result.solidGroup = std::move(group);
    }
    if (value.has("solver")) {
        FEM_IO_ASSIGN(solver, value.at("solver"));
        core::StaticResult::SolverReport& report = result.solver;
        FEM_IO_ASSIGN(iterativeValue, solver.at("iterative"));
        FEM_IO_ASSIGN(iterative, iterativeValue.boolean());
        FEM_IO_ASSIGN(dofsValue, solver.at("dofs"));
        FEM_IO_ASSIGN(dofs, dofsValue.integer<std::int64_t>());
        FEM_IO_ASSIGN(iterationsValue, solver.at("iterations"));
        FEM_IO_ASSIGN(iterations, iterationsValue.integer<int>());
        if (dofs < 0 || iterations < 0) {
            return tl::unexpected(
                solver.error(Kind::Inconsistent, "non-negative dofs and iterations"));
        }
        FEM_IO_ASSIGN(residual, reportNumberAt(solver, "residual"));
        FEM_IO_ASSIGN(assembly, reportNumberAt(solver, "assembly"));
        FEM_IO_ASSIGN(factorization, reportNumberAt(solver, "factorization"));
        FEM_IO_ASSIGN(solution, reportNumberAt(solver, "solution"));
        FEM_IO_ASSIGN(recovery, reportNumberAt(solver, "recovery"));
        report.iterative = iterative;
        report.dofs = dofs;
        report.iterations = iterations;
        report.residual = residual;
        report.assembly = assembly;
        report.factorization = factorization;
        report.solution = solution;
        report.recovery = recovery;
        for (const auto& [key, text] :
             {std::pair{"device", &report.device}, std::pair{"fallback", &report.fallback}}) {
            if (solver.has(key)) {
                FEM_IO_ASSIGN(textValue, solver.at(key));
                FEM_IO_ASSIGN(read, textValue.string());
                *text = read;
            }
        }
        if (solver.has("threads")) {
            FEM_IO_ASSIGN(threadsValue, solver.at("threads"));
            FEM_IO_ASSIGN(threads, threadsValue.integer<int>());
            report.threads = threads;
        }
        if (solver.has("factorBytes")) {
            FEM_IO_ASSIGN(bytesValue, solver.at("factorBytes"));
            FEM_IO_ASSIGN(bytes, bytesValue.integer<std::int64_t>());
            report.factorBytes = bytes;
        }
        if (report.threads < 0 || report.factorBytes < 0) {
            return tl::unexpected(
                solver.error(Kind::Inconsistent, "non-negative threads and memory"));
        }
    }
    return {};
}

// REQ-035-14 (version 16): the axes of a shell as doubles: its x, its normal.
constexpr std::size_t kFrameSize = 6;

// The forces and strains of the shells, their groups, thicknesses and axes:
// all absent in a result without shells.
void writeShellResults(Json& object, const core::StaticResult& result)
{
    if (!result.shells.any()) {
        return;
    }
    object["shells"] = writeTensorTable(result.shells);
    object["shellGroup"] = writeBlob<std::int32_t>(result.shellGroup);
    object["shellThickness"] = writeBlob<double>(result.shellThickness);
    std::vector<double> frames;
    frames.reserve(kFrameSize * result.shellFrames.size());
    for (const core::ShellFrame& frame : result.shellFrames) {
        frames.insert(frames.end(), {frame.x.x(), frame.x.y(), frame.x.z(), frame.normal.x(),
                                     frame.normal.y(), frame.normal.z()});
    }
    object["shellFrames"] = writeBlob<double>(frames);
}

// Whether the axes are unit vectors square to each other.
bool isFrame(const core::ShellFrame& frame)
{
    constexpr double kTolerance = 1e-6;
    // Written so that NaN is not.
    return std::abs(frame.x.norm() - 1.0) <= kTolerance &&
           std::abs(frame.normal.norm() - 1.0) <= kTolerance &&
           std::abs(frame.x.dot(frame.normal)) <= kTolerance;
}

Decoded<void> readShellResults(const JsonReader& value, const core::Mesh& mesh,
                               core::StaticResult& result)
{
    if (!value.has("shells")) {
        return {};
    }
    const auto elements = static_cast<std::size_t>(mesh.elementCount());
    FEM_IO_ASSIGN(shells, value.at("shells"));
    FEM_IO_ASSIGN(table, readTensorTable(shells, mesh, 2, kShellSize, &shellTensorAt));
    FEM_IO_ASSIGN(group, blobAt<std::int32_t>(value, "shellGroup", elements));
    FEM_IO_ASSIGN(thickness, blobAt<double>(value, "shellThickness", elements));
    FEM_IO_ASSIGN(axes, blobAt<double>(value, "shellFrames", kFrameSize * elements));
    std::vector<core::ShellFrame> frames;
    frames.reserve(elements);
    for (std::size_t e = 0; e < elements; ++e) {
        const double* at = axes.data() + (kFrameSize * e);
        frames.push_back({.x = Eigen::Vector3d(at[0], at[1], at[2]),
                          .normal = Eigen::Vector3d(at[3], at[4], at[5])});
        if (table.count(static_cast<core::ElementIndex>(e)) == 0) {
            continue;
        }
        if (!std::isfinite(thickness[e]) || !(thickness[e] > 0.0)) {
            return tl::unexpected(value.errorAt("shellThickness", Kind::Inconsistent,
                                                "element " + std::to_string(e) +
                                                    " must have a finite positive thickness"));
        }
        if (!isFrame(frames.back())) {
            return tl::unexpected(value.errorAt("shellFrames", Kind::Inconsistent,
                                                "the axes of element " + std::to_string(e) +
                                                    " are not unit vectors at right angles"));
        }
    }
    result.shells = std::move(table);
    result.shellGroup = std::move(group);
    result.shellThickness = std::move(thickness);
    result.shellFrames = std::move(frames);
    return {};
}

Json writeStatic(const core::StaticResult& result, ReferenceWriter& references, IsoWriter& isoBeams)
{
    Json applied = Json::array();
    for (int i = 0; i < 3; ++i) {
        applied.push_back(writeNumber(result.appliedForce(i)));
    }
    Json object{{"displacements", writeVectors3(result.displacements)},
                {"reactions", writeVectors3(result.reactions)},
                {"rotations", writeVectors3(result.rotations)},
                {"reactionMoments", writeVectors3(result.reactionMoments)},
                {"warping", writeBlob<double>(result.warping)},
                {"reactionBimoments", writeBlob<double>(result.reactionBimoments)},
                {"axialForce", writeBlob<double>(result.axialForce)},
                {"strain", writeBlob<double>(result.strain)},
                {"stress", writeBlob<double>(result.stress)},
                {"appliedForce", std::move(applied)},
                {"beams", writeBeams(result.beams, references, isoBeams)}};
    writePlaneResults(object, result);
    writeSolidResults(object, result);
    writeShellResults(object, result);
    return object;
}

Decoded<core::StaticResult> readStatic(const JsonReader& value, const SavedMesh& mesh,
                                       const Tables& tables)
{
    const auto nodes = static_cast<std::size_t>(mesh.mesh->nodeCount());
    const auto elements = static_cast<std::size_t>(mesh.mesh->elementCount());
    core::StaticResult result;
    result.mesh = mesh.mesh;
    FEM_IO_ASSIGN(displacements, vectors3At(value, "displacements", nodes));
    FEM_IO_ASSIGN(reactions, vectors3At(value, "reactions", nodes));
    FEM_IO_ASSIGN(rotations, vectors3At(value, "rotations", nodes));
    FEM_IO_ASSIGN(reactionMoments, vectors3At(value, "reactionMoments", nodes));
    FEM_IO_ASSIGN(warping, sizedAt(value, "warping", nodes, 1, true));
    FEM_IO_ASSIGN(reactionBimoments, sizedAt(value, "reactionBimoments", nodes, 1, true));
    FEM_IO_ASSIGN(axialForce, sizedAt(value, "axialForce", elements, 1, true));
    FEM_IO_ASSIGN(strain, sizedAt(value, "strain", elements, 1, true));
    FEM_IO_ASSIGN(stress, sizedAt(value, "stress", elements, 1, true));
    FEM_IO_ASSIGN(appliedValue, value.at("appliedForce"));
    FEM_IO_ASSIGN(applied, readVector3(appliedValue));
    FEM_IO_ASSIGN(beamsValue, value.at("beams"));
    FEM_IO_ASSIGN(hasValue, beamsValue.at("has"));
    FEM_IO_ASSIGN(hasFlags, hasValue.blob<std::uint8_t>());
    const std::size_t hasCount = hasFlags.size();
    // Without bars the vector is empty; otherwise one entry per element.
    FEM_IO_ASSIGN(beams, readBeams(beamsValue, hasCount == 0 ? 0 : elements, tables));
    result.displacements = std::move(displacements);
    result.reactions = std::move(reactions);
    result.rotations = std::move(rotations);
    result.reactionMoments = std::move(reactionMoments);
    result.warping = std::move(warping);
    result.reactionBimoments = std::move(reactionBimoments);
    result.axialForce = std::move(axialForce);
    result.strain = std::move(strain);
    result.stress = std::move(stress);
    result.appliedForce = applied;
    result.beams = std::move(beams);
    FEM_IO_TRY(readPlaneResults(value, *mesh.mesh, result));
    FEM_IO_TRY(readSolidResults(value, *mesh.mesh, result));
    FEM_IO_TRY(readShellResults(value, *mesh.mesh, result));
    return result;
}

// --- The modes, of the buckling and of the vibration (REQ-033-13).

// The number of a mode (its factor or frequency) under `key`, and its shape.
template <class Mode>
Json writeMode(std::string_view key, double number, const Mode& mode, ReferenceWriter& references,
               IsoWriter& isoBeams)
{
    Json object{{"displacements", writeVectors3(mode.displacements)},
                {"rotations", writeVectors3(mode.rotations)},
                {"warping", writeBlob<double>(mode.warping)},
                {"beams", writeBeams(mode.beams, references, isoBeams)}};
    object[std::string(key)] = writeNumber(number);
    return object;
}

// The shape of a mode; its number is read apart.
template <class Mode>
Decoded<Mode> readModeShape(const JsonReader& value, const core::Mesh& mesh, const Tables& tables)
{
    const auto nodes = static_cast<std::size_t>(mesh.nodeCount());
    const auto elements = static_cast<std::size_t>(mesh.elementCount());
    FEM_IO_ASSIGN(displacements, vectors3At(value, "displacements", nodes));
    FEM_IO_ASSIGN(rotations, vectors3At(value, "rotations", nodes));
    FEM_IO_ASSIGN(warping, sizedAt(value, "warping", nodes, 1, true));
    FEM_IO_ASSIGN(beamsValue, value.at("beams"));
    FEM_IO_ASSIGN(hasValue, beamsValue.at("has"));
    FEM_IO_ASSIGN(hasFlags, hasValue.blob<std::uint8_t>());
    const std::size_t hasCount = hasFlags.size();
    FEM_IO_ASSIGN(beams, readBeams(beamsValue, hasCount == 0 ? 0 : elements, tables));
    Mode mode;
    mode.displacements = std::move(displacements);
    mode.rotations = std::move(rotations);
    mode.warping = std::move(warping);
    mode.beams = std::move(beams);
    return mode;
}

Json writeModal(const core::ModalResult& result, ReferenceWriter& references, IsoWriter& isoBeams)
{
    Json modes = Json::array();
    for (const core::VibrationMode& mode : result.modes) {
        Json object = writeMode("frequency", mode.frequency, mode, references, isoBeams);
        object["participation"] = writeVectors3({mode.participation});
        object["effectiveMass"] = writeVectors3({mode.effectiveMass}); // NaN kept
        modes.push_back(std::move(object));
    }
    std::vector<std::uint8_t> roles;
    roles.reserve(result.roles.size());
    for (const core::ElementRole role : result.roles) {
        roles.push_back(static_cast<std::uint8_t>(role));
    }
    return {{"note", result.note},
            {"roles", writeBlob<std::uint8_t>(roles)},
            {"rigidModes", result.rigidModes},
            {"mass", writeNumber(result.mass)},
            {"centre", writeVectors3({result.centre})},
            {"modes", std::move(modes)}};
}

// The vector of three numbers at `key`, each one passing `valid`.
template <class Valid>
Decoded<Eigen::Vector3d> checkedVectorAt(const JsonReader& object, std::string_view key,
                                         Valid valid, std::string_view expected)
{
    FEM_IO_ASSIGN(values, blobAt<double>(object, key, 3));
    if (!std::ranges::all_of(values, valid)) {
        return tl::unexpected(object.errorAt(key, Kind::Inconsistent, std::string(expected)));
    }
    return Eigen::Vector3d(values[0], values[1], values[2]);
}

Decoded<core::ModalResult> readModal(const JsonReader& value, const core::Mesh& mesh,
                                     const Tables& tables)
{
    core::ModalResult result;
    FEM_IO_ASSIGN(note, value.at("note").and_then([](const JsonReader& r) { return r.string(); }));
    result.note = std::move(note);
    FEM_IO_ASSIGN(mass, value.at("mass").and_then([](const JsonReader& r) { return r.number(); }));
    if (!std::isfinite(mass) || mass < 0.0) {
        return tl::unexpected(
            value.errorAt("mass", Kind::Inconsistent, "expected a finite non-negative mass"));
    }
    result.mass = mass;
    FEM_IO_ASSIGN(centre, checkedVectorAt(
                              value, "centre", [](double x) { return std::isfinite(x); },
                              "expected finite coordinates"));
    result.centre = centre;

    FEM_IO_ASSIGN(modesValue, value.at("modes"));
    FEM_IO_ASSIGN(modes, modesValue.elements());
    result.modes.reserve(modes.size());
    for (const JsonReader& modeValue : modes) {
        FEM_IO_ASSIGN(frequency, modeValue.at("frequency").and_then([](const JsonReader& r) {
            return r.number();
        }));
        if (!std::isfinite(frequency) || frequency < 0.0) {
            return tl::unexpected(modeValue.errorAt("frequency", Kind::Inconsistent,
                                                    "expected a finite non-negative frequency"));
        }
        if (!result.modes.empty() && frequency < result.modes.back().frequency) {
            return tl::unexpected(modeValue.errorAt("frequency", Kind::Inconsistent,
                                                    "the frequencies are not in order"));
        }
        FEM_IO_ASSIGN(mode, readModeShape<core::VibrationMode>(modeValue, mesh, tables));
        mode.frequency = frequency;
        // NaN: a direction that is not a translation of the model.
        FEM_IO_ASSIGN(participation,
                      checkedVectorAt(
                          modeValue, "participation", [](double x) { return !std::isinf(x); },
                          "expected finite factors or nan"));
        FEM_IO_ASSIGN(effectiveMass, checkedVectorAt(
                                         modeValue, "effectiveMass",
                                         [](double x) { return !std::isinf(x) && !(x < 0.0); },
                                         "expected finite non-negative masses or nan"));
        mode.participation = participation;
        mode.effectiveMass = effectiveMass;
        result.modes.push_back(std::move(mode));
    }

    FEM_IO_ASSIGN(rigidModes, value.at("rigidModes").and_then([](const JsonReader& r) {
        return r.integer<int>();
    }));
    if (rigidModes < 0 || static_cast<std::size_t>(rigidModes) > result.modes.size()) {
        return tl::unexpected(value.errorAt("rigidModes", Kind::Inconsistent,
                                            std::to_string(rigidModes) + " rigid modes of " +
                                                std::to_string(result.modes.size())));
    }
    result.rigidModes = rigidModes;

    FEM_IO_ASSIGN(roles, blobAt<std::uint8_t>(value, "roles"));
    if (!roles.empty() && roles.size() != static_cast<std::size_t>(mesh.elementCount())) {
        return tl::unexpected(
            value.errorAt("roles", Kind::Inconsistent, "expected one role per element"));
    }
    result.roles.reserve(roles.size());
    for (const std::uint8_t role : roles) {
        if (role > static_cast<std::uint8_t>(core::ElementRole::Shell)) {
            return tl::unexpected(value.errorAt("roles", Kind::Inconsistent, "an unknown role"));
        }
        // Each role is of elements of one dimension.
        constexpr std::array<int, 6> kDimension{-1, 1, 1, 2, 3, 2};
        const auto e = static_cast<core::ElementIndex>(result.roles.size());
        if (role != 0 &&
            core::elementTypeInfo(mesh.elementType(e)).dimension != kDimension.at(role)) {
            return tl::unexpected(value.errorAt("roles", Kind::Inconsistent,
                                                "a role that the type of the element cannot have"));
        }
        result.roles.push_back(static_cast<core::ElementRole>(role));
    }
    return result;
}

// --- The transient analysis (REQ-034-17, version 15).
//
// Each instant is {"time", "state", "velocities", "accelerations"}, the state
// as of a static result. Much of it does not change in time (the offsets of
// the tensors, the groups, the section and the axes of the beams), and from
// the second instant on it is left out:
// - "same": the fields of "state" equal to the ones of the first instant, as
//   "field" or "field/part" (one level down), and absent from this "state";
// - "beamColumns": the columns of "state/beams/values" (of kBeamValues) that
//   differ from the first instant in some beam; "values" then has only those.

constexpr const char* kSame = "same";
constexpr const char* kBeamColumns = "beamColumns";

// The columns of `values` that differ from `first`, tables of the same rows.
std::vector<std::int32_t> changedColumns(std::span<const double> values,
                                         std::span<const double> first)
{
    std::vector<std::int32_t> columns;
    for (std::size_t c = 0; c < kBeamValues; ++c) {
        for (std::size_t k = c; k < values.size(); k += kBeamValues) {
            if (std::bit_cast<std::uint64_t>(values[k]) != std::bit_cast<std::uint64_t>(first[k])) {
                columns.push_back(static_cast<std::int32_t>(c));
                break;
            }
        }
    }
    return columns;
}

// Leaves in the state of `frame` only the fields that differ from `first`,
// the whole state of the first instant.
void leaveOutSame(Json& frame, const Json& first)
{
    Json& state = frame.at("state");
    std::vector<std::string> same;
    for (const auto& [field, before] : first.items()) {
        const auto now = state.find(field);
        if (now == state.end()) {
            continue;
        }
        if (*now == before) {
            state.erase(now);
            same.push_back(field);
        } else if (now->is_object() && before.is_object()) {
            for (const auto& [part, partBefore] : before.items()) {
                const auto partNow = now->find(part);
                if (partNow != now->end() && *partNow == partBefore) {
                    now->erase(partNow);
                    std::string path = field;
                    path += '/';
                    path += part;
                    same.push_back(std::move(path));
                }
            }
        }
    }
    if (!same.empty()) {
        frame[kSame] = same;
    }
}

// Leaves in the values of the beams of `frame` only the columns that differ
// from `first`.
void leaveOutColumns(Json& frame, const Json& first)
{
    Json& state = frame.at("state");
    const auto beams = state.find("beams");
    if (beams == state.end() || !beams->contains("values")) {
        return;
    }
    const Json& nowNode = beams->at("values");
    const Json& firstNode = first.at("beams").at("values");
    BlobSpill* spill = BlobSpill::current();
    const Json nowWhole = spill != nullptr ? spill->whole(nowNode) : Json();
    const Json firstWhole = spill != nullptr ? spill->whole(firstNode) : Json();
    const auto values = JsonReader(spill != nullptr ? nowWhole : nowNode).blob<double>();
    const auto before = JsonReader(spill != nullptr ? firstWhole : firstNode).blob<double>();
    if (!values || !before || values->size() != before->size()) {
        return;
    }
    const std::vector<std::int32_t> columns = changedColumns(*values, *before);
    if (columns.size() == kBeamValues) {
        return;
    }
    std::vector<double> changed;
    changed.reserve(values->size() / kBeamValues * columns.size());
    for (std::size_t row = 0; row < values->size(); row += kBeamValues) {
        for (const std::int32_t c : columns) {
            changed.push_back((*values)[row + static_cast<std::size_t>(c)]);
        }
    }
    frame[kBeamColumns] = writeBlob<std::int32_t>(columns);
    (*beams)["values"] = writeBlob<double>(changed);
}

// The fields of "same" put back into `state`, an object.
Decoded<void> putBackSame(const JsonReader& frame, const Json& first, Json& state)
{
    FEM_IO_ASSIGN(sameValue, frame.at(kSame));
    FEM_IO_ASSIGN(names, sameValue.elements());
    for (const JsonReader& nameValue : names) {
        FEM_IO_ASSIGN(name, nameValue.string());
        const Json* source = &first;
        Json* target = &state;
        std::string key = name;
        if (const std::size_t slash = name.find('/'); slash != std::string::npos) {
            const std::string field = name.substr(0, slash);
            const auto from = first.find(field);
            const auto to = state.find(field);
            source = from != first.end() && from->is_object() ? &*from : nullptr;
            target = to != state.end() && to->is_object() ? &*to : nullptr;
            key = name.substr(slash + 1);
        }
        if (source == nullptr || target == nullptr || !source->contains(key) ||
            target->contains(key)) {
            return tl::unexpected(nameValue.error(
                Kind::Inconsistent, "\"" + name + "\" is not a field left out of this instant"));
        }
        (*target)[key] = source->at(key);
    }
    return {};
}

// The columns left out of the values of the beams put back into `state`.
Decoded<void> putBackColumns(const JsonReader& frame, const Json& first, Json& state)
{
    FEM_IO_ASSIGN(columnsValue, frame.at(kBeamColumns));
    FEM_IO_ASSIGN(columns, columnsValue.blob<std::int32_t>());
    for (std::size_t k = 0; k < columns.size(); ++k) {
        if (columns[k] < 0 || static_cast<std::size_t>(columns[k]) >= kBeamValues ||
            (k > 0 && columns[k] <= columns[k - 1])) {
            return tl::unexpected(
                columnsValue.error(Kind::Inconsistent, "expected increasing columns from 0 to " +
                                                           std::to_string(kBeamValues - 1)));
        }
    }
    // The first instant was read before this one: its beams are right.
    FEM_IO_ASSIGN(values, JsonReader(first.at("beams").at("values")).blob<double>());
    const std::size_t rows = values.size() / kBeamValues;
    FEM_IO_ASSIGN(stateValue, frame.at("state"));
    FEM_IO_ASSIGN(beamsValue, stateValue.at("beams"));
    FEM_IO_ASSIGN(changed, blobAt<double>(beamsValue, "values", rows * columns.size()));
    std::size_t next = 0;
    for (std::size_t row = 0; row < values.size(); row += kBeamValues) {
        for (const std::int32_t c : columns) {
            values[row + static_cast<std::size_t>(c)] = changed[next++];
        }
    }
    state.at("beams")["values"] = writeBlob<double>(values);
    return {};
}

Json writeTransient(const core::TransientResult& result, ReferenceWriter& references,
                    IsoWriter& isoBeams)
{
    Json frames = Json::array();
    for (const core::TransientFrame& instant : result.frames) {
        Json frame{{"time", writeNumber(instant.time)},
                   {"state", writeStatic(instant.state, references, isoBeams)},
                   {"velocities", writeVectors3(instant.velocities)},
                   {"accelerations", writeVectors3(instant.accelerations)}};
        if (!frames.empty()) {
            const Json& first = frames.front().at("state");
            leaveOutSame(frame, first);
            leaveOutColumns(frame, first);
        }
        frames.push_back(std::move(frame));
    }
    Json damping{{"alpha", writeNumber(result.damping.alpha)},
                 {"beta", writeNumber(result.damping.beta)}};
    if (result.damping.ratio) {
        damping["ratio"] = writeNumber(*result.damping.ratio);
    }
    return {{"note", result.note},
            {"step", writeNumber(result.step)},
            {"steps", result.steps},
            {"modes", result.modes},
            {"groundMotion", result.groundMotion},
            {"damping", std::move(damping)},
            {"peak",
             {{"value", writeNumber(result.peak.value)},
              {"node", result.peak.node},
              {"direction", result.peak.direction},
              {"time", writeNumber(result.peak.time)}}},
            {"frames", std::move(frames)}};
}

// An integer from `low` to `high`.
template <std::integral T>
Decoded<T> integerWithin(const JsonReader& object, std::string_view key, T low, T high)
{
    FEM_IO_ASSIGN(field, object.at(key));
    FEM_IO_ASSIGN(number, field.integer<T>());
    if (number < low || number > high) {
        return tl::unexpected(field.error(Kind::Inconsistent, "expected an integer from " +
                                                                  std::to_string(low) + " to " +
                                                                  std::to_string(high)));
    }
    return number;
}

// One finite vector per node.
Decoded<std::vector<Eigen::Vector3d>> motionAt(const JsonReader& object, std::string_view key,
                                               std::size_t nodes)
{
    FEM_IO_ASSIGN(vectors, vectors3At(object, key, nodes));
    if (vectors.size() != nodes ||
        !std::ranges::all_of(vectors, [](const Eigen::Vector3d& v) { return v.allFinite(); })) {
        return tl::unexpected(
            object.errorAt(key, Kind::Inconsistent, "expected a finite vector per node"));
    }
    return vectors;
}

// `first`: the state of the first instant; none for itself.
Decoded<core::TransientFrame> readFrame(const JsonReader& value, const Json* first,
                                        const SavedMesh& mesh, const Tables& tables)
{
    const auto nodes = static_cast<std::size_t>(mesh.mesh->nodeCount());
    core::TransientFrame frame;
    FEM_IO_ASSIGN(time, reportNumberAt(value, "time"));
    frame.time = time;
    FEM_IO_ASSIGN(stateValue, value.at("state"));
    const bool columns = value.has(kBeamColumns);
    const bool same = value.has(kSame);
    Json whole;
    if (columns || same) {
        if (first == nullptr) {
            return tl::unexpected(
                value.error(Kind::Inconsistent, "the first instant must be whole"));
        }
        if (!stateValue.value().is_object()) {
            return tl::unexpected(stateValue.error(Kind::WrongType, "expected an object"));
        }
        whole = stateValue.value();
        if (columns) {
            FEM_IO_TRY(putBackColumns(value, *first, whole));
        }
        if (same) {
            FEM_IO_TRY(putBackSame(value, *first, whole));
        }
    }
    // Whole again, it is read as any other; its errors keep their place.
    const JsonReader state = columns || same ? JsonReader(whole, stateValue.pointer()) : stateValue;
    FEM_IO_ASSIGN(read, readStatic(state, mesh, tables));
    frame.state = std::move(read);
    if (!std::ranges::all_of(frame.state.displacements,
                             [](const Eigen::Vector3d& v) { return v.allFinite(); })) {
        return tl::unexpected(
            stateValue.errorAt("displacements", Kind::Inconsistent, "expected finite numbers"));
    }
    FEM_IO_ASSIGN(velocities, motionAt(value, "velocities", nodes));
    FEM_IO_ASSIGN(accelerations, motionAt(value, "accelerations", nodes));
    frame.velocities = std::move(velocities);
    frame.accelerations = std::move(accelerations);
    return frame;
}

Decoded<core::TransientPeak> readPeak(const JsonReader& value, const core::Mesh& mesh)
{
    core::TransientPeak peak;
    FEM_IO_ASSIGN(number,
                  value.at("value").and_then([](const JsonReader& r) { return r.number(); }));
    if (!std::isfinite(number)) {
        return tl::unexpected(
            value.errorAt("value", Kind::Inconsistent, "expected a finite displacement"));
    }
    peak.value = number;
    // -1: none (a result without instants).
    FEM_IO_ASSIGN(node, integerWithin<core::NodeIndex>(value, "node", -1, mesh.nodeCount() - 1));
    peak.node = node;
    FEM_IO_ASSIGN(direction, integerWithin<int>(value, "direction", 0, 2));
    peak.direction = direction;
    FEM_IO_ASSIGN(time, reportNumberAt(value, "time"));
    peak.time = time;
    return peak;
}

Decoded<core::TransientResult> readTransient(const JsonReader& value, const SavedMesh& mesh,
                                             const Tables& tables)
{
    core::TransientResult result;
    FEM_IO_ASSIGN(note, value.at("note").and_then([](const JsonReader& r) { return r.string(); }));
    result.note = std::move(note);
    FEM_IO_ASSIGN(step, reportNumberAt(value, "step"));
    result.step = step;
    FEM_IO_ASSIGN(steps, integerWithin<std::int64_t>(value, "steps", 0, core::kMaxTimeSteps));
    result.steps = steps;
    FEM_IO_ASSIGN(modes, integerWithin<int>(value, "modes", 0, core::kMaxFrequencies));
    result.modes = modes;
    FEM_IO_ASSIGN(groundMotion, value.at("groundMotion").and_then([](const JsonReader& r) {
        return r.boolean();
    }));
    result.groundMotion = groundMotion;
    FEM_IO_ASSIGN(damping, value.at("damping"));
    FEM_IO_ASSIGN(alpha, reportNumberAt(damping, "alpha"));
    FEM_IO_ASSIGN(beta, reportNumberAt(damping, "beta"));
    result.damping = {.alpha = alpha, .beta = beta};
    if (damping.has("ratio")) {
        FEM_IO_ASSIGN(ratio, reportNumberAt(damping, "ratio"));
        result.damping.ratio = ratio;
    }
    FEM_IO_ASSIGN(peakValue, value.at("peak"));
    FEM_IO_ASSIGN(peak, readPeak(peakValue, *mesh.mesh));
    result.peak = peak;

    FEM_IO_ASSIGN(framesValue, value.at("frames"));
    FEM_IO_ASSIGN(frames, framesValue.elements());
    result.frames.reserve(frames.size());
    const Json* first = nullptr;
    for (const JsonReader& frameValue : frames) {
        FEM_IO_ASSIGN(frame, readFrame(frameValue, first, mesh, tables));
        if (!result.frames.empty() && frame.time <= result.frames.back().time) {
            return tl::unexpected(
                frameValue.errorAt("time", Kind::Inconsistent, "the times do not increase"));
        }
        result.frames.push_back(std::move(frame));
        if (first == nullptr) {
            first = &frameValue.value().at("state");
        }
    }
    return result;
}

} // namespace

Json writeResult(const setup::AnalysisResult& result, std::size_t meshIndex)
{
    ReferenceWriter references;
    IsoWriter isoBeams(references);

    Json warnings = Json::array();
    for (const setup::BuildIssue& issue : result.warnings) {
        Json warning{{"severity", writeEnum(issue.severity)},
                     {"kind", writeEnum(issue.kind)},
                     {"detail", issue.detail}};
        if (issue.item) {
            warning["item"] = static_cast<std::uint64_t>(*issue.item);
        }
        warnings.push_back(std::move(warning));
    }

    Json object{{"item", static_cast<std::uint64_t>(result.item)},
                {"mesh", meshIndex},
                {"settings", writeAnalysisSettings(result.settings)},
                {"warnings", std::move(warnings)},
                {"supported", writeBlob<std::int32_t>(result.supported)}};
    std::visit(Overloaded{[&](const core::StaticResult& r) {
                              object["static"] = writeStatic(r, references, isoBeams);
                          },
                          [&](const core::SecondOrderResult& r) {
                              object["secondOrder"] = {
                                  {"result", writeStatic(r.result, references, isoBeams)},
                                  {"iterations", r.iterations},
                                  {"change", writeNumber(r.change)}};
                          },
                          [&](const core::BucklingResult& r) {
                              Json modes = Json::array();
                              for (const core::BucklingMode& mode : r.modes) {
                                  modes.push_back(
                                      writeMode("factor", mode.factor, mode, references, isoBeams));
                              }
                              object["buckling"] = {{"note", r.note}, {"modes", std::move(modes)}};
                          },
                          [&](const core::ModalResult& r) {
                              object["modal"] = writeModal(r, references, isoBeams);
                          },
                          [&](const core::TransientResult& r) {
                              object["transient"] = writeTransient(r, references, isoBeams);
                          }},
               result.data);
    // The tables last: the beams fill them.
    object["references"] = references.write();
    object["isoBeams"] = isoBeams.write();
    return object;
}

Decoded<setup::AnalysisResult> readResult(const JsonReader& value,
                                          std::span<const SavedMesh> meshes)
{
    setup::AnalysisResult result;
    FEM_IO_ASSIGN(item, value.at("item").and_then(
                            [](const JsonReader& r) { return r.integer<std::uint64_t>(); }));
    if (item == 0) {
        return tl::unexpected(
            value.errorAt("item", CodecError::Kind::Inconsistent, "id 0 is not used"));
    }
    result.item = setup::ItemId{item};
    FEM_IO_ASSIGN(meshIndex, value.at("mesh").and_then(
                                 [](const JsonReader& r) { return r.integer<std::uint64_t>(); }));
    if (meshIndex >= meshes.size()) {
        return tl::unexpected(
            value.errorAt("mesh", CodecError::Kind::Inconsistent, "no mesh with this index"));
    }
    const SavedMesh& mesh = meshes[static_cast<std::size_t>(meshIndex)];
    result.mesh = mesh.mesh;
    FEM_IO_ASSIGN(settingsValue, value.at("settings"));
    FEM_IO_ASSIGN(settings, readAnalysisSettings(settingsValue));
    result.settings = settings;

    FEM_IO_ASSIGN(warningsValue, value.at("warnings"));
    FEM_IO_ASSIGN(warnings, warningsValue.elements());
    for (const JsonReader& warning : warnings) {
        setup::BuildIssue issue;
        FEM_IO_ASSIGN(severity, warning.at("severity").and_then([](const JsonReader& r) {
            return r.enumeration<setup::Severity>();
        }));
        FEM_IO_ASSIGN(kind, warning.at("kind").and_then([](const JsonReader& r) {
            return r.enumeration<setup::IssueKind>();
        }));
        FEM_IO_ASSIGN(
            detail, warning.at("detail").and_then([](const JsonReader& r) { return r.string(); }));
        issue.severity = severity;
        issue.kind = kind;
        issue.detail = std::move(detail);
        if (warning.has("item")) {
            FEM_IO_ASSIGN(id, warning.at("item").and_then(
                                  [](const JsonReader& r) { return r.integer<std::uint64_t>(); }));
            issue.item = setup::ItemId{id};
        }
        result.warnings.push_back(std::move(issue));
    }

    FEM_IO_ASSIGN(supported, blobAt<std::int32_t>(value, "supported"));
    for (const std::int32_t node : supported) {
        if (node < 0 || node >= mesh.mesh->nodeCount()) {
            return tl::unexpected(
                value.errorAt("supported", CodecError::Kind::Inconsistent,
                              "node index " + std::to_string(node) + " outside the mesh"));
        }
    }
    result.supported = std::move(supported);

    Tables tables;
    FEM_IO_ASSIGN(referencesValue, value.at("references"));
    FEM_IO_ASSIGN(references, readReferences(referencesValue));
    tables.references = std::move(references);
    FEM_IO_ASSIGN(isoValue, value.at("isoBeams"));
    FEM_IO_ASSIGN(isoBeams, readIsoBeams(isoValue, tables.references));
    tables.isoBeams = std::move(isoBeams);

    const int kinds =
        static_cast<int>(value.has("static")) + static_cast<int>(value.has("secondOrder")) +
        static_cast<int>(value.has("buckling")) + static_cast<int>(value.has("modal")) +
        static_cast<int>(value.has("transient"));
    if (kinds != 1) {
        return tl::unexpected(
            value.error(CodecError::Kind::WrongType,
                        "expected one of static, secondOrder, buckling, modal and transient"));
    }
    if (value.has("static")) {
        FEM_IO_ASSIGN(staticValue, value.at("static"));
        FEM_IO_ASSIGN(data, readStatic(staticValue, mesh, tables));
        result.data = std::move(data);
    } else if (value.has("secondOrder")) {
        FEM_IO_ASSIGN(secondValue, value.at("secondOrder"));
        FEM_IO_ASSIGN(staticValue, secondValue.at("result"));
        FEM_IO_ASSIGN(data, readStatic(staticValue, mesh, tables));
        FEM_IO_ASSIGN(iterations, secondValue.at("iterations").and_then([](const JsonReader& r) {
            return r.integer<int>();
        }));
        FEM_IO_ASSIGN(change, secondValue.at("change").and_then(
                                  [](const JsonReader& r) { return r.number(); }));
        result.data = core::SecondOrderResult{
            .result = std::move(data), .iterations = iterations, .change = change};
    } else if (value.has("modal")) {
        FEM_IO_ASSIGN(modalValue, value.at("modal"));
        FEM_IO_ASSIGN(modal, readModal(modalValue, *mesh.mesh, tables));
        result.data = std::move(modal);
    } else if (value.has("transient")) {
        FEM_IO_ASSIGN(transientValue, value.at("transient"));
        FEM_IO_ASSIGN(transient, readTransient(transientValue, mesh, tables));
        result.data = std::move(transient);
    } else {
        FEM_IO_ASSIGN(bucklingValue, value.at("buckling"));
        core::BucklingResult buckling;
        FEM_IO_ASSIGN(note, bucklingValue.at("note").and_then(
                                [](const JsonReader& r) { return r.string(); }));
        buckling.note = std::move(note);
        FEM_IO_ASSIGN(modesValue, bucklingValue.at("modes"));
        FEM_IO_ASSIGN(modes, modesValue.elements());
        for (const JsonReader& modeValue : modes) {
            FEM_IO_ASSIGN(factor, modeValue.at("factor").and_then(
                                      [](const JsonReader& r) { return r.number(); }));
            FEM_IO_ASSIGN(mode, readModeShape<core::BucklingMode>(modeValue, *mesh.mesh, tables));
            mode.factor = factor;
            buckling.modes.push_back(std::move(mode));
        }
        result.data = std::move(buckling);
    }
    return result;
}

} // namespace fem::io::detail
