#pragma once

// Feature 014 (T06, design §5.2): the meshes of the project file and the
// line mesh map of feature 009. The results (T07) join them here.

#include "json_codec.hpp"

#include <fem/core/mesh.hpp>
#include <fem/mesher/line_mesher.hpp>

#include <cstddef>
#include <memory>
#include <optional>
#include <vector>

namespace fem::io::detail {

// A mesh of the file with its map; the map is null for an imported mesh.
struct SavedMesh
{
    std::shared_ptr<const core::Mesh> mesh;
    std::shared_ptr<const mesher::LineMeshMap> map;
};

// The meshes to write, each once by pointer: the current one and those the
// results were analysed on.
class MeshTable
{
public:
    // The index of `mesh` in the table, adding it the first time. The map
    // of the first addition is the one kept.
    std::size_t add(const std::shared_ptr<const core::Mesh>& mesh,
                    const std::shared_ptr<const mesher::LineMeshMap>& map);
    [[nodiscard]] std::optional<std::size_t> find(const core::Mesh* mesh) const;
    [[nodiscard]] const std::vector<SavedMesh>& meshes() const noexcept { return m_meshes; }

private:
    std::vector<SavedMesh> m_meshes;
};

// {"nodes", "blocks", "groups"} by the internal indices, and "map" when
// there is one.
[[nodiscard]] Json writeMesh(const core::Mesh& mesh, const mesher::LineMeshMap* map);
// Rebuilt by the MeshBuilder: the internal indices come back the same.
[[nodiscard]] Decoded<SavedMesh> readMesh(const JsonReader& value);

} // namespace fem::io::detail
