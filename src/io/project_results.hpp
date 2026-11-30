#pragma once

// Feature 014 (T06, design §5.2): the meshes of the project file and the
// line mesh map of feature 009. The results (T07) join them here.

#include "json_codec.hpp"

#include <fem/core/mesh.hpp>
#include <fem/mesher/line_mesher.hpp>
#include <fem/setup/analysis.hpp>

#include <cstddef>
#include <memory>
#include <optional>
#include <span>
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

// Feature 014 (T07, design §5.3): a result with its options, warnings,
// supported nodes and the index of its mesh in the file; the beams in
// columns, with the reference states in a table, each once by pointer.
// Whether it is current is the project's (T08).
[[nodiscard]] Json writeResult(const setup::AnalysisResult& result, std::size_t meshIndex);
// Every vector is checked against the mesh it names; the analysed state is
// left for the restore (design §5.4).
[[nodiscard]] Decoded<setup::AnalysisResult> readResult(const JsonReader& value,
                                                        std::span<const SavedMesh> meshes);

} // namespace fem::io::detail
