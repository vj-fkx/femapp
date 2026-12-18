#pragma once

// Feature 021 (design §4, §5.5, §5.7, §5.8) and 022 (design §5.9): the
// regions (free or structured) and the bars of a drawing as one conforming
// mesh; the path of the MESH command.

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/mesher/line_mesher.hpp>
#include <fem/mesher/mesh_progress.hpp>
#include <fem/mesher/transfinite_mesher.hpp>

#include <tl/expected.hpp>

#include <array>
#include <cstdint>
#include <vector>

namespace fem::mesher {

// The implicit move of the unordered_map of LineMeshOptions may throw (MSVC).
struct DrawingMeshOptions // NOLINT(bugprone-exception-escape)
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    // The bars (009); lines.defaults.length is also the size of the regions
    // (REQ-021-06). lines.entities and lines.threads are ignored: below.
    LineMeshOptions lines{};
    std::vector<geom::EntityId> entities{}; // all when empty
    // NOLINTEND(readability-redundant-member-init)
    int threads = 0; // 0: all cores
};

// REQ-021-16, REQ-022-19: a region border a node lies on.
struct BorderOrigin
{
    geom::EntityId region{};
    int side = -1; // structured: 0..3, from the first corner of the region; free: -1
    int loop = 0;  // free: the loop (0 the outer one)
    int edge = -1; // free: the edge of the loop; structured: -1
};

// The 009 map (elements: a region's are {region, 0}; nodes: the entities
// through each node, the regions and their border edges included), so that
// the app's users of LineMeshMap (010) take it as it is, and the borders.
struct DrawingMeshMap : LineMeshMap
{
    // Per node; empty off the region borders.
    std::vector<std::vector<BorderOrigin>> borders{}; // NOLINT(readability-redundant-member-init)
};

struct DrawingMeshReport
{
    LineMeshReport lines{};     // NOLINT(readability-redundant-member-init)
    RegionMeshReport regions{}; // NOLINT(readability-redundant-member-init)
    std::array<int, core::kElementTypeCount> elementsByType{};
    int nodes = 0;
    int elements = 0;
};

struct DrawingMeshResult
{
    core::Mesh mesh;
    DrawingMeshMap map;
    DrawingMeshReport report;
};

struct DrawingMeshError
{
    enum class Kind : std::uint8_t {
        Nothing,          // no bars, points or meshable regions (leftOut says why)
        Lines,            // the 009 error, in `lines`
        DivisionConflict, // REQ-021-10, in `conflicts`
        PartialContact,   // REQ-021-10, in `conflicts` (the point of contact)
        BarOffNode,       // REQ-021-11: `conflicts` {bar, region, point}
        Cancelled,
        Overlap, // REQ-022-14: `conflicts` {region, region, point}
    };
    Kind kind = Kind::Nothing;
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    LineMeshError lines{};
    std::vector<DivisionConflict> conflicts{};
    std::vector<std::pair<geom::EntityId, RegionLeftOut>> leftOut{};
    // NOLINTEND(readability-redundant-member-init)
};

// REQ-021-01 to 18, REQ-022-01 to 19: the regions (free or structured,
// Quad4 or Tri3) and the bars of `drawing` (or of `options.entities`) as one
// mesh, the nodes on the region borders shared with the neighbouring regions
// and the bars that run over them; the bars and points inside a free region
// are edges and nodes of its mesh.
[[nodiscard]] tl::expected<DrawingMeshResult, DrawingMeshError>
meshDrawing(const geom::Drawing& drawing, const DrawingMeshOptions& options,
            const MeshProgress& progress = {});

} // namespace fem::mesher
