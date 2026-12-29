#pragma once

// Feature 021 (design §4, §5.5, §5.7, §5.8) and 022 (design §5.9): the
// regions (free or structured) and the bars of a drawing as one conforming
// mesh; the path of the MESH command.

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/mesher/line_mesher.hpp>
#include <fem/mesher/mesh_progress.hpp>
#include <fem/mesher/surface_mesher.hpp>
#include <fem/mesher/sweep_mesher.hpp>
#include <fem/mesher/tetra_mesher.hpp>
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
    // REQ-028-13, 14: Quadratic makes the 2D and 3D elements Tri6, Quad8,
    // Tet10, Hex20, Wedge15 and Pyramid13 (the MESH passes the drawing's).
    geom::ElementOrder order = geom::ElementOrder::Linear;
    // REQ-029-10: with Quadratic, Lagrange makes them Tri6, Quad9, Tet10,
    // Hex27, Wedge18 and Pyramid14 (the MESH passes the drawing's).
    geom::ElementFamily family = geom::ElementFamily::Serendipity;
};

// The 009 map (elements: a region's are {region, 0}; nodes: the entities
// through each node, the regions and their border edges included) with the
// borders (LineMeshMap::borders, feature 024 moved them there so that the
// app, the setup and the project files keep one map type).
struct DrawingMeshMap : LineMeshMap
{
};

// REQ-026-04, 16, 19: the solids and the swept regions; REQ-037-02, 13: and the
// solids of tetrahedra.
struct SweepReport
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    std::vector<SweepSummary> meshed{};
    std::vector<TetraSummary> tetrahedra{};
    std::vector<std::pair<geom::EntityId, SweepLeftOut>> leftOut{};
    std::vector<geom::EntityId> touching{}; // bars, points and regions that touch one, not tied
    // NOLINTEND(readability-redundant-member-init)
};

// REQ-027-26: a Structured face meshed Free.
struct SurfaceFellBack
{
    geom::EntityId id{};
    int face = -1;
    SurfaceFallback reason = SurfaceFallback::Holes;

    friend bool operator==(const SurfaceFellBack&, const SurfaceFellBack&) = default;
};

// REQ-027-20, 23 to 26: the surfaces and the solids of kind Surface.
struct SurfaceReport
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    std::vector<SurfaceSummary> meshed{};
    std::vector<SurfaceLeftOut> leftOut{};
    std::vector<SurfaceFellBack> fellBack{};
    std::vector<SurfaceWarning> warnings{};
    // NOLINTEND(readability-redundant-member-init)
};

struct DrawingMeshReport
{
    LineMeshReport lines{};     // NOLINT(readability-redundant-member-init)
    RegionMeshReport regions{}; // NOLINT(readability-redundant-member-init)
    SweepReport sweeps{};       // NOLINT(readability-redundant-member-init): 026
    SurfaceReport surfaces{};   // NOLINT(readability-redundant-member-init): 027
    std::array<int, core::kElementTypeCount> elementsByType{};
    int nodes = 0;
    int elements = 0;
    geom::ElementOrder order = geom::ElementOrder::Linear;         // REQ-028-17
    geom::ElementFamily family = geom::ElementFamily::Serendipity; // REQ-029-10, when quadratic
    int midNodes = 0;    // REQ-028-14: the nodes the elevation added
    int centreNodes = 0; // REQ-029-11: the face and element centres (Lagrange)
    // REQ-029-07: the higher-order nodes moved onto the geometry, the curved
    // edges sent back to the chord and the drawing items they lie on.
    int onGeometry = 0;
    int straightened = 0;
    std::vector<geom::EntityId> straightItems{}; // NOLINT(readability-redundant-member-init)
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
        Sweeps,  // REQ-026-15: `sweepConflicts`
    };
    Kind kind = Kind::Nothing;
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    LineMeshError lines{};
    std::vector<DivisionConflict> conflicts{};
    std::vector<std::pair<geom::EntityId, RegionLeftOut>> leftOut{};
    std::vector<SweepConflict> sweepConflicts{};
    std::vector<std::pair<geom::EntityId, SweepLeftOut>> sweepsLeftOut{}; // Nothing
    std::vector<SurfaceLeftOut> surfacesLeftOut{};                        // Nothing (027)
    // NOLINTEND(readability-redundant-member-init)
};

// REQ-021-01 to 18, REQ-022-01 to 19: the regions (free or structured,
// Quad4 or Tri3) and the bars of `drawing` (or of `options.entities`) as one
// mesh, the nodes on the region borders shared with the neighbouring regions
// and the bars that run over them; the bars and points inside a free region
// are edges and nodes of its mesh. REQ-026-01 to 16: and the solids and the
// swept regions, in 3D elements, not tied to the others. REQ-027-13, 21 to
// 26: and the surfaces and the skins of the solids of kind Surface, in Tri3
// and Quad4, on the nodes of the bars and of the swept solids they touch.
// REQ-037-01 to 09: and the solids of tetrahedra, on the nodes of all those.
[[nodiscard]] tl::expected<DrawingMeshResult, DrawingMeshError>
meshDrawing(const geom::Drawing& drawing, const DrawingMeshOptions& options,
            const MeshProgress& progress = {});

} // namespace fem::mesher
