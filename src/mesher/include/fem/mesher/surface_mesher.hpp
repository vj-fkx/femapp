#pragma once

// Feature 027 (design §4, §5.4 to §5.8; ADR 0026): the surfaces and the
// skins of solids in Tri3 and Quad4, the faces meshed in their parameters
// but measured on them, the edges divided once for all, tied to the bars and
// to the swept solids that have nodes already. Without OpenCASCADE: the
// faces come as geom::ShellTopology. meshDrawing (drawing_mesher.hpp) joins
// them to the rest.

#include <fem/core/element_type.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/face_geometry.hpp>
#include <fem/mesher/mesh_progress.hpp>

#include <tl/expected.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace fem::mesher {

// A surface, or the skin of a solid of kind Surface, to mesh.
struct SurfaceItem
{
    geom::EntityId id{};
    const geom::ShellTopology* shell = nullptr;
    // REQ-027-12: the target size (> 0); else 1/20 of the diagonal of the
    // box of the shell.
    double size = 0.0;
    geom::RegionElement element = geom::RegionElement::Tri;
    geom::RegionMethod method = geom::RegionMethod::Free;
    // REQ-037-04: the skin of a solid to fill with tetrahedra. A face equal to
    // one of another item has the elements of the first volume with it.
    bool volume = false;
};

// REQ-027-24: a face of a swept solid with its mesh: the element faces on it
// (each 3 or 4 global nodes; a triangle has nodes[3] = -1).
struct SweptFace
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    geom::EntityId solid{};
    int index = -1;                          // the face of the solid
    const geom::TopoFace* face = nullptr;    // its geometry
    std::span<const geom::TopoEdge> edges{}; // the edges of the solid's shell
    std::vector<std::array<std::int32_t, 4>> elements{};
    // NOLINTEND(readability-redundant-member-init)
};

// What has nodes already (design §5.7): the bars and the swept solids.
struct SurfaceFixed
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    std::vector<geom::Vec3> nodes{}; // global 0..n-1
    // The node chains of the bars, each in order along its bar.
    std::vector<std::vector<std::int32_t>> bars{};
    std::vector<geom::EntityId> barEntities{}; // per chain, for the warnings; may be empty
    std::vector<SweptFace> sweptFaces{};
    // NOLINTEND(readability-redundant-member-init)
};

struct SurfaceOptions
{
    double tolerance = 1e-9; // of the drawing
    int threads = 0;         // 0: all cores
};

// REQ-027-19: why a Structured face was meshed Free.
enum class SurfaceFallback : std::uint8_t {
    Holes,
    TooFewCorners,
    TooManyCorners,
    UnequalSides,
    Poles,
    Inverted,
};

// REQ-027-20: why an item has no mesh.
enum class SurfaceFailure : std::uint8_t {
    Inverted,      // an element against the normal of the face
    Degenerate,    // the edges do not bound a domain in (u, v)
    TooManyPoints, // the face needs too many nodes
    Empty,         // no faces (no shell)
};

struct SurfaceLeftOut
{
    geom::EntityId id{};
    int face = -1; // the face that failed; -1: the whole item
    SurfaceFailure reason = SurfaceFailure::Degenerate;

    friend bool operator==(const SurfaceLeftOut&, const SurfaceLeftOut&) = default;
};

// REQ-027-26
struct SurfaceSummary
{
    geom::EntityId id{};
    // Structured when every face was; Free otherwise.
    geom::RegionMethod method = geom::RegionMethod::Free;
    std::array<int, core::kElementTypeCount> elementsByType{};
    double minAngle = 0.0;   // degrees, in 3D
    double minQuality = 0.0; // REQ-027-26: the least scaled Jacobian (023)
    int sweptFaces = 0;      // faces taken from a swept solid
    // NOLINTNEXTLINE(readability-redundant-member-init): GCC warns without it
    std::vector<std::pair<int, SurfaceFallback>> fellBack{}; // per face
};

// REQ-027-23 to 25: what the mesh does not tie.
struct SurfaceWarning
{
    enum class Kind : std::uint8_t {
        BarCrossing,  // a bar crosses a face or lies on it only in part
        Crossing,     // two surfaces cross away from their edges
        Overlap,      // two surfaces share a part of a face
        PartialSolid, // a surface touches a swept solid in part of a face
    };
    Kind kind = Kind::BarCrossing;
    geom::EntityId first{};  // the surface
    geom::EntityId second{}; // the bar, the other surface or the solid
    geom::Vec3 point = geom::Vec3::Zero();

    friend bool operator==(const SurfaceWarning&, const SurfaceWarning&) = default;
};

// The elements of face `face` of item `item` (into SurfaceMesh::types).
struct SurfaceFaceElements
{
    std::size_t item = 0;
    int face = -1;
    std::vector<std::int32_t> elements{}; // NOLINT(readability-redundant-member-init)
};

// REQ-035-06: the global nodes on edge `edge` of the shell of item `item`,
// from TopoEdge::first to last (a closed edge has its first node again at
// the end).
struct SurfaceEdgeNodes
{
    std::size_t item = 0;
    int edge = -1;
    std::vector<std::int32_t> nodes{}; // NOLINT(readability-redundant-member-init)
};

struct SurfaceMesh
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    // The new nodes: node k is the global node fixed.nodes.size() + k.
    std::vector<geom::Vec3> nodes{};
    std::vector<core::ElementType> types{}; // Tri3, Quad4
    // The global nodes of element e: connectivity[offsets[e] .. offsets[e + 1]),
    // counterclockwise about the normal of its face.
    std::vector<std::int32_t> connectivity{};
    std::vector<std::size_t> offsets{0};
    // The elements of item i: [firstElement[i], firstElement[i + 1]).
    std::vector<std::int32_t> firstElement{0};
    std::vector<SurfaceFaceElements> faces{}; // by item, then by face
    std::vector<SurfaceEdgeNodes> edges{};    // by item, then by edge; no poles
    std::vector<SurfaceSummary> summaries{};  // the items meshed, in order
    std::vector<SurfaceLeftOut> leftOut{};
    std::vector<SurfaceWarning> warnings{};
    // NOLINTEND(readability-redundant-member-init)
};

struct SurfaceError
{
    bool cancelled = true;
};

// REQ-027-12 to 24: the same for any number of threads. Reports the stage
// Surfaces (faces done of total) and 0 .. 1.
[[nodiscard]] tl::expected<SurfaceMesh, SurfaceError>
meshSurfaces(std::span<const SurfaceItem> items, const SurfaceFixed& fixed,
             const SurfaceOptions& options, const MeshProgress& progress = {});

} // namespace fem::mesher
