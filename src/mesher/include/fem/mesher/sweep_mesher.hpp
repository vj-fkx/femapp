#pragma once

// Feature 026 (design §4, §5.2 to §5.7; ADR 0025): solids and regions swept
// into Hex8, Wedge6, Pyramid5 and Tet4, conforming across their whole common
// faces. meshDrawing (drawing_mesher.hpp) joins them to the rest.

#include <fem/core/element_type.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/sweep.hpp>
#include <fem/mesher/mesh_progress.hpp>

#include <tl/expected.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace fem::mesher {

// REQ-026-04, 11: why a solid or a swept region has no mesh. The numbers are
// part of the project format: only add.
enum class SweepLeftOut : std::uint8_t {
    NotSweepable = 0, // geom::SweepRefusal, one by one
    ModeNotAvailable = 1,
    ZeroSize = 2,
    DirectionInPlane = 3,
    AxisOutOfPlane = 4,
    AxisCrosses = 5,
    Failed = 6,
    SectionFailed = 7, // the 2D mesh of the section failed
    Inverted = 8,      // an element without a positive Jacobian
    SurfaceOnly = 9,   // REQ-027-13, 28: a solid of kind Surface (only its faces are meshed)
    // REQ-037-09: of a solid to fill with tetrahedra.
    SkinFailed = 10,       // a face of it could not be meshed
    SkinCrosses = 11,      // its skin cuts itself: a wall too thin for the size
    TetrahedraFailed = 12, // the inside could not be filled
};
[[nodiscard]] SweepLeftOut leftOutOf(geom::SweepRefusal refusal) noexcept;

// A solid or a swept region to mesh.
struct SweepItem
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    geom::EntityId id{};
    // One or more, in the order of preference. section.mesh has the element
    // (Quad: hexahedra, Tri: prisms), the method, and for a region its
    // divisions and corners.
    std::vector<geom::SweepShape> modes{};
    double size = 1.0; // the target size, already resolved (> 0)
    geom::LayerOptions layers{};
    // NOLINTEND(readability-redundant-member-init)
};

struct SweepOptions
{
    double tolerance = 1e-9; // of the drawing
    int threads = 0;         // 0: all cores
};

struct SweepSummary
{
    geom::EntityId id{};
    geom::SweepKind kind = geom::SweepKind::Extrusion;
    std::size_t mode = 0; // into SweepItem::modes
    int layers = 0;
    geom::RegionMethod section = geom::RegionMethod::Free; // how its section was meshed
    // A neighbour set its divisions, its element or its section.
    bool propagated = false;
    std::array<int, core::kElementTypeCount> elementsByType{};
    double minQuality = 0.0; // the least scaled Jacobian (023)
};

// The elements on face `face` of an item: each the element (into the mesh)
// and its local face, as core::elementFaces.
struct SweepFace
{
    std::size_t item = 0;
    int face = -1; // SweepShape: startFace, endFace or a wall part
    // NOLINTNEXTLINE(readability-redundant-member-init)
    std::vector<std::pair<std::int32_t, std::uint8_t>> elements{};
};

struct SweepMesh
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    std::vector<geom::Vec3> nodes{};
    std::vector<core::ElementType> types{};
    // The nodes of element e: connectivity[offsets[e] .. offsets[e + 1]).
    std::vector<std::int32_t> connectivity{};
    std::vector<std::size_t> offsets{0};
    // The elements of item i: [firstElement[i], firstElement[i + 1]), one
    // more than the items; an item left out has none.
    std::vector<std::int32_t> firstElement{0};
    std::vector<SweepFace> faces{};        // by item, then by face
    std::vector<SweepSummary> summaries{}; // the items meshed, in order
    std::vector<std::pair<geom::EntityId, SweepLeftOut>> leftOut{};
    // NOLINTEND(readability-redundant-member-init)
};

// REQ-026-15: why the whole mesh is refused.
struct SweepConflict
{
    enum class Kind : std::uint8_t {
        Overlap,        // the two share volume
        PartialContact, // they touch in part of a face
        Divisions,      // own divisions that differ on a common edge
        Modes,          // no modes whose meshes agree on the common face
    };
    Kind kind = Kind::Overlap;
    geom::EntityId first{};
    geom::EntityId second{};
    geom::Vec3 at = geom::Vec3::Zero();
};

struct SweepError
{
    bool cancelled = false;
    // Each pair once. NOLINTNEXTLINE(readability-redundant-member-init)
    std::vector<SweepConflict> conflicts{};
};

// REQ-026-06 to 15: the same for any number of threads. Reports the stage
// Solids (done of total) and 0 .. 1.
[[nodiscard]] tl::expected<SweepMesh, SweepError> meshSweeps(std::span<const SweepItem> items,
                                                             const SweepOptions& options,
                                                             const MeshProgress& progress = {});

} // namespace fem::mesher
