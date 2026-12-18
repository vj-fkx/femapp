#pragma once

// Feature 021 (design §4, §5.3 to §5.6): the structured mesh of regions by
// transfinite interpolation. Two steps: the plan (corners, sides, shared
// sides, divisions and the nodes of the sides) and the grid of each region.
// meshDrawing (drawing_mesher.hpp) moves side nodes to the bars between
// the two steps (design §5.5).

#include <fem/core/element_type.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/region_corners.hpp>
#include <fem/mesher/mesh_progress.hpp>
#include <fem/mesher/region_mesh.hpp>

#include <tl/expected.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace fem::mesher {

// REQ-021-17, REQ-022-03, 10: why a region was left out (or, structured,
// fell back to the free mesh).
enum class RegionLeftOut : std::uint8_t {
    Holes,
    TooFewCorners,
    TooManyCorners,
    Inverted,
    Degenerate,    // 022: the free mesh could not triangulate it
    TooManyPoints, // 022: the free mesh went over its limit of points
};

struct RegionMeshSummary
{
    geom::EntityId region{};
    // Direction 1 (sides 0 and 2), direction 2 (sides 1 and 3; with three
    // sides, the base, side 1).
    std::array<int, 2> divisions{};
    int sides = 4;
    bool pickedCorners = false;
    bool cornersDropped = false; // REQ-021-23: picked corners off the loop
    bool propagated = false;     // REQ-021-09: raised by a neighbour
    // REQ-022-17: the method used, the elements and the least angle (degrees).
    geom::RegionMethod method = geom::RegionMethod::Structured;
    int elements = 0;
    double minAngle = 0.0;
};

struct RegionMeshReport
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    std::vector<RegionMeshSummary> meshed{};
    std::vector<std::pair<geom::EntityId, RegionLeftOut>> leftOut{};
    std::vector<geom::EntityId> unlinked{}; // REQ-021-12: bars and points inside a region
    std::vector<std::pair<geom::EntityId, geom::Vec3>> snapped{}; // REQ-021-11
    // REQ-022-03: the structured regions meshed free instead, and why.
    std::vector<std::pair<geom::EntityId, RegionLeftOut>> fellBack{};
    // NOLINTEND(readability-redundant-member-init)
};

struct TransfiniteOptions
{
    std::optional<double> size = std::nullopt; // the MESH size h; none: 1 division
    double tolerance = 1e-9;                   // of the drawing
    int threads = 0;                           // 0: all cores
    // 022 (design §5.7.4): the sides that a free Quad region shares (their
    // ends and middle); the direction class of each gets an even number of
    // divisions. NOLINTNEXTLINE(readability-redundant-member-init)
    std::vector<std::array<geom::Vec3, 3>> evenSides{};
};

// A side shared by the regions that run over it (design §5.3), with its
// nodes (design §5.5): nodes.front() and nodes.back() are its corners.
struct CanonicalSide
{
    geom::RegionSide side;
    std::vector<geom::Vec3> nodes{}; // NOLINT(readability-redundant-member-init)
    // The arc length of each node from side.start (0 .. side.length).
    std::vector<double> at{}; // NOLINT(readability-redundant-member-init)
    // Interior nodes already moved to a bar (design §5.5): not moved again.
    std::vector<bool> pulled{}; // NOLINT(readability-redundant-member-init)
};

struct PlannedRegion
{
    geom::EntityId id{};
    const geom::RegionEntity* region = nullptr; // in the drawing meshed
    // Side k of the region: the canonical side and whether the region walks
    // it from its end to its start.
    std::vector<std::pair<std::size_t, bool>> sides{}; // NOLINT(readability-redundant-member-init)
    RegionMeshSummary summary{};
    geom::RegionElement element = geom::RegionElement::Quad;
};

struct TransfinitePlan
{
    std::vector<CanonicalSide> sides{};   // NOLINT(readability-redundant-member-init)
    std::vector<PlannedRegion> regions{}; // NOLINT(readability-redundant-member-init)
    std::vector<std::pair<geom::EntityId, RegionLeftOut>>
        leftOut{}; // NOLINT(readability-redundant-member-init)
};

// REQ-021-10: own divisions that differ along a chain of sides.
struct DivisionConflict
{
    geom::EntityId first{};
    geom::EntityId second{};
    geom::Vec3 at = geom::Vec3::Zero(); // a point of the side that ties them
};

// The regions of `regions` (ids of RegionEntity in `drawing`, in drawing
// order; others ignored) planned: corners, sides, shared sides, divisions
// and the nodes of the sides by arc length (design §5.1 to §5.5). The size
// of a region (REQ-022-02) wins over options.size. An own odd division on
// an even side (022 §5.7.4) is a DivisionConflict.
[[nodiscard]] tl::expected<TransfinitePlan, std::vector<DivisionConflict>>
planRegions(const geom::Drawing& drawing, std::span<const geom::EntityId> regions,
            const TransfiniteOptions& options);

// Design §5.5: moves the interior node of `side` nearest to `target` (on
// the side, within `tolerance`) there, if it is not pulled yet and lies
// within half the smaller of its two elements; the order of the nodes is
// kept.
enum class Pull : std::uint8_t { OnNode, Moved, NoNode, OffSide };
[[nodiscard]] Pull pullSideNode(CanonicalSide& side, const geom::Vec3& target, double tolerance);

// The mesh of one planned region (design §5.6), in local numbering:
// nodes (n1 + 1) * (n2 + 1), index i + j * (n1 + 1), i along direction 1
// (the bottom side 0 from its first corner), j along direction 2; with three
// sides the apex nodes (i = 0) are repeated. Elements counterclockwise about
// the normal of the region; Tri3 rows where nodes repeat.
struct RegionGrid
{
    std::vector<geom::Vec3> nodes{};                   // NOLINT(readability-redundant-member-init)
    std::vector<core::ElementType> types{};            // NOLINT(readability-redundant-member-init)
    std::vector<std::vector<std::int32_t>> elements{}; // NOLINT(readability-redundant-member-init)
    int n1 = 0;
    int n2 = 0;
};
[[nodiscard]] tl::expected<RegionGrid, RegionLeftOut> regionGrid(const TransfinitePlan& plan,
                                                                 const PlannedRegion& region);

// 022 (design §4, §5.9): the grid as a RegionMesh: the border nodes placed
// on their side (a corner on the side that starts there), one run per side
// (its edges in RegionMesh::runEdges, run k for side k) and the least angle.
[[nodiscard]] RegionMesh meshOfGrid(const PlannedRegion& region, const RegionGrid& grid);

} // namespace fem::mesher
