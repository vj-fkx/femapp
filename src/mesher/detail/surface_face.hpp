#pragma once

// Feature 027 (design §5.5; REQ-027-14 to 20): the mesh of one face of a
// surface, or of the skin of a solid, in the parameters of the face but
// measured on it. The caller divides the edges once for all the faces
// (design §5.4) and gives each use of an edge its nodes; this file only
// meshes the inside of one face, without OpenCASCADE (ADR 0026).

#include <fem/core/element_type.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/face_geometry.hpp>

#include <tl/expected.hpp>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <stop_token>
#include <vector>

namespace fem::mesher::detail {

// A node that the caller already has: on an edge (with the parameter t of
// the edge's curve, TopoEdge::curve) or on a bar inside the face.
struct FaceNode
{
    std::int32_t node = -1; // the global node index (>= 0)
    geom::Vec3 point = geom::Vec3::Zero();
    double t = 0.0; // on the edge's curve; unused inside the face
};

// The nodes of one use of an edge in a loop, in the order of the EDGE (t
// growing from TopoEdge::first to last), its two ends included, whatever
// the direction of the use: the same list for every face that uses the
// edge. A closed edge lists its vertex at both ends; a degenerate edge (a
// pole) has one node.
struct FaceEdgeNodes
{
    std::vector<FaceNode> nodes{}; // NOLINT(readability-redundant-member-init)
    // Frozen (the default): shared, or carrying a bar; no node is added on
    // it. Else the mesh may split its pieces (REQ-022-05 at the border; a
    // seam, used twice by the face, on both copies at once), and the new
    // nodes come back in SurfaceFaceMesh::nodes with their edge and t: the
    // caller gives a use unfrozen only when no other face uses the edge.
    bool frozen = true;
};

struct SurfaceFaceInput
{
    const geom::TopoFace* face = nullptr;
    // The edges of the shell (TopoFace::loops index them).
    std::span<const geom::TopoEdge> edges{}; // NOLINT(readability-redundant-member-init)
    // Per loop, per use: as face->loops.
    std::vector<std::vector<FaceEdgeNodes>> loops{}; // NOLINT(readability-redundant-member-init)
    // REQ-027-23: chains of frozen nodes inside the face (bars on it), each
    // a sequence of mesh edges. A node of a chain on the border must be the
    // same global node as there.
    std::vector<std::vector<FaceNode>> constraints{}; // NOLINT(readability-redundant-member-init)
    // REQ-027-16: the target size at a point of the face (> 0), e.g. a
    // SizeField of design §5.6. Empty: no size limit (only the angles).
    std::function<double(const geom::Vec3&)> size{}; // NOLINT(readability-redundant-member-init)
    // REQ-027-18: with Quad, the uses (and chains) with an even number of
    // pieces give their odd nodes as the middles of the coarse triangles'
    // sides (like 022 §5.7.1); the caller divides them evenly.
    geom::RegionElement element = geom::RegionElement::Tri;
    geom::RegionMethod method = geom::RegionMethod::Free;
    double tolerance = 1e-6; // of the drawing
    std::size_t maxPoints = 5'000'000;
    std::stop_token stop{}; // NOLINT(readability-redundant-member-init)
    // NFR-027-01: 1 meshes on the calling thread only; else the large steps
    // run in parallel on the current task arena (the same result).
    int threads = 0;
};

enum class SurfaceFaceFailure : std::uint8_t {
    Inverted,      // REQ-027-20: an element against the normal of the face
    Degenerate,    // the loops do not bound a domain in (u, v)
    TooManyPoints, // over maxPoints
    Cancelled,
};

// REQ-027-19: why a Structured face was meshed Free.
enum class StructuredFallback : std::uint8_t {
    Holes,
    TooFewCorners,
    TooManyCorners,
    UnequalSides, // opposite sides with different numbers of pieces
    Poles,        // two opposite sides are poles
    Inverted,
};

// A node made by the mesh. edge >= 0: on that edge (a split piece of a
// non-frozen use) at the parameter t.
struct SurfaceFaceNode
{
    geom::Vec3 point = geom::Vec3::Zero();
    geom::Vec2 uv = geom::Vec2::Zero(); // the parameters of the face
    std::int32_t edge = -1;
    double t = 0.0;
};

// The reference of new node k in SurfaceFaceMesh::connectivity.
[[nodiscard]] constexpr std::int32_t newNodeRef(std::size_t k) noexcept
{
    return -1 - static_cast<std::int32_t>(k);
}

// The new node of a reference < 0.
[[nodiscard]] constexpr std::size_t newNodeOf(std::int32_t ref) noexcept
{
    return static_cast<std::size_t>(-1 - ref);
}

struct SurfaceFaceMesh
{
    std::vector<SurfaceFaceNode> nodes{};   // NOLINT(readability-redundant-member-init)
    std::vector<core::ElementType> types{}; // NOLINT(readability-redundant-member-init)
    // 3 or 4 references per element, in order: >= 0 a global node (of the
    // input), < 0 a new node (newNodeOf). Counterclockwise about the normal
    // of the face (REQ-027-20).
    std::vector<std::int32_t> connectivity{}; // NOLINT(readability-redundant-member-init)
    double minAngle = 0.0;                    // degrees, in 3D, over all the elements
    geom::RegionMethod method = geom::RegionMethod::Free; // the method used
    std::optional<StructuredFallback> fellBack{}; // NOLINT(readability-redundant-member-init)
};

// Design §5.5: the mesh of input.face. Deterministic, without threads; safe
// to call for many faces at once (the face geometry is const). The middles
// of a Quad mesh on the border are the odd nodes the caller gives (even
// divisions), or the edge's curve at the middle parameter of a piece the
// mesh split (or of an odd division); inside, the surface point nearest the
// 3D middle (FaceSurface::project). Triangles touching a pole, a corner of
// the border under 60 degrees or a frozen node may stay under 20 degrees
// (REQ-027-15).
[[nodiscard]] tl::expected<SurfaceFaceMesh, SurfaceFaceFailure>
meshFace(const SurfaceFaceInput& input);

} // namespace fem::mesher::detail
