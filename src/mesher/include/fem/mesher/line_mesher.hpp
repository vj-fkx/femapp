#pragma once

// Feature 009: the bars of a drawing as a mesh (design 009 §4, §5).

#include <fem/core/mesh.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/mesher/sweep_mesher.hpp>

#include <tl/expected.hpp>

#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace fem::mesher {

// REQ-009-06: where a geometric grading makes the elements grow; in geom
// since 015 (REQ-015-05).
using Grading = geom::Grading;

// REQ-009-05 to 07: how the pieces of an entity are divided. Without
// divisions or length: one element per piece.
struct LineSizing
{
    std::optional<int> divisions = std::nullopt; // per piece, >= 1
    std::optional<double> length = std::nullopt; // target length, > 0 (divisions win if both)
    double ratio = 1.0;                          // > 0; 1 is uniform
    Grading grading = Grading::TowardEnd;
    bool quadratic = false; // REQ-009-07: Line3 instead of Line2
};

// The implicit move of the unordered_map may throw (MSVC).
struct LineMeshOptions // NOLINT(bugprone-exception-escape)
{
    LineSizing defaults{};
    // REQ-009-06: per entity, over the defaults (by the value of the id).
    std::unordered_map<std::uint64_t, LineSizing> sizing;
    // REQ-009-01: only these entities (all when empty).
    std::vector<geom::EntityId> entities;
    int threads = 0; // 0: all cores
};

// REQ-009-09: the name of the mesh group of an entity, "entity <id>".
[[nodiscard]] std::string entityGroupName(geom::EntityId id);

// REQ-009-10: where an element comes from.
struct ElementOrigin
{
    geom::EntityId entity{};
    // The piece of the entity (016 §5.8): of a polyline, its piece (as
    // geom::segmentsOf when straight); of a swept solid or region (ADR 0028),
    // the index of the sweep it was meshed by in geom::allowedSweeps of the
    // solid (SweepItem::modes; 0 for a region); of a solid filled with
    // tetrahedra (037), kTetrahedraSegment; 0 for the other entities.
    int segment = 0;
};
inline constexpr int kTetrahedraSegment = -1;

// REQ-009-10: where a node comes from.
struct NodeOrigin
{
    std::vector<geom::EntityId> entities; // through the node, in drawing order
    // The vertex (index in geom::verticesOf) or the point it comes from.
    std::optional<std::pair<geom::EntityId, int>> vertex;
};

// REQ-021-16, REQ-022-19, REQ-024-10: a region border a node lies on.
struct BorderOrigin
{
    geom::EntityId region{};
    int side = -1; // structured: 0..3, from the first corner of the region; free: -1
    int loop = 0;  // the loop (0 the outer one)
    int edge = -1; // the edge of the loop (024: also in the structured mesh)

    friend bool operator==(const BorderOrigin&, const BorderOrigin&) = default;
};

// REQ-026-22, 27 (ADR 0025): the element faces on a face of a solid or of a
// swept region (geom::SweepShape numbers them).
struct SolidFaceOrigin
{
    geom::EntityId solid{};
    int face = 0;
    std::vector<core::FaceRef> faces{}; // NOLINT(readability-redundant-member-init)

    friend bool operator==(const SolidFaceOrigin&, const SolidFaceOrigin&) = default;
};

// REQ-027-21, 30: the Tri3/Quad4 elements on a face of a surface or of the
// skin of a solid of kind Surface (the faces of geom::shellTopology).
struct SurfaceFaceOrigin
{
    geom::EntityId entity{};
    int face = 0;
    std::vector<core::ElementIndex> elements{}; // NOLINT(readability-redundant-member-init)

    friend bool operator==(const SurfaceFaceOrigin&, const SurfaceFaceOrigin&) = default;
};

// REQ-035-06: the nodes on an edge of a surface or of the skin of a solid of
// kind Surface (the edges of geom::shellTopology), in order along the edge;
// the first is also the last on a closed one.
struct SurfaceEdgeOrigin
{
    geom::EntityId entity{};
    int edge = 0;
    std::vector<core::NodeIndex> nodes{}; // NOLINT(readability-redundant-member-init)

    friend bool operator==(const SurfaceEdgeOrigin&, const SurfaceEdgeOrigin&) = default;
};

struct LineMeshMap
{
    std::vector<ElementOrigin> elements; // per element (internal index)
    std::vector<NodeOrigin> nodes;       // per node (internal index)
    // Per node; empty off the region borders and for a mesh of lines only
    // (the borders of feature 021/022, saved since project version 8).
    std::vector<std::vector<BorderOrigin>> borders;
    // Feature 026: every face of the solids and swept regions meshed, in the
    // order of the drawing and of the faces; and the ones left out.
    std::vector<SolidFaceOrigin> solidFaces;
    std::vector<std::pair<geom::EntityId, SweepLeftOut>> solidsLeftOut;
    // Feature 027: every face of the surfaces (and skins) meshed, in the order
    // of the drawing and of the faces.
    std::vector<SurfaceFaceOrigin> surfaceFaces;
    // Feature 035: every edge of them (the poles apart), in the same order.
    std::vector<SurfaceEdgeOrigin> surfaceEdges;
};

// REQ-009-11
enum class SplitKind : std::uint8_t { TJoint, Crossing, PointOnLine };

struct Split
{
    SplitKind kind = SplitKind::Crossing;
    geom::Vec3 position = geom::Vec3::Zero();
    // The entities split, then the one that causes the split.
    std::vector<geom::EntityId> entities;
};

struct LineMeshReport
{
    int nodes = 0;
    int elements = 0;
    std::vector<Split> splits;
    int mergedNodes = 0; // candidates merged into another
    // (entity, segment) shorter than the tolerance of the drawing.
    std::vector<std::pair<geom::EntityId, int>> ignored;
    // REQ-016-33: the closed entities raised to three elements.
    std::vector<geom::EntityId> closedCurvesRaised;
};

struct LineMeshResult
{
    core::Mesh mesh;
    LineMeshMap map;
    LineMeshReport report;
};

// REQ-009-04: two pieces that share a stretch.
struct Overlap
{
    geom::EntityId first{};
    geom::EntityId second{};
    geom::Vec3 from = geom::Vec3::Zero();
    geom::Vec3 to = geom::Vec3::Zero();
};

// REQ-009-14: why a drawing could not be meshed; the app words it.
struct LineMeshError
{
    enum class Kind : std::uint8_t { NoLines, Overlaps, InvalidSizing, UnknownEntity };
    Kind kind = Kind::NoLines;
    std::vector<Overlap> overlaps;     // Overlaps: all of them
    std::vector<geom::EntityId> items; // InvalidSizing, UnknownEntity
};

// REQ-009-01 to 11, REQ-016-31 to 34: the lines, polylines and curves of
// `drawing` (or of `options.entities`) divided into bars, its points as
// nodes.
[[nodiscard]] tl::expected<LineMeshResult, LineMeshError>
meshLines(const geom::Drawing& drawing, const LineMeshOptions& options = {});

} // namespace fem::mesher
