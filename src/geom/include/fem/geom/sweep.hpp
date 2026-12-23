#pragma once

// Feature 026 (design §4, §5.1; ADR 0025): a solid or a region as a flat
// section moved by a translation or a rotation. The mesher sweeps these and
// never sees OpenCASCADE.

#include <fem/geom/command_input.hpp>
#include <fem/geom/drawing.hpp>

#include <tl/expected.hpp>

#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace fem::geom {

// What an edge of the section makes as it moves: the faces of the solid, in
// order along the sweep. One face spans [0, 1]; more when the solid has the
// wall divided across the sweep; none for an edge on the axis.
struct SweepWall
{
    struct Part
    {
        int face = -1;
        double from = 0.0; // fractions of the sweep
        double to = 1.0;
    };
    std::vector<Part> parts{}; // NOLINT(readability-redundant-member-init)
};

// A face of a solid: its index in the order of solidMesh (faceStart), the
// one that the project keeps. The virtual faces of a swept region: 0 the
// start, 1 the end (-1 for both in a full turn), 2 + k the wall of edge k,
// counting the edges of all the loops of the region in order.
struct SweepShape
{
    SweepKind kind = SweepKind::Extrusion;
    // Where the sweep starts. The normal is along the motion (vector . normal
    // > 0; for a revolution, the direction in which the section leaves its
    // plane). `mesh` holds the options (region: its own; solid: see
    // allowedSweeps).
    RegionEntity section{};     // NOLINT(readability-redundant-member-init)
    Vec3 vector = Vec3::Zero(); // Extrusion: from the start to the end, maybe oblique
    // Revolution: counterclockwise about the unit axisDirection, 0 < angle <=
    // 2 pi. The axis is in the plane of the section and does not cross it.
    Vec3 axisPoint = Vec3::Zero();
    Vec3 axisDirection = Vec3::UnitZ();
    double angle = 0.0;
    int startFace = -1; // -1 for a full turn
    int endFace = -1;
    // Per loop, per edge of `section`.
    std::vector<std::vector<SweepWall>> walls{}; // NOLINT(readability-redundant-member-init)

    [[nodiscard]] bool fullTurn() const noexcept;
    // The greatest distance of the section to the axis (Revolution).
    [[nodiscard]] double maxRadius() const;
    // The length of the vector, or of the arc at the greatest radius.
    [[nodiscard]] double height() const;
};

// The point of the sweep at `fraction` (0 .. 1) of the motion of `start`, a
// point of the plane of the section. fraction 0 gives `start` exactly.
[[nodiscard]] Vec3 sweepPoint(const SweepShape& sweep, const Vec3& start, double fraction);

// REQ-029-03: where a point of the swept solid comes from: the point of the
// section plane and the fraction of the motion (sweepPoint inverted).
// Revolution: the angle about the axis over sweep.angle, in [0, 1] (the
// full turn's seam taken as 0 or 1 by `nearFraction`; a point on the axis
// takes `nearFraction`); Extrusion: along the vector. Nothing when the point
// is off the swept range by more than `tolerance` (a length, against
// height()); within it, the fraction is clamped to [0, 1].
struct SweepCoordinates
{
    Vec3 section = Vec3::Zero();
    double fraction = 0.0;
};
[[nodiscard]] std::optional<SweepCoordinates> sweepChart(const SweepShape& sweep, const Vec3& point,
                                                         double nearFraction, double tolerance);

enum class SweepRefusal : std::uint8_t {
    NotSweepable,     // neither an extrusion nor a revolution (REQ-026-04)
    ModeNotAvailable, // not in the mode or the direction the user fixed
    ZeroSize,         // a zero vector or angle
    DirectionInPlane, // as EXTRUDE refuses
    AxisOutOfPlane,   // as REVOLVE refuses
    AxisCrosses,      // as REVOLVE refuses
    Failed,           // the kernel failed
};

// REQ-026-01 to 03 (design §5.1): every way to sweep the solid, whatever it
// was made by: the extrusions by growing height, then the revolutions.
// Each reproduces the volume and the box of the solid within 1e-6. Cached in
// the shape; thread-safe. Does not look at solid.mesh.
[[nodiscard]] const tl::expected<std::vector<SweepShape>, SweepRefusal>&
solidSweeps(const SolidEntity& solid);

// The modes that `solid.mesh` allows (mode and direction, REQ-026-17; the
// direction either way round), with section.mesh set from its options
// (element, method, size). ModeNotAvailable when none is left.
[[nodiscard]] tl::expected<std::vector<SweepShape>, SweepRefusal>
allowedSweeps(const SolidEntity& solid);

// REQ-026-05: the sweep of `region.mesh.sweep` (which must be there), with
// the virtual faces above. The section is turned over when the motion goes
// against the normal; the walls keep the numbers of the edges of `region`.
[[nodiscard]] tl::expected<SweepShape, SweepRefusal> regionSweep(const RegionEntity& region,
                                                                 double tolerance);

// REQ-026-21: the face of the solid that `ray` hits first, by its triangles.
struct SolidFaceHit
{
    int face = -1;
    double t = 0.0; // along the ray, in lengths of its direction
    Vec3 point = Vec3::Zero();
};
[[nodiscard]] std::optional<SolidFaceHit> nearestFace(const SolidEntity& solid, const Ray& ray);
// REQ-027-09: of the shape of a solid or of a surface (bodyOf).
[[nodiscard]] std::optional<SolidFaceHit> nearestFace(const SolidShape& shape, const Ray& ray);

[[nodiscard]] int solidFaceCount(const SolidEntity& solid);

// REQ-026-23 (ADR 0025): the pairs (face of `before`, face of `after`) on the
// same surface that share some area, sorted. A face of `before` in no pair
// was lost.
[[nodiscard]] std::vector<std::pair<int, int>>
matchFaces(const SolidEntity& before, const SolidEntity& after, double tolerance);

} // namespace fem::geom
