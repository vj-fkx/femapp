#pragma once

// Feature 027 (design §4, §5.1, §5.2, ADR 0026): the surfaces, open shells
// of faces of any shape. The entity (`SurfaceEntity`) lives in drawing.hpp,
// with the other shapes; it shares the shape of the solids (SolidShape), so
// that what the solids show, pick and save works for it. The operations run
// in OpenCASCADE, behind this header.

#include <fem/geom/drawing.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/solid_record.hpp>
#include <fem/geom/sweep.hpp>

#include <tl/expected.hpp>

#include <Eigen/Geometry>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace fem::geom {

// REQ-027-03 (design §5.2): an open or closed chain of curves, end to end,
// to extrude or revolve into a surface. A polyline gives one piece per
// stretch.
struct SurfaceProfile
{
    std::vector<EdgeShape> pieces; // NOLINT(readability-redundant-member-init)
    bool closed = false;

    friend bool operator==(const SurfaceProfile&, const SurfaceProfile&) = default;
};

// REQ-027-03: the chain of a curve (or of the outer loop of a region);
// NotProfile for the entities that are not curves, SelfCrossing as profileOf.
[[nodiscard]] tl::expected<SurfaceProfile, ProfileRefusal>
surfaceProfileOf(const EntityShape& shape, double tol);

// REQ-027-03: the chain swept along `vector` (BRepPrimAPI_MakePrism);
// ZeroSize for a vector no longer than `tol`, DirectionInPlane as extrude
// when the chain is planar and the vector lies in its plane.
[[nodiscard]] SolidResult<SurfaceEntity> extrudeSurface(const SurfaceProfile& profile,
                                                        const Vec3& vector, double tol);

// REQ-027-03: the chain turned about the axis (BRepPrimAPI_MakeRevol), the
// refusals as revolve (the axis may be out of the plane of an open chain,
// but may not cross it).
[[nodiscard]] SolidResult<SurfaceEntity> revolveSurface(const SurfaceProfile& profile,
                                                        const Vec3& axisPoint,
                                                        const Vec3& axisDirection, double angle,
                                                        double tol);

// REQ-027-04 (design §5.2): why EDGESURF was refused, and where.
struct EdgeSurfaceRefusal
{
    enum class Reason : std::uint8_t {
        Count,      // not four curves
        Gap,        // they do not close a loop end to end
        Degenerate, // a curve of no length, or two the same
        Failed,     // the kernel failed
    };
    Reason reason = Reason::Failed;
    Vec3 point = Vec3::Zero(); // Gap: the end that has no neighbour

    friend bool operator==(const EdgeSurfaceRefusal&, const EdgeSurfaceRefusal&) = default;
};

// REQ-027-04, NFR-027-04: the Coons surface of four curves that close a
// loop end to end (in any order and direction); its edges are the curves.
[[nodiscard]] tl::expected<SurfaceEntity, EdgeSurfaceRefusal>
edgeSurface(std::span<const EntityShape> curves, double tol);

// REQ-027-05: the planar surface of a region (with its holes).
[[nodiscard]] SolidResult<SurfaceEntity> planeSurface(const RegionEntity& region, double tol);

// REQ-027-06 (design §5.2): copies of the faces `faces` (indices of
// solidMesh) of the solid, one surface per group joined by common edges.
[[nodiscard]] std::vector<SurfaceEntity> extractFaces(const SolidEntity& solid,
                                                      std::span<const int> faces);

// REQ-027-11: what the properties panel shows, in the WCS, cached.
struct SurfaceSummary
{
    double area = 0.0;
    int faces = 0;
    Vec3 centroid = Vec3::Zero(); // of the area
};
[[nodiscard]] SurfaceSummary surfaceSummary(const SurfaceEntity& surface);

// REQ-027-10: MOVE, ROTATE, MIRROR, SCALE (uniform only) and ARRAY, as for
// the solids; the mesh options are kept as they are (the caller scales the
// size).
[[nodiscard]] SurfaceEntity transformed(const SurfaceEntity& surface, const Eigen::Affine3d& map);

// REQ-027-29 (design §5.11): the record of the open shell, in the tables
// of the solids (a shell with closed = 0, the shell as the root).
[[nodiscard]] tl::expected<SolidRecord, RecordProblem> surfaceRecord(const SurfaceEntity& surface);
[[nodiscard]] tl::expected<SurfaceEntity, RecordProblem>
surfaceFromRecord(const SolidRecord& record);

// REQ-027-08, 09: as for the solids (solid.hpp, sweep.hpp).
[[nodiscard]] const SolidMesh& solidMesh(const SurfaceEntity& surface);
[[nodiscard]] std::span<const EdgeShape> solidEdges(const SurfaceEntity& surface);
[[nodiscard]] std::span<const EdgeShape> solidIsolines(const SurfaceEntity& surface, int count);
[[nodiscard]] std::optional<int> nearestEdge(const SurfaceEntity& surface, const Ray& ray,
                                             double radius);
[[nodiscard]] std::optional<SolidFaceHit> nearestFace(const SurfaceEntity& surface, const Ray& ray);
[[nodiscard]] const Box& solidBox(const SurfaceEntity& surface);

} // namespace fem::geom
