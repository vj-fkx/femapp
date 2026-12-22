#pragma once

// Feature 019b (design §4.2, ADR 0018): the solids. The entity
// (`SolidEntity`) lives in drawing.hpp, with the other shapes; the
// operations run in OpenCASCADE, behind this header.

#include <fem/geom/command_input.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/ucs.hpp>

#include <tl/expected.hpp>

#include <Eigen/Geometry>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace fem::geom {

// REQ-019b-02, 06, 09, 16: why an operation was refused.
enum class SolidProblem : std::uint8_t {
    ZeroSize,           // a measure of a primitive, the height, the angle
    TubeTooLarge,       // TORUS: tube radius >= torus radius
    DirectionInPlane,   // EXTRUDE: the direction lies in the plane of the profile
    AxisOutOfPlane,     // REVOLVE: the axis is not in the plane of the profile
    AxisCrossesProfile, // REVOLVE: the profile is on both sides of the axis
    TooLarge,           // FILLETEDGE, CHAMFEREDGE: does not fit the faces
    Invalid,            // the result is not a valid solid
    Failed,             // the kernel failed
};

template <class T>
using SolidResult = tl::expected<T, SolidProblem>;

// REQ-019b-03: a box with a corner at `corner` (WCS) and the sides `size`
// along the axes of `frame` (the work plane), each of either sign: the
// other side of the corner. ZeroSize when a side is not longer than `tol`.
[[nodiscard]] SolidResult<SolidEntity> makeBox(const WorkPlane& frame, const Vec3& corner,
                                               const Vec3& size, double tol);

// REQ-019b-05: a wedge: the box of makeBox with its top sloping down from
// the side of `corner` (height |size.z|) to the opposite side along the x
// of the frame (height 0).
[[nodiscard]] SolidResult<SolidEntity> makeWedge(const WorkPlane& frame, const Vec3& corner,
                                                 const Vec3& size, double tol);
// REQ-019b-04: a cylinder about the axis from `base` to `top` (WCS); the
// seam is toward `xHint` (the x of the work plane), across the axis.
[[nodiscard]] SolidResult<SolidEntity> makeCylinder(const Vec3& base, const Vec3& top,
                                                    double radius, const Vec3& xHint, double tol);
// REQ-019b-04: a cone, or a frustum with `topRadius` > 0; equal radii give
// a cylinder. A radius below 0, or both no larger than `tol`: ZeroSize.
[[nodiscard]] SolidResult<SolidEntity> makeCone(const Vec3& base, const Vec3& top,
                                                double baseRadius, double topRadius,
                                                const Vec3& xHint, double tol);
// REQ-019b-05: a sphere, its poles on the z of the frame.
[[nodiscard]] SolidResult<SolidEntity> makeSphere(const WorkPlane& frame, const Vec3& centre,
                                                  double radius, double tol);
// REQ-019b-05, 06: a torus about the z of the frame; TubeTooLarge when the
// tube radius is not smaller than the radius of the torus.
[[nodiscard]] SolidResult<SolidEntity> makeTorus(const WorkPlane& frame, const Vec3& centre,
                                                 double radius, double tubeRadius, double tol);

// REQ-019b-07 to 09 (design §5.2): a profile is a region (019); a closed
// planar curve (a circle, a closed polyline, ellipse or spline) becomes one
// without holes, as REGION makes it; else the reason, as REGION counts it.
// A region is its own profile.
enum class ProfileRefusal : std::uint8_t { Open, NotPlanar, SelfCrossing, NotProfile };
[[nodiscard]] tl::expected<RegionEntity, ProfileRefusal> profileOf(const EntityShape& shape,
                                                                   double tol);
// REQ-019b-07: the profile swept along `vector` (WCS), which may be oblique.
// ZeroSize when |vector| is not larger than `tol`; DirectionInPlane when
// |vector . normal| is not larger than tol |vector|.
[[nodiscard]] SolidResult<SolidEntity> extrude(const RegionEntity& profile, const Vec3& vector,
                                               double tol);

// REQ-019b-08, 09 (design §5.2): the profile turned by `angle` (radians,
// right hand about `axisDirection`; a whole turn or more: closed) about
// the axis through `axisPoint`. ZeroSize for no angle or no direction;
// AxisOutOfPlane when the axis is not in the plane of the profile;
// AxisCrossesProfile when the profile is on both sides of it (on it is
// accepted).
[[nodiscard]] SolidResult<SolidEntity> revolve(const RegionEntity& profile, const Vec3& axisPoint,
                                               const Vec3& axisDirection, double angle, double tol);

// REQ-019b-11 (design §5.3): as regionBoolean (019): UNION of `first` and
// `second`; SUBTRACT of `second` from `first`; INTERSECT of all of them, in
// a chain. The faces on one surface are joined. One solid per connected
// part; empty: nothing is left. `tol` is the fuzzy value of the kernel.
[[nodiscard]] SolidResult<std::vector<SolidEntity>>
solidBoolean(RegionBoolean op, std::span<const SolidEntity> first,
             std::span<const SolidEntity> second, double tol);

// REQ-019b-13 (design §5.3): the pieces of the solid cut by the plane
// through `planePoint` square to `normal`, on the sides kept (Positive: the
// side `normal` points to). std::nullopt when the plane misses the solid or
// only touches it (it stays as it is).
enum class SliceKeep : std::uint8_t { Positive, Negative, Both };
[[nodiscard]] SolidResult<std::optional<std::vector<SolidEntity>>>
slice(const SolidEntity& solid, const Vec3& planePoint, const Vec3& normal, SliceKeep keep,
      double tol);

// REQ-019b-14, 16 (design §5.3): the edges (indices into solidEdges)
// rounded with `radius`; the kernel follows the edges tangent to them.
// ZeroSize for a radius not above 0; TooLarge when it does not fit the faces
// beside an edge (not below the distance to an edge of the face that does
// not touch it); Invalid or Failed otherwise.
[[nodiscard]] SolidResult<SolidEntity> filletEdges(const SolidEntity& solid,
                                                   std::span<const int> edges, double radius);
// REQ-019b-15, 16 (design §5.3): the edges cut off, `first` along the face
// beside each edge that comes first in the faces of the solid, `second`
// along the other. Refusals as filletEdges.
[[nodiscard]] SolidResult<SolidEntity>
chamferEdges(const SolidEntity& solid, std::span<const int> edges, double first, double second);
// REQ-019b-14 (Chain): the edges joined to `edge` end to end with a common
// tangent (the edge itself included), in increasing order.
[[nodiscard]] std::vector<int> tangentChain(const SolidEntity& solid, int edge);

// REQ-019b-21: MOVE, ROTATE, MIRROR, SCALE (uniform only) and ARRAY; the
// geometry is copied, so that no location is left on the shape.
[[nodiscard]] SolidEntity transformed(const SolidEntity& solid, const Eigen::Affine3d& map);

// REQ-019b-18 to 20 (design §5.1): the edges that show (no seams nor
// degenerate ones) as curves of the drawing, cached; an edge is known by
// its index here.
[[nodiscard]] std::span<const EdgeShape> solidEdges(const SolidEntity& solid);
// REQ-027-08, 09 (ADR 0026): these, solidMesh, solidBox and prepareSolids
// also for the shape of bodyOf, a solid's or a surface's.
[[nodiscard]] std::span<const EdgeShape> solidEdges(const SolidShape& shape);
// REQ-019b-30 (design §5.7): the isolines of the curved faces, `count` per
// direction of each face (clamped to 0 to kMaxIsolines), clipped by the
// boundary of the face, as curves of the drawing; cached for the last count.
// Empty for a count of 0 or a solid with flat faces only.
inline constexpr int kMaxIsolines = 2047;
[[nodiscard]] std::span<const EdgeShape> solidIsolines(const SolidEntity& solid, int count);
[[nodiscard]] std::span<const EdgeShape> solidIsolines(const SolidShape& shape, int count);
// REQ-019b-14, 15: the edge nearest the line of `ray`, if within `radius`
// of it (the pick aperture, in drawing units).
[[nodiscard]] std::optional<int> nearestEdge(const SolidEntity& solid, const Ray& ray,
                                             double radius);
[[nodiscard]] std::optional<int> nearestEdge(const SolidShape& shape, const Ray& ray,
                                             double radius);

// REQ-019b-18, 19 (design §5.1): the triangles of the faces, made once
// (deflection 1e-3 of the diagonal of the solid's box, angular 0.2 rad),
// cached; the normals point
// out of the solid. The triangles of face k are the indices from
// faceStart[k] to faceStart[k + 1] (or the end).
struct SolidMesh
{
    // NOLINTBEGIN(readability-redundant-member-init): see PolylineEntity::bulges.
    std::vector<Vec3> positions{};
    std::vector<Vec3> normals{}; // per position
    std::vector<std::uint32_t> indices{};
    std::vector<std::uint32_t> faceStart{};
    // NOLINTEND(readability-redundant-member-init)
};
[[nodiscard]] const SolidMesh& solidMesh(const SolidEntity& solid);
[[nodiscard]] const SolidMesh& solidMesh(const SolidShape& shape);

// NFR-019b-04 (design §5.7, T38): fills the caches the screen needs, the
// mesh, the edges and the isolines of `isolines` per direction (none for
// 0), of all the solids in parallel; null entries are skipped. The caches
// are the ones the calls one by one would make.
void prepareSolids(std::span<const SolidEntity* const> solids, int isolines);
void prepareSolids(std::span<const SolidShape* const> shapes, int isolines);

// The box (WCS) that holds the solid, cached.
[[nodiscard]] const Box& solidBox(const SolidEntity& solid);
[[nodiscard]] const Box& solidBox(const SolidShape& shape);

// REQ-019b-17 (design §5.6): the mass properties of solids, as MASSPROP
// gives them, in the axes of `frame` (the current UCS), with the density 1.
// The inertia tensors have the moments on the diagonal and minus the
// products off it.
struct VolumeProperties
{
    double volume = 0.0;
    double mass = 0.0;
    double area = 0.0;                                 // of the surface
    Box box;                                           // in the frame
    Vec3 centroid = Vec3::Zero();                      // in the frame
    Eigen::Matrix3d inertia = Eigen::Matrix3d::Zero(); // about the frame's origin
    Eigen::Matrix3d central = Eigen::Matrix3d::Zero(); // about the centroid
    Vec3 radii = Vec3::Zero();                         // of gyration, about the centroid
    Vec3 principal = Vec3::Zero(); // principal moments about the centroid, descending
    Eigen::Matrix3d directions = Eigen::Matrix3d::Identity(); // theirs, as columns
};
// `solids` must not be empty.
[[nodiscard]] VolumeProperties volumeProperties(std::span<const SolidEntity> solids,
                                                const Ucs& frame);

// REQ-019b-23: what the properties panel shows, in the WCS, cached.
struct SolidSummary
{
    double volume = 0.0;
    double area = 0.0;
    int faces = 0;
    Vec3 centroid = Vec3::Zero();
};
[[nodiscard]] const SolidSummary& solidSummary(const SolidEntity& solid);

} // namespace fem::geom
