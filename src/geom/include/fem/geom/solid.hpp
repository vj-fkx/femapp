#pragma once

// Feature 019b (design §4.2, ADR 0018): the solids. The entity
// (`SolidEntity`) lives in drawing.hpp, with the other shapes; the
// operations run in OpenCASCADE, behind this header.

#include <fem/geom/command_input.hpp>
#include <fem/geom/drawing.hpp>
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

// REQ-019b-21: MOVE, ROTATE, MIRROR, SCALE (uniform only) and ARRAY; the
// geometry is copied, so that no location is left on the shape.
[[nodiscard]] SolidEntity transformed(const SolidEntity& solid, const Eigen::Affine3d& map);

// REQ-019b-18 to 20 (design §5.1): the edges that show (no seams nor
// degenerate ones) as curves of the drawing, cached; an edge is known by
// its index here.
[[nodiscard]] std::span<const EdgeShape> solidEdges(const SolidEntity& solid);
// REQ-019b-14, 15: the edge nearest the line of `ray`, if within `radius`
// of it (the pick aperture, in drawing units).
[[nodiscard]] std::optional<int> nearestEdge(const SolidEntity& solid, const Ray& ray,
                                             double radius);

// REQ-019b-18, 19 (design §5.1): the triangles of the faces, made once
// (relative deflection 1e-3, angular 0.2 rad), cached; the normals point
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

// The box (WCS) that holds the solid, cached.
[[nodiscard]] const Box& solidBox(const SolidEntity& solid);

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
