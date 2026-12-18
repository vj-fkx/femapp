#pragma once

// Feature 023 (design §5.1; ADR 0022): the quality of one element from its
// points. Shared by computeQuality and by the least angle of the free mesh
// of 022 (REQ-023-06).

#include <fem/core/element_type.hpp>

#include <Eigen/Core>
#include <span>

namespace fem::mesher::detail {

using QVec3 = Eigen::Vector3d;

struct CornerQuality
{
    double scaledJacobian = 0.0; // <= 1; <= 0 inverted or degenerate
    double aspectRatio = 1.0;    // >= 1; +inf degenerate
    double minAngle = 0.0;       // degrees
    double maxAngle = 0.0;       // degrees
};

// REQ-023-02 to 04: the metrics of an area or volume element of `family`
// from its corners, in Gmsh order (3 or 4 for area elements; 4, 8, 6 or 5
// for volume ones). `planeNormal`: the unit normal that orients area
// elements (+Z for a mesh in the XY plane); null to use the element's own
// mean normal. Not for points or lines.
[[nodiscard]] CornerQuality cornerQuality(core::ElementFamily family,
                                          std::span<const QVec3> corners, const QVec3* planeNormal);

// REQ-023-02: the least scaled Jacobian at all the nodes of an element of
// `type` (which must have shape functions, core::hasShapeFunctions), from
// the Jacobian of its shape functions at the natural coordinates of each
// node, normalized as cornerQuality. `nodes` are all the nodes, in Gmsh
// order. `planeNormal` as in cornerQuality (area elements only).
[[nodiscard]] double nodalScaledJacobian(core::ElementType type, std::span<const QVec3> nodes,
                                         const QVec3* planeNormal);

// REQ-023-04, 06: the least and greatest interior angle, in degrees, of a
// polygon of 3 or 4 corners about `normal`: a reflex corner gives
// 360 - theta. An element turning the other way about `normal` is measured
// about -normal, so that its angles stay geometric.
void polygonAngles(std::span<const QVec3> corners, const QVec3& normal, double& least,
                   double& greatest);

} // namespace fem::mesher::detail
