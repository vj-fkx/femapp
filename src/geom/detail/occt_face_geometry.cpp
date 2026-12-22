// Feature 027 (design §5.3, ADR 0026): the faces and edges of a solid or of
// a surface for the mesher, over Geom_Surface and Geom2d_Curve.

#include "detail/solid_shape.hpp"

#include <fem/geom/face_geometry.hpp>

namespace fem::geom {

namespace detail {

ShellTopology makeShellTopology(const SolidShape& /*shape*/)
{
    // T03 makes it.
    return {};
}

} // namespace detail

namespace {

const ShellTopology& topologyOf(const std::shared_ptr<const SolidShape>& shape)
{
    static const ShellTopology none;
    return shape ? shape->topology() : none;
}

} // namespace

const ShellTopology& shellTopology(const SolidEntity& solid)
{
    return topologyOf(solid.shape);
}

const ShellTopology& shellTopology(const SurfaceEntity& surface)
{
    return topologyOf(surface.shape);
}

} // namespace fem::geom
