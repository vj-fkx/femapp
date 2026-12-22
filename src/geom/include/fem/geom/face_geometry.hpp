#pragma once

// Feature 027 (design §4, §5.3, ADR 0026): the faces and edges of a solid or
// of a surface as the mesher sees them, without OpenCASCADE. Every object is
// immutable and safe to evaluate from many threads at once.

#include <fem/geom/curve.hpp>
#include <fem/geom/drawing.hpp>

#include <Eigen/Core>
#include <array>
#include <memory>
#include <optional>
#include <vector>

namespace fem::geom {

using Vec2 = Eigen::Vector2d;

// A point of a surface with its first and second derivatives in (u, v).
struct SurfacePoint
{
    Vec3 point = Vec3::Zero();
    Vec3 du = Vec3::Zero();
    Vec3 dv = Vec3::Zero();
    Vec3 duu = Vec3::Zero();
    Vec3 duv = Vec3::Zero();
    Vec3 dvv = Vec3::Zero();
};

// REQ-027-14: the underlying surface of a face, in its own parameters.
class FaceSurface
{
public:
    virtual ~FaceSurface() = default;

    [[nodiscard]] virtual SurfacePoint at(const Vec2& uv) const = 0;
    [[nodiscard]] virtual Vec3 point(const Vec2& uv) const { return at(uv).point; }
    // The parameters of the point of the surface nearest to `p` (searched
    // near `hint` when given), or nothing when the search fails.
    [[nodiscard]] virtual std::optional<Vec2> project(const Vec3& p,
                                                      const Vec2* hint = nullptr) const = 0;
    // The bounds of the trimmed face in (u, v): u0, u1, v0, v1.
    [[nodiscard]] virtual std::array<double, 4> domain() const = 0;
    // The period in u and in v, when the surface is periodic there.
    [[nodiscard]] virtual std::array<std::optional<double>, 2> period() const = 0;

protected:
    FaceSurface() = default;
    FaceSurface(const FaceSurface&) = default;
    FaceSurface& operator=(const FaceSurface&) = default;
    FaceSurface(FaceSurface&&) = default;
    FaceSurface& operator=(FaceSurface&&) = default;
};

// The curve of an edge in the parameters of one face, with the parameter t
// of the edge's 3D curve (TopoEdge::curve).
class FaceCurve2d
{
public:
    virtual ~FaceCurve2d() = default;
    [[nodiscard]] virtual Vec2 uv(double t) const = 0;

protected:
    FaceCurve2d() = default;
    FaceCurve2d(const FaceCurve2d&) = default;
    FaceCurve2d& operator=(const FaceCurve2d&) = default;
    FaceCurve2d(FaceCurve2d&&) = default;
    FaceCurve2d& operator=(FaceCurve2d&&) = default;
};

// One use of an edge in a loop of a face. `reversed`: the loop runs the
// edge from `last` to `first`. A seam is used twice in the same loop, with
// two different curves.
struct FaceEdgeUse
{
    int edge = -1;
    bool reversed = false;
    std::shared_ptr<const FaceCurve2d> pcurve;
};

struct TopoFace
{
    std::shared_ptr<const FaceSurface> surface;
    // The face's normal is -(du x dv) when reversed.
    bool reversed = false;
    // loops[0] is the outer loop; each runs counterclockwise around the
    // face in (u, v) when the face is not reversed.
    std::vector<std::vector<FaceEdgeUse>> loops;
};

struct TopoEdge
{
    // Null for a degenerate edge (a pole).
    std::shared_ptr<const Curve> curve;
    double first = 0.0;
    double last = 1.0;
    bool degenerate = false;
    // The point of a degenerate edge.
    Vec3 point = Vec3::Zero();
    // The faces that use the edge, in order, without repeats.
    std::vector<int> faces;
};

// The faces are in the order of solidMesh (ADR 0025); the edges, in the
// order of the indexed map of the shape.
struct ShellTopology
{
    std::vector<TopoEdge> edges;
    std::vector<TopoFace> faces;
    double tolerance = 0.0;
};

// Cached in the shape; empty when the entity has no shape.
[[nodiscard]] const ShellTopology& shellTopology(const SolidEntity& solid);
[[nodiscard]] const ShellTopology& shellTopology(const SurfaceEntity& surface);

} // namespace fem::geom
