#include <fem/geom/modify.hpp>
#include <fem/geom/plane_frame.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>

#include <Eigen/Geometry>
#include <cmath>
#include <numbers>
#include <optional>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace fem::geom {

namespace {

constexpr double kTwoPi = 2.0 * std::numbers::pi;

// The angle of `direction` in planeFrame(normal), in [0, 2 pi).
double angleIn(const PlaneFrame& frame, const Vec3& direction)
{
    const double angle = std::atan2(direction.dot(frame.y), direction.dot(frame.x));
    return angle < 0.0 ? angle + kTwoPi : angle;
}

// `angle` turned into [0, 2 pi) by whole turns, and `other` by the same.
void shiftIntoTurn(double& angle, double& other)
{
    const double turns = std::floor(angle / kTwoPi);
    angle -= turns * kTwoPi;
    other -= turns * kTwoPi;
}

} // namespace

Similarity Similarity::rotationZ(const Vec3& base, double radians)
{
    Similarity result;
    result.q = Eigen::AngleAxisd(radians, Vec3::UnitZ()).toRotationMatrix();
    result.base = base;
    return result;
}

Similarity Similarity::scaling(const Vec3& base, double factor)
{
    Similarity result;
    result.scale = factor;
    result.base = base;
    return result;
}

std::optional<Similarity> Similarity::mirror(const Vec3& a, const Vec3& b, double tol)
{
    const Vec3 along(b.x() - a.x(), b.y() - a.y(), 0.0);
    const double length = along.norm();
    if (!(length > tol)) {
        return std::nullopt;
    }
    // Q = I - 2 m m^T, m the horizontal unit vector across the line.
    const Vec3 m = Vec3(-along.y(), along.x(), 0.0) / length;
    Similarity result;
    result.q = Eigen::Matrix3d::Identity() - 2.0 * m * m.transpose();
    result.base = a;
    return result;
}

Vec3 Similarity::apply(const Vec3& x) const
{
    return scale * (q * (x - base)) + base + shift;
}

bool Similarity::reflects() const
{
    return q.determinant() < 0.0;
}

Entity transformed(const Entity& entity, const Similarity& s, EntityId id)
{
    // REQ-016-29: the layer and the color go with it.
    Entity result{.id = id, .shape = entity.shape, .layer = entity.layer, .color = entity.color};
    const bool reflects = s.reflects();
    const auto map = [&](std::vector<Vec3>& points) {
        for (Vec3& p : points) {
            p = s.apply(p);
        }
    };
    std::visit(
        [&](auto& shape) {
            using Shape = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<Shape, RegionEntity>) {
                // REQ-019-12 (design §5.7): edge by edge, as the entities;
                // an edge whose curve now runs the other way (an arc in a
                // mirror) is walked the other way, and the loops are
                // oriented again about the new normal.
                for (RegionLoop& loop : shape.loops) {
                    for (RegionEdge& edge : loop) {
                        const Vec3 start = s.apply(edgeStart(edge));
                        const Vec3 end = s.apply(edgeEnd(edge));
                        const Entity mapped =
                            transformed(Entity{.id = id, .shape = edgeShape(edge)}, s, id);
                        auto next = asEdgeShape(mapped.shape);
                        if (!next) {
                            continue;
                        }
                        edge.shape = std::move(*next);
                        const Vec3 now = edgeStart(edge);
                        if ((now - end).norm() < (now - start).norm()) {
                            edge.reversed = !edge.reversed;
                        }
                    }
                }
                shape.normal = (s.q * shape.normal).normalized();
                orientLoops(shape);
                // REQ-021-23 (ADR 0020): the picked corners go with it.
                map(shape.mesh.corners);
                // REQ-022-02: a length, scaled with the region.
                if (shape.mesh.size) {
                    *shape.mesh.size *= s.scale;
                }
                if (shape.mesh.sweep) {
                    RegionSweep& sweep = *shape.mesh.sweep;
                    sweep.vector = s.scale * (s.q * sweep.vector);
                    sweep.axisPoint = s.apply(sweep.axisPoint);
                    // REQ-026-05: a reflection turns the rotation about the
                    // image of the axis the other way (Q R(a, t) Q^T =
                    // R(-Q a, t)), so the axis is turned over.
                    sweep.axisDirection =
                        (reflects ? -1.0 : 1.0) * (s.q * sweep.axisDirection).normalized();
                }
            } else if constexpr (std::is_same_v<Shape, DimensionEntity>) {
                // REQ-018-16 (design 018 §5.4): a mirror keeps the normal
                // and turns the x axis back, so that the frame stays right
                // handed (y' = Q y) and the text made again reads.
                mapPoints(shape, [&](const Vec3& p) -> Vec3 { return s.apply(p); });
                shape.normal = s.q * shape.normal;
                shape.xAxis = s.q * shape.xAxis;
                if (reflects) {
                    shape.xAxis = -shape.xAxis;
                    shape.rotation = -shape.rotation;
                    if (shape.textAngle) {
                        shape.textAngle = std::numbers::pi - *shape.textAngle;
                    }
                }
            } else if constexpr (std::is_same_v<Shape, PointEntity>) {
                shape.position = s.apply(shape.position);
            } else if constexpr (std::is_same_v<Shape, LineEntity>) {
                shape.start = s.apply(shape.start);
                shape.end = s.apply(shape.end);
            } else if constexpr (std::is_same_v<Shape, PolylineEntity>) {
                map(shape.vertices);
                shape.normal = s.q * shape.normal;
                if (reflects) {
                    for (double& bulge : shape.bulges) {
                        bulge = -bulge;
                    }
                }
            } else if constexpr (std::is_same_v<Shape, SplineEntity>) {
                // Knots and weights do not change: a NURBS is affine
                // invariant.
                map(shape.controlPoints);
                map(shape.fitPoints);
            } else if constexpr (std::is_same_v<Shape, CircleEntity>) {
                shape.center = s.apply(shape.center);
                shape.radius *= s.scale;
                shape.normal = s.q * shape.normal;
            } else if constexpr (std::is_same_v<Shape, ArcEntity>) {
                // The ends are found again in the frame of the new normal,
                // which need not be the image of the old frame.
                const PlaneFrame from = planeFrame(shape.normal);
                const auto direction = [&](double angle) {
                    return Vec3(std::cos(angle) * from.x + std::sin(angle) * from.y);
                };
                const Vec3 start = s.q * direction(shape.startAngle);
                const Vec3 end = s.q * direction(shape.endAngle);
                shape.center = s.apply(shape.center);
                shape.radius *= s.scale;
                shape.normal = s.q * shape.normal;
                const PlaneFrame to = planeFrame(shape.normal);
                // A reflection turns counterclockwise into clockwise: the
                // image runs from the image of the end to that of the start.
                shape.startAngle = angleIn(to, reflects ? end : start);
                shape.endAngle = angleIn(to, reflects ? start : end);
            } else if constexpr (std::is_same_v<Shape, SolidEntity>) {
                // REQ-019b-21: the shape through OpenCASCADE (ADR 0018).
                Eigen::Affine3d affine = Eigen::Affine3d::Identity();
                affine.linear() = s.scale * s.q;
                affine.translation() = s.apply(Vec3::Zero());
                // REQ-026-17: the options go with it; the direction counts
                // either way round, so a reflection asks nothing more.
                SolidMeshOptions mesh = shape.mesh;
                if (mesh.size) {
                    *mesh.size *= s.scale;
                }
                if (mesh.direction) {
                    mesh.direction = (s.q * *mesh.direction).normalized();
                }
                shape = geom::transformed(shape, affine);
                shape.mesh = mesh;
            } else if constexpr (std::is_same_v<Shape, SurfaceEntity>) {
                // REQ-027-10: as a solid; the size scales.
                Eigen::Affine3d affine = Eigen::Affine3d::Identity();
                affine.linear() = s.scale * s.q;
                affine.translation() = s.apply(Vec3::Zero());
                SurfaceMeshOptions mesh = shape.mesh;
                if (mesh.size) {
                    *mesh.size *= s.scale;
                }
                shape = geom::transformed(shape, affine);
                shape.mesh = mesh;
            } else if constexpr (std::is_same_v<Shape, EllipseEntity>) {
                shape.center = s.apply(shape.center);
                shape.majorAxis = s.scale * (s.q * shape.majorAxis);
                shape.normal = s.q * shape.normal;
                if (reflects) {
                    // The minor axis n' x a' is -Q (n x a): t becomes -t.
                    double start = -shape.endParameter;
                    double end = -shape.startParameter;
                    shiftIntoTurn(start, end);
                    shape.startParameter = start;
                    shape.endParameter = end;
                }
            }
        },
        result.shape);
    return result;
}

void noteReversed(DrawingEdit& edit, const Entity& entity, const Similarity& s)
{
    // A reflection turns the sense of every loop about its (reflected)
    // normal, so that orientLoops reverses all of them: edge i of n is now
    // n - 1 - i (design 024 §5.4).
    if (s.reflects() && std::holds_alternative<RegionEntity>(entity.shape)) {
        edit.derived.push_back(
            {.kind = Derivation::Kind::Reversed, .entity = entity.id, .from = {entity.id}});
    }
}

} // namespace fem::geom
