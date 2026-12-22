#include <fem/geom/construction.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/plane_frame.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>

#include <tl/expected.hpp>

#include <Eigen/Geometry>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <stdexcept>
#include <type_traits>
#include <variant>
#include <vector>

// Feature 017 (design §5.7): the grips and their stretching.

namespace fem::geom {

namespace {

using Kind = Grip::Kind;

[[noreturn]] void noSuchGrip()
{
    throw std::invalid_argument("stretchGrip: the entity has no such grip");
}

// The part of v in the plane of the unit `normal`.
Vec3 inPlane(const Vec3& v, const Vec3& normal)
{
    return v - v.dot(normal) * normal;
}

// The point of a circle or arc at an angle of planeFrame(normal).
Vec3 onCircle(const Vec3& center, double radius, const Vec3& normal, double angle)
{
    const PlaneFrame frame = planeFrame(normal);
    return center + radius * (std::cos(angle) * frame.x + std::sin(angle) * frame.y);
}

double angleAbout(const Vec3& center, const Vec3& normal, const Vec3& p)
{
    const PlaneFrame frame = planeFrame(normal);
    const Vec3 r = p - center;
    return std::atan2(r.dot(frame.y), r.dot(frame.x));
}

// The counterclockwise sweep from a to b, in (0, 2 pi].
double sweepOf(double a, double b)
{
    constexpr double kTwoPi = 2.0 * std::numbers::pi;
    double s = std::fmod(b - a, kTwoPi);
    if (s <= 0.0) {
        s += kTwoPi;
    }
    return s;
}

// The axes of an ellipse: x along the major one, y = normal x x.
struct EllipseAxes
{
    Vec3 normal = Vec3::Zero();
    Vec3 x = Vec3::Zero();
    Vec3 y = Vec3::Zero();
    double a = 0.0;
    double b = 0.0;
};
EllipseAxes axesOf(const EllipseEntity& e)
{
    EllipseAxes out;
    out.normal = e.normal.normalized();
    const Vec3 major = inPlane(e.majorAxis, out.normal);
    out.a = major.norm();
    out.b = e.ratio * out.a;
    out.x = major / out.a;
    out.y = out.normal.cross(out.x);
    return out;
}

// The number of control points that are grips (a closed spline repeats
// its first `degree` at the end).
std::size_t controlGrips(const SplineEntity& s)
{
    const auto repeated = s.closed ? static_cast<std::size_t>(s.degree) : std::size_t{0};
    return s.controlPoints.size() > repeated ? s.controlPoints.size() - repeated : 0;
}

Constructed<EntityShape> stretchEllipse(EllipseEntity e, std::size_t index, const Vec3& to,
                                        double tol)
{
    const EllipseAxes axes = axesOf(e);
    const Vec3 d = inPlane(to - e.center, axes.normal);
    const double length = d.norm();
    if (!(length > tol)) {
        return tl::unexpected(ConstructionError::ZeroLength);
    }
    // The new major axis (direction and size) and the other half axis.
    Vec3 major;
    double other = 0.0;
    if (index % 2 == 0) {
        major = (index == 0 ? 1.0 : -1.0) * d;
        other = axes.b;
    } else {
        major = axes.a * axes.x;
        other = length;
    }
    const double a = major.norm();
    if (other <= a) {
        e.majorAxis = major;
        e.ratio = other / a;
        return e;
    }
    // The other axis is the longer: it becomes the major one, and the
    // parameters turn back a quarter, so that the points stay.
    const Vec3 y = axes.normal.cross(major / a);
    e.majorAxis = other * y;
    e.ratio = a / other;
    e.startParameter -= std::numbers::pi / 2.0;
    e.endParameter -= std::numbers::pi / 2.0;
    return e;
}

Constructed<EntityShape> stretchArc(const ArcEntity& arc, std::size_t index, const Vec3& to,
                                    double tol)
{
    const Vec3 normal = arc.normal.normalized();
    const double sweep = sweepOf(arc.startAngle, arc.endAngle);
    const Vec3 middle = onCircle(arc.center, arc.radius, normal, arc.startAngle + sweep / 2.0);
    const Vec3 moved = arc.center + inPlane(to - arc.center, normal);
    const Vec3 start =
        index == 0 ? moved : onCircle(arc.center, arc.radius, normal, arc.startAngle);
    const Vec3 end = index == 1 ? moved : onCircle(arc.center, arc.radius, normal, arc.endAngle);
    return arcThreePoints(start, middle, end, tol).map([&](ArcEntity made) -> EntityShape {
        if (made.normal.dot(normal) >= 0.0) {
            return made;
        }
        // The same arc about the normal of the original: it runs the
        // other way, from the end it had to its start.
        const Vec3 from = onCircle(made.center, made.radius, made.normal, made.endAngle);
        const Vec3 back = onCircle(made.center, made.radius, made.normal, made.startAngle);
        made.normal = arc.normal;
        made.startAngle = angleAbout(made.center, normal, from);
        made.endAngle = angleAbout(made.center, normal, back);
        return made;
    });
}

Constructed<EntityShape> stretchSpline(SplineEntity s, const Grip& grip, const Vec3& to, double tol)
{
    if (grip.kind == Kind::FitPoint && grip.index < s.fitPoints.size()) {
        std::vector<Vec3> fit = s.fitPoints;
        fit[grip.index] = to;
        return splineThroughPoints(fit, s.closed, tol).map([](SplineEntity made) -> EntityShape {
            return made;
        });
    }
    if (grip.kind != Kind::ControlPoint || !s.fitPoints.empty() || grip.index >= controlGrips(s)) {
        noSuchGrip();
    }
    s.controlPoints[grip.index] = to;
    const auto repeated = s.closed ? static_cast<std::size_t>(s.degree) : std::size_t{0};
    if (grip.index < repeated) {
        s.controlPoints[s.controlPoints.size() - repeated + grip.index] = to;
    }
    return s;
}

// The polyline with the vertex i at `to`; Coincident when it falls on a
// neighbour.
Constructed<EntityShape> stretchVertex(PolylineEntity p, std::size_t i, const Vec3& to, double tol)
{
    const std::size_t n = p.vertices.size();
    const bool closed = p.closed && n >= 3;
    const bool hasBefore = i > 0 || closed;
    const bool hasAfter = i + 1 < n || closed;
    if ((hasBefore && !((p.vertices[(i + n - 1) % n] - to).norm() > tol)) ||
        (hasAfter && !((p.vertices[(i + 1) % n] - to).norm() > tol))) {
        return tl::unexpected(ConstructionError::Coincident);
    }
    p.vertices[i] = to;
    return p;
}

} // namespace

std::vector<Grip> gripsOf(const Entity& entity)
{
    return std::visit(
        [](const auto& shape) -> std::vector<Grip> {
            using Shape = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<Shape, PointEntity>) {
                return {Grip{.kind = Kind::Point, .point = shape.position}};
            } else if constexpr (std::is_same_v<Shape, LineEntity>) {
                return {Grip{.kind = Kind::End, .index = 0, .point = shape.start},
                        Grip{.kind = Kind::End, .index = 1, .point = shape.end},
                        Grip{.kind = Kind::Mid, .point = (shape.start + shape.end) / 2.0}};
            } else if constexpr (std::is_same_v<Shape, PolylineEntity>) {
                std::vector<Grip> out;
                out.reserve(shape.vertices.size());
                for (std::size_t i = 0; i < shape.vertices.size(); ++i) {
                    out.push_back(
                        Grip{.kind = Kind::Vertex, .index = i, .point = shape.vertices[i]});
                }
                return out;
            } else if constexpr (std::is_same_v<Shape, CircleEntity>) {
                const Vec3 normal = shape.normal.normalized();
                std::vector<Grip> out{Grip{.kind = Kind::Center, .point = shape.center}};
                for (std::size_t k = 0; k < 4; ++k) {
                    out.push_back(
                        Grip{.kind = Kind::Quadrant,
                             .index = k,
                             .point = onCircle(shape.center, shape.radius, normal,
                                               static_cast<double>(k) * std::numbers::pi / 2.0)});
                }
                return out;
            } else if constexpr (std::is_same_v<Shape, ArcEntity>) {
                const Vec3 normal = shape.normal.normalized();
                return {
                    Grip{.kind = Kind::Center, .point = shape.center},
                    Grip{.kind = Kind::End,
                         .index = 0,
                         .point = onCircle(shape.center, shape.radius, normal, shape.startAngle)},
                    Grip{.kind = Kind::End,
                         .index = 1,
                         .point = onCircle(shape.center, shape.radius, normal, shape.endAngle)}};
            } else if constexpr (std::is_same_v<Shape, EllipseEntity>) {
                const EllipseAxes axes = axesOf(shape);
                return {
                    Grip{.kind = Kind::Center, .point = shape.center},
                    Grip{
                        .kind = Kind::AxisEnd, .index = 0, .point = shape.center + axes.a * axes.x},
                    Grip{
                        .kind = Kind::AxisEnd, .index = 1, .point = shape.center + axes.b * axes.y},
                    Grip{
                        .kind = Kind::AxisEnd, .index = 2, .point = shape.center - axes.a * axes.x},
                    Grip{.kind = Kind::AxisEnd,
                         .index = 3,
                         .point = shape.center - axes.b * axes.y}};
            } else if constexpr (std::is_same_v<Shape, DimensionEntity>) {
                std::vector<Grip> out;
                out.reserve(shape.origins.size() + 2);
                for (std::size_t i = 0; i < shape.origins.size(); ++i) {
                    out.push_back(
                        Grip{.kind = Kind::Origin, .index = i, .point = shape.origins[i]});
                }
                out.push_back(Grip{.kind = Kind::DimensionLine, .point = shape.line});
                const auto& box = shape.graphics.textBox;
                out.push_back(Grip{.kind = Kind::DimensionText,
                                   .point = shape.textAt.value_or((box[0] + box[2]) / 2.0)});
                return out;
            } else if constexpr (std::is_same_v<Shape, RegionEntity>) {
                return {Grip{.kind = Kind::Centroid, .point = regionCentroid(shape)}};
            } else if constexpr (std::is_same_v<Shape, SolidEntity>) {
                // REQ-019b-21: the grip of the centroid, as a region's.
                return {Grip{.kind = Kind::Centroid, .point = solidSummary(shape).centroid}};
            } else if constexpr (std::is_same_v<Shape, SurfaceEntity>) {
                // REQ-027-10: the grip of the centroid of its area, as a solid's.
                return {Grip{.kind = Kind::Centroid, .point = surfaceSummary(shape).centroid}};
            } else {
                static_assert(std::is_same_v<Shape, SplineEntity>);
                std::vector<Grip> out;
                if (!shape.fitPoints.empty()) {
                    for (std::size_t i = 0; i < shape.fitPoints.size(); ++i) {
                        out.push_back(
                            Grip{.kind = Kind::FitPoint, .index = i, .point = shape.fitPoints[i]});
                    }
                    return out;
                }
                for (std::size_t i = 0; i < controlGrips(shape); ++i) {
                    out.push_back(Grip{
                        .kind = Kind::ControlPoint, .index = i, .point = shape.controlPoints[i]});
                }
                return out;
            }
        },
        entity.shape);
}

Constructed<EntityShape> stretchGrip(const Entity& entity, const Grip& grip, const Vec3& to,
                                     double tol)
{
    return std::visit(
        // A copy to change (a region is only moved whole).
        // NOLINTNEXTLINE(performance-unnecessary-value-param)
        [&](auto shape) -> Constructed<EntityShape> {
            using Shape = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<Shape, DimensionEntity>) {
                // REQ-018-15: the line and the text only move; an origin
                // changes the measure. The graphics are made again by
                // followDimensions (design 018 §5.3, step 7).
                if (grip.kind == Kind::Origin && grip.index < shape.origins.size()) {
                    shape.origins[grip.index] = to;
                } else if (grip.kind == Kind::DimensionLine) {
                    shape.line = to;
                } else if (grip.kind == Kind::DimensionText) {
                    shape.textAt = to;
                } else {
                    noSuchGrip();
                }
                return shape;
            } else if constexpr (std::is_same_v<Shape, RegionEntity>) {
                // REQ-019-24: the centroid only moves the region.
                if (grip.kind != Kind::Centroid) {
                    noSuchGrip();
                }
                return std::get<RegionEntity>(
                    translated(Entity{.id = {}, .shape = shape}, to - grip.point, {}).shape);
            } else if constexpr (std::is_same_v<Shape, SolidEntity>) {
                // REQ-019b-21: the centroid only moves the solid.
                if (grip.kind != Kind::Centroid) {
                    noSuchGrip();
                }
                return std::get<SolidEntity>(
                    translated(Entity{.id = {}, .shape = shape}, to - grip.point, {}).shape);
            } else if constexpr (std::is_same_v<Shape, SurfaceEntity>) {
                // REQ-027-10: the centroid only moves the surface.
                if (grip.kind != Kind::Centroid) {
                    noSuchGrip();
                }
                return std::get<SurfaceEntity>(
                    translated(Entity{.id = {}, .shape = shape}, to - grip.point, {}).shape);
            } else if constexpr (std::is_same_v<Shape, PointEntity>) {
                if (grip.kind != Kind::Point) {
                    noSuchGrip();
                }
                shape.position = to;
                return shape;
            } else if constexpr (std::is_same_v<Shape, LineEntity>) {
                if (grip.kind == Kind::Mid) {
                    const Vec3 shift = to - (shape.start + shape.end) / 2.0;
                    shape.start += shift;
                    shape.end += shift;
                    return shape;
                }
                if (grip.kind != Kind::End || grip.index > 1) {
                    noSuchGrip();
                }
                (grip.index == 0 ? shape.start : shape.end) = to;
                if (!((shape.end - shape.start).norm() > tol)) {
                    return tl::unexpected(ConstructionError::Coincident);
                }
                return shape;
            } else if constexpr (std::is_same_v<Shape, PolylineEntity>) {
                if (grip.kind != Kind::Vertex || grip.index >= shape.vertices.size()) {
                    noSuchGrip();
                }
                return stretchVertex(std::move(shape), grip.index, to, tol);
            } else if constexpr (std::is_same_v<Shape, SplineEntity>) {
                return stretchSpline(std::move(shape), grip, to, tol);
            } else {
                // A circle, an arc or an ellipse: the center moves it.
                if (grip.kind == Kind::Center) {
                    shape.center = to;
                    return shape;
                }
                if constexpr (std::is_same_v<Shape, CircleEntity>) {
                    if (grip.kind != Kind::Quadrant || grip.index > 3) {
                        noSuchGrip();
                    }
                    const double radius =
                        inPlane(to - shape.center, shape.normal.normalized()).norm();
                    if (!(radius > tol)) {
                        return tl::unexpected(ConstructionError::ZeroLength);
                    }
                    shape.radius = radius;
                    return shape;
                } else if constexpr (std::is_same_v<Shape, ArcEntity>) {
                    if (grip.kind != Kind::End || grip.index > 1) {
                        noSuchGrip();
                    }
                    return stretchArc(shape, grip.index, to, tol);
                } else {
                    if (grip.kind != Kind::AxisEnd || grip.index > 3) {
                        noSuchGrip();
                    }
                    return stretchEllipse(std::move(shape), grip.index, to, tol);
                }
            }
        },
        entity.shape);
}

} // namespace fem::geom
