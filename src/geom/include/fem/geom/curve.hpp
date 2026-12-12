#pragma once

// Feature 015 (design §4, §5.1, §13): the curves of a drawing, as a
// parameter t over a domain [t0, t1] mapped to a point in space.

#include <fem/geom/drawing.hpp>
#include <fem/geom/plane_frame.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace fem::geom {

struct Interval
{
    double t0 = 0.0;
    double t1 = 1.0;
};

struct CurveDerivatives
{
    Vec3 point = Vec3::Zero();
    Vec3 first = Vec3::Zero();  // dC/dt
    Vec3 second = Vec3::Zero(); // d2C/dt2
};

// Lets the algorithms take the fast paths of the straight curves (and, from
// feature 016, of the arcs) without a dynamic_cast in their loops.
enum class CurveKind : std::uint8_t { Line, Polyline, Arc, Ellipse, Spline, Other };

// REQ-015-01
class Curve
{
public:
    virtual ~Curve() = default;

    [[nodiscard]] virtual CurveKind kind() const noexcept = 0;
    [[nodiscard]] virtual Interval domain() const noexcept = 0;
    [[nodiscard]] virtual bool closed() const noexcept = 0;
    // t is clamped to the domain.
    [[nodiscard]] virtual Vec3 point(double t) const = 0;
    [[nodiscard]] virtual CurveDerivatives derivatives(double t) const = 0;
    // A box that contains the curve (not necessarily the tightest).
    [[nodiscard]] virtual Box box() const = 0;
    // The parameters, in order, where the tangent may jump (the ends
    // included); the generic algorithms never cross them inside a step.
    // By default the ends of the domain.
    [[nodiscard]] virtual std::vector<double> breaks() const;
    // REQ-015-07: the same geometry on [a, b], t0 <= a < b <= t1, with the
    // parameters of this curve: the piece has the domain [a, b] and the same
    // point at every t in it. Throws std::invalid_argument otherwise.
    [[nodiscard]] virtual std::unique_ptr<Curve> piece(double a, double b) const = 0;

protected:
    Curve() = default;
    Curve(const Curve&) = default;
    Curve(Curve&&) = default;
    Curve& operator=(const Curve&) = default;
    Curve& operator=(Curve&&) = default;
};

// REQ-015-08: the straight line from `start` to `end`, over `domain`
// ([0, 1] by default): start + (t - t0) / (t1 - t0) (end - start).
class LineCurve final : public Curve
{
public:
    LineCurve(Vec3 start, Vec3 end, Interval domain = {});

    [[nodiscard]] const Vec3& start() const noexcept { return m_start; }
    [[nodiscard]] const Vec3& end() const noexcept { return m_end; }

    [[nodiscard]] CurveKind kind() const noexcept override { return CurveKind::Line; }
    [[nodiscard]] Interval domain() const noexcept override { return m_domain; }
    [[nodiscard]] bool closed() const noexcept override { return false; }
    [[nodiscard]] Vec3 point(double t) const override;
    [[nodiscard]] CurveDerivatives derivatives(double t) const override;
    [[nodiscard]] Box box() const override;
    [[nodiscard]] std::unique_ptr<Curve> piece(double a, double b) const override;

private:
    Vec3 m_start;
    Vec3 m_end;
    Interval m_domain;
};

// REQ-016-01, 05 (design 016 §4, §5.2): a circle or a circular arc. t is the
// angle in radians in the axes of planeFrame(normal), on [start, start +
// sweep], counterclockwise about the normal: C(t) = center + radius (cos t x
// + sin t y). A sweep of 2 pi is a whole circle, and closed. Everything is
// computed relative to the center.
class ArcCurve final : public Curve
{
public:
    // radius > 0, 0 < sweep <= 2 pi, normal not zero; throws
    // std::invalid_argument otherwise.
    ArcCurve(Vec3 center, double radius, const Vec3& normal, double start, double sweep);

    [[nodiscard]] const Vec3& center() const noexcept { return m_center; }
    [[nodiscard]] double radius() const noexcept { return m_radius; }
    [[nodiscard]] const PlaneFrame& frame() const noexcept { return m_frame; }
    [[nodiscard]] double start() const noexcept { return m_start; }
    [[nodiscard]] double sweep() const noexcept { return m_sweep; }

    [[nodiscard]] CurveKind kind() const noexcept override { return CurveKind::Arc; }
    [[nodiscard]] Interval domain() const noexcept override;
    [[nodiscard]] bool closed() const noexcept override;
    [[nodiscard]] Vec3 point(double t) const override;
    [[nodiscard]] CurveDerivatives derivatives(double t) const override;
    // The ends, and the extremes of the circle along x, y and z that fall
    // on the arc: the tightest box.
    [[nodiscard]] Box box() const override;
    [[nodiscard]] std::unique_ptr<Curve> piece(double a, double b) const override;

private:
    // The point minus the center, at an angle not clamped.
    [[nodiscard]] Vec3 offsetAt(double angle) const;

    Vec3 m_center;
    double m_radius;
    Vec3 m_normal; // as given, for the pieces
    PlaneFrame m_frame;
    double m_start;
    double m_sweep;
};

// REQ-016-02, 05 (design 016 §4, §5.2): an ellipse or an elliptical arc, as
// the DXF ELLIPSE. t is the eccentric anomaly on [start, start + sweep]:
// C(t) = center + a cos t x + b sin t y, with x along the major axis, a its
// length, b = ratio a, and y = normal x x. A sweep of 2 pi is the whole
// ellipse, and closed. Everything is computed relative to the center; the
// paths of the 015 do the rest (design 016 §5.3).
class EllipseCurve final : public Curve
{
public:
    // The major axis finite and not along the normal (its part across the
    // normal is taken), 0 < ratio <= 1, the normal finite and not zero, 0 <
    // sweep <= 2 pi; throws std::invalid_argument otherwise.
    EllipseCurve(Vec3 center, const Vec3& majorAxis, double ratio, const Vec3& normal, double start,
                 double sweep);

    [[nodiscard]] const Vec3& center() const noexcept { return m_center; }
    // From the center to the ends of the axes at t = 0 and t = pi / 2.
    [[nodiscard]] Vec3 majorAxis() const { return m_major * m_frame.x; }
    [[nodiscard]] Vec3 minorAxis() const { return m_minor * m_frame.y; }
    [[nodiscard]] double ratio() const noexcept { return m_minor / m_major; }
    // x along the major axis, z the unit normal.
    [[nodiscard]] const PlaneFrame& frame() const noexcept { return m_frame; }
    [[nodiscard]] double start() const noexcept { return m_start; }
    [[nodiscard]] double sweep() const noexcept { return m_sweep; }

    [[nodiscard]] CurveKind kind() const noexcept override { return CurveKind::Ellipse; }
    [[nodiscard]] Interval domain() const noexcept override;
    [[nodiscard]] bool closed() const noexcept override;
    [[nodiscard]] Vec3 point(double t) const override;
    [[nodiscard]] CurveDerivatives derivatives(double t) const override;
    // The ends, and the extremes of the ellipse along x, y and z that fall
    // on the arc: the tightest box.
    [[nodiscard]] Box box() const override;
    [[nodiscard]] std::unique_ptr<Curve> piece(double a, double b) const override;

private:
    // The point minus the center, at a t not clamped.
    [[nodiscard]] Vec3 offsetAt(double t) const;

    Vec3 m_center;
    double m_major = 1.0; // a
    double m_minor = 1.0; // b
    PlaneFrame m_frame;
    double m_start;
    double m_sweep;
};

// REQ-016-09 (design 016 §5.2): the eccentric anomaly of the point of an
// ellipse at `angle` from its major axis, as AutoCAD converts the angles of
// the command: atan2(sin angle, ratio cos angle), in the same turn as the
// angle (within pi of it).
[[nodiscard]] double eccentricAnomaly(double angle, double ratio);

// REQ-016-03, 05 (design 016 §4, §5.2): a NURBS of degree p (1 to 5)
// over its knot vector u_0 <= ... <= u_m, m = points + p, with positive
// weights (none: all 1). The domain is [u_p, u_{m - p}]: the whole curve
// when the knots are clamped (open), the periodic part when it is closed
// (the first p points repeated at the end). The points come from de Boor in
// homogeneous coordinates, the derivatives from those of the basis (Piegl
// and Tiller A2.3, A4.2), all relative to the first control point. The
// breaks are the ends and the knots of multiplicity >= p inside, where the
// tangent may turn; the box is that of the control points (the convex
// hull).
class NurbsCurve final : public Curve
{
public:
    // 1 <= degree <= 5, at least degree + 1 points, points + degree + 1
    // knots, finite and in order, the domain not empty, the weights empty or
    // one for each point, finite and positive; throws std::invalid_argument
    // otherwise.
    NurbsCurve(int degree, std::vector<Vec3> points, std::vector<double> knots,
               std::vector<double> weights, bool closed);

    [[nodiscard]] int degree() const noexcept { return m_degree; }
    [[nodiscard]] std::span<const double> knots() const noexcept { return m_knots; }

    [[nodiscard]] CurveKind kind() const noexcept override { return CurveKind::Spline; }
    [[nodiscard]] Interval domain() const noexcept override { return m_domain; }
    [[nodiscard]] bool closed() const noexcept override { return m_closed; }
    [[nodiscard]] Vec3 point(double t) const override;
    [[nodiscard]] CurveDerivatives derivatives(double t) const override;
    [[nodiscard]] Box box() const override;
    [[nodiscard]] std::vector<double> breaks() const override;
    // The same curve over [a, b], its parameters kept, and open.
    [[nodiscard]] std::unique_ptr<Curve> piece(double a, double b) const override;

private:
    // The span k of t: u_k <= t < u_{k+1}, within p <= k < m - p; the last
    // nonempty one at the end of the domain.
    [[nodiscard]] std::size_t span(double t) const;

    int m_degree = 3;
    Vec3 m_origin = Vec3::Zero();               // the first control point
    std::vector<Eigen::Vector4d> m_homogeneous; // (w (P - origin), w)
    std::vector<double> m_knots;
    Interval m_domain;
    bool m_closed = false;
};

// REQ-017-17 (design 017 §5.2): the knot u inserted `times` times in
// `spline` by Boehm's algorithm in homogeneous coordinates (Piegl and
// Tiller A5.1), but never past the multiplicity p. The curve is the same,
// point for point; u must be in the domain. The fit points are dropped,
// since the knots no longer come from them; the weights stay empty when
// they were.
[[nodiscard]] SplineEntity insertKnot(const SplineEntity& spline, double u, int times);
// The part of `spline` over [a, b], t0 <= a < b <= t1, as an open clamped
// spline with the same parameters: a and b are inserted up to the
// multiplicity p and the control points outside are dropped. Over the whole
// domain it turns a periodic closed spline into an open clamped one with
// the same points. Throws std::invalid_argument when [a, b] is not a
// nonempty part of the domain.
[[nodiscard]] SplineEntity clampedPart(const SplineEntity& spline, double a, double b);

// REQ-015-08, 09: pieces through the vertices. The vertex k is at t = k; a
// closed polyline of n > 2 vertices has n pieces, the last back to the
// first vertex, and the domain [0, n]; otherwise n - 1 pieces and the domain
// [0, n - 1] (as geom::segmentsOf). A piece of a polyline keeps the
// parameters of its vertices (design §13) and is open.
//
// REQ-016-04 (design 016 §5.1, §5.2): the piece k is straight, or an arc
// when bulges[k] = tan(sweep / 4) is not zero (> 0: counterclockwise about
// `normal`), in the plane of the normal; its local t goes linearly in the
// angle. Without bulges (or with all of them zero), the polyline is the
// straight one of 015, bit for bit.
class PolylineCurve final : public Curve
{
public:
    // At least two vertices, the normal finite and not zero, the bulges
    // finite: empty, or one for each piece (a closed polyline of two
    // vertices, which does not close, leaves its second one out); throws
    // std::invalid_argument otherwise.
    PolylineCurve(std::vector<Vec3> vertices, bool closed, std::vector<double> bulges = {},
                  Vec3 normal = Vec3::UnitZ());

    // Where a parameter falls: the piece and the local t in [0, 1] on it. A
    // vertex goes to the piece it starts; the end of the domain to the last
    // piece, at 1.
    struct Local
    {
        std::size_t piece = 0;
        double t = 0.0;
    };

    [[nodiscard]] std::size_t pieceCount() const noexcept { return m_parameters.size() - 1; }
    // Whether the piece k is straight (always, without bulges).
    [[nodiscard]] bool straight(std::size_t k) const noexcept
    {
        return m_arcs.empty() || !m_arcs[k].has_value();
    }
    // Whether some piece is an arc.
    [[nodiscard]] bool hasArcs() const noexcept { return !m_arcs.empty(); }
    // The piece k as a line over [0, 1], for the local t of locate(): the
    // chord of an arc piece.
    [[nodiscard]] LineCurve pieceAt(std::size_t k) const;
    // The arc of the piece k, an arc piece only: the local t is at the angle
    // start + t sweep.
    [[nodiscard]] const ArcCurve& arcAt(std::size_t k) const;
    [[nodiscard]] Local locate(double t) const;
    // The vertices, without the first one repeated when closed.
    [[nodiscard]] std::span<const Vec3> vertices() const noexcept { return m_vertices; }
    // The parameter of each end of a piece: pieceCount() + 1 values.
    [[nodiscard]] std::span<const double> parameters() const noexcept { return m_parameters; }

    [[nodiscard]] CurveKind kind() const noexcept override { return CurveKind::Polyline; }
    [[nodiscard]] Interval domain() const noexcept override;
    [[nodiscard]] bool closed() const noexcept override { return m_closed; }
    [[nodiscard]] Vec3 point(double t) const override;
    [[nodiscard]] CurveDerivatives derivatives(double t) const override;
    [[nodiscard]] Box box() const override;
    [[nodiscard]] std::vector<double> breaks() const override;
    [[nodiscard]] std::unique_ptr<Curve> piece(double a, double b) const override;

    // One for each piece (0: straight), or empty without arcs.
    [[nodiscard]] std::span<const double> bulges() const noexcept { return m_bulges; }
    [[nodiscard]] const Vec3& normal() const noexcept { return m_normal; }

private:
    PolylineCurve(std::vector<Vec3> vertices, std::vector<double> parameters,
                  std::vector<double> bulges, Vec3 normal);

    // The arcs of the bulges, or none when all are zero.
    void makeArcs();
    // The angle of the arc piece k at its local t.
    [[nodiscard]] double angleAt(std::size_t k, double t) const;

    [[nodiscard]] const Vec3& vertexAt(std::size_t k) const
    {
        return m_vertices[k % m_vertices.size()];
    }

    std::vector<Vec3> m_vertices;
    std::vector<double> m_parameters;
    bool m_closed = false;
    std::vector<double> m_bulges;
    Vec3 m_normal = Vec3::UnitZ();
    std::vector<std::optional<ArcCurve>> m_arcs; // empty without arcs
};

// The sweep of the DXF arc from `startAngle` to `endAngle`, counterclockwise:
// in (0, 2 pi]; equal angles give the whole circle.
[[nodiscard]] double arcSweep(double startAngle, double endAngle);

// REQ-015-08, 09, 016-05: the curve of a line, a polyline, a circle, an
// arc, an ellipse or a spline; nullptr for a point.
[[nodiscard]] std::unique_ptr<Curve> curveOf(const Entity& entity);

// REQ-016-16 (design 016 §4): the center of a circle, an arc or an ellipse,
// or of each arc piece of a polyline, in order; none for the other shapes.
// The snaps read them without knowing the kind.
[[nodiscard]] std::vector<Vec3> centersOf(const Entity& entity);

} // namespace fem::geom
