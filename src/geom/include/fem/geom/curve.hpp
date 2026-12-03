#pragma once

// Feature 015 (design §4, §5.1, §13): the curves of a drawing, as a
// parameter t over a domain [t0, t1] mapped to a point in space.

#include <fem/geom/drawing.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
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

// Lets the algorithms take the fast paths of the straight curves without a
// dynamic_cast in their loops.
enum class CurveKind : std::uint8_t { Line, Polyline, Other };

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

// REQ-015-08, 09: straight pieces through the vertices. The vertex k is at
// t = k; a closed polyline of n > 2 vertices has n pieces, the last back to
// the first vertex, and the domain [0, n]; otherwise n - 1 pieces and the
// domain [0, n - 1] (as geom::segmentsOf). A piece of a polyline keeps the
// parameters of its vertices (design §13) and is open.
class PolylineCurve final : public Curve
{
public:
    // At least two vertices; throws std::invalid_argument otherwise.
    PolylineCurve(std::vector<Vec3> vertices, bool closed);

    // Where a parameter falls: the piece and the local t in [0, 1] on it. A
    // vertex goes to the piece it starts; the end of the domain to the last
    // piece, at 1.
    struct Local
    {
        std::size_t piece = 0;
        double t = 0.0;
    };

    [[nodiscard]] std::size_t pieceCount() const noexcept { return m_parameters.size() - 1; }
    // The piece k as a line over [0, 1], for the local t of locate().
    [[nodiscard]] LineCurve pieceAt(std::size_t k) const;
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

private:
    PolylineCurve(std::vector<Vec3> vertices, std::vector<double> parameters);

    [[nodiscard]] const Vec3& vertexAt(std::size_t k) const
    {
        return m_vertices[k % m_vertices.size()];
    }

    std::vector<Vec3> m_vertices;
    std::vector<double> m_parameters;
    bool m_closed = false;
};

// REQ-015-08, 09: the curve of a line or a polyline; nullptr for a point.
[[nodiscard]] std::unique_ptr<Curve> curveOf(const Entity& entity);

} // namespace fem::geom
