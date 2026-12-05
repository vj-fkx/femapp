#include <fem/geom/curve.hpp>

#include <algorithm>
#include <iterator>
#include <numbers>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <variant>

namespace fem::geom {

namespace {

// Design §7: a piece outside the domain, or of no extent, is a programming
// error.
void checkPiece(const Interval& domain, double a, double b)
{
    if (a < domain.t0 || b <= a || domain.t1 < b) {
        throw std::invalid_argument("Curve::piece: [a, b] must be a nonempty part of the domain");
    }
}

} // namespace

std::vector<double> Curve::breaks() const
{
    const Interval d = domain();
    return {d.t0, d.t1};
}

LineCurve::LineCurve(Vec3 start, Vec3 end, Interval domain)
    : m_start(std::move(start))
    , m_end(std::move(end))
    , m_domain(domain)
{
    if (!(domain.t0 < domain.t1)) {
        throw std::invalid_argument("LineCurve: the domain must be nonempty");
    }
}

Vec3 LineCurve::point(double t) const
{
    // With the default domain, u is t itself.
    const double u =
        (std::clamp(t, m_domain.t0, m_domain.t1) - m_domain.t0) / (m_domain.t1 - m_domain.t0);
    return m_start + u * (m_end - m_start);
}

CurveDerivatives LineCurve::derivatives(double t) const
{
    return {.point = point(t),
            .first = (m_end - m_start) / (m_domain.t1 - m_domain.t0),
            .second = Vec3::Zero()};
}

Box LineCurve::box() const
{
    return {.min = m_start.cwiseMin(m_end), .max = m_start.cwiseMax(m_end)};
}

std::unique_ptr<Curve> LineCurve::piece(double a, double b) const
{
    checkPiece(m_domain, a, b);
    return std::make_unique<LineCurve>(point(a), point(b), Interval{.t0 = a, .t1 = b});
}

PolylineCurve::PolylineCurve(std::vector<Vec3> vertices, bool closed)
    : m_vertices(std::move(vertices))
{
    if (m_vertices.size() < 2) {
        throw std::invalid_argument("PolylineCurve: at least two vertices");
    }
    // As geom::segmentsOf: two vertices never close.
    m_closed = closed && m_vertices.size() > 2;
    const std::size_t pieces = m_closed ? m_vertices.size() : m_vertices.size() - 1;
    m_parameters.reserve(pieces + 1);
    for (std::size_t k = 0; k <= pieces; ++k) {
        m_parameters.push_back(static_cast<double>(k));
    }
}

PolylineCurve::PolylineCurve(std::vector<Vec3> vertices, std::vector<double> parameters)
    : m_vertices(std::move(vertices))
    , m_parameters(std::move(parameters))
{}

LineCurve PolylineCurve::pieceAt(std::size_t k) const
{
    return {vertexAt(k), vertexAt(k + 1)};
}

PolylineCurve::Local PolylineCurve::locate(double t) const
{
    const double tc = std::clamp(t, m_parameters.front(), m_parameters.back());
    // The last parameter not after t, but never the end of the domain.
    const auto after = std::ranges::upper_bound(m_parameters, tc);
    const auto k = std::min(
        static_cast<std::size_t>(std::distance(m_parameters.begin(), after)) - 1, pieceCount() - 1);
    // With the default parameters, the local t is t - k exactly.
    const double t0 = m_parameters[k];
    return {.piece = k, .t = (tc - t0) / (m_parameters[k + 1] - t0)};
}

Interval PolylineCurve::domain() const noexcept
{
    return {.t0 = m_parameters.front(), .t1 = m_parameters.back()};
}

Vec3 PolylineCurve::point(double t) const
{
    const Local local = locate(t);
    const Vec3& a = vertexAt(local.piece);
    const Vec3& b = vertexAt(local.piece + 1);
    return a + local.t * (b - a);
}

CurveDerivatives PolylineCurve::derivatives(double t) const
{
    const Local local = locate(t);
    const Vec3& a = vertexAt(local.piece);
    const Vec3& b = vertexAt(local.piece + 1);
    const double span = m_parameters[local.piece + 1] - m_parameters[local.piece];
    return {.point = a + local.t * (b - a), .first = (b - a) / span, .second = Vec3::Zero()};
}

Box PolylineCurve::box() const
{
    Box box{.min = m_vertices.front(), .max = m_vertices.front()};
    for (const Vec3& v : m_vertices) {
        box.min = box.min.cwiseMin(v);
        box.max = box.max.cwiseMax(v);
    }
    return box;
}

std::vector<double> PolylineCurve::breaks() const
{
    return m_parameters;
}

std::unique_ptr<Curve> PolylineCurve::piece(double a, double b) const
{
    checkPiece(domain(), a, b);
    std::vector<Vec3> vertices{point(a)};
    std::vector<double> parameters{a};
    for (std::size_t k = 0; k < m_parameters.size(); ++k) {
        if (a < m_parameters[k] && m_parameters[k] < b) {
            vertices.push_back(vertexAt(k));
            parameters.push_back(m_parameters[k]);
        }
    }
    vertices.push_back(point(b));
    parameters.push_back(b);
    // The private constructor: make_unique cannot reach it.
    return std::unique_ptr<Curve>(new PolylineCurve(std::move(vertices), std::move(parameters)));
}

std::unique_ptr<Curve> curveOf(const Entity& entity)
{
    return std::visit(
        [](const auto& shape) -> std::unique_ptr<Curve> {
            using Shape = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<Shape, LineEntity>) {
                return std::make_unique<LineCurve>(shape.start, shape.end);
            } else if constexpr (std::is_same_v<Shape, PolylineEntity>) {
                return std::make_unique<PolylineCurve>(shape.vertices, shape.closed);
            } else if constexpr (std::is_same_v<Shape, CircleEntity>) {
                return std::make_unique<ArcCurve>(shape.center, shape.radius, shape.normal, 0.0,
                                                  2.0 * std::numbers::pi);
            } else if constexpr (std::is_same_v<Shape, ArcEntity>) {
                return std::make_unique<ArcCurve>(shape.center, shape.radius, shape.normal,
                                                  shape.startAngle,
                                                  arcSweep(shape.startAngle, shape.endAngle));
            } else {
                return nullptr;
            }
        },
        entity.shape);
}

} // namespace fem::geom
