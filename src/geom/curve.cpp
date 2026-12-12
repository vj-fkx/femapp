#include <fem/geom/curve.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <iterator>
#include <numbers>
#include <optional>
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

// The arc of a piece that has one (the callers check `straight` first).
const ArcCurve& arcIn(const std::optional<ArcCurve>& arc)
{
    if (!arc.has_value()) {
        throw std::logic_error("PolylineCurve: the piece has no arc");
    }
    return *arc;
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

PolylineCurve::PolylineCurve(std::vector<Vec3> vertices, bool closed, std::vector<double> bulges,
                             Vec3 normal)
    : m_vertices(std::move(vertices))
    , m_bulges(std::move(bulges))
    , m_normal(std::move(normal))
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
    if (!m_bulges.empty() && m_bulges.size() < pieces) {
        throw std::invalid_argument("PolylineCurve: one bulge for each piece");
    }
    m_bulges.resize(std::min(m_bulges.size(), pieces));
    makeArcs();
}

PolylineCurve::PolylineCurve(std::vector<Vec3> vertices, std::vector<double> parameters,
                             std::vector<double> bulges, Vec3 normal)
    : m_vertices(std::move(vertices))
    , m_parameters(std::move(parameters))
    , m_bulges(std::move(bulges))
    , m_normal(std::move(normal))
{
    makeArcs();
}

// Design 016 §5.1: the arc of the bulge b over the chord from a to b, in the
// plane of the normal n: the sweep 4 atan|b|, the radius |chord| / (2 sin
// (sweep / 2)), and the center r cos(sweep / 2) to the left of the chord
// about the normal of the turn (n, or -n for b < 0), from its middle. The
// arc goes counterclockwise about that normal.
void PolylineCurve::makeArcs()
{
    const bool anyArc = std::ranges::any_of(m_bulges, [](double b) { return b != 0.0; });
    if (!anyArc) {
        m_bulges.clear();
        return;
    }
    const bool finite = std::ranges::all_of(m_bulges, [](double b) { return std::isfinite(b); });
    if (!finite || !(m_normal.norm() > 0.0) || !m_normal.allFinite()) {
        throw std::invalid_argument("PolylineCurve: finite bulges and a normal not zero");
    }
    const Vec3 n = m_normal.normalized();
    m_arcs.resize(pieceCount());
    for (std::size_t k = 0; k < pieceCount(); ++k) {
        const double bulge = m_bulges[k];
        const Vec3& a = vertexAt(k);
        const Vec3& b = vertexAt(k + 1);
        const Vec3 d = b - a;
        const Vec3 chord = d - d.dot(n) * n;
        const double length = chord.norm();
        if (bulge == 0.0 || !(length > 0.0)) {
            continue; // straight, or a piece of no extent
        }
        const Vec3 turn = bulge > 0.0 ? n : Vec3(-n);
        const double sweep = 4.0 * std::atan(std::abs(bulge));
        const double radius = 0.5 * length / std::sin(0.5 * sweep);
        const Vec3 left = turn.cross(chord) / length;
        const Vec3 center = a + 0.5 * d + radius * std::cos(0.5 * sweep) * left;
        const PlaneFrame f = planeFrame(turn);
        const Vec3 v = a - center;
        const double start = std::atan2(v.dot(f.y), v.dot(f.x));
        m_arcs[k].emplace(center, radius, turn, start, sweep);
    }
}

double PolylineCurve::angleAt(std::size_t k, double t) const
{
    const ArcCurve& arc = arcIn(m_arcs[k]);
    return t >= 1.0 ? arc.domain().t1 : arc.start() + t * arc.sweep();
}

LineCurve PolylineCurve::pieceAt(std::size_t k) const
{
    return {vertexAt(k), vertexAt(k + 1)};
}

const ArcCurve& PolylineCurve::arcAt(std::size_t k) const
{
    if (straight(k)) {
        throw std::invalid_argument("PolylineCurve::arcAt: the piece is straight");
    }
    return arcIn(m_arcs[k]);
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
    if (straight(local.piece)) {
        return a + local.t * (b - a);
    }
    // The vertices exactly at the ends of an arc piece.
    if (local.t <= 0.0) {
        return a;
    }
    if (local.t >= 1.0) {
        return b;
    }
    return arcAt(local.piece).point(angleAt(local.piece, local.t));
}

CurveDerivatives PolylineCurve::derivatives(double t) const
{
    const Local local = locate(t);
    const Vec3& a = vertexAt(local.piece);
    const Vec3& b = vertexAt(local.piece + 1);
    const double span = m_parameters[local.piece + 1] - m_parameters[local.piece];
    if (straight(local.piece)) {
        return {.point = a + local.t * (b - a), .first = (b - a) / span, .second = Vec3::Zero()};
    }
    const ArcCurve& arc = arcIn(m_arcs[local.piece]);
    const CurveDerivatives d = arc.derivatives(angleAt(local.piece, local.t));
    // d(angle)/dt, constant over the piece.
    const double rate = arc.sweep() / span;
    return {.point = point(t), .first = rate * d.first, .second = rate * rate * d.second};
}

Box PolylineCurve::box() const
{
    Box box{.min = m_vertices.front(), .max = m_vertices.front()};
    for (const Vec3& v : m_vertices) {
        box.min = box.min.cwiseMin(v);
        box.max = box.max.cwiseMax(v);
    }
    for (const std::optional<ArcCurve>& arc : m_arcs) {
        if (arc) {
            const Box b = arc->box();
            box.min = box.min.cwiseMin(b.min);
            box.max = box.max.cwiseMax(b.max);
        }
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
    // A part of an arc piece is the arc of the same part of its sweep.
    std::vector<double> bulges;
    if (hasArcs()) {
        bulges.reserve(parameters.size() - 1);
        for (std::size_t i = 0; i + 1 < parameters.size(); ++i) {
            const std::size_t k = locate(parameters[i]).piece;
            const double bulge = m_bulges[k];
            if (straight(k)) {
                bulges.push_back(0.0); // straight, or of no extent
                continue;
            }
            const double part =
                (parameters[i + 1] - parameters[i]) / (m_parameters[k + 1] - m_parameters[k]);
            const double sweep = part * arcAt(k).sweep();
            bulges.push_back(std::copysign(std::tan(0.25 * sweep), bulge));
        }
    }
    // The private constructor: make_unique cannot reach it.
    return std::unique_ptr<Curve>(
        new PolylineCurve(std::move(vertices), std::move(parameters), std::move(bulges), m_normal));
}

std::unique_ptr<Curve> curveOf(const Entity& entity)
{
    return std::visit(
        [](const auto& shape) -> std::unique_ptr<Curve> {
            using Shape = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<Shape, LineEntity>) {
                return std::make_unique<LineCurve>(shape.start, shape.end);
            } else if constexpr (std::is_same_v<Shape, PolylineEntity>) {
                return std::make_unique<PolylineCurve>(shape.vertices, shape.closed, shape.bulges,
                                                       shape.normal);
            } else if constexpr (std::is_same_v<Shape, CircleEntity>) {
                return std::make_unique<ArcCurve>(shape.center, shape.radius, shape.normal, 0.0,
                                                  2.0 * std::numbers::pi);
            } else if constexpr (std::is_same_v<Shape, ArcEntity>) {
                return std::make_unique<ArcCurve>(shape.center, shape.radius, shape.normal,
                                                  shape.startAngle,
                                                  arcSweep(shape.startAngle, shape.endAngle));
            } else if constexpr (std::is_same_v<Shape, EllipseEntity>) {
                // As the DXF: equal parameters give the whole ellipse.
                return std::make_unique<EllipseCurve>(
                    shape.center, shape.majorAxis, shape.ratio, shape.normal, shape.startParameter,
                    arcSweep(shape.startParameter, shape.endParameter));
            } else if constexpr (std::is_same_v<Shape, SplineEntity>) {
                return std::make_unique<NurbsCurve>(shape.degree, shape.controlPoints, shape.knots,
                                                    shape.weights, shape.closed);
            } else {
                return nullptr;
            }
        },
        entity.shape);
}

std::vector<Vec3> centersOf(const Entity& entity)
{
    return std::visit(
        [](const auto& shape) -> std::vector<Vec3> {
            using Shape = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<Shape, CircleEntity> || std::is_same_v<Shape, ArcEntity> ||
                          std::is_same_v<Shape, EllipseEntity>) {
                return {shape.center};
            } else if constexpr (std::is_same_v<Shape, PolylineEntity>) {
                const bool arcs =
                    std::ranges::any_of(shape.bulges, [](double b) { return b != 0.0; });
                if (!arcs || shape.vertices.size() < 2) {
                    return {};
                }
                const PolylineCurve curve(shape.vertices, shape.closed, shape.bulges, shape.normal);
                std::vector<Vec3> centers;
                for (std::size_t k = 0; k < curve.pieceCount(); ++k) {
                    if (!curve.straight(k)) {
                        centers.push_back(curve.arcAt(k).center());
                    }
                }
                return centers;
            } else {
                return {};
            }
        },
        entity.shape);
}

} // namespace fem::geom
