#include <fem/geom/curve.hpp>
#include <fem/geom/plane_frame.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <utility>

// Feature 016, T07 (design §4, §5.2; REQ-016-01, 05): the circle and the
// circular arc as a curve.

namespace fem::geom {

namespace {

constexpr double kTwoPi = 2.0 * std::numbers::pi;

// `angle` lies on the arc from `start` over `sweep`, the turns aside.
bool onArc(double angle, double start, double sweep)
{
    double u = std::fmod(angle - start, kTwoPi);
    if (u < 0.0) {
        u += kTwoPi;
    }
    return u <= sweep;
}

PlaneFrame checkedFrame(const Vec3& normal)
{
    if (!(normal.norm() > 0.0) || !normal.allFinite()) {
        throw std::invalid_argument("ArcCurve: the normal must be finite and not zero");
    }
    return planeFrame(normal);
}

} // namespace

double arcSweep(double startAngle, double endAngle)
{
    double sweep = std::fmod(endAngle - startAngle, kTwoPi);
    if (sweep <= 0.0) {
        sweep += kTwoPi;
    }
    return sweep;
}

ArcCurve::ArcCurve(Vec3 center, double radius, const Vec3& normal, double start, double sweep)
    : m_center(std::move(center))
    , m_radius(radius)
    , m_normal(normal)
    , m_frame(checkedFrame(normal))
    , m_start(start)
    , m_sweep(sweep)
{
    if (!(radius > 0.0) || !std::isfinite(radius)) {
        throw std::invalid_argument("ArcCurve: the radius must be finite and positive");
    }
    const bool sweepInRange = sweep > 0.0 && sweep <= kTwoPi; // false for NaN
    if (!sweepInRange || !std::isfinite(start)) {
        throw std::invalid_argument("ArcCurve: the sweep must be in (0, 2 pi]");
    }
}

Interval ArcCurve::domain() const noexcept
{
    return {.t0 = m_start, .t1 = m_start + m_sweep};
}

bool ArcCurve::closed() const noexcept
{
    return m_sweep >= kTwoPi;
}

Vec3 ArcCurve::offsetAt(double angle) const
{
    return m_radius * (std::cos(angle) * m_frame.x + std::sin(angle) * m_frame.y);
}

Vec3 ArcCurve::point(double t) const
{
    const Interval d = domain();
    const double tc = std::clamp(t, d.t0, d.t1);
    // The end of a circle is exactly its start.
    return m_center + offsetAt(closed() && tc == d.t1 ? d.t0 : tc);
}

CurveDerivatives ArcCurve::derivatives(double t) const
{
    const Interval d = domain();
    const double tc = std::clamp(t, d.t0, d.t1);
    const double c = std::cos(tc);
    const double s = std::sin(tc);
    const Vec3 radial = m_radius * (c * m_frame.x + s * m_frame.y);
    return {
        .point = point(t), .first = m_radius * (-s * m_frame.x + c * m_frame.y), .second = -radial};
}

Box ArcCurve::box() const
{
    const Interval d = domain();
    Vec3 low = offsetAt(d.t0).cwiseMin(offsetAt(d.t1));
    Vec3 high = offsetAt(d.t0).cwiseMax(offsetAt(d.t1));
    for (int i = 0; i < 3; ++i) {
        // The coordinate i of the offset is r A cos(t - phi), A the length
        // of (x_i, y_i): largest at phi, smallest at phi + pi.
        const double a = std::hypot(m_frame.x(i), m_frame.y(i));
        if (a == 0.0) {
            continue;
        }
        const double phi = std::atan2(m_frame.y(i), m_frame.x(i));
        if (closed() || onArc(phi, m_start, m_sweep)) {
            high(i) = m_radius * a;
        }
        if (closed() || onArc(phi + std::numbers::pi, m_start, m_sweep)) {
            low(i) = -m_radius * a;
        }
    }
    return {.min = m_center + low, .max = m_center + high};
}

std::unique_ptr<Curve> ArcCurve::piece(double a, double b) const
{
    const Interval d = domain();
    if (a < d.t0 || b <= a || d.t1 < b) {
        throw std::invalid_argument("Curve::piece: [a, b] must be a nonempty part of the domain");
    }
    return std::make_unique<ArcCurve>(m_center, m_radius, m_normal, a, b - a);
}

} // namespace fem::geom
