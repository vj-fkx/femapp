#include <fem/geom/curve.hpp>
#include <fem/geom/plane_frame.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <utility>

// Feature 016, T11 (design §4, §5.2; REQ-016-02, 05): the ellipse and the
// elliptical arc as a curve.

namespace fem::geom {

namespace {

constexpr double kTwoPi = 2.0 * std::numbers::pi;

// `t` lies on the arc from `start` over `sweep`, the turns aside.
bool onArc(double t, double start, double sweep)
{
    double u = std::fmod(t - start, kTwoPi);
    if (u < 0.0) {
        u += kTwoPi;
    }
    return u <= sweep;
}

// x along the part of the major axis across the normal, z the unit normal.
PlaneFrame ellipseFrame(const Vec3& majorAxis, const Vec3& normal)
{
    if (!(normal.norm() > 0.0) || !normal.allFinite() || !majorAxis.allFinite()) {
        throw std::invalid_argument("EllipseCurve: the axis and the normal must be finite");
    }
    const Vec3 z = normal.normalized();
    const Vec3 across = majorAxis - majorAxis.dot(z) * z;
    if (!(across.norm() > 0.0)) {
        throw std::invalid_argument("EllipseCurve: the major axis must cross the normal");
    }
    const Vec3 x = across.normalized();
    return {.x = x, .y = z.cross(x), .z = z};
}

} // namespace

double eccentricAnomaly(double angle, double ratio)
{
    const double t = std::atan2(std::sin(angle), ratio * std::cos(angle));
    // atan2 gives (-pi, pi]: the turn of the angle back.
    return t + kTwoPi * std::round((angle - t) / kTwoPi);
}

EllipseCurve::EllipseCurve(Vec3 center, const Vec3& majorAxis, double ratio, const Vec3& normal,
                           double start, double sweep)
    : m_center(std::move(center))
    , m_frame(ellipseFrame(majorAxis, normal))
    , m_start(start)
    , m_sweep(sweep)
{
    m_major = (majorAxis - majorAxis.dot(m_frame.z) * m_frame.z).norm();
    const bool ratioInRange = ratio > 0.0 && ratio <= 1.0; // false for NaN
    if (!ratioInRange || !std::isfinite(m_major)) {
        throw std::invalid_argument("EllipseCurve: the ratio must be in (0, 1]");
    }
    m_minor = ratio * m_major;
    const bool sweepInRange = sweep > 0.0 && sweep <= kTwoPi; // false for NaN
    if (!sweepInRange || !std::isfinite(start) || !m_center.allFinite()) {
        throw std::invalid_argument("EllipseCurve: the sweep must be in (0, 2 pi]");
    }
}

Interval EllipseCurve::domain() const noexcept
{
    return {.t0 = m_start, .t1 = m_start + m_sweep};
}

bool EllipseCurve::closed() const noexcept
{
    return m_sweep >= kTwoPi;
}

Vec3 EllipseCurve::offsetAt(double t) const
{
    return m_major * std::cos(t) * m_frame.x + m_minor * std::sin(t) * m_frame.y;
}

Vec3 EllipseCurve::point(double t) const
{
    const Interval d = domain();
    const double tc = std::clamp(t, d.t0, d.t1);
    // The end of a whole ellipse is exactly its start.
    return m_center + offsetAt(closed() && tc == d.t1 ? d.t0 : tc);
}

CurveDerivatives EllipseCurve::derivatives(double t) const
{
    const Interval d = domain();
    const double tc = std::clamp(t, d.t0, d.t1);
    const double c = std::cos(tc);
    const double s = std::sin(tc);
    return {.point = point(t),
            .first = -m_major * s * m_frame.x + m_minor * c * m_frame.y,
            .second = -m_major * c * m_frame.x - m_minor * s * m_frame.y};
}

Box EllipseCurve::box() const
{
    const Interval d = domain();
    Vec3 low = offsetAt(d.t0).cwiseMin(offsetAt(d.t1));
    Vec3 high = offsetAt(d.t0).cwiseMax(offsetAt(d.t1));
    for (int i = 0; i < 3; ++i) {
        // The coordinate i of the offset is A cos(t - phi), A the length of
        // (a x_i, b y_i): largest at phi, smallest at phi + pi.
        const double ax = m_major * m_frame.x(i);
        const double by = m_minor * m_frame.y(i);
        const double amplitude = std::hypot(ax, by);
        if (amplitude == 0.0) {
            continue;
        }
        const double phi = std::atan2(by, ax);
        if (closed() || onArc(phi, m_start, m_sweep)) {
            high(i) = amplitude;
        }
        if (closed() || onArc(phi + std::numbers::pi, m_start, m_sweep)) {
            low(i) = -amplitude;
        }
    }
    return {.min = m_center + low, .max = m_center + high};
}

std::unique_ptr<Curve> EllipseCurve::piece(double a, double b) const
{
    const Interval d = domain();
    if (a < d.t0 || b <= a || d.t1 < b) {
        throw std::invalid_argument("Curve::piece: [a, b] must be a nonempty part of the domain");
    }
    return std::make_unique<EllipseCurve>(m_center, majorAxis(), ratio(), m_frame.z, a, b - a);
}

} // namespace fem::geom
