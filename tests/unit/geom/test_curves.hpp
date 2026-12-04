#pragma once

// Feature 015 (design §8, NFR-015-03): curves that the library does not
// have, with their exact derivatives, for the generic paths of the
// algorithms. Each one is a Curve of kind Other over a domain that its
// pieces narrow.

#include <fem/geom/curve.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <utility>
#include <vector>

namespace fem::geom::test {

template <typename Self>
class TestCurve : public Curve
{
public:
    [[nodiscard]] CurveKind kind() const noexcept override { return CurveKind::Other; }
    [[nodiscard]] Interval domain() const noexcept override { return m_domain; }
    [[nodiscard]] bool closed() const noexcept override
    {
        return m_closes && m_domain.t0 == m_full.t0 && m_domain.t1 == m_full.t1;
    }
    [[nodiscard]] Vec3 point(double t) const override { return derivatives(t).point; }
    [[nodiscard]] CurveDerivatives derivatives(double t) const override
    {
        return static_cast<const Self&>(*this).at(std::clamp(t, m_domain.t0, m_domain.t1));
    }
    [[nodiscard]] std::unique_ptr<Curve> piece(double a, double b) const override
    {
        if (a < m_domain.t0 || b <= a || m_domain.t1 < b) {
            throw std::invalid_argument("piece outside the domain");
        }
        auto copy = std::make_unique<Self>(static_cast<const Self&>(*this));
        copy->m_domain = {.t0 = a, .t1 = b};
        return copy;
    }

private:
    friend Self;

    TestCurve(Interval full, bool closes)
        : m_full(full)
        , m_domain(full)
        , m_closes(closes)
    {}

    Interval m_full;
    Interval m_domain;
    bool m_closes = false;
};

// The circle of radius r around c, in the plane z = c.z: c + r (cos t, sin t, 0),
// t in [0, 2 pi], closed.
class Circle final : public TestCurve<Circle>
{
public:
    Circle(Vec3 centre, double radius)
        : TestCurve({.t0 = 0.0, .t1 = 2.0 * std::numbers::pi}, true)
        , m_centre(std::move(centre))
        , m_radius(radius)
    {}
    [[nodiscard]] CurveDerivatives at(double t) const
    {
        const Vec3 u(std::cos(t), std::sin(t), 0.0);
        const Vec3 v(-std::sin(t), std::cos(t), 0.0);
        return {.point = m_centre + m_radius * u, .first = m_radius * v, .second = -m_radius * u};
    }
    [[nodiscard]] Box box() const override
    {
        const Vec3 r(m_radius, m_radius, 0.0);
        return {.min = m_centre - r, .max = m_centre + r};
    }
    [[nodiscard]] const Vec3& centre() const { return m_centre; }
    [[nodiscard]] double radius() const { return m_radius; }

private:
    Vec3 m_centre;
    double m_radius;
};

// The helix (r cos t, r sin t, c t), t in [t0, t1].
class Helix final : public TestCurve<Helix>
{
public:
    Helix(double radius, double pitch, Interval domain)
        : TestCurve(domain, false)
        , m_radius(radius)
        , m_pitch(pitch)
    {}
    [[nodiscard]] CurveDerivatives at(double t) const
    {
        const double c = std::cos(t);
        const double s = std::sin(t);
        return {.point = Vec3(m_radius * c, m_radius * s, m_pitch * t),
                .first = Vec3(-m_radius * s, m_radius * c, m_pitch),
                .second = Vec3(-m_radius * c, -m_radius * s, 0.0)};
    }
    [[nodiscard]] Box box() const override
    {
        const double z0 = m_pitch * domain().t0;
        const double z1 = m_pitch * domain().t1;
        return {.min = Vec3(-m_radius, -m_radius, std::min(z0, z1)),
                .max = Vec3(m_radius, m_radius, std::max(z0, z1))};
    }

private:
    double m_radius;
    double m_pitch;
};

// The parabola (t, t^2, 0), t in [t0, t1].
class Parabola final : public TestCurve<Parabola>
{
public:
    explicit Parabola(Interval domain)
        : TestCurve(domain, false)
    {}
    [[nodiscard]] static CurveDerivatives at(double t)
    {
        return {.point = Vec3(t, t * t, 0.0),
                .first = Vec3(1.0, 2.0 * t, 0.0),
                .second = Vec3(0.0, 2.0, 0.0)};
    }
    [[nodiscard]] Box box() const override
    {
        const double t0 = domain().t0;
        const double t1 = domain().t1;
        const double low = t0 <= 0.0 && 0.0 <= t1 ? 0.0 : std::min(t0 * t0, t1 * t1);
        return {.min = Vec3(t0, low, 0.0), .max = Vec3(t1, std::max(t0 * t0, t1 * t1), 0.0)};
    }
};

// The lemniscate of Gerono (cos t, sin t cos t, 0), t in [0, 2 pi], closed:
// a figure eight that crosses itself at the origin (t = pi/2 and 3 pi/2).
class Gerono final : public TestCurve<Gerono>
{
public:
    Gerono()
        : TestCurve({.t0 = 0.0, .t1 = 2.0 * std::numbers::pi}, true)
    {}
    [[nodiscard]] static CurveDerivatives at(double t)
    {
        const double s2 = std::sin(2.0 * t);
        return {.point = Vec3(std::cos(t), 0.5 * s2, 0.0),
                .first = Vec3(-std::sin(t), std::cos(2.0 * t), 0.0),
                .second = Vec3(-std::cos(t), -2.0 * s2, 0.0)};
    }
    [[nodiscard]] Box box() const override
    {
        return {.min = Vec3(-1.0, -0.5, 0.0), .max = Vec3(1.0, 0.5, 0.0)};
    }
};

// Another curve moved and scaled: offset + scale C(t), scale > 0, for the
// curves far from the origin and at other scales (REQ-015-15).
class Moved final : public Curve
{
public:
    Moved(std::shared_ptr<const Curve> inner, Vec3 offset, double scale)
        : m_inner(std::move(inner))
        , m_offset(std::move(offset))
        , m_scale(scale)
    {}
    [[nodiscard]] Vec3 map(const Vec3& x) const { return m_offset + m_scale * x; }

    [[nodiscard]] CurveKind kind() const noexcept override { return CurveKind::Other; }
    [[nodiscard]] Interval domain() const noexcept override { return m_inner->domain(); }
    [[nodiscard]] bool closed() const noexcept override { return m_inner->closed(); }
    [[nodiscard]] Vec3 point(double t) const override { return map(m_inner->point(t)); }
    [[nodiscard]] CurveDerivatives derivatives(double t) const override
    {
        const CurveDerivatives d = m_inner->derivatives(t);
        return {.point = map(d.point), .first = m_scale * d.first, .second = m_scale * d.second};
    }
    [[nodiscard]] Box box() const override
    {
        const Box b = m_inner->box();
        return {.min = map(b.min), .max = map(b.max)};
    }
    [[nodiscard]] std::vector<double> breaks() const override { return m_inner->breaks(); }
    [[nodiscard]] std::unique_ptr<Curve> piece(double a, double b) const override
    {
        return std::make_unique<Moved>(std::shared_ptr<const Curve>(m_inner->piece(a, b)), m_offset,
                                       m_scale);
    }

private:
    std::shared_ptr<const Curve> m_inner;
    Vec3 m_offset;
    double m_scale;
};

} // namespace fem::geom::test
