#pragma once

// Feature 027 (T11 to T13): analytic shells for the tests of the edge
// registry and of meshSurfaces, without OpenCASCADE: bilinear patches whose
// edges are straight lines (shared by index inside a shell), and a full
// cylinder with its seam.

#include <fem/geom/curve.hpp>
#include <fem/geom/face_geometry.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <utility>
#include <vector>

namespace surface_test {

using fem::geom::Box;
using fem::geom::Curve;
using fem::geom::CurveDerivatives;
using fem::geom::CurveKind;
using fem::geom::FaceCurve2d;
using fem::geom::FaceEdgeUse;
using fem::geom::FaceSurface;
using fem::geom::Interval;
using fem::geom::ShellTopology;
using fem::geom::SurfacePoint;
using fem::geom::TopoEdge;
using fem::geom::TopoFace;
using fem::geom::Vec2;
using fem::geom::Vec3;

inline constexpr double kPi = std::numbers::pi;

// A surface from its point function; derivatives by central differences,
// the projection by Gauss-Newton.
class FnSurface final : public FaceSurface
{
public:
    using PointFn = std::function<Vec3(const Vec2&)>;

    FnSurface(PointFn f, std::array<double, 4> domain, std::array<std::optional<double>, 2> period)
        : m_f(std::move(f))
        , m_domain(domain)
        , m_period(period)
    {}

    [[nodiscard]] SurfacePoint at(const Vec2& uv) const override
    {
        constexpr double kStep = 1e-5;
        const Vec2 du(kStep, 0.0);
        const Vec2 dv(0.0, kStep);
        SurfacePoint sp;
        sp.point = m_f(uv);
        sp.du = (m_f(uv + du) - m_f(uv - du)) / (2.0 * kStep);
        sp.dv = (m_f(uv + dv) - m_f(uv - dv)) / (2.0 * kStep);
        sp.duu = (m_f(uv + du) - (2.0 * sp.point) + m_f(uv - du)) / (kStep * kStep);
        sp.dvv = (m_f(uv + dv) - (2.0 * sp.point) + m_f(uv - dv)) / (kStep * kStep);
        sp.duv = (m_f(uv + du + dv) - m_f(uv + du - dv) - m_f(uv - du + dv) + m_f(uv - du - dv)) /
                 (4.0 * kStep * kStep);
        return sp;
    }

    [[nodiscard]] Vec3 point(const Vec2& uv) const override { return m_f(uv); }

    [[nodiscard]] std::optional<Vec2> project(const Vec3& p, const Vec2* hint) const override
    {
        Vec2 uv = hint != nullptr
                      ? *hint
                      : Vec2(0.5 * (m_domain[0] + m_domain[1]), 0.5 * (m_domain[2] + m_domain[3]));
        if (hint == nullptr) {
            // The nearest of a coarse grid first.
            double best = std::numeric_limits<double>::infinity();
            for (int i = 0; i <= 16; ++i) {
                for (int j = 0; j <= 16; ++j) {
                    const Vec2 q(m_domain[0] + ((m_domain[1] - m_domain[0]) * i / 16.0),
                                 m_domain[2] + ((m_domain[3] - m_domain[2]) * j / 16.0));
                    const double d = (m_f(q) - p).norm();
                    if (d < best) {
                        best = d;
                        uv = q;
                    }
                }
            }
        }
        for (int i = 0; i < 60; ++i) {
            const SurfacePoint sp = at(uv);
            Eigen::Matrix<double, 3, 2> j;
            j.col(0) = sp.du;
            j.col(1) = sp.dv;
            Eigen::Matrix2d a = j.transpose() * j;
            a += 1e-12 * (a.trace() + 1e-30) * Eigen::Matrix2d::Identity();
            const Vec2 step = a.ldlt().solve(j.transpose() * (p - sp.point));
            uv += step;
            if (step.norm() < 1e-14) {
                break;
            }
        }
        if (!uv.allFinite()) {
            return std::nullopt;
        }
        return uv;
    }

    [[nodiscard]] std::array<double, 4> domain() const override { return m_domain; }
    [[nodiscard]] std::array<std::optional<double>, 2> period() const override { return m_period; }

private:
    PointFn m_f;
    std::array<double, 4> m_domain;
    std::array<std::optional<double>, 2> m_period;
};

class FnPcurve final : public FaceCurve2d
{
public:
    explicit FnPcurve(std::function<Vec2(double)> f)
        : m_f(std::move(f))
    {}
    [[nodiscard]] Vec2 uv(double t) const override { return m_f(t); }

private:
    std::function<Vec2(double)> m_f;
};

class FnCurve final : public Curve
{
public:
    FnCurve(std::function<Vec3(double)> f, Interval domain, bool closed = false)
        : m_f(std::move(f))
        , m_domain(domain)
        , m_closed(closed)
    {}

    [[nodiscard]] CurveKind kind() const noexcept override { return CurveKind::Other; }
    [[nodiscard]] Interval domain() const noexcept override { return m_domain; }
    [[nodiscard]] bool closed() const noexcept override { return m_closed; }

    [[nodiscard]] Vec3 point(double t) const override
    {
        return m_f(std::clamp(t, m_domain.t0, m_domain.t1));
    }

    [[nodiscard]] CurveDerivatives derivatives(double t) const override
    {
        constexpr double kStep = 1e-6;
        CurveDerivatives d;
        d.point = point(t);
        d.first = (m_f(t + kStep) - m_f(t - kStep)) / (2.0 * kStep);
        return d;
    }

    [[nodiscard]] Box box() const override
    {
        Box b{.min = point(m_domain.t0), .max = point(m_domain.t0)};
        for (int k = 1; k <= 64; ++k) {
            const Vec3 p = point(m_domain.t0 + ((m_domain.t1 - m_domain.t0) * k / 64.0));
            b.min = b.min.cwiseMin(p);
            b.max = b.max.cwiseMax(p);
        }
        return b;
    }

    [[nodiscard]] std::unique_ptr<Curve> piece(double a, double b) const override
    {
        return std::make_unique<FnCurve>(m_f, Interval{.t0 = a, .t1 = b});
    }

private:
    std::function<Vec3(double)> m_f;
    Interval m_domain;
    bool m_closed;
};

// A shell of bilinear patches over shared corner points; the straight edges
// between two corners are shared by the patches that use them.
class PatchShell
{
public:
    // The corner k, at p.
    int corner(const Vec3& p)
    {
        m_corners.push_back(p);
        return static_cast<int>(m_corners.size() - 1);
    }

    // The patch with corners a, b, c, d (counterclockwise about its normal):
    // S(u, v) bilinear, (0, 0) at a, (1, 0) at b, (1, 1) at c, (0, 1) at d.
    int patch(int a, int b, int c, int d)
    {
        const std::array<Vec3, 4> p{m_corners[ix(a)], m_corners[ix(b)], m_corners[ix(c)],
                                    m_corners[ix(d)]};
        TopoFace face;
        face.surface = std::make_shared<FnSurface>(
            [p](const Vec2& uv) -> Vec3 {
                const double u = uv.x();
                const double v = uv.y();
                return ((1 - u) * (1 - v) * p[0]) + (u * (1 - v) * p[1]) + (u * v * p[2]) +
                       ((1 - u) * v * p[3]);
            },
            std::array<double, 4>{0.0, 1.0, 0.0, 1.0}, std::array<std::optional<double>, 2>{});
        const std::array<int, 4> ids{a, b, c, d};
        const std::array<Vec2, 4> uvs{Vec2(0, 0), Vec2(1, 0), Vec2(1, 1), Vec2(0, 1)};
        const int f = static_cast<int>(shell.faces.size());
        std::vector<FaceEdgeUse> loop;
        for (std::size_t k = 0; k < 4; ++k) {
            const int s = ids[k];
            const int e = ids[(k + 1) % 4];
            const auto [edge, reversed] = edgeOf(s, e);
            shell.edges[ix(edge)].faces.push_back(f);
            // The stored edge runs from its first corner to its second.
            const Vec2 uvFirst = reversed ? uvs[(k + 1) % 4] : uvs[k];
            const Vec2 uvLast = reversed ? uvs[k] : uvs[(k + 1) % 4];
            loop.push_back({.edge = edge,
                            .reversed = reversed,
                            .pcurve = std::make_shared<FnPcurve>([uvFirst, uvLast](double t) {
                                return Vec2(uvFirst + (t * (uvLast - uvFirst)));
                            })});
        }
        face.loops.push_back(std::move(loop));
        shell.faces.push_back(std::move(face));
        return f;
    }

    ShellTopology shell;

private:
    static std::size_t ix(int i) { return static_cast<std::size_t>(i); }

    std::pair<int, bool> edgeOf(int s, int e)
    {
        const auto found = m_edges.find({std::min(s, e), std::max(s, e)});
        if (found != m_edges.end()) {
            return {found->second, s > e};
        }
        const int a = std::min(s, e);
        const int b = std::max(s, e);
        const Vec3 pa = m_corners[ix(a)];
        const Vec3 pb = m_corners[ix(b)];
        TopoEdge edge;
        edge.curve =
            std::make_shared<FnCurve>([pa, pb](double t) { return Vec3(pa + (t * (pb - pa))); },
                                      Interval{.t0 = 0.0, .t1 = 1.0});
        edge.first = 0.0;
        edge.last = 1.0;
        const int id = static_cast<int>(shell.edges.size());
        shell.edges.push_back(std::move(edge));
        m_edges.emplace(std::pair{a, b}, id);
        return {id, s > e};
    }

    std::vector<Vec3> m_corners;
    std::map<std::pair<int, int>, int> m_edges;
};

// A flat rectangle [x0, x1] x [y0, y1] at height z as a one-patch shell.
inline ShellTopology rectangle(double x0, double y0, double x1, double y1, double z = 0.0)
{
    PatchShell s;
    const int a = s.corner(Vec3(x0, y0, z));
    const int b = s.corner(Vec3(x1, y0, z));
    const int c = s.corner(Vec3(x1, y1, z));
    const int d = s.corner(Vec3(x0, y1, z));
    s.patch(a, b, c, d);
    return std::move(s.shell);
}

// The skin of the box [0, a] x [0, b] x [0, c], the normals outward.
inline ShellTopology boxSkin(double a, double b, double c)
{
    PatchShell s;
    std::array<int, 8> v{};
    for (int k = 0; k < 8; ++k) {
        v[static_cast<std::size_t>(k)] =
            s.corner(Vec3((k & 1) != 0 ? a : 0.0, (k & 2) != 0 ? b : 0.0, (k & 4) != 0 ? c : 0.0));
    }
    s.patch(v[0], v[2], v[3], v[1]); // z = 0, down
    s.patch(v[4], v[5], v[7], v[6]); // z = c, up
    s.patch(v[0], v[1], v[5], v[4]); // y = 0
    s.patch(v[2], v[6], v[7], v[3]); // y = b
    s.patch(v[0], v[4], v[6], v[2]); // x = 0
    s.patch(v[1], v[3], v[7], v[5]); // x = a
    return std::move(s.shell);
}

// The side of the cylinder of radius r and height h about z: one face, its
// seam (edge 2) used twice, the circles closed edges 0 (bottom) and 1 (top).
inline ShellTopology cylinder(double r, double h)
{
    ShellTopology shell;
    TopoFace face;
    face.surface = std::make_shared<FnSurface>(
        [r](const Vec2& uv) -> Vec3 {
            return {r * std::cos(uv.x()), r * std::sin(uv.x()), uv.y()};
        },
        std::array<double, 4>{0.0, 2.0 * kPi, 0.0, h},
        std::array<std::optional<double>, 2>{2.0 * kPi, {}});
    const auto circle = [r](double z) {
        return [r, z](double t) { return Vec3(r * std::cos(t), r * std::sin(t), z); };
    };
    TopoEdge bottom;
    bottom.curve =
        std::make_shared<FnCurve>(circle(0.0), Interval{.t0 = 0.0, .t1 = 2.0 * kPi}, true);
    bottom.first = 0.0;
    bottom.last = 2.0 * kPi;
    bottom.faces = {0};
    TopoEdge top = bottom;
    top.curve = std::make_shared<FnCurve>(circle(h), Interval{.t0 = 0.0, .t1 = 2.0 * kPi}, true);
    TopoEdge seam;
    seam.curve = std::make_shared<FnCurve>([r](double t) { return Vec3(r, 0.0, t); },
                                           Interval{.t0 = 0.0, .t1 = h});
    seam.first = 0.0;
    seam.last = h;
    seam.faces = {0};
    shell.edges = {bottom, top, seam};
    const auto use = [](int edge, bool reversed, std::function<Vec2(double)> f) {
        return FaceEdgeUse{
            .edge = edge, .reversed = reversed, .pcurve = std::make_shared<FnPcurve>(std::move(f))};
    };
    face.loops.push_back({use(0, false, [](double t) { return Vec2(t, 0.0); }),
                          use(2, false, [](double t) { return Vec2(2.0 * kPi, t); }),
                          use(1, true, [h](double t) { return Vec2(t, h); }),
                          use(2, true, [](double t) { return Vec2(0.0, t); })});
    shell.faces.push_back(std::move(face));
    return shell;
}

} // namespace surface_test
