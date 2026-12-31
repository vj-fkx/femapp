// Feature 027, T09 and T10 (design §5.5): the mesh of one face in its
// parameters, with analytic surfaces written here (no OpenCASCADE): a plane
// patch, a plane with a hole, a cylinder patch, a full cylinder (a seam), a
// cone (an apex), a sphere (two poles and a seam), a torus (two seams), a
// polynomial patch with a strongly stretched parametrization and a hole
// across a seam. Checked: the nodes on the surface, the angles in 3D
// (REQ-027-15, 18), the conformity and the border (NFR-027-03), the normals
// (REQ-027-20), the area in O(h^2) and the centres of the elements within
// h / 8 of the surface (NFR-027-02), the poles and seams (REQ-027-17), the
// structured faces and their fallbacks (REQ-027-19), the cancellation.

#include "detail/surface_face.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/face_geometry.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <set>
#include <stop_token>
#include <utility>
#include <vector>

namespace {

using fem::geom::Box;
using fem::geom::Curve;
using fem::geom::CurveDerivatives;
using fem::geom::CurveKind;
using fem::geom::FaceCurve2d;
using fem::geom::FaceEdgeUse;
using fem::geom::FaceSurface;
using fem::geom::Interval;
using fem::geom::RegionElement;
using fem::geom::RegionMethod;
using fem::geom::SurfacePoint;
using fem::geom::TopoEdge;
using fem::geom::TopoFace;
using fem::geom::Vec2;
using fem::geom::Vec3;
using fem::mesher::detail::FaceEdgeNodes;
using fem::mesher::detail::FaceNode;
using fem::mesher::detail::meshFace;
using fem::mesher::detail::newNodeOf;
using fem::mesher::detail::StructuredFallback;
using fem::mesher::detail::SurfaceFaceFailure;
using fem::mesher::detail::SurfaceFaceInput;
using fem::mesher::detail::SurfaceFaceMesh;

constexpr double kPi = std::numbers::pi;
constexpr double kDeg = 180.0 / kPi;

using PointFn = std::function<Vec3(const Vec2&)>;

// A surface from its point function; derivatives by central differences,
// the projection by Gauss-Newton from the hint.
class FnSurface final : public FaceSurface
{
public:
    FnSurface(PointFn f, std::array<double, 4> domain, std::array<std::optional<double>, 2> period)
        : m_f(std::move(f))
        , m_domain(domain)
        , m_period(period)
    {}

    [[nodiscard]] SurfacePoint at(const Vec2& uv) const override
    {
        constexpr double kStep = 1e-6;
        SurfacePoint sp;
        sp.point = m_f(uv);
        const Vec2 du(kStep, 0.0);
        const Vec2 dv(0.0, kStep);
        sp.du = (m_f(uv + du) - m_f(uv - du)) / (2.0 * kStep);
        sp.dv = (m_f(uv + dv) - m_f(uv - dv)) / (2.0 * kStep);
        return sp;
    }

    [[nodiscard]] Vec3 point(const Vec2& uv) const override { return m_f(uv); }

    [[nodiscard]] std::optional<Vec2> project(const Vec3& p, const Vec2* hint) const override
    {
        Vec2 uv = hint != nullptr
                      ? *hint
                      : Vec2(0.5 * (m_domain[0] + m_domain[1]), 0.5 * (m_domain[2] + m_domain[3]));
        for (int i = 0; i < 50; ++i) {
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
    FnCurve(std::function<Vec3(double)> f, Interval domain)
        : m_f(std::move(f))
        , m_domain(domain)
    {}

    [[nodiscard]] CurveKind kind() const noexcept override { return CurveKind::Other; }
    [[nodiscard]] Interval domain() const noexcept override { return m_domain; }
    [[nodiscard]] bool closed() const noexcept override { return false; }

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
        Box b;
        b.min = Vec3::Constant(-1e9);
        b.max = Vec3::Constant(1e9);
        return b;
    }

    [[nodiscard]] std::unique_ptr<Curve> piece(double a, double b) const override
    {
        return std::make_unique<FnCurve>(m_f, Interval{.t0 = a, .t1 = b});
    }

private:
    std::function<Vec3(double)> m_f;
    Interval m_domain;
};

using PcurveFn = std::function<Vec2(double)>;

// One face, its edges divided by arc length, and its global nodes.
struct Case
{
    std::shared_ptr<FnSurface> surface;
    std::vector<TopoEdge> edges;
    TopoFace face;
    std::vector<Vec3> nodes; // global
    std::vector<std::vector<FaceNode>> edgeNodes;
    std::vector<bool> edgeFrozen;
    std::set<std::int32_t> poles;
    std::function<double(const Vec3&)> distance; // to the exact surface
    double area = 0.0;
    double h = 0.0;
    bool even = false; // Quad: even divisions

    std::int32_t node(const Vec3& p)
    {
        nodes.push_back(p);
        return static_cast<std::int32_t>(nodes.size() - 1);
    }

    std::int32_t vertex(const Vec2& uv) { return node(surface->point(uv)); }

    // An edge whose 3D curve is the surface along `pcurve`, from node `a`
    // to node `b`, divided by arc length into pieces of at most h.
    std::int32_t edge(const PcurveFn& pcurve, double t0, double t1, std::int32_t a, std::int32_t b,
                      bool frozen = false, int pieces = 0)
    {
        const std::shared_ptr<FnSurface> s = surface;
        const auto f = [s, pcurve](double t) { return s->point(pcurve(t)); };
        TopoEdge e;
        e.curve = std::make_shared<FnCurve>(f, Interval{.t0 = t0, .t1 = t1});
        e.first = t0;
        e.last = t1;
        constexpr int kSamples = 4000;
        std::vector<double> length(kSamples + 1, 0.0);
        for (int i = 1; i <= kSamples; ++i) {
            const double ta = t0 + (t1 - t0) * (i - 1) / kSamples;
            const double tb = t0 + (t1 - t0) * i / kSamples;
            length[static_cast<std::size_t>(i)] =
                length[static_cast<std::size_t>(i - 1)] + (f(tb) - f(ta)).norm();
        }
        const double total = length.back();
        int n = pieces > 0 ? pieces : std::max(1, static_cast<int>(std::ceil(total / h - 1e-9)));
        if (even && n % 2 != 0) {
            ++n;
        }
        std::vector<FaceNode> list;
        list.push_back({.node = a, .point = nodes[static_cast<std::size_t>(a)], .t = t0});
        std::size_t i = 0;
        for (int k = 1; k < n; ++k) {
            const double target = total * k / n;
            while (length[i + 1] < target) {
                ++i;
            }
            const double f0 = (target - length[i]) / (length[i + 1] - length[i]);
            const double t = t0 + (t1 - t0) * (static_cast<double>(i) + f0) / kSamples;
            const std::int32_t id = node(f(t));
            list.push_back({.node = id, .point = nodes[static_cast<std::size_t>(id)], .t = t});
        }
        list.push_back({.node = b, .point = nodes[static_cast<std::size_t>(b)], .t = t1});
        edges.push_back(std::move(e));
        edgeNodes.push_back(std::move(list));
        edgeFrozen.push_back(frozen);
        return static_cast<std::int32_t>(edges.size() - 1);
    }

    std::int32_t pole(std::int32_t node)
    {
        TopoEdge e;
        e.degenerate = true;
        e.point = nodes[static_cast<std::size_t>(node)];
        e.first = 0.0;
        e.last = 2.0 * kPi;
        edges.push_back(std::move(e));
        edgeNodes.push_back(
            {{.node = node, .point = nodes[static_cast<std::size_t>(node)], .t = 0.0}});
        edgeFrozen.push_back(true);
        poles.insert(node);
        return static_cast<std::int32_t>(edges.size() - 1);
    }

    static FaceEdgeUse use(std::int32_t edge, bool reversed, const PcurveFn& pcurve)
    {
        return FaceEdgeUse{
            .edge = edge, .reversed = reversed, .pcurve = std::make_shared<FnPcurve>(pcurve)};
    }

    [[nodiscard]] SurfaceFaceInput input(RegionElement element = RegionElement::Tri,
                                         RegionMethod method = RegionMethod::Free) const
    {
        SurfaceFaceInput in;
        in.face = &face;
        in.edges = edges;
        for (const auto& loop : face.loops) {
            std::vector<FaceEdgeNodes> uses;
            for (const FaceEdgeUse& u : loop) {
                const auto e = static_cast<std::size_t>(u.edge);
                uses.push_back(FaceEdgeNodes{.nodes = edgeNodes[e], .frozen = edgeFrozen[e]});
            }
            in.loops.push_back(std::move(uses));
        }
        const double size = h;
        in.size = [size](const Vec3&) { return size; };
        in.element = element;
        in.method = method;
        in.tolerance = 1e-7;
        return in;
    }
};

// --- The surfaces -----------------------------------------------------------

// The four sides of [u0, u1] x [v0, v1] as edges, counterclockwise.
void rectangleLoop(Case& c, double u0, double u1, double v0, double v1, bool frozen = false,
                   int n1 = 0, int n2 = 0)
{
    const std::int32_t a = c.vertex(Vec2(u0, v0));
    const std::int32_t b = c.vertex(Vec2(u1, v0));
    const std::int32_t d = c.vertex(Vec2(u1, v1));
    const std::int32_t e = c.vertex(Vec2(u0, v1));
    const PcurveFn bottom = [v0](double t) { return Vec2(t, v0); };
    const PcurveFn right = [u1](double t) { return Vec2(u1, t); };
    const PcurveFn top = [v1](double t) { return Vec2(t, v1); };
    const PcurveFn left = [u0](double t) { return Vec2(u0, t); };
    const std::int32_t e0 = c.edge(bottom, u0, u1, a, b, frozen, n1);
    const std::int32_t e1 = c.edge(right, v0, v1, b, d, frozen, n2);
    const std::int32_t e2 = c.edge(top, u0, u1, e, d, frozen, n1);
    const std::int32_t e3 = c.edge(left, v0, v1, a, e, frozen, n2);
    c.face.loops.push_back({Case::use(e0, false, bottom), Case::use(e1, false, right),
                            Case::use(e2, true, top), Case::use(e3, true, left)});
}

Case planePatch(double h, bool even = false, bool frozen = false)
{
    Case c;
    c.h = h;
    c.even = even;
    const Vec3 o(1.0, -2.0, 0.5);
    const Vec3 e1(1.0, 0.0, 0.3);
    const Vec3 e2(0.0, 1.0, 0.2);
    c.surface = std::make_shared<FnSurface>(
        [o, e1, e2](const Vec2& uv) -> Vec3 { return o + uv.x() * e1 + uv.y() * e2; },
        std::array<double, 4>{0.0, 4.0, 0.0, 3.0}, std::array<std::optional<double>, 2>{});
    c.face.surface = c.surface;
    rectangleLoop(c, 0.0, 4.0, 0.0, 3.0, frozen);
    const Vec3 n = e1.cross(e2).normalized();
    c.distance = [o, n](const Vec3& p) { return std::abs((p - o).dot(n)); };
    c.area = 12.0 * e1.cross(e2).norm();
    return c;
}

Case planeWithHole(double h, bool even = false)
{
    Case c;
    c.h = h;
    c.even = even;
    c.surface = std::make_shared<FnSurface>(
        [](const Vec2& uv) -> Vec3 { return {uv.x(), uv.y(), 0.0}; },
        std::array<double, 4>{0.0, 4.0, 0.0, 3.0}, std::array<std::optional<double>, 2>{});
    c.face.surface = c.surface;
    rectangleLoop(c, 0.0, 4.0, 0.0, 3.0);
    const PcurveFn circle = [](double t) {
        return Vec2(2.0 + 0.6 * std::cos(t), 1.5 + 0.6 * std::sin(t));
    };
    const std::int32_t v = c.vertex(circle(0.0));
    const std::int32_t e = c.edge(circle, 0.0, 2.0 * kPi, v, v);
    c.face.loops.push_back({Case::use(e, true, circle)});
    c.distance = [](const Vec3& p) { return std::abs(p.z()); };
    c.area = 12.0 - kPi * 0.36;
    return c;
}

PointFn cylinderFn(double r)
{
    return [r](const Vec2& uv) -> Vec3 {
        return {r * std::cos(uv.x()), r * std::sin(uv.x()), uv.y()};
    };
}

Case cylinderPatch(double h, bool even = false)
{
    Case c;
    c.h = h;
    c.even = even;
    constexpr double kR = 2.0;
    c.surface =
        std::make_shared<FnSurface>(cylinderFn(kR), std::array<double, 4>{0.0, kPi / 2.0, 0.0, 3.0},
                                    std::array<std::optional<double>, 2>{2.0 * kPi, {}});
    c.face.surface = c.surface;
    rectangleLoop(c, 0.0, kPi / 2.0, 0.0, 3.0);
    c.distance = [](const Vec3& p) { return std::abs(std::hypot(p.x(), p.y()) - kR); };
    c.area = kR * kPi / 2.0 * 3.0;
    return c;
}

// The full cylinder: the seam at u = 0 (= 2 pi), used twice.
Case fullCylinder(double h, bool even = false)
{
    Case c;
    c.h = h;
    c.even = even;
    constexpr double kR = 1.0;
    constexpr double kH = 2.0;
    c.surface =
        std::make_shared<FnSurface>(cylinderFn(kR), std::array<double, 4>{0.0, 2.0 * kPi, 0.0, kH},
                                    std::array<std::optional<double>, 2>{2.0 * kPi, {}});
    c.face.surface = c.surface;
    const std::int32_t a = c.vertex(Vec2(0.0, 0.0));
    const std::int32_t b = c.vertex(Vec2(0.0, kH));
    const PcurveFn bottom = [](double t) { return Vec2(t, 0.0); };
    const PcurveFn top = [=](double t) { return Vec2(t, kH); };
    const PcurveFn seam0 = [](double t) { return Vec2(0.0, t); };
    const PcurveFn seam1 = [](double t) { return Vec2(2.0 * kPi, t); };
    const std::int32_t eb = c.edge(bottom, 0.0, 2.0 * kPi, a, a);
    const std::int32_t et = c.edge(top, 0.0, 2.0 * kPi, b, b);
    const std::int32_t es = c.edge(seam0, 0.0, kH, a, b);
    c.face.loops.push_back({Case::use(eb, false, bottom), Case::use(es, false, seam1),
                            Case::use(et, true, top), Case::use(es, true, seam0)});
    c.distance = [](const Vec3& p) { return std::abs(std::hypot(p.x(), p.y()) - kR); };
    c.area = 2.0 * kPi * kR * kH;
    return c;
}

// A cone with its apex at v = 1 (a pole).
Case cone(double h, bool even = false)
{
    Case c;
    c.h = h;
    c.even = even;
    constexpr double kR = 1.0;
    constexpr double kH = 1.5;
    c.surface = std::make_shared<FnSurface>(
        [](const Vec2& uv) -> Vec3 {
            const double r = (1.0 - uv.y()) * kR;
            return {r * std::cos(uv.x()), r * std::sin(uv.x()), uv.y() * kH};
        },
        std::array<double, 4>{0.0, 2.0 * kPi, 0.0, 1.0},
        std::array<std::optional<double>, 2>{2.0 * kPi, {}});
    c.face.surface = c.surface;
    const std::int32_t a = c.vertex(Vec2(0.0, 0.0));
    const std::int32_t apex = c.vertex(Vec2(0.0, 1.0));
    const PcurveFn base = [](double t) { return Vec2(t, 0.0); };
    const PcurveFn seam0 = [](double t) { return Vec2(0.0, t); };
    const PcurveFn seam1 = [](double t) { return Vec2(2.0 * kPi, t); };
    const PcurveFn top = [](double t) { return Vec2(t, 1.0); };
    const std::int32_t eb = c.edge(base, 0.0, 2.0 * kPi, a, a);
    const std::int32_t es = c.edge(seam0, 0.0, 1.0, a, apex);
    const std::int32_t ep = c.pole(apex);
    c.face.loops.push_back({Case::use(eb, false, base), Case::use(es, false, seam1),
                            Case::use(ep, true, top), Case::use(es, true, seam0)});
    const double slant = std::hypot(kR, kH);
    c.distance = [slant](const Vec3& p) {
        // The distance to the line from (R, 0) to (0, H) in the (r, z) plane.
        const double r = std::hypot(p.x(), p.y());
        return std::abs((r * kH) + (p.z() * kR) - (kR * kH)) / slant;
    };
    c.area = kPi * kR * slant;
    return c;
}

PointFn sphereFn(double r)
{
    return [r](const Vec2& uv) -> Vec3 {
        return {r * std::cos(uv.y()) * std::cos(uv.x()), r * std::cos(uv.y()) * std::sin(uv.x()),
                r * std::sin(uv.y())};
    };
}

Case sphere(double h, bool even = false, bool reversed = false)
{
    Case c;
    c.h = h;
    c.even = even;
    constexpr double kR = 1.0;
    c.surface = std::make_shared<FnSurface>(
        sphereFn(kR), std::array<double, 4>{0.0, 2.0 * kPi, -kPi / 2.0, kPi / 2.0},
        std::array<std::optional<double>, 2>{2.0 * kPi, {}});
    c.face.surface = c.surface;
    c.face.reversed = reversed;
    const std::int32_t south = c.vertex(Vec2(0.0, -kPi / 2.0));
    const std::int32_t north = c.vertex(Vec2(0.0, kPi / 2.0));
    const PcurveFn seam0 = [](double t) { return Vec2(0.0, t); };
    const PcurveFn seam1 = [](double t) { return Vec2(2.0 * kPi, t); };
    const PcurveFn bottom = [](double t) { return Vec2(t, -kPi / 2.0); };
    const PcurveFn top = [](double t) { return Vec2(t, kPi / 2.0); };
    const std::int32_t es = c.edge(seam0, -kPi / 2.0, kPi / 2.0, south, north);
    const std::int32_t ps = c.pole(south);
    const std::int32_t pn = c.pole(north);
    c.face.loops.push_back({Case::use(ps, false, bottom), Case::use(es, false, seam1),
                            Case::use(pn, true, top), Case::use(es, true, seam0)});
    c.distance = [](const Vec3& p) { return std::abs(p.norm() - kR); };
    c.area = 4.0 * kPi * kR * kR;
    return c;
}

// A torus: two seams, all four corners of (u, v) one node.
Case torus(double h, bool even = false)
{
    Case c;
    c.h = h;
    c.even = even;
    constexpr double kBig = 2.0;
    constexpr double kSmall = 0.6;
    c.surface = std::make_shared<FnSurface>(
        [](const Vec2& uv) -> Vec3 {
            const double w = kBig + kSmall * std::cos(uv.y());
            return {w * std::cos(uv.x()), w * std::sin(uv.x()), kSmall * std::sin(uv.y())};
        },
        std::array<double, 4>{0.0, 2.0 * kPi, 0.0, 2.0 * kPi},
        std::array<std::optional<double>, 2>{2.0 * kPi, 2.0 * kPi});
    c.face.surface = c.surface;
    const std::int32_t a = c.vertex(Vec2(0.0, 0.0));
    const PcurveFn v0 = [](double t) { return Vec2(t, 0.0); };
    const PcurveFn v1 = [](double t) { return Vec2(t, 2.0 * kPi); };
    const PcurveFn u0 = [](double t) { return Vec2(0.0, t); };
    const PcurveFn u1 = [](double t) { return Vec2(2.0 * kPi, t); };
    const std::int32_t ev = c.edge(v0, 0.0, 2.0 * kPi, a, a);
    const std::int32_t eu = c.edge(u0, 0.0, 2.0 * kPi, a, a);
    c.face.loops.push_back({Case::use(ev, false, v0), Case::use(eu, false, u1),
                            Case::use(ev, true, v1), Case::use(eu, true, u0)});
    c.distance = [](const Vec3& p) {
        return std::abs(std::hypot(std::hypot(p.x(), p.y()) - kBig, p.z()) - kSmall);
    };
    c.area = 4.0 * kPi * kPi * kBig * kSmall;
    return c;
}

// A polynomial patch whose u is stretched tenfold from one side to the
// other: x = u + 3 u^3, y = 3 v, z = 0.1 x y - 0.05 y^2.
PointFn stretchedFn()
{
    return [](const Vec2& uv) -> Vec3 {
        const double x = uv.x() + 3.0 * uv.x() * uv.x() * uv.x();
        const double y = 3.0 * uv.y();
        return {x, y, (0.1 * x * y) - (0.05 * y * y)};
    };
}

// The area of a patch by Gauss-Legendre (5 points) on 64 x 64 panels.
double patchArea(const FnSurface& s, std::array<double, 4> d)
{
    constexpr std::array<double, 5> kX{-0.9061798459386640, -0.5384693101056831, 0.0,
                                       0.5384693101056831, 0.9061798459386640};
    constexpr std::array<double, 5> kW{0.2369268850561891, 0.4786286704993665, 0.5688888888888889,
                                       0.4786286704993665, 0.2369268850561891};
    constexpr int kPanels = 64;
    const double hu = (d[1] - d[0]) / kPanels;
    const double hv = (d[3] - d[2]) / kPanels;
    double area = 0.0;
    for (int i = 0; i < kPanels; ++i) {
        for (int j = 0; j < kPanels; ++j) {
            for (std::size_t a = 0; a < 5; ++a) {
                for (std::size_t b = 0; b < 5; ++b) {
                    const Vec2 uv(d[0] + hu * (i + 0.5 * (1.0 + kX[a])),
                                  d[2] + hv * (j + 0.5 * (1.0 + kX[b])));
                    const SurfacePoint sp = s.at(uv);
                    area += kW[a] * kW[b] * 0.25 * hu * hv * sp.du.cross(sp.dv).norm();
                }
            }
        }
    }
    return area;
}

Case stretched(double h, bool even = false, int n1 = 0, int n2 = 0)
{
    Case c;
    c.h = h;
    c.even = even;
    c.surface =
        std::make_shared<FnSurface>(stretchedFn(), std::array<double, 4>{0.0, 1.0, 0.0, 1.0},
                                    std::array<std::optional<double>, 2>{});
    c.face.surface = c.surface;
    rectangleLoop(c, 0.0, 1.0, 0.0, 1.0, false, n1, n2);
    const std::shared_ptr<FnSurface> s = c.surface;
    c.distance = [s](const Vec3& p) {
        // The point of the patch with the same x and y: x = u + 3 u^3 by
        // Newton, then the vertical gap times the cosine of the slope.
        double u = 0.5;
        for (int i = 0; i < 60; ++i) {
            u -= (u + 3.0 * u * u * u - p.x()) / (1.0 + 9.0 * u * u);
        }
        const Vec2 start(u, p.y() / 3.0);
        const auto best = s->project(p, &start);
        return best ? (s->point(*best) - p).norm() : std::numeric_limits<double>::infinity();
    };
    c.area = patchArea(*c.surface, {0.0, 1.0, 0.0, 1.0});
    return c;
}

// The full cylinder with a round hole (radius 0.4 in the developed plane)
// centred on the seam: the seam is cut in two, and the hole is two arcs of
// the outer loop, one on each side of the seam.
Case holeOnSeam(double h, bool even = false)
{
    Case c;
    c.h = h;
    c.even = even;
    constexpr double kR = 1.0;
    constexpr double kH = 2.0;
    constexpr double kRho = 0.4;
    c.surface =
        std::make_shared<FnSurface>(cylinderFn(kR), std::array<double, 4>{0.0, 2.0 * kPi, 0.0, kH},
                                    std::array<std::optional<double>, 2>{2.0 * kPi, {}});
    c.face.surface = c.surface;
    const std::int32_t a = c.vertex(Vec2(0.0, 0.0));
    const std::int32_t b = c.vertex(Vec2(0.0, kH));
    const std::int32_t lo = c.vertex(Vec2(0.0, 1.0 - kRho));
    const std::int32_t hi = c.vertex(Vec2(0.0, 1.0 + kRho));
    const PcurveFn bottom = [](double t) { return Vec2(t, 0.0); };
    const PcurveFn top = [=](double t) { return Vec2(t, kH); };
    const PcurveFn seam0 = [](double t) { return Vec2(0.0, t); };
    const PcurveFn seam1 = [](double t) { return Vec2(2.0 * kPi, t); };
    // The hole: theta from -pi/2 (bottom) to pi/2 (top) on the u > 0 side,
    // and from pi/2 to 3 pi/2 on the u < 2 pi side.
    const PcurveFn arc0 = [](double t) {
        return Vec2(kRho * std::cos(t) / kR, 1.0 + kRho * std::sin(t));
    };
    const PcurveFn arc1 = [](double t) {
        return Vec2(2.0 * kPi + kRho * std::cos(t) / kR, 1.0 + kRho * std::sin(t));
    };
    const std::int32_t eb = c.edge(bottom, 0.0, 2.0 * kPi, a, a);
    const std::int32_t et = c.edge(top, 0.0, 2.0 * kPi, b, b);
    const std::int32_t sLow = c.edge(seam0, 0.0, 1.0 - kRho, a, lo);
    const std::int32_t sHigh = c.edge(seam0, 1.0 + kRho, kH, hi, b);
    const std::int32_t h0 = c.edge(arc0, -kPi / 2.0, kPi / 2.0, lo, hi);
    const std::int32_t h1 = c.edge(arc1, kPi / 2.0, 3.0 * kPi / 2.0, hi, lo);
    c.face.loops.push_back({Case::use(eb, false, bottom), Case::use(sLow, false, seam1),
                            Case::use(h1, true, arc1), Case::use(sHigh, false, seam1),
                            Case::use(et, true, top), Case::use(sHigh, true, seam0),
                            Case::use(h0, true, arc0), Case::use(sLow, true, seam0)});
    c.distance = [](const Vec3& p) { return std::abs(std::hypot(p.x(), p.y()) - kR); };
    c.area = 2.0 * kPi * kR * kH - kPi * kRho * kRho;
    return c;
}

// --- The checks -------------------------------------------------------------

struct Stats
{
    std::size_t tris = 0;
    std::size_t quads = 0;
    double minTriAngle = 180.0;  // over the triangles the rule binds
    Vec3 worstAt = Vec3::Zero(); // the centre of that triangle
    double minQuadAngle = 180.0; // over all the quads
    double maxQuadAngle = 0.0;
    double area = 0.0;
    double nodeDistance = 0.0;   // the farthest node from the surface
    double centreDistance = 0.0; // the farthest element centre, over h
    bool conforming = true;
    bool border = true;   // the border edges are pieces of the edges
    bool oriented = true; // the normals on the side of the face
    bool distinct = true; // no node twice, no element with a node twice
};

// The projection from the nearest point of a 48 x 48 grid of the domain.
std::optional<Vec2> projectWell(const FnSurface& s, const Vec3& p)
{
    const auto d = s.domain();
    Vec2 best(d[0], d[2]);
    double bestDistance = std::numeric_limits<double>::infinity();
    constexpr int kGrid = 48;
    for (int i = 0; i <= kGrid; ++i) {
        for (int j = 0; j <= kGrid; ++j) {
            const Vec2 uv(d[0] + (d[1] - d[0]) * i / kGrid, d[2] + (d[3] - d[2]) * j / kGrid);
            const double distance = (s.point(uv) - p).norm();
            if (distance < bestDistance) {
                bestDistance = distance;
                best = uv;
            }
        }
    }
    return s.project(p, &best);
}

Vec3 nodePoint(const Case& c, const SurfaceFaceMesh& m, std::int32_t ref)
{
    if (ref >= 0) {
        return c.nodes[static_cast<std::size_t>(ref)];
    }
    return m.nodes[newNodeOf(ref)].point;
}

double angleAt(const Vec3& prev, const Vec3& p, const Vec3& next)
{
    const Vec3 u = next - p;
    const Vec3 v = prev - p;
    return kDeg * std::atan2(u.cross(v).norm(), u.dot(v));
}

Stats check(const Case& c, const SurfaceFaceMesh& m)
{
    Stats s;
    // The pieces of the given edges, and the uses per edge.
    std::map<std::pair<std::int32_t, std::int32_t>, int> pieces;
    std::map<std::int32_t, int> usesOf;
    for (const auto& loop : c.face.loops) {
        for (const FaceEdgeUse& u : loop) {
            ++usesOf[u.edge];
        }
    }
    std::set<std::int32_t> frozenNodes;
    for (const auto& [edge, count] : usesOf) {
        const auto& list = c.edgeNodes[static_cast<std::size_t>(edge)];
        const bool frozen = c.edgeFrozen[static_cast<std::size_t>(edge)];
        for (std::size_t k = 0; k + 1 < list.size(); ++k) {
            const auto key = std::minmax(list[k].node, list[k + 1].node);
            pieces[{key.first, key.second}] = frozen ? count : -count;
        }
        if (frozen) {
            for (const FaceNode& n : list) {
                frozenNodes.insert(n.node);
            }
        }
    }
    std::map<std::pair<std::int32_t, std::int32_t>, int> edgeCount;
    std::size_t at = 0;
    for (const auto type : m.types) {
        const bool tri = type == fem::core::ElementType::Tri3;
        const std::size_t n = tri ? 3 : 4;
        std::vector<std::int32_t> refs(m.connectivity.begin() + static_cast<std::ptrdiff_t>(at),
                                       m.connectivity.begin() +
                                           static_cast<std::ptrdiff_t>(at + n));
        at += n;
        std::vector<Vec3> p;
        p.reserve(refs.size());
        for (const std::int32_t r : refs) {
            p.push_back(nodePoint(c, m, r));
        }
        const std::set<std::int32_t> unique(refs.begin(), refs.end());
        if (unique.size() != n) {
            s.distinct = false;
        }
        for (std::size_t k = 0; k < n; ++k) {
            const auto key = std::minmax(refs[k], refs[(k + 1) % n]);
            ++edgeCount[{key.first, key.second}];
        }
        // The normal: du x dv at the centre, reversed with the face.
        Vec3 centre = Vec3::Zero();
        for (const Vec3& q : p) {
            centre += q;
        }
        centre /= static_cast<double>(n);
        const Vec3 normal =
            tri ? Vec3((p[1] - p[0]).cross(p[2] - p[0])) : Vec3((p[2] - p[0]).cross(p[3] - p[1]));
        s.area += tri ? 0.5 * normal.norm()
                      : 0.5 * ((p[1] - p[0]).cross(p[2] - p[0]).norm() +
                               (p[2] - p[0]).cross(p[3] - p[0]).norm());
        const auto uv = projectWell(*c.surface, centre);
        if (uv) {
            const SurfacePoint sp = c.surface->at(*uv);
            Vec3 faceNormal = sp.du.cross(sp.dv);
            if (c.face.reversed) {
                faceNormal = -faceNormal;
            }
            if (faceNormal.norm() > 1e-9 && !(normal.dot(faceNormal) > 0.0)) {
                s.oriented = false;
            }
        }
        s.centreDistance = std::max(s.centreDistance, c.distance(centre) / c.h);
        bool exempt = false;
        for (const std::int32_t r : refs) {
            exempt = exempt || c.poles.contains(r) || frozenNodes.contains(r);
        }
        for (std::size_t k = 0; k < n; ++k) {
            const double angle = angleAt(p[(k + n - 1) % n], p[k], p[(k + 1) % n]);
            if (tri) {
                if (!exempt && angle < s.minTriAngle) {
                    s.minTriAngle = angle;
                    s.worstAt = centre;
                }
            } else {
                s.minQuadAngle = std::min(s.minQuadAngle, angle);
                s.maxQuadAngle = std::max(s.maxQuadAngle, angle);
            }
        }
        (tri ? s.tris : s.quads) += 1;
    }
    for (const auto& [key, count] : edgeCount) {
        if (count > 2) {
            s.conforming = false;
        }
        const auto piece = pieces.find(key);
        if (count == 1) {
            // A border edge: a given piece, or a split of a free edge.
            const auto allowed = [&](std::int32_t r) {
                // A new node on an edge the face uses once (not a seam).
                return r >= 0 ||
                       (m.nodes[newNodeOf(r)].edge >= 0 && usesOf[m.nodes[newNodeOf(r)].edge] == 1);
            };
            const bool onEdge = allowed(key.first) && allowed(key.second);
            if ((piece == pieces.end() && !onEdge) ||
                (piece != pieces.end() && std::abs(piece->second) > 1)) {
                s.border = false;
            }
        }
    }
    // Every frozen piece used once is a border edge; a seam piece is inside.
    for (const auto& [key, count] : pieces) {
        const auto found = edgeCount.find(key);
        if (count == 1 && (found == edgeCount.end() || found->second != 1)) {
            s.border = false;
        }
        if (count == 2 && (found == edgeCount.end() || found->second != 2)) {
            s.border = false;
        }
    }
    // The nodes of the elements: on the surface, and no two at one place.
    std::vector<Vec3> all;
    for (const auto& n : m.nodes) {
        s.nodeDistance = std::max(s.nodeDistance, c.distance(n.point));
    }
    const std::set<std::int32_t> used(m.connectivity.begin(), m.connectivity.end());
    all.reserve(used.size());
    for (const std::int32_t r : used) {
        all.push_back(nodePoint(c, m, r));
    }
    std::ranges::sort(all, [](const Vec3& a, const Vec3& b) { return a.x() < b.x(); });
    for (std::size_t i = 0; i < all.size(); ++i) {
        for (std::size_t j = i + 1; j < all.size() && all[j].x() - all[i].x() < 1e-9; ++j) {
            if ((all[j] - all[i]).norm() < 1e-9) {
                s.distinct = false;
            }
        }
    }
    return s;
}

SurfaceFaceMesh meshed(const Case& c, RegionElement element = RegionElement::Tri,
                       RegionMethod method = RegionMethod::Free)
{
    const auto m = meshFace(c.input(element, method));
    REQUIRE(m.has_value());
    return *m;
}

void requireGood(const Case& c, const SurfaceFaceMesh& m, const Stats& s)
{
    INFO("tris " << s.tris << " quads " << s.quads << " min tri " << s.minTriAngle << " at "
                 << s.worstAt.transpose() << " quads " << s.minQuadAngle << ".." << s.maxQuadAngle
                 << " area " << s.area << " / " << c.area << " node d " << s.nodeDistance
                 << " centre d/h " << s.centreDistance);
    CHECK(s.conforming);
    CHECK(s.border);
    CHECK(s.oriented);
    CHECK(s.distinct);
    CHECK(s.nodeDistance < 1e-7);
    CHECK(s.centreDistance < 0.125);
    if (s.tris > 0) {
        CHECK(s.minTriAngle >= 20.0);
    }
    if (s.quads > 0) {
        CHECK(s.minQuadAngle >= 10.0);
        CHECK(s.maxQuadAngle <= 170.0);
    }
    CHECK(m.minAngle > 0.0);
    CHECK(std::abs(s.area - c.area) < 0.05 * c.area);
}

// The relative area error with h and h / 2, and their ratio (NFR-027-02).
double areaRatio(const std::function<Case(double)>& make, double h)
{
    const Case coarse = make(h);
    const Case fine = make(h / 2.0);
    const Stats a = check(coarse, meshed(coarse));
    const Stats b = check(fine, meshed(fine));
    const double e1 = std::abs(a.area - coarse.area) / coarse.area;
    const double e2 = std::abs(b.area - fine.area) / fine.area;
    INFO("errors " << e1 << " " << e2 << " ratio " << e1 / e2);
    CHECK(e1 / e2 > 2.5);
    CHECK(e1 / e2 < 6.5);
    return e1 / e2;
}

} // namespace

TEST_CASE("surface face: a plane patch", "[mesher][surface]")
{
    const Case c = planePatch(0.3);
    const SurfaceFaceMesh m = meshed(c);
    const Stats s = check(c, m);
    requireGood(c, m, s);
    CHECK(std::abs(s.area - c.area) < 1e-9 * c.area);
    CHECK(m.method == RegionMethod::Free);
    CHECK_FALSE(m.fellBack.has_value());
}

TEST_CASE("surface face: frozen edges keep their division", "[mesher][surface]")
{
    const Case c = planePatch(0.3, false, true);
    const SurfaceFaceMesh m = meshed(c);
    const Stats s = check(c, m);
    requireGood(c, m, s);
    for (const auto& n : m.nodes) {
        CHECK(n.edge < 0);
    }
}

TEST_CASE("surface face: a plane with a hole", "[mesher][surface]")
{
    const Case c = planeWithHole(0.25);
    const SurfaceFaceMesh m = meshed(c);
    requireGood(c, m, check(c, m));
}

TEST_CASE("surface face: a cylinder patch", "[mesher][surface]")
{
    const Case c = cylinderPatch(0.25);
    const SurfaceFaceMesh m = meshed(c);
    requireGood(c, m, check(c, m));
}

TEST_CASE("surface face: a full cylinder sews its seam", "[mesher][surface]")
{
    const Case c = fullCylinder(0.2);
    const SurfaceFaceMesh m = meshed(c);
    const Stats s = check(c, m);
    requireGood(c, m, s);
}

TEST_CASE("surface face: a cone has one node at its apex", "[mesher][surface]")
{
    const Case c = cone(0.15);
    const SurfaceFaceMesh m = meshed(c);
    const Stats s = check(c, m);
    requireGood(c, m, s);
    const Vec3 apex = c.nodes[static_cast<std::size_t>(*c.poles.begin())];
    for (const auto& n : m.nodes) {
        CHECK((n.point - apex).norm() > 1e-6);
    }
}

TEST_CASE("surface face: a sphere has two poles and a seam", "[mesher][surface]")
{
    const Case c = sphere(0.2);
    const SurfaceFaceMesh m = meshed(c);
    const Stats s = check(c, m);
    requireGood(c, m, s);
    SECTION("reversed: the normals inward")
    {
        const Case r = sphere(0.2, false, true);
        const SurfaceFaceMesh mr = meshed(r);
        const Stats sr = check(r, mr);
        CHECK(sr.oriented);
        CHECK(mr.connectivity.size() == m.connectivity.size());
    }
}

TEST_CASE("surface face: a torus", "[mesher][surface]")
{
    const Case c = torus(0.25);
    const SurfaceFaceMesh m = meshed(c);
    requireGood(c, m, check(c, m));
}

TEST_CASE("surface face: a strongly stretched parametrization", "[mesher][surface]")
{
    const Case c = stretched(0.2);
    const SurfaceFaceMesh m = meshed(c);
    requireGood(c, m, check(c, m));
}

TEST_CASE("surface face: a hole across the seam", "[mesher][surface]")
{
    const Case c = holeOnSeam(0.15);
    const SurfaceFaceMesh m = meshed(c);
    requireGood(c, m, check(c, m));
}

TEST_CASE("surface face: the area converges as h^2", "[mesher][surface]")
{
    // NFR-027-02
    areaRatio([](double h) { return fullCylinder(h); }, 0.3);
    areaRatio([](double h) { return sphere(h); }, 0.3);
    areaRatio([](double h) { return torus(h); }, 0.4);
    areaRatio([](double h) { return stretched(h); }, 0.3);
}

TEST_CASE("surface face: quads", "[mesher][surface][quad]")
{
    // REQ-027-18: Quad4 only, angles in 10 .. 170 degrees in 3D.
    for (const auto& make : std::vector<std::function<Case()>>{
             [] { return planeWithHole(0.25, true); }, [] { return cylinderPatch(0.25, true); },
             [] { return fullCylinder(0.2, true); }, [] { return cone(0.15, true); },
             [] { return sphere(0.2, true); }, [] { return torus(0.25, true); },
             [] { return stretched(0.2, true); }, [] { return holeOnSeam(0.15, true); }}) {
        const Case c = make();
        const SurfaceFaceMesh m = meshed(c, RegionElement::Quad);
        const Stats s = check(c, m);
        requireGood(c, m, s);
        CHECK(s.tris == 0);
        CHECK(s.quads > 0);
    }
}

TEST_CASE("surface face: structured faces", "[mesher][surface][structured]")
{
    SECTION("a cylinder patch: the grid")
    {
        const Case c = cylinderPatch(0.25);
        const SurfaceFaceMesh m = meshed(c, RegionElement::Quad, RegionMethod::Structured);
        const Stats s = check(c, m);
        requireGood(c, m, s);
        CHECK(m.method == RegionMethod::Structured);
        CHECK_FALSE(m.fellBack.has_value());
        const auto n1 = c.edgeNodes[0].size() - 1;
        const auto n2 = c.edgeNodes[1].size() - 1;
        CHECK(s.quads == n1 * n2);
        CHECK(s.minQuadAngle > 80.0);
    }
    SECTION("a full cylinder across its seam, in triangles")
    {
        const Case c = fullCylinder(0.25);
        const SurfaceFaceMesh m = meshed(c, RegionElement::Tri, RegionMethod::Structured);
        const Stats s = check(c, m);
        requireGood(c, m, s);
        CHECK(m.method == RegionMethod::Structured);
    }
    SECTION("a cone: the apex is a side")
    {
        const Case c = cone(0.2);
        const SurfaceFaceMesh m = meshed(c, RegionElement::Quad, RegionMethod::Structured);
        const Stats s = check(c, m);
        CHECK(m.method == RegionMethod::Structured);
        CHECK(s.conforming);
        CHECK(s.oriented);
        CHECK(s.distinct);
        CHECK(s.tris > 0); // the ring at the apex
        CHECK(s.border);
    }
    SECTION("a stretched patch")
    {
        const Case c = stretched(0.2, false, 22, 16);
        const SurfaceFaceMesh m = meshed(c, RegionElement::Quad, RegionMethod::Structured);
        requireGood(c, m, check(c, m));
        CHECK(m.method == RegionMethod::Structured);
    }
    SECTION("a hole: free, with the reason")
    {
        const Case c = planeWithHole(0.25);
        const SurfaceFaceMesh m = meshed(c, RegionElement::Tri, RegionMethod::Structured);
        requireGood(c, m, check(c, m));
        CHECK(m.method == RegionMethod::Free);
        REQUIRE(m.fellBack.has_value());
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
        CHECK(*m.fellBack == StructuredFallback::Holes);
    }
    SECTION("a sphere: two poles")
    {
        const Case c = sphere(0.25);
        const SurfaceFaceMesh m = meshed(c, RegionElement::Tri, RegionMethod::Structured);
        CHECK(m.method == RegionMethod::Free);
        REQUIRE(m.fellBack.has_value());
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
        CHECK(*m.fellBack == StructuredFallback::Poles);
    }
}

TEST_CASE("surface face: unequal sides fall back", "[mesher][surface][structured]")
{
    Case c;
    c.h = 0.3;
    c.surface = std::make_shared<FnSurface>(
        [](const Vec2& uv) -> Vec3 { return {uv.x(), uv.y(), 0.0}; },
        std::array<double, 4>{0.0, 4.0, 0.0, 3.0}, std::array<std::optional<double>, 2>{});
    c.face.surface = c.surface;
    const std::int32_t a = c.vertex(Vec2(0.0, 0.0));
    const std::int32_t b = c.vertex(Vec2(4.0, 0.0));
    const std::int32_t d = c.vertex(Vec2(4.0, 3.0));
    const std::int32_t e = c.vertex(Vec2(0.0, 3.0));
    const PcurveFn bottom = [](double t) { return Vec2(t, 0.0); };
    const PcurveFn right = [](double t) { return Vec2(4.0, t); };
    const PcurveFn top = [](double t) { return Vec2(t, 3.0); };
    const PcurveFn left = [](double t) { return Vec2(0.0, t); };
    const std::int32_t e0 = c.edge(bottom, 0.0, 4.0, a, b, false, 10);
    const std::int32_t e1 = c.edge(right, 0.0, 3.0, b, d, false, 8);
    const std::int32_t e2 = c.edge(top, 0.0, 4.0, e, d, false, 12);
    const std::int32_t e3 = c.edge(left, 0.0, 3.0, a, e, false, 8);
    c.face.loops.push_back({Case::use(e0, false, bottom), Case::use(e1, false, right),
                            Case::use(e2, true, top), Case::use(e3, true, left)});
    c.distance = [](const Vec3& p) { return std::abs(p.z()); };
    c.area = 12.0;
    const SurfaceFaceMesh m = meshed(c, RegionElement::Tri, RegionMethod::Structured);
    requireGood(c, m, check(c, m));
    REQUIRE(m.fellBack.has_value());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    CHECK(*m.fellBack == StructuredFallback::UnequalSides);
}

TEST_CASE("surface face: deterministic, and cancelled", "[mesher][surface]")
{
    const Case c = sphere(0.2);
    const SurfaceFaceMesh a = meshed(c);
    const SurfaceFaceMesh b = meshed(c);
    CHECK(a.connectivity == b.connectivity);
    REQUIRE(a.nodes.size() == b.nodes.size());
    for (std::size_t i = 0; i < a.nodes.size(); ++i) {
        CHECK(a.nodes[i].point == b.nodes[i].point);
    }
    // NOLINTNEXTLINE(misc-const-correctness): request_stop() is const only in libstdc++.
    std::stop_source source;
    source.request_stop();
    SurfaceFaceInput in = c.input();
    in.stop = source.get_token();
    const auto cancelled = meshFace(in);
    REQUIRE_FALSE(cancelled.has_value());
    CHECK(cancelled.error() == SurfaceFaceFailure::Cancelled);
    SurfaceFaceInput few = c.input();
    few.maxPoints = 50;
    const auto tooMany = meshFace(few);
    REQUIRE_FALSE(tooMany.has_value());
    CHECK(tooMany.error() == SurfaceFaceFailure::TooManyPoints);
}

TEST_CASE("NFR-027-01: the same mesh on one thread and on many", "[mesher][surface]")
{
    // Large enough for the parallel steps (smoothing, qualities, quad nodes).
    for (const RegionElement element : {RegionElement::Tri, RegionElement::Quad}) {
        const Case c = sphere(0.05, element == RegionElement::Quad);
        SurfaceFaceInput serial = c.input(element, RegionMethod::Free);
        serial.threads = 1;
        SurfaceFaceInput parallel = c.input(element, RegionMethod::Free);
        parallel.threads = 0;
        const auto a = meshFace(serial);
        const auto b = meshFace(parallel);
        REQUIRE(a.has_value());
        REQUIRE(b.has_value());
        CHECK(a->types == b->types);
        CHECK(a->connectivity == b->connectivity);
        REQUIRE(a->nodes.size() == b->nodes.size());
        bool same = true;
        for (std::size_t i = 0; i < a->nodes.size(); ++i) {
            same =
                same && a->nodes[i].point == b->nodes[i].point && a->nodes[i].uv == b->nodes[i].uv;
        }
        CHECK(same);
        CHECK(a->minAngle == b->minAngle);
    }
}

TEST_CASE("surface face: a bar inside the face is a frozen chain", "[mesher][surface]")
{
    // REQ-027-23: a bar along a generator of the cylinder patch.
    Case c = cylinderPatch(0.25);
    std::vector<FaceNode> chain;
    for (int k = 0; k <= 8; ++k) {
        const Vec2 uv(kPi / 4.0, 0.5 + 2.0 * k / 8.0);
        const std::int32_t id = c.vertex(uv);
        chain.push_back({.node = id, .point = c.nodes[static_cast<std::size_t>(id)], .t = 0.0});
    }
    SurfaceFaceInput in = c.input();
    in.constraints.push_back(chain);
    const auto m = meshFace(in);
    REQUIRE(m.has_value());
    // Every piece of the bar is an edge of two triangles.
    std::map<std::pair<std::int32_t, std::int32_t>, int> count;
    for (std::size_t e = 0; e < m->connectivity.size(); e += 3) {
        for (std::size_t k = 0; k < 3; ++k) {
            const auto key = std::minmax(m->connectivity[e + k], m->connectivity[e + (k + 1) % 3]);
            ++count[{key.first, key.second}];
        }
    }
    for (std::size_t k = 0; k + 1 < chain.size(); ++k) {
        const auto key = std::minmax(chain[k].node, chain[k + 1].node);
        CHECK(count[{key.first, key.second}] == 2);
    }
}

TEST_CASE("surface face: a narrow face and a tiny face", "[mesher][surface]")
{
    // NFR-027-03: a strip far narrower than the size, and a face far
    // smaller than it (one piece per edge).
    for (const auto& [width, h] : {std::pair{0.05, 0.3}, std::pair{0.01, 1.0}}) {
        Case c;
        c.h = h;
        c.surface = std::make_shared<FnSurface>(cylinderFn(2.0),
                                                std::array<double, 4>{0.0, 1.0, 0.0, width},
                                                std::array<std::optional<double>, 2>{});
        c.face.surface = c.surface;
        rectangleLoop(c, 0.0, 1.0, 0.0, width);
        c.distance = [](const Vec3& p) { return std::abs(std::hypot(p.x(), p.y()) - 2.0); };
        c.area = 2.0 * width;
        const SurfaceFaceMesh m = meshed(c);
        requireGood(c, m, check(c, m));
    }
}
