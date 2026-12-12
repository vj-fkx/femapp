#include <fem/geom/curve.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <memory>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

// Feature 016, T12 (design §4, §5.2; REQ-016-03, 05): the NURBS of the
// splines.

namespace fem::geom {

namespace {

constexpr int kMaxDegree = 5;
// The derivatives of the basis up to the second.
constexpr int kOrders = 2;

using Vec4 = Eigen::Vector4d;

// N^(k)_{i,p}(t) for k = 0..2 and the p + 1 functions not zero on the span
// (Piegl and Tiller, A2.3). The orders above p are zero.
using Basis = std::array<std::array<double, kMaxDegree + 1>, kOrders + 1>;

Basis basisDerivatives(std::span<const double> u, std::size_t k, double t, int p)
{
    std::array<std::array<double, kMaxDegree + 1>, kMaxDegree + 1> ndu{};
    std::array<double, kMaxDegree + 1> left{};
    std::array<double, kMaxDegree + 1> right{};
    ndu[0][0] = 1.0;
    for (int j = 1; j <= p; ++j) {
        left[j] = t - u[k + 1 - j];
        right[j] = u[k + j] - t;
        double saved = 0.0;
        for (int r = 0; r < j; ++r) {
            ndu[j][r] = right[r + 1] + left[j - r];
            const double temp = ndu[r][j - 1] / ndu[j][r];
            ndu[r][j] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        ndu[j][j] = saved;
    }
    Basis ders{};
    for (int j = 0; j <= p; ++j) {
        ders[0][j] = ndu[j][p];
    }
    const int orders = std::min(kOrders, p);
    std::array<std::array<double, kMaxDegree + 1>, 2> a{};
    for (int r = 0; r <= p; ++r) {
        int s1 = 0;
        int s2 = 1;
        a[0][0] = 1.0;
        for (int order = 1; order <= orders; ++order) {
            double d = 0.0;
            const int rk = r - order;
            const int pk = p - order;
            if (r >= order) {
                a[s2][0] = a[s1][0] / ndu[pk + 1][rk];
                d = a[s2][0] * ndu[rk][pk];
            }
            const int j1 = rk >= -1 ? 1 : -rk;
            const int j2 = r - 1 <= pk ? order - 1 : p - r;
            for (int j = j1; j <= j2; ++j) {
                a[s2][j] = (a[s1][j] - a[s1][j - 1]) / ndu[pk + 1][rk + j];
                d += a[s2][j] * ndu[rk + j][pk];
            }
            if (r <= pk) {
                a[s2][order] = -a[s1][order - 1] / ndu[pk + 1][r];
                d += a[s2][order] * ndu[r][pk];
            }
            ders[order][r] = d;
            std::swap(s1, s2);
        }
    }
    double factor = p;
    for (int order = 1; order <= orders; ++order) {
        for (int j = 0; j <= p; ++j) {
            ders[order][j] *= factor;
        }
        factor *= p - order;
    }
    return ders;
}

} // namespace

NurbsCurve::NurbsCurve(int degree, std::vector<Vec3> points, std::vector<double> knots,
                       std::vector<double> weights, bool closed)
    : m_degree(degree)
    , m_knots(std::move(knots))
    , m_closed(closed)
{
    if (degree < 1 || degree > kMaxDegree) {
        throw std::invalid_argument("NurbsCurve: the degree must be 1 to 5");
    }
    const auto p = static_cast<std::size_t>(degree);
    if (points.size() < p + 1) {
        throw std::invalid_argument("NurbsCurve: at least degree + 1 points");
    }
    if (m_knots.size() != points.size() + p + 1) {
        throw std::invalid_argument("NurbsCurve: points + degree + 1 knots");
    }
    const bool knotsFinite =
        std::ranges::all_of(m_knots, [](double x) { return std::isfinite(x); });
    if (!knotsFinite || !std::ranges::is_sorted(m_knots)) {
        throw std::invalid_argument("NurbsCurve: the knots must be finite and in order");
    }
    const std::size_t m = m_knots.size() - 1;
    m_domain = {.t0 = m_knots[p], .t1 = m_knots[m - p]};
    if (!(m_domain.t0 < m_domain.t1)) {
        throw std::invalid_argument("NurbsCurve: the domain must not be empty");
    }
    const bool weightsValid =
        weights.empty() ||
        (weights.size() == points.size() &&
         std::ranges::all_of(weights, [](double w) { return std::isfinite(w) && w > 0.0; }));
    if (!weightsValid) {
        throw std::invalid_argument("NurbsCurve: one finite positive weight for each point");
    }
    if (!std::ranges::all_of(points, [](const Vec3& x) { return x.allFinite(); })) {
        throw std::invalid_argument("NurbsCurve: the points must be finite");
    }
    m_origin = points.front();
    m_homogeneous.reserve(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        const double w = weights.empty() ? 1.0 : weights[i];
        const Vec3 q = w * (points[i] - m_origin);
        m_homogeneous.emplace_back(q.x(), q.y(), q.z(), w);
    }
}

std::size_t NurbsCurve::span(double t) const
{
    const auto p = static_cast<std::size_t>(m_degree);
    const std::size_t m = m_knots.size() - 1;
    if (t >= m_knots[m - p]) {
        // The last span that is not empty.
        std::size_t k = m - p - 1;
        while (k > p && m_knots[k] == m_knots[k + 1]) {
            --k;
        }
        return k;
    }
    const auto first = m_knots.begin() + static_cast<std::ptrdiff_t>(p);
    const auto last = m_knots.begin() + static_cast<std::ptrdiff_t>(m - p);
    const auto after = std::upper_bound(first, last, t);
    const auto k = static_cast<std::size_t>(std::distance(m_knots.begin(), after)) - 1;
    return std::max(k, p);
}

Vec3 NurbsCurve::point(double t) const
{
    double tc = std::clamp(t, m_domain.t0, m_domain.t1);
    // The end of a closed curve is exactly its start.
    if (m_closed && tc == m_domain.t1) {
        tc = m_domain.t0;
    }
    // De Boor on the homogeneous points (Piegl and Tiller, A5.1 in effect).
    const auto p = static_cast<std::size_t>(m_degree);
    const std::size_t k = span(tc);
    std::array<Vec4, kMaxDegree + 1> d{};
    for (std::size_t j = 0; j <= p; ++j) {
        d[j] = m_homogeneous[j + k - p];
    }
    for (std::size_t r = 1; r <= p; ++r) {
        for (std::size_t j = p; j >= r; --j) {
            const double lo = m_knots[j + k - p];
            const double hi = m_knots[j + 1 + k - r];
            const double alpha = (tc - lo) / (hi - lo);
            d[j] = (1.0 - alpha) * d[j - 1] + alpha * d[j];
        }
    }
    return m_origin + d[p].head<3>() / d[p].w();
}

CurveDerivatives NurbsCurve::derivatives(double t) const
{
    double tc = std::clamp(t, m_domain.t0, m_domain.t1);
    if (m_closed && tc == m_domain.t1) {
        tc = m_domain.t0;
    }
    const auto p = static_cast<std::size_t>(m_degree);
    const std::size_t k = span(tc);
    const Basis n = basisDerivatives(m_knots, k, tc, m_degree);
    std::array<Vec4, kOrders + 1> a{};
    for (std::size_t order = 0; order <= kOrders; ++order) {
        a[order] = Vec4::Zero();
        for (std::size_t j = 0; j <= p; ++j) {
            a[order] += n[order][j] * m_homogeneous[k - p + j];
        }
    }
    // Piegl and Tiller A4.2: C = A / w, C' = (A' - w' C) / w, C'' = (A'' -
    // 2 w' C' - w'' C) / w, relative to the origin.
    const double w = a[0].w();
    const Vec3 c = a[0].head<3>() / w;
    const Vec3 first = (a[1].head<3>() - a[1].w() * c) / w;
    const Vec3 second = (a[2].head<3>() - 2.0 * a[1].w() * first - a[2].w() * c) / w;
    return {.point = point(t), .first = first, .second = second};
}

Box NurbsCurve::box() const
{
    // The points of the spans over the domain: the curve is in their hull.
    const auto p = static_cast<std::size_t>(m_degree);
    const std::size_t first = span(m_domain.t0) - p;
    const std::size_t last = span(m_domain.t1);
    Vec3 low = m_homogeneous[first].head<3>() / m_homogeneous[first].w();
    Vec3 high = low;
    for (std::size_t i = first + 1; i <= last; ++i) {
        const Vec3 q = m_homogeneous[i].head<3>() / m_homogeneous[i].w();
        low = low.cwiseMin(q);
        high = high.cwiseMax(q);
    }
    return {.min = m_origin + low, .max = m_origin + high};
}

std::vector<double> NurbsCurve::breaks() const
{
    std::vector<double> out{m_domain.t0};
    const auto p = static_cast<std::size_t>(m_degree);
    std::size_t i = 0;
    while (i < m_knots.size()) {
        std::size_t j = i;
        while (j < m_knots.size() && m_knots[j] == m_knots[i]) {
            ++j;
        }
        const double u = m_knots[i];
        if (j - i >= p && m_domain.t0 < u && u < m_domain.t1) {
            out.push_back(u);
        }
        i = j;
    }
    out.push_back(m_domain.t1);
    return out;
}

namespace {

// The number of knots equal to u.
std::size_t multiplicity(std::span<const double> knots, double u)
{
    return static_cast<std::size_t>(std::ranges::count(knots, u));
}

} // namespace

SplineEntity insertKnot(const SplineEntity& spline, double u, int times)
{
    const auto p = static_cast<std::size_t>(spline.degree);
    const std::vector<double>& knots = spline.knots;
    const std::size_t m = knots.size() - 1;
    const bool inDomain = knots[p] <= u && u <= knots[m - p]; // false for NaN
    if (!inDomain) {
        throw std::invalid_argument("insertKnot: the knot must be in the domain");
    }
    const std::size_t s = multiplicity(knots, u);
    if (times <= 0 || s >= p) {
        SplineEntity out = spline;
        out.fitPoints.clear();
        return out;
    }
    const std::size_t r = std::min(static_cast<std::size_t>(times), p - s);
    // The span k: u_k <= u < u_{k+1}; it exists since u is not a clamped end
    // (there the multiplicity is p + 1).
    const auto after = std::ranges::upper_bound(knots, u);
    const auto k = static_cast<std::size_t>(std::distance(knots.begin(), after)) - 1;

    // Homogeneous points (w (P - origin), w), relative to the first point
    // for precision far from the origin.
    const Vec3 origin = spline.controlPoints.front();
    const std::size_t n = spline.controlPoints.size();
    std::vector<Vec4> pw(n);
    for (std::size_t i = 0; i < n; ++i) {
        const double w = spline.weights.empty() ? 1.0 : spline.weights[i];
        const Vec3 q = w * (spline.controlPoints[i] - origin);
        pw[i] = Vec4(q.x(), q.y(), q.z(), w);
    }

    // Piegl and Tiller, A5.1.
    std::vector<double> uq(knots.size() + r);
    std::copy_n(knots.begin(), k + 1, uq.begin());
    std::fill_n(uq.begin() + static_cast<std::ptrdiff_t>(k + 1), r, u);
    std::copy(knots.begin() + static_cast<std::ptrdiff_t>(k + 1), knots.end(),
              uq.begin() + static_cast<std::ptrdiff_t>(k + 1 + r));
    std::vector<Vec4> qw(n + r);
    for (std::size_t i = 0; i + p <= k; ++i) {
        qw[i] = pw[i];
    }
    for (std::size_t i = k - s; i < n; ++i) {
        qw[i + r] = pw[i];
    }
    std::array<Vec4, kMaxDegree + 1> rw{};
    for (std::size_t i = 0; i <= p - s; ++i) {
        rw[i] = pw[k - p + i];
    }
    for (std::size_t j = 1; j <= r; ++j) {
        const std::size_t l = k - p + j;
        for (std::size_t i = 0; i + j + s <= p; ++i) {
            const double alpha = (u - knots[l + i]) / (knots[i + k + 1] - knots[l + i]);
            rw[i] = alpha * rw[i + 1] + (1.0 - alpha) * rw[i];
        }
        qw[l] = rw[0];
        qw[k + r - j - s] = rw[p - j - s];
    }
    const std::size_t l = k - p + r;
    for (std::size_t i = l + 1; i < k - s; ++i) {
        qw[i] = rw[i - l];
    }

    SplineEntity out{.degree = spline.degree,
                     .controlPoints = {},
                     .knots = std::move(uq),
                     .weights = {},
                     .fitPoints = {},
                     .closed = spline.closed};
    out.controlPoints.reserve(qw.size());
    for (const Vec4& q : qw) {
        out.controlPoints.emplace_back(origin + q.head<3>() / q.w());
    }
    if (!spline.weights.empty()) {
        out.weights.reserve(qw.size());
        for (const Vec4& q : qw) {
            out.weights.push_back(q.w());
        }
    }
    return out;
}

SplineEntity clampedPart(const SplineEntity& spline, double a, double b)
{
    const auto p = static_cast<std::size_t>(spline.degree);
    const std::size_t m = spline.knots.size() - 1;
    const bool inDomain = spline.knots[p] <= a && a < b && b <= spline.knots[m - p];
    if (!inDomain) {
        throw std::invalid_argument("clampedPart: [a, b] must be a nonempty part of the domain");
    }
    const int pi = spline.degree;
    const SplineEntity full = insertKnot(insertKnot(spline, a, pi), b, pi);
    const std::vector<double>& knots = full.knots;
    // a now has at least p copies; the last p of them end at lastA. The
    // first p copies of b start at firstB. At a only the basis function
    // lastA - p is one, at b only firstB - 1.
    const auto lastA = static_cast<std::size_t>(
        std::distance(knots.begin(), std::ranges::upper_bound(knots, a)) - 1);
    const auto firstB =
        static_cast<std::size_t>(std::distance(knots.begin(), std::ranges::lower_bound(knots, b)));
    const std::size_t first = lastA - p;
    const std::size_t last = firstB - 1;

    SplineEntity out{.degree = spline.degree,
                     .controlPoints = {},
                     .knots = {},
                     .weights = {},
                     .fitPoints = {},
                     .closed = false};
    const auto from = static_cast<std::ptrdiff_t>(first);
    const auto to = static_cast<std::ptrdiff_t>(last + 1);
    out.controlPoints.assign(full.controlPoints.begin() + from, full.controlPoints.begin() + to);
    if (!full.weights.empty()) {
        out.weights.assign(full.weights.begin() + from, full.weights.begin() + to);
    }
    out.knots.assign(p + 1, a);
    out.knots.insert(out.knots.end(), knots.begin() + static_cast<std::ptrdiff_t>(lastA + 1),
                     knots.begin() + static_cast<std::ptrdiff_t>(firstB));
    out.knots.insert(out.knots.end(), p + 1, b);
    return out;
}

std::unique_ptr<Curve> NurbsCurve::piece(double a, double b) const
{
    if (a < m_domain.t0 || b <= a || m_domain.t1 < b) {
        throw std::invalid_argument("Curve::piece: [a, b] must be a nonempty part of the domain");
    }
    auto out = std::make_unique<NurbsCurve>(*this);
    out->m_domain = {.t0 = a, .t1 = b};
    out->m_closed = false;
    return out;
}

} // namespace fem::geom
