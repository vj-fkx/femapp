#pragma once

// Design 019 §5.5: the Gauss-Legendre quadrature of the 018 (AREA), with the
// integrand as a parameter, shared by the area of the curves (measure.cpp)
// and the properties of the regions (region.cpp).

#include <fem/geom/curve.hpp>

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <vector>

namespace fem::geom::detail {

// The rule of 16 points on [-1, 1].
struct GaussRule
{
    std::array<double, 16> x{};
    std::array<double, 16> w{};
};
[[nodiscard]] const GaussRule& gauss16();

// The integral of `f(CurveDerivatives)` (an Eigen vector of N) over the
// domain of `curve`: 16 points per piece between the breaks, each piece
// halved until the halves change the sum by less than 1e-13 of it (at most
// 2^10 parts a piece).
template <int N, typename F>
[[nodiscard]] Eigen::Matrix<double, N, 1> integrateCurve(const Curve& curve, const F& f)
{
    using Sum = Eigen::Matrix<double, N, 1>;
    constexpr double kChange = 1e-13;
    constexpr int kDepth = 10;
    const GaussRule& rule = gauss16();
    const auto once = [&](double a, double b) {
        const double half = (b - a) / 2.0;
        const double mid = (a + b) / 2.0;
        Sum sum = Sum::Zero();
        for (std::size_t i = 0; i < rule.x.size(); ++i) {
            sum += rule.w[i] * half * f(curve.derivatives(mid + half * rule.x[i]));
        }
        return sum;
    };
    const auto piece = [&](const auto& self, double a, double b, const Sum& whole,
                           int depth) -> Sum {
        const double mid = (a + b) / 2.0;
        const Sum left = once(a, mid);
        const Sum right = once(mid, b);
        const Sum halves = left + right;
        if (depth >= kDepth || (halves - whole).norm() <= kChange * halves.norm()) {
            return halves;
        }
        return self(self, a, mid, left, depth + 1) + self(self, mid, b, right, depth + 1);
    };
    const std::vector<double> breaks = curve.breaks();
    Sum total = Sum::Zero();
    for (std::size_t k = 0; k + 1 < breaks.size(); ++k) {
        total += piece(piece, breaks[k], breaks[k + 1], once(breaks[k], breaks[k + 1]), 0);
    }
    return total;
}

} // namespace fem::geom::detail
