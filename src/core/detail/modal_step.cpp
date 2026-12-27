#include "detail/modal_step.hpp"

#include <algorithm>
#include <cmath>

namespace fem::core::detail {

namespace {

// The response at the time t to a unit impulse, h, its rate, and its
// integrals: the responses to a unit step load, s, and to the load t, r.
struct Responses
{
    double h = 0.0;
    double rate = 0.0;
    double s = 0.0;
    double r = 0.0;
};

// Of h'' + c h' + w2 h = 0, h(0) = 0, h'(0) = 1, by its power series: without
// cancellation while w t and c t are small.
Responses bySeries(double w2, double c, double t)
{
    constexpr int kTerms = 30; // 1 / 30! is far below the rounding
    Responses out;
    double value = 0.0; // the k-th derivative of h at 0, and the next one
    double next = 1.0;
    double power = 1.0; // t^k / k!
    for (int k = 0; k < kTerms; ++k) {
        const double once = power * t / (k + 1);
        out.h += value * power;
        out.rate += next * power;
        out.s += value * once;
        out.r += value * once * t / (k + 2);
        const double after = -c * next - w2 * value;
        value = next;
        next = after;
        power = once;
    }
    return out;
}

// The integral of exp(-x u) over u in [0, t], and the integral of that.
double phi(double x, double t)
{
    return x * t < 1e-12 ? t : -std::expm1(-x * t) / x;
}

double psi(double x, double t)
{
    const double z = x * t;
    if (z > 0.5) {
        return (t - phi(x, t)) / x;
    }
    double sum = 0.0;
    double term = 0.5; // (-z)^k / (k + 2)!
    for (int k = 0; k < 20; ++k) {
        sum += term;
        term *= -z / (k + 3);
    }
    return sum * t * t;
}

Responses responses(double w2, double c, double t)
{
    const double w = std::sqrt(w2);
    if (std::max(w, c) * t <= 1.0) {
        return bySeries(w2, c, t);
    }
    const double a = c / 2.0;
    if (a > 1.5 * w) {
        // Two real rates far apart, the slow one without cancellation.
        const double k = std::sqrt((a - w) * (a + w));
        const double fast = a + k;
        const double slow = w2 / fast;
        const double gap = 2.0 * k;
        const double h = std::exp(-slow * t) * -std::expm1(-gap * t) / gap;
        return {.h = h,
                .rate = std::exp(-fast * t) - slow * h,
                .s = (phi(slow, t) - phi(fast, t)) / gap,
                .r = (psi(slow, t) - psi(fast, t)) / gap};
    }
    // Here w t > 1/3, so that dividing by w2 loses little.
    Responses out;
    if (a < w) {
        const double d = std::sqrt((w - a) * (w + a));
        const double x = d * t;
        const double decay = std::exp(-a * t);
        out.h = decay * (x < 1e-8 ? t : std::sin(x) / d);
        out.rate = decay * std::cos(x) - a * out.h;
    } else {
        const double k = std::sqrt((a - w) * (a + w));
        const double slow = w2 / (a + k);
        const double y = 2.0 * k * t;
        out.h = std::exp(-slow * t) * (y < 1e-12 ? t : -std::expm1(-y) / (2.0 * k));
        out.rate = std::exp(-(a + k) * t) - slow * out.h;
    }
    out.s = (1.0 - out.rate - c * out.h) / w2;
    out.r = (t - c * out.s - out.h) / w2;
    return out;
}

} // namespace

ModalStep modalStep(double omega2, double c, double step)
{
    const Responses u = responses(omega2, c, step);
    return {.qq = 1.0 - omega2 * u.s,
            .qv = u.h,
            .q0p = u.s - u.r / step,
            .q1p = u.r / step,
            .vq = -omega2 * u.h,
            .vv = u.rate,
            .v0p = u.h - u.s / step,
            .v1p = u.s / step};
}

} // namespace fem::core::detail
