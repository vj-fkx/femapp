#include <fem/geom/curve_algorithms.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

namespace fem::geom {

namespace {

// Design §5.3: 4 first steps per interval, halved at most this many times
// (4 x 2^18 = 2^20 steps), and the most the tangent may turn in a step.
constexpr int kFirstSteps = 4;
// Design 016 §5.3: the largest angular step of an arc, and the most steps
// (as the 2^20 of the general path).
constexpr double kMaxArcStep = std::numbers::pi / 4.0;
constexpr double kMaxArcSteps = 1048576.0;
constexpr int kMaxHalvings = 18;
const double kCosMaxTurn = std::cos(10.0 * std::numbers::pi / 180.0);

double distanceToChord(const Vec3& p, const Vec3& a, const Vec3& b)
{
    const Vec3 ab = b - a;
    const double squared = ab.squaredNorm();
    const double u = squared > 0.0 ? std::clamp((p - a).dot(ab) / squared, 0.0, 1.0) : 0.0;
    return (p - (a + u * ab)).norm();
}

struct Sample
{
    double t = 0.0;
    Vec3 point = Vec3::Zero();
    Vec3 tangent = Vec3::Zero();
};

Sample sampleAt(const Curve& curve, double t)
{
    const CurveDerivatives d = curve.derivatives(t);
    return {.t = t, .point = d.point, .tangent = d.first};
}

bool needsHalving(const Curve& curve, const Sample& a, const Sample& b, double sag)
{
    const double na = a.tangent.norm();
    const double nb = b.tangent.norm();
    if (na > 0.0 && nb > 0.0 && a.tangent.dot(b.tangent) < kCosMaxTurn * na * nb) {
        return true;
    }
    return std::ranges::any_of(std::array{0.25, 0.5, 0.75}, [&](double f) {
        const Vec3 p = curve.point(a.t + f * (b.t - a.t));
        return distanceToChord(p, a.point, b.point) > sag;
    });
}

// Appends the parameters after a.t up to b.t.
void refine(const Curve& curve, const Sample& a, const Sample& b, double sag, int halvings,
            std::vector<double>& out)
{
    const double mid = 0.5 * (a.t + b.t);
    if (halvings < kMaxHalvings && a.t < mid && mid < b.t && needsHalving(curve, a, b, sag)) {
        const Sample m = sampleAt(curve, mid);
        refine(curve, a, m, sag, halvings + 1, out);
        refine(curve, m, b, sag, halvings + 1, out);
        return;
    }
    out.push_back(b.t);
}

// Design 016 §5.3: equal angular steps of at most 2 acos(1 - sag / r) (in
// the equal form 4 asin(sqrt(sag / 2r)), exact for small sags), and of at
// most pi / 4: the chord of a step is then within `sag` of the arc.
std::vector<double> arcSteps(const ArcCurve& arc, double sag)
{
    const double ratio = sag / (2.0 * arc.radius());
    const double step =
        ratio >= 0.5 ? kMaxArcStep : std::min(kMaxArcStep, 4.0 * std::asin(std::sqrt(ratio)));
    const double n = std::clamp(std::ceil(arc.sweep() / step), 1.0, kMaxArcSteps);
    const auto steps = static_cast<int>(n);
    const Interval d = arc.domain();
    std::vector<double> out;
    out.reserve(static_cast<std::size_t>(steps) + 1);
    for (int k = 0; k < steps; ++k) {
        out.push_back(d.t0 + arc.sweep() * k / steps);
    }
    out.push_back(d.t1); // the end exactly
    return out;
}

} // namespace

// Moved from the mesher (fractionsOf, feature 009), with the same
// computations, so that the meshes do not change (design §5.2).
std::vector<double> gradedFractions(int n, double ratio, Grading grading)
{
    if (n < 1) {
        throw std::invalid_argument("gradedFractions: at least one division");
    }
    if (!std::isfinite(ratio) || ratio <= 0.0) {
        throw std::invalid_argument("gradedFractions: the ratio must be finite and positive");
    }
    std::vector<double> lengths(static_cast<std::size_t>(n), 1.0);
    if (ratio != 1.0) {
        if (grading == Grading::TowardEnd && n > 1) {
            const double q = std::pow(ratio, 1.0 / (n - 1));
            for (int k = 1; k < n; ++k) {
                lengths[static_cast<std::size_t>(k)] = lengths[static_cast<std::size_t>(k - 1)] * q;
            }
        } else if (grading == Grading::TowardBoth) {
            // From both ends to the middle: m sizes, mirrored.
            const int m = (n + 1) / 2;
            if (m > 1) {
                const double q = std::pow(ratio, 1.0 / (m - 1));
                for (int k = 1; k < m; ++k) {
                    const double l = lengths[static_cast<std::size_t>(k - 1)] * q;
                    lengths[static_cast<std::size_t>(k)] = l;
                    lengths[static_cast<std::size_t>(n - 1 - k)] = l;
                }
            }
        }
    }
    double total = 0.0;
    for (const double l : lengths) {
        total += l;
    }
    std::vector<double> fractions{0.0};
    double sum = 0.0;
    for (int k = 0; k + 1 < n; ++k) {
        sum += lengths[static_cast<std::size_t>(k)];
        fractions.push_back(sum / total);
    }
    fractions.push_back(1.0); // the end exactly
    return fractions;
}

// Design §5.3: each fraction f is the parameter at f times the length of
// [a, b], from a.
std::vector<double> divide(const Curve& curve, double a, double b,
                           std::span<const double> fractions)
{
    const Interval d = curve.domain();
    a = std::clamp(a, d.t0, d.t1);
    b = std::clamp(b, d.t0, d.t1);
    if (b < a) {
        std::swap(a, b);
    }
    const double total = length(curve, a, b);
    // On an arc, the fractions of the length are fractions of the angle
    // (design 016 §5.3).
    const bool byParameter =
        curve.kind() == CurveKind::Line || curve.kind() == CurveKind::Arc || total == 0.0;
    std::vector<double> out;
    out.reserve(fractions.size());
    for (const double f : fractions) {
        if (f <= 0.0) {
            out.push_back(a);
        } else if (f >= 1.0) {
            out.push_back(b);
        } else if (byParameter) {
            out.push_back(std::min(a + f * (b - a), b));
        } else {
            out.push_back(std::min(parameterAtLength(curve, a, f * total), b));
        }
    }
    return out;
}

std::vector<double> tessellate(const Curve& curve, double sag)
{
    if (!std::isfinite(sag) || sag <= 0.0) {
        throw std::invalid_argument("tessellate: the sag must be finite and positive");
    }
    switch (curve.kind()) {
    case CurveKind::Line: {
        const Interval d = curve.domain();
        return {d.t0, d.t1};
    }
    case CurveKind::Polyline: {
        const auto& polyline = static_cast<const PolylineCurve&>(curve);
        const std::span<const double> p = polyline.parameters();
        if (!polyline.hasArcs()) {
            return {p.begin(), p.end()};
        }
        // The arc pieces by their equal angular steps, mapped on the piece.
        std::vector<double> out{p.front()};
        for (std::size_t k = 0; k < polyline.pieceCount(); ++k) {
            if (!polyline.straight(k)) {
                const ArcCurve& arc = polyline.arcAt(k);
                const std::vector<double> steps = arcSteps(arc, sag);
                for (std::size_t i = 1; i + 1 < steps.size(); ++i) {
                    const double u = (steps[i] - arc.start()) / arc.sweep();
                    out.push_back(p[k] + u * (p[k + 1] - p[k]));
                }
            }
            out.push_back(p[k + 1]); // the vertex exactly
        }
        return out;
    }
    case CurveKind::Arc:
        return arcSteps(static_cast<const ArcCurve&>(curve), sag);
    case CurveKind::Ellipse: // design 016 §5.3: the general path
    case CurveKind::Spline:
    case CurveKind::Other:
        break;
    }
    const std::vector<double> breaks = curve.breaks();
    std::vector<double> out{breaks.front()};
    for (std::size_t k = 0; k + 1 < breaks.size(); ++k) {
        const double t0 = breaks[k];
        const double t1 = breaks[k + 1];
        if (t1 <= t0) {
            continue;
        }
        Sample a = sampleAt(curve, t0);
        for (int step = 1; step <= kFirstSteps; ++step) {
            const double t = step == kFirstSteps ? t1 : t0 + (t1 - t0) * step / kFirstSteps;
            const Sample b = sampleAt(curve, t);
            refine(curve, a, b, sag, 0, out);
            a = b;
        }
    }
    return out;
}

} // namespace fem::geom
