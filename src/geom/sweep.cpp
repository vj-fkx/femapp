// Feature 026 (design §5.1): the parts of the sweeps without OpenCASCADE.

#include "detail/quadrature.hpp"
#include "detail/sweep_measure.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/sweep.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

namespace fem::geom {

namespace {

constexpr double kTurn = 2.0 * std::numbers::pi;

// Of value(t) = m . C(t), whose slope is `slope`, over [a, b]: at the ends,
// and at the zeros of the slope between the samples (by bisection).
template <typename Value, typename Slope>
void widenBetween(double a, double b, const Value& value, const Slope& slope,
                  std::pair<double, double>& range)
{
    constexpr int kSamples = 16;
    constexpr int kBisections = 60;
    const auto take = [&](double t) {
        const double v = value(t);
        range.first = std::min(range.first, v);
        range.second = std::max(range.second, v);
    };
    take(a);
    double before = a;
    bool rising = slope(a) > 0.0;
    for (int i = 1; i <= kSamples; ++i) {
        const double t = i == kSamples ? b : a + (b - a) * i / kSamples;
        take(t);
        const bool next = slope(t) > 0.0;
        if (next != rising) {
            double lo = before;
            double hi = t;
            for (int k = 0; k < kBisections; ++k) {
                const double mid = (lo + hi) / 2.0;
                ((slope(mid) > 0.0) == rising ? lo : hi) = mid;
            }
            take((lo + hi) / 2.0);
        }
        before = t;
        rising = next;
    }
}

void widen(const Curve& curve, const Vec3& from, const Vec3& along,
           std::pair<double, double>& range)
{
    const auto value = [&](double t) { return (curve.point(t) - from).dot(along); };
    const Interval domain = curve.domain();
    const auto take = [&](double t) {
        const double v = value(t);
        range.first = std::min(range.first, v);
        range.second = std::max(range.second, v);
    };
    take(domain.t0);
    take(domain.t1);
    // A cos t + B sin t turns at atan2(B, A), and half a turn on.
    const auto turns = [&](double cosine, double sine) {
        const double at = std::atan2(sine, cosine);
        for (int half = 0; half < 2; ++half) {
            const double t = at + half * std::numbers::pi;
            const double inside = t + kTurn * std::ceil((domain.t0 - t) / kTurn);
            if (inside <= domain.t1) {
                take(inside);
            }
        }
    };
    if (curve.kind() == CurveKind::Line) {
        return;
    }
    if (const auto* arc = dynamic_cast<const ArcCurve*>(&curve)) {
        turns(arc->frame().x.dot(along), arc->frame().y.dot(along));
        return;
    }
    if (const auto* ellipse = dynamic_cast<const EllipseCurve*>(&curve)) {
        turns(ellipse->majorAxis().dot(along), ellipse->minorAxis().dot(along));
        return;
    }
    std::vector<double> cuts = curve.breaks();
    if (const auto* spline = dynamic_cast<const NurbsCurve*>(&curve)) {
        // A polynomial (or a ratio of two) between each two knots.
        cuts.assign(spline->knots().begin(), spline->knots().end());
        std::erase_if(cuts, [&](double t) { return t < domain.t0 || t > domain.t1; });
        std::ranges::sort(cuts);
        const auto repeated = std::ranges::unique(cuts);
        cuts.erase(repeated.begin(), repeated.end());
    }
    const auto slope = [&](double t) { return curve.derivatives(t).first.dot(along); };
    for (std::size_t k = 0; k + 1 < cuts.size(); ++k) {
        widenBetween(cuts[k], cuts[k + 1], value, slope, range);
    }
}

bool parallel(const Vec3& a, const Vec3& b)
{
    constexpr double kSame = 1e-6; // radians: a direction the user picked or typed
    return a.cross(b).norm() <= kSame * a.norm() * b.norm();
}

} // namespace

namespace detail {

std::pair<double, double> sectionExtent(const RegionEntity& section, const Vec3& from,
                                        const Vec3& along)
{
    const auto curves = regionCurves(section);
    if (curves.empty()) {
        return {0.0, 0.0};
    }
    const double first = (curves.front()->point(curves.front()->domain().t0) - from).dot(along);
    std::pair<double, double> range{first, first};
    for (const auto& curve : curves) {
        widen(*curve, from, along, range);
    }
    return range;
}

SectionMoments sectionMoments(const RegionEntity& section, const Vec3& origin,
                              const PlaneFrame& axes)
{
    Vec3 sum = Vec3::Zero();
    for (const RegionLoop& loop : section.loops) {
        for (const RegionEdge& edge : loop) {
            if (std::holds_alternative<LineEntity>(edge.shape)) {
                // Many sections have only these: in closed form.
                const Vec3 a = edgeStart(edge) - origin;
                const Vec3 b = edgeEnd(edge) - origin;
                const double x0 = a.dot(axes.x);
                const double y0 = a.dot(axes.y);
                const double x1 = b.dot(axes.x);
                const double y1 = b.dot(axes.y);
                sum +=
                    Vec3((x0 * y1 - x1 * y0) / 2.0, (y1 - y0) * (x0 * x0 + x0 * x1 + x1 * x1) / 6.0,
                         -(x1 - x0) * (y0 * y0 + y0 * y1 + y1 * y1) / 6.0);
                continue;
            }
            const auto curve = curveOf(Entity{.id = {}, .shape = edgeShape(edge)});
            const Vec3 part = integrateCurve<3>(*curve, [&](const CurveDerivatives& d) {
                const Vec3 p = d.point - origin;
                const double x = p.dot(axes.x);
                const double y = p.dot(axes.y);
                const double dx = d.first.dot(axes.x);
                const double dy = d.first.dot(axes.y);
                return Vec3((x * dy - y * dx) / 2.0, x * x * dy / 2.0, -y * y * dx / 2.0);
            });
            sum += edge.reversed ? Vec3(-part) : part;
        }
    }
    SectionMoments out{.area = sum.x()};
    if (sum.x() != 0.0) {
        out.x = sum.y() / sum.x();
        out.y = sum.z() / sum.x();
    }
    return out;
}

} // namespace detail

bool SweepShape::fullTurn() const noexcept
{
    return kind == SweepKind::Revolution && angle >= kTurn * (1.0 - 1e-12);
}

double SweepShape::maxRadius() const
{
    if (kind != SweepKind::Revolution) {
        return 0.0;
    }
    // The section is in a plane with the axis: the distance is linear in it.
    const Vec3 across = section.normal.cross(axisDirection).normalized();
    const auto [low, high] = detail::sectionExtent(section, axisPoint, across);
    return std::max(std::abs(low), std::abs(high));
}

double SweepShape::height() const
{
    return kind == SweepKind::Extrusion ? vector.norm() : angle * maxRadius();
}

Vec3 sweepPoint(const SweepShape& sweep, const Vec3& start, double fraction)
{
    if (fraction == 0.0 || (fraction == 1.0 && sweep.fullTurn())) {
        return start;
    }
    if (sweep.kind == SweepKind::Extrusion) {
        return start + fraction * sweep.vector;
    }
    // From the foot of the point on the axis: a point of the axis stays.
    const Vec3 offset = start - sweep.axisPoint;
    const Vec3 radial = offset - offset.dot(sweep.axisDirection) * sweep.axisDirection;
    return start +
           (Eigen::AngleAxisd(fraction * sweep.angle, sweep.axisDirection) * radial - radial);
}

std::optional<SweepCoordinates> sweepChart(const SweepShape& sweep, const Vec3& point,
                                           double nearFraction, double tolerance)
{
    const double height = sweep.height();
    if (!(height > 0.0) || sweep.section.loops.empty() || sweep.section.loops.front().empty()) {
        return std::nullopt;
    }
    const double slack = std::max(tolerance, 0.0) / height; // in fractions
    const auto inRange = [slack](double f) { return f >= -slack && f <= 1.0 + slack; };
    const Vec3& normal = sweep.section.normal;
    if (sweep.kind == SweepKind::Extrusion) {
        const double rise = sweep.vector.dot(normal);
        if (!(rise > 0.0)) {
            return std::nullopt;
        }
        const Vec3 origin = edgeStart(sweep.section.loops.front().front());
        const double fraction = (point - origin).dot(normal) / rise;
        if (!inRange(fraction)) {
            return std::nullopt;
        }
        return SweepCoordinates{.section = point - fraction * sweep.vector,
                                .fraction = std::clamp(fraction, 0.0, 1.0)};
    }
    // Revolution: the section is on the side `out` of the axis, and turning
    // counterclockwise about the axis moves it along the normal.
    const Vec3& axis = sweep.axisDirection;
    const Vec3 out = normal.cross(axis).normalized();
    const Vec3 offset = point - sweep.axisPoint;
    const Vec3 foot = sweep.axisPoint + offset.dot(axis) * axis;
    const Vec3 radial = point - foot;
    const double radius = radial.norm();
    const Vec3 section = foot + radius * out;
    if (radius <= std::max(tolerance, 0.0)) {
        return SweepCoordinates{.section = section, .fraction = std::clamp(nearFraction, 0.0, 1.0)};
    }
    double turned = std::atan2(radial.dot(normal), radial.dot(out)); // (-pi, pi]
    if (turned < 0.0) {
        turned += kTurn;
    }
    const double period = kTurn / sweep.angle; // one whole turn, in fractions
    const double fraction = turned / sweep.angle;
    // The same point a turn before or after: keep those in range, the one
    // nearest [0, 1], or for a full turn (the seam) nearest `nearFraction`.
    std::optional<double> best;
    double bestScore = 0.0;
    for (const double f : {fraction, fraction - period, fraction + period}) {
        if (!inRange(f)) {
            continue;
        }
        const double score =
            sweep.fullTurn() ? std::abs(f - nearFraction) : std::max({-f, f - 1.0, 0.0});
        if (!best || score < bestScore) {
            best = f;
            bestScore = score;
        }
    }
    if (!best) {
        return std::nullopt;
    }
    return SweepCoordinates{.section = section, .fraction = std::clamp(*best, 0.0, 1.0)};
}

tl::expected<std::vector<SweepShape>, SweepRefusal> allowedSweeps(const SolidEntity& solid)
{
    const auto& all = solidSweeps(solid);
    if (!all) {
        return tl::unexpected(all.error());
    }
    const SolidMeshOptions& options = solid.mesh;
    std::vector<SweepShape> out;
    for (const SweepShape& sweep : *all) {
        if (options.mode && *options.mode != sweep.kind) {
            continue;
        }
        if (options.direction &&
            !parallel(*options.direction,
                      sweep.kind == SweepKind::Extrusion ? sweep.vector : sweep.axisDirection)) {
            continue;
        }
        out.push_back(sweep);
        RegionMeshOptions& mesh = out.back().section.mesh;
        mesh.element = options.element;
        mesh.method = options.method;
        mesh.size = options.size;
    }
    if (out.empty()) {
        return tl::unexpected(SweepRefusal::ModeNotAvailable);
    }
    return out;
}

tl::expected<SweepShape, SweepRefusal> regionSweep(const RegionEntity& region, double tolerance)
{
    if (!region.mesh.sweep || region.loops.empty() || region.loops.front().empty() ||
        !(region.normal.norm() > 0.0)) {
        return tl::unexpected(SweepRefusal::Failed);
    }
    const RegionSweep& given = *region.mesh.sweep;
    SweepShape out;
    out.kind = given.kind;
    out.section = region;
    const Vec3 n = region.normal.normalized();
    bool over = false; // the motion goes against the normal
    if (given.kind == SweepKind::Extrusion) {
        // As extrude of solid.hpp.
        const double length = given.vector.norm();
        if (!(length > tolerance)) {
            return tl::unexpected(SweepRefusal::ZeroSize);
        }
        const double along = given.vector.dot(n);
        if (!(std::abs(along) > tolerance * length)) {
            return tl::unexpected(SweepRefusal::DirectionInPlane);
        }
        out.vector = given.vector;
        over = along < 0.0;
    } else {
        // As revolve of solid.hpp.
        if (!(given.axisDirection.norm() > tolerance) ||
            !(std::abs(given.angle) > detail::kSweepAngle)) {
            return tl::unexpected(SweepRefusal::ZeroSize);
        }
        Vec3 d = given.axisDirection.normalized();
        const Vec3 on = edgeStart(region.loops.front().front());
        if (!(std::abs(d.dot(n)) <= detail::kSweepAngle) ||
            !(std::abs((given.axisPoint - on).dot(n)) <= tolerance)) {
            return tl::unexpected(SweepRefusal::AxisOutOfPlane);
        }
        if (given.angle < 0.0) {
            d = -d; // clockwise is counterclockwise about the other sense
        }
        const auto [low, high] = detail::sectionExtent(region, given.axisPoint, n.cross(d));
        if (low < -tolerance && high > tolerance) {
            return tl::unexpected(SweepRefusal::AxisCrosses);
        }
        out.axisPoint = given.axisPoint;
        out.axisDirection = d;
        out.angle = std::abs(given.angle);
        if (out.angle >= kTurn - detail::kSweepAngle) {
            out.angle = kTurn;
        }
        // On the side of n x d the section moves along n.
        over = high < -low;
    }
    if (over) {
        out.section.normal = -out.section.normal;
        for (RegionLoop& loop : out.section.loops) {
            reverseLoop(loop);
        }
    }
    if (!out.fullTurn()) {
        out.startFace = 0;
        out.endFace = 1;
    }
    // The virtual faces keep the numbers of the edges of `region`, which
    // reverseLoop put in the reverse order in each loop.
    int before = 2;
    for (const RegionLoop& loop : out.section.loops) {
        const int count = static_cast<int>(loop.size());
        std::vector<SweepWall> walls(loop.size());
        for (int k = 0; k < count; ++k) {
            const auto at = static_cast<std::size_t>(k);
            if (out.kind == SweepKind::Revolution) {
                const RegionEntity edge{.normal = n, .loops = {{loop[at]}}};
                const auto [low, high] =
                    detail::sectionExtent(edge, out.axisPoint, n.cross(out.axisDirection));
                if (std::max(std::abs(low), std::abs(high)) <= tolerance) {
                    continue; // on the axis
                }
            }
            walls[at].parts.push_back(SweepWall::Part{.face = before + (over ? count - 1 - k : k)});
        }
        out.walls.push_back(std::move(walls));
        before += count;
    }
    return out;
}

} // namespace fem::geom
