#include "detail/size_field.hpp"

#include <fem/geom/box_tree.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/region.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace fem::mesher::detail {

namespace {

using geom::Vec3;

constexpr double kInfinity = std::numeric_limits<double>::infinity();

geom::Box pointBox(const Vec3& p)
{
    return {.min = p, .max = p};
}

geom::Box segmentBox(const Vec3& a, const Vec3& b)
{
    return {.min = a.cwiseMin(b), .max = a.cwiseMax(b)};
}

// The closest point to p on the segment a-b, and its fraction along it.
std::pair<Vec3, double> closestOnSegment(const Vec3& p, const Vec3& a, const Vec3& b)
{
    const Vec3 ab = b - a;
    const double squared = ab.squaredNorm();
    if (squared <= 0.0) {
        return {a, 0.0};
    }
    const double t = std::clamp((p - a).dot(ab) / squared, 0.0, 1.0);
    return {a + t * ab, t};
}

// A point of the fine polyline of a loop or of a polyline inside.
struct Place
{
    Vec3 point = Vec3::Zero();
    double arc = 0.0;             // the length along its chain up to it
    Vec3 inward = Vec3::Zero();   // zero: no side (inside polylines)
    double curvature = kInfinity; // R * pi / 8, or infinity
};

// A chain: a loop (closed) or a polyline inside (open).
struct Chain
{
    std::vector<Place> places;
    bool closed = false;
    double length = 0.0;
};

// The arc length between two positions along a chain (the shorter way
// around a closed one).
double along(const Chain& chain, double a, double b)
{
    const double d = std::abs(a - b);
    return chain.closed ? std::min(d, chain.length - d) : d;
}

// The loop walked as a fine polyline with the curvature limits, the points
// at most `step` apart, every vertex included (the last not repeated).
Chain loopChain(const geom::RegionLoop& loop, const Vec3& normal, double step)
{
    Chain chain;
    chain.closed = true;
    for (const geom::RegionEdge& edge : loop) {
        const std::unique_ptr<geom::Curve> curve =
            geom::curveOf(geom::Entity{.id = {}, .shape = geom::edgeShape(edge)});
        if (curve == nullptr) {
            continue;
        }
        const geom::Interval domain = curve->domain();
        const double total = geom::length(*curve);
        const bool straight =
            curve->kind() == geom::CurveKind::Line || curve->kind() == geom::CurveKind::Polyline;
        // The curvature limit along the edge, at a few parameters.
        double edgeLimit = kInfinity;
        const auto limitAt = [&](double t) {
            if (straight) {
                return kInfinity;
            }
            const geom::CurveDerivatives d = curve->derivatives(t);
            const double speed = d.first.norm();
            if (speed <= 0.0) {
                return kInfinity;
            }
            const double kappa = d.first.cross(d.second).norm() / (speed * speed * speed);
            return kappa > 0.0 ? std::numbers::pi / (8.0 * kappa) : kInfinity;
        };
        if (!straight) {
            for (int k = 0; k <= 8; ++k) {
                edgeLimit =
                    std::min(edgeLimit, limitAt(domain.t0 + (domain.t1 - domain.t0) * k / 8.0));
            }
        }
        double spacing = step;
        if (std::isfinite(edgeLimit)) {
            spacing = std::min(spacing, edgeLimit);
        }
        auto count = static_cast<int>(std::ceil(total / spacing - 1e-9));
        count = std::max(count, 1);
        // A polyline: its own vertices are breaks of the curve.
        std::vector<double> params;
        params.reserve(static_cast<std::size_t>(count));
        for (int k = 0; k < count; ++k) {
            params.push_back(geom::parameterAtLength(*curve, domain.t0, total * k / count));
        }
        if (curve->kind() == geom::CurveKind::Polyline) {
            for (const double b : curve->breaks()) {
                if (b > domain.t0 && b < domain.t1) {
                    params.push_back(b);
                }
            }
            std::ranges::sort(params);
        }
        if (edge.reversed) {
            // Walked from the end: the end first, the start not (it is the
            // first point of the next edge).
            std::vector<double> back;
            back.reserve(params.size());
            back.push_back(domain.t1);
            for (std::size_t k = params.size(); k-- > 1;) {
                back.push_back(params[k]);
            }
            params = std::move(back);
        }
        for (const double t : params) {
            const geom::CurveDerivatives d = curve->derivatives(t);
            Vec3 tangent = edge.reversed ? Vec3(-d.first) : Vec3(d.first);
            if (tangent.squaredNorm() > 0.0) {
                tangent.normalize();
            }
            Place const place{.point = d.point,
                              .arc = 0.0,
                              .inward = normal.cross(tangent),
                              .curvature = straight ? kInfinity : limitAt(t)};
            chain.places.push_back(place);
        }
    }
    // The arc lengths, and at the vertices (where the tangent jumps) the
    // inward normal of the two sides averaged.
    const std::size_t n = chain.places.size();
    for (std::size_t k = 1; k < n; ++k) {
        chain.places[k].arc =
            chain.places[k - 1].arc + (chain.places[k].point - chain.places[k - 1].point).norm();
    }
    if (n > 0) {
        chain.length = chain.places.back().arc +
                       (chain.places.front().point - chain.places.back().point).norm();
    }
    for (std::size_t k = 0; k < n; ++k) {
        const Vec3& prev = chain.places[(k + n - 1) % n].point;
        const Vec3& next = chain.places[(k + 1) % n].point;
        const Vec3 in1 = normal.cross(chain.places[k].point - prev);
        const Vec3 in2 = normal.cross(next - chain.places[k].point);
        Vec3 sum = Vec3::Zero();
        if (in1.squaredNorm() > 0.0) {
            sum += in1.normalized();
        }
        if (in2.squaredNorm() > 0.0) {
            sum += in2.normalized();
        }
        if (sum.squaredNorm() > 1e-24) {
            chain.places[k].inward = sum.normalized();
        }
    }
    return chain;
}

// A polyline inside, split at most `step` apart.
Chain insideChain(const std::vector<Vec3>& points, double step)
{
    Chain chain;
    if (points.empty()) {
        return chain;
    }
    chain.places.push_back({.point = points.front(), .arc = 0.0, .inward = Vec3::Zero()});
    for (std::size_t k = 1; k < points.size(); ++k) {
        const Vec3 a = points[k - 1];
        const Vec3 b = points[k];
        const double l = (b - a).norm();
        const auto count = std::max(1, static_cast<int>(std::ceil(l / step - 1e-9)));
        for (int j = 1; j <= count; ++j) {
            const Vec3 p = a + (b - a) * (static_cast<double>(j) / count);
            chain.places.push_back(
                {.point = p, .arc = chain.places.back().arc + l / count, .inward = Vec3::Zero()});
        }
    }
    chain.length = chain.places.back().arc;
    return chain;
}

} // namespace

struct SizeField::Impl
{
    double regionSize = 1.0;
    double grade = 0.3;
    double minSize = 1.0;
    std::vector<SizeSample> samples;
    std::optional<geom::BoxTree> tree;
    double radius = 0.0;
};

SizeField::SizeField(double regionSize)
    : SizeField(regionSize, {}, 0.3)
{}

SizeField::SizeField(double regionSize, const std::vector<SizeSample>& samples, double grade)
{
    if (!(regionSize > 0.0) || !std::isfinite(regionSize) || !(grade > 0.0)) {
        throw std::invalid_argument("SizeField: the region size and the grade must be > 0");
    }
    auto impl = std::make_shared<Impl>();
    impl->regionSize = regionSize;
    impl->grade = grade;
    impl->minSize = regionSize;
    // Only the samples smaller than the region size count.
    for (SizeSample const& s : samples) {
        if (s.size < regionSize && s.size > 0.0) {
            impl->minSize = std::min(impl->minSize, s.size);
            impl->samples.push_back(s);
        }
    }
    if (!impl->samples.empty()) {
        std::vector<geom::Box> boxes;
        boxes.reserve(impl->samples.size());
        for (const SizeSample& s : impl->samples) {
            boxes.push_back(pointBox(s.point));
        }
        impl->tree.emplace(boxes);
        impl->radius = (regionSize - impl->minSize) / grade;
    }
    m_impl = std::move(impl);
}

double SizeField::regionSize() const noexcept
{
    return m_impl->regionSize;
}

double SizeField::minSize() const noexcept
{
    return m_impl->minSize;
}

double SizeField::at(const geom::Vec3& x) const
{
    const Impl& f = *m_impl;
    double h = f.regionSize;
    if (!f.tree) {
        return h;
    }
    thread_local std::vector<std::int32_t> found;
    f.tree->near(x, f.radius, found);
    for (const std::int32_t i : found) {
        const SizeSample& s = f.samples[static_cast<std::size_t>(i)];
        h = std::min(h, s.size + f.grade * (x - s.point).norm());
    }
    return h;
}

SizeField SizeField::scaled(double factor) const
{
    if (!(factor > 0.0)) {
        throw std::invalid_argument("SizeField::scaled: the factor must be > 0");
    }
    std::vector<SizeSample> samples = m_impl->samples;
    for (SizeSample& s : samples) {
        s.size *= factor;
    }
    return {m_impl->regionSize * factor, samples, m_impl->grade};
}

double defaultRegionSize(const geom::RegionEntity& region)
{
    Vec3 low = Vec3::Constant(kInfinity);
    Vec3 high = Vec3::Constant(-kInfinity);
    for (const geom::RegionLoop& loop : region.loops) {
        for (const Vec3& p : geom::loopPoints(loop)) {
            low = low.cwiseMin(p);
            high = high.cwiseMax(p);
        }
    }
    if (!(high.x() >= low.x())) {
        return 1.0;
    }
    const double diagonal = (high - low).norm();
    return diagonal > 0.0 ? diagonal / 20.0 : 1.0;
}

SizeField regionSizeField(const geom::RegionEntity& region, double regionSize,
                          std::span<const std::vector<geom::Vec3>> inside, double tolerance)
{
    const double step = regionSize / 4.0;
    const Vec3 normal =
        region.normal.squaredNorm() > 0.0 ? region.normal.normalized() : Vec3(Vec3::UnitZ());
    std::vector<Chain> chains;
    chains.reserve(region.loops.size() + inside.size());
    for (const geom::RegionLoop& loop : region.loops) {
        chains.push_back(loopChain(loop, normal, step));
    }
    for (const std::vector<Vec3>& polyline : inside) {
        chains.push_back(insideChain(polyline, step));
    }

    // The segments of every chain, for the proximity.
    struct Segment
    {
        std::size_t chain = 0;
        std::size_t from = 0; // the place it starts at
    };
    std::vector<Segment> segments;
    std::vector<geom::Box> boxes;
    for (std::size_t c = 0; c < chains.size(); ++c) {
        const Chain& chain = chains[c];
        const std::size_t n = chain.places.size();
        if (n == 1) {
            // A point inside: a segment of length zero.
            segments.push_back({.chain = c, .from = 0});
            boxes.push_back(pointBox(chain.places[0].point));
            continue;
        }
        const std::size_t count = chain.closed ? n : n - 1;
        for (std::size_t k = 0; k < count; ++k) {
            segments.push_back({.chain = c, .from = k});
            boxes.push_back(segmentBox(chain.places[k].point, chain.places[(k + 1) % n].point));
        }
    }
    if (segments.empty()) {
        return SizeField(regionSize);
    }
    const geom::BoxTree tree(boxes);

    std::vector<SizeSample> samples;
    std::vector<std::int32_t> found;
    for (std::size_t c = 0; c < chains.size(); ++c) {
        const Chain& chain = chains[c];
        for (const Place& s : chain.places) {
            double h = std::min(regionSize, s.curvature);
            // Proximity: only a border nearer than 2 h can lower h.
            tree.near(s.point, 2.0 * h, found);
            for (const std::int32_t j : found) {
                const Segment& seg = segments[static_cast<std::size_t>(j)];
                const Chain& other = chains[seg.chain];
                const std::size_t n = other.places.size();
                const Place& a = other.places[seg.from];
                const Place& b = other.places[(seg.from + 1) % n];
                const auto [q, t] = closestOnSegment(s.point, a.point, b.point);
                const double d = (q - s.point).norm();
                if (d <= tolerance) {
                    continue;
                }
                if (seg.chain == c) {
                    // The neighbours along the same chain do not count.
                    double arc = a.arc + t * (b.point - a.point).norm();
                    if (other.closed && seg.from + 1 == n) {
                        arc = a.arc + t * (other.length - a.arc);
                    }
                    if (along(chain, s.arc, arc) < 2.0 * d) {
                        continue;
                    }
                }
                if (s.inward.squaredNorm() > 0.0 && (q - s.point).dot(s.inward) <= 0.0) {
                    continue;
                }
                h = std::min(h, d / 2.0);
            }
            samples.push_back({.point = s.point, .size = std::max(h, tolerance)});
        }
    }
    return {regionSize, samples};
}

} // namespace fem::mesher::detail
