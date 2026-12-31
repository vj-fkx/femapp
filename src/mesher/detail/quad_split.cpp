#include "detail/quad_split.hpp"

#include "detail/quality_kernels.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <span>
#include <unordered_map>
#include <utility>
#include <vector>

namespace fem::mesher::detail {

namespace {

constexpr double kDegrees = 180.0 / std::numbers::pi;

std::uint64_t edgeKey(std::int32_t a, std::int32_t b)
{
    const auto low = static_cast<std::uint32_t>(std::min(a, b));
    const auto high = static_cast<std::uint32_t>(std::max(a, b));
    return (static_cast<std::uint64_t>(low) << 32U) | high;
}

int cornerCount(const std::array<std::int32_t, 4>& element)
{
    return element[3] < 0 ? 3 : 4;
}

double cross(const Vec2& u, const Vec2& v)
{
    return (u.x() * v.y()) - (u.y() * v.x());
}

// The interior angle at `p` between the edges to `prev` and `next`, in
// degrees, for a counterclockwise polygon: > 180 when reflex.
double angleAt(const Vec2& prev, const Vec2& p, const Vec2& next)
{
    const Vec2 u = next - p;
    const Vec2 v = prev - p;
    double angle = std::atan2(cross(u, v), u.dot(v)) * kDegrees;
    if (angle < 0.0) {
        angle += 360.0;
    }
    return angle;
}

double signedArea(const PlanarMesh& mesh, const std::array<std::int32_t, 4>& element)
{
    const int n = cornerCount(element);
    double area = 0.0;
    for (int k = 0; k < n; ++k) {
        const Vec2& a = mesh.points[static_cast<std::size_t>(element[static_cast<std::size_t>(k)])];
        const Vec2& b =
            mesh.points[static_cast<std::size_t>(element[static_cast<std::size_t>((k + 1) % n)])];
        area += cross(a, b);
    }
    return 0.5 * area;
}

// The quality of an element in [0, 1] (design §5.8): a triangle its least
// angle over 60 degrees, a quad quadQuality; negative when inverted. One
// inverse sine per element: the least angle of a triangle is below 90
// degrees, with sin = 2 A / (the two longer edges); a convex quad's worst
// |angle - 90| is asin of its largest |cos|.
double elementQuality(const PlanarMesh& mesh, const std::array<std::int32_t, 4>& element)
{
    const auto at = [&](int k) -> const Vec2& {
        return mesh.points[static_cast<std::size_t>(element[static_cast<std::size_t>(k)])];
    };
    const double area = signedArea(mesh, element);
    if (area <= 0.0) {
        return -1.0;
    }
    constexpr double kRightAngle = std::numbers::pi / 2.0;
    if (cornerCount(element) == 4) {
        double largest = 0.0;
        for (int k = 0; k < 4; ++k) {
            const Vec2 u = at((k + 1) % 4) - at(k);
            const Vec2 v = at((k + 3) % 4) - at(k);
            if (cross(at(k) - at((k + 3) % 4), u) <= 0.0) {
                return 0.0; // not strictly convex
            }
            const double lengths = u.norm() * v.norm();
            if (!(lengths > 0.0)) {
                return 0.0;
            }
            largest = std::max(largest, std::abs(u.dot(v)) / lengths);
        }
        return std::max(0.0, 1.0 - (std::asin(std::min(1.0, largest)) / kRightAngle));
    }
    std::array<double, 3> lengths{(at(1) - at(0)).squaredNorm(), (at(2) - at(1)).squaredNorm(),
                                  (at(0) - at(2)).squaredNorm()};
    std::ranges::sort(lengths);
    const double product = std::sqrt(lengths[1] * lengths[2]);
    if (!(product > 0.0)) {
        return -1.0;
    }
    const double least = std::asin(std::min(1.0, 2.0 * area / product));
    return least / (kRightAngle / 1.5); // over 60 degrees
}

} // namespace

double quadQuality(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d)
{
    // REQ-022-08: 1 - max |angle - 90| / 90; 0 when not strictly convex.
    const std::array<const Vec2*, 4> p{&a, &b, &c, &d};
    double worst = 0.0;
    for (std::size_t k = 0; k < 4; ++k) {
        const Vec2& prev = *p[(k + 3) % 4];
        const Vec2& here = *p[k];
        const Vec2& next = *p[(k + 1) % 4];
        if (cross(here - prev, next - here) <= 0.0) {
            return 0.0;
        }
        worst = std::max(worst, std::abs(angleAt(prev, here, next) - 90.0));
    }
    return std::max(0.0, 1.0 - (worst / 90.0));
}

PlanarMesh recombineAndSplit(const PlanarMesh& triangles, const EdgeMiddle& middle,
                             double minQuality)
{
    // REQ-022-08 (design §5.7.2): the constrained edges, by key.
    std::unordered_map<std::uint64_t, std::size_t> constrained;
    for (std::size_t e = 0; e < triangles.constrained.size(); ++e) {
        const RunEdge& edge = triangles.constrained[e];
        constrained.emplace(edgeKey(edge.a, edge.b), e);
    }

    // The two triangles of each interior edge.
    struct Side
    {
        std::int32_t triangle = -1;
        int local = 0; // the edge from corner local to local + 1
    };
    std::unordered_map<std::uint64_t, std::array<Side, 2>> sides;
    const std::size_t count = triangles.elements.size();
    for (std::size_t t = 0; t < count; ++t) {
        const auto& element = triangles.elements[t];
        if (cornerCount(element) != 3) {
            continue;
        }
        for (int k = 0; k < 3; ++k) {
            const std::int32_t a = element[static_cast<std::size_t>(k)];
            const std::int32_t b = element[static_cast<std::size_t>((k + 1) % 3)];
            auto& pair = sides[edgeKey(a, b)];
            const Side side{.triangle = static_cast<std::int32_t>(t), .local = k};
            if (pair[0].triangle < 0) {
                pair[0] = side;
            } else {
                pair[1] = side;
            }
        }
    }

    // The candidate pairs, best first; ties by the least node indices.
    struct Candidate
    {
        double quality = 0.0;
        std::int32_t low = 0;
        std::int32_t high = 0;
        std::int32_t first = 0;
        std::int32_t second = 0;
        std::array<std::int32_t, 4> quad{};
    };
    std::vector<Candidate> candidates;
    for (const auto& [key, pair] : sides) {
        if (pair[1].triangle < 0 || constrained.contains(key)) {
            continue;
        }
        const auto& t1 = triangles.elements[static_cast<std::size_t>(pair[0].triangle)];
        const auto& t2 = triangles.elements[static_cast<std::size_t>(pair[1].triangle)];
        const int k = pair[0].local;
        const std::int32_t a = t1[static_cast<std::size_t>(k)];
        const std::int32_t b = t1[static_cast<std::size_t>((k + 1) % 3)];
        const std::int32_t c = t1[static_cast<std::size_t>((k + 2) % 3)];
        const std::int32_t d = t2[static_cast<std::size_t>((pair[1].local + 2) % 3)];
        // t1 = a b c, t2 = b a d: the quad a d b c, counterclockwise.
        const std::array<std::int32_t, 4> quad{a, d, b, c};
        const auto at = [&](std::int32_t i) -> const Vec2& {
            return triangles.points[static_cast<std::size_t>(i)];
        };
        const double q = quadQuality(at(a), at(d), at(b), at(c));
        if (q < minQuality || q <= 0.0) {
            continue;
        }
        candidates.push_back({.quality = q,
                              .low = std::min(a, b),
                              .high = std::max(a, b),
                              .first = pair[0].triangle,
                              .second = pair[1].triangle,
                              .quad = quad});
    }
    std::ranges::sort(candidates, [](const Candidate& x, const Candidate& y) {
        if (x.quality != y.quality) {
            return x.quality > y.quality;
        }
        return std::pair{x.low, x.high} < std::pair{y.low, y.high};
    });
    std::vector<bool> paired(count, false);
    std::vector<std::array<std::int32_t, 4>> coarse;
    coarse.reserve(count);
    for (const Candidate& c : candidates) {
        const auto first = static_cast<std::size_t>(c.first);
        const auto second = static_cast<std::size_t>(c.second);
        if (paired[first] || paired[second]) {
            continue;
        }
        paired[first] = true;
        paired[second] = true;
        coarse.push_back(c.quad);
    }
    for (std::size_t t = 0; t < count; ++t) {
        if (!paired[t]) {
            coarse.push_back(triangles.elements[t]);
        }
    }

    // Design §5.7.3: every element split into quads.
    PlanarMesh out;
    out.points = triangles.points;
    out.place = triangles.place;
    out.inputPoint = triangles.inputPoint;
    out.place.resize(out.points.size());
    out.inputPoint.resize(out.points.size(), -1);
    const auto addPoint = [&](const Vec2& p, RunPlace place, std::int32_t input) {
        out.points.push_back(p);
        out.place.push_back(place);
        out.inputPoint.push_back(input);
        return static_cast<std::int32_t>(out.points.size() - 1);
    };
    std::unordered_map<std::uint64_t, std::int32_t> middles;
    const auto middleOf = [&](std::int32_t a, std::int32_t b) {
        const std::uint64_t key = edgeKey(a, b);
        if (const auto found = middles.find(key); found != middles.end()) {
            return found->second;
        }
        std::int32_t index = 0;
        if (const auto c = constrained.find(key); c != constrained.end()) {
            const RunEdge& edge = triangles.constrained[c->second];
            std::int32_t input = -1;
            const Vec2 p = middle(edge, input);
            index = addPoint(p, {.run = edge.run, .at = 0.5 * (edge.atA + edge.atB)}, input);
        } else {
            const Vec2 p = 0.5 * (out.points[static_cast<std::size_t>(a)] +
                                  out.points[static_cast<std::size_t>(b)]);
            index = addPoint(p, {}, -1);
        }
        middles.emplace(key, index);
        return index;
    };
    out.elements.reserve(coarse.size() * 4);
    for (const auto& element : coarse) {
        const int n = cornerCount(element);
        Vec2 center = Vec2::Zero();
        std::array<std::int32_t, 4> mid{-1, -1, -1, -1};
        for (int k = 0; k < n; ++k) {
            const std::int32_t a = element[static_cast<std::size_t>(k)];
            const std::int32_t b = element[static_cast<std::size_t>((k + 1) % n)];
            center += out.points[static_cast<std::size_t>(a)];
            mid[static_cast<std::size_t>(k)] = middleOf(a, b);
        }
        center /= static_cast<double>(n);
        const std::int32_t c = addPoint(center, {}, -1);
        for (int k = 0; k < n; ++k) {
            out.elements.push_back({element[static_cast<std::size_t>(k)],
                                    mid[static_cast<std::size_t>(k)], c,
                                    mid[static_cast<std::size_t>((k + n - 1) % n)]});
        }
    }
    // The constrained edges, each in two, in run order.
    out.constrained.reserve(triangles.constrained.size() * 2);
    for (const RunEdge& edge : triangles.constrained) {
        const std::int32_t m = middleOf(edge.a, edge.b);
        const double at = 0.5 * (edge.atA + edge.atB);
        out.constrained.push_back(
            {.a = edge.a, .b = m, .run = edge.run, .atA = edge.atA, .atB = at});
        out.constrained.push_back(
            {.a = m, .b = edge.b, .run = edge.run, .atA = at, .atB = edge.atB});
    }
    return out;
}

void smooth(PlanarMesh& mesh, const std::vector<bool>& fixed, int passes)
{
    // REQ-022-09 (design §5.8): the elements around each point and its
    // neighbours along element edges, in flat arrays (NFR-022-01).
    const std::size_t n = mesh.points.size();
    const std::size_t count = mesh.elements.size();
    std::vector<std::size_t> aroundAt(n + 1, 0);
    std::vector<std::size_t> nextAt(n + 1, 0);
    for (const auto& element : mesh.elements) {
        const int corners = cornerCount(element);
        for (int k = 0; k < corners; ++k) {
            ++aroundAt[static_cast<std::size_t>(element[static_cast<std::size_t>(k)]) + 1];
            nextAt[static_cast<std::size_t>(element[static_cast<std::size_t>(k)]) + 1] += 2;
        }
    }
    for (std::size_t p = 0; p < n; ++p) {
        aroundAt[p + 1] += aroundAt[p];
        nextAt[p + 1] += nextAt[p];
    }
    std::vector<std::int32_t> around(aroundAt[n]);
    std::vector<std::int32_t> next(nextAt[n]);
    {
        std::vector<std::size_t> fillAround(aroundAt.begin(), aroundAt.end() - 1);
        std::vector<std::size_t> fillNext(nextAt.begin(), nextAt.end() - 1);
        for (std::size_t e = 0; e < count; ++e) {
            const auto& element = mesh.elements[e];
            const int corners = cornerCount(element);
            for (int k = 0; k < corners; ++k) {
                const auto a = static_cast<std::size_t>(element[static_cast<std::size_t>(k)]);
                around[fillAround[a]++] = static_cast<std::int32_t>(e);
                // Both neighbours along the element's edges (each edge is
                // seen from both of its elements: duplicates, removed below).
                next[fillNext[a]++] = element[static_cast<std::size_t>((k + 1) % corners)];
                next[fillNext[a]++] =
                    element[static_cast<std::size_t>((k + corners - 1) % corners)];
            }
        }
    }
    // The unique neighbours of each point, compacted in place.
    std::vector<std::size_t> nextEnd(n, 0);
    for (std::size_t p = 0; p < n; ++p) {
        const auto first = next.begin() + static_cast<std::ptrdiff_t>(nextAt[p]);
        const auto last = next.begin() + static_cast<std::ptrdiff_t>(nextAt[p + 1]);
        std::sort(first, last); // NOLINT(modernize-use-ranges): a piece of one array
        nextEnd[p] = nextAt[p] + static_cast<std::size_t>(std::unique(first, last) - first);
    }

    // The quality of each element, kept up to date.
    std::vector<double> quality(count);
    for (std::size_t e = 0; e < count; ++e) {
        quality[e] = elementQuality(mesh, mesh.elements[e]);
    }
    std::vector<double> moved;
    for (int pass = 0; pass < passes; ++pass) {
        for (std::size_t p = 0; p < n; ++p) {
            const std::size_t first = aroundAt[p];
            const std::size_t last = aroundAt[p + 1];
            if ((p < fixed.size() && fixed[p]) || nextEnd[p] == nextAt[p] || first == last) {
                continue;
            }
            Vec2 target = Vec2::Zero();
            for (std::size_t k = nextAt[p]; k < nextEnd[p]; ++k) {
                target += mesh.points[static_cast<std::size_t>(next[k])];
            }
            target /= static_cast<double>(nextEnd[p] - nextAt[p]);
            double before = std::numeric_limits<double>::infinity();
            for (std::size_t k = first; k < last; ++k) {
                before = std::min(before, quality[static_cast<std::size_t>(around[k])]);
            }
            const Vec2 old = mesh.points[p];
            mesh.points[p] = target;
            moved.clear();
            double after = std::numeric_limits<double>::infinity();
            for (std::size_t k = first; k < last; ++k) {
                moved.push_back(
                    elementQuality(mesh, mesh.elements[static_cast<std::size_t>(around[k])]));
                after = std::min(after, moved.back());
            }
            // A move is kept only when the worst element around does not get
            // worse and none turns inverted.
            if (after < 0.0 || after < before) {
                mesh.points[p] = old;
                continue;
            }
            for (std::size_t k = first; k < last; ++k) {
                quality[static_cast<std::size_t>(around[k])] = moved[k - first];
            }
        }
    }
}

double minAngle(const PlanarMesh& mesh)
{
    // REQ-023-06: the same angles as the MinAngle quality metric.
    double least = 180.0;
    const QVec3 up = QVec3::UnitZ();
    std::array<QVec3, 4> corners{};
    for (const auto& element : mesh.elements) {
        const int n = cornerCount(element);
        for (int k = 0; k < n; ++k) {
            const Vec2& p =
                mesh.points[static_cast<std::size_t>(element[static_cast<std::size_t>(k)])];
            corners.at(static_cast<std::size_t>(k)) = QVec3(p.x(), p.y(), 0.0);
        }
        double elementLeast = 0.0;
        double elementMost = 0.0;
        polygonAngles(std::span<const QVec3>(corners.data(), static_cast<std::size_t>(n)), up,
                      elementLeast, elementMost);
        least = std::min(least, elementLeast);
    }
    return least;
}

bool hasInverted(const PlanarMesh& mesh)
{
    // REQ-022-10: signed area <= 1e-12 times the mean.
    if (mesh.elements.empty()) {
        return false;
    }
    std::vector<double> areas;
    areas.reserve(mesh.elements.size());
    double total = 0.0;
    for (const auto& element : mesh.elements) {
        areas.push_back(signedArea(mesh, element));
        total += areas.back();
    }
    const double mean = total / static_cast<double>(areas.size());
    if (mean <= 0.0) {
        return true;
    }
    return std::ranges::any_of(areas, [&](double a) { return a <= 1e-12 * mean; });
}

} // namespace fem::mesher::detail
