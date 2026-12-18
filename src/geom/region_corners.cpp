#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/region_corners.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

// Feature 021 (design §5.1, §5.2): the corners and the sides of a region.

namespace fem::geom {

namespace {

// An edge of the outer loop with its curve, walked from `start` to `end`
// (parameters of the curve; start > end when the edge is reversed).
struct WalkEdge
{
    const RegionEdge* edge = nullptr;
    std::unique_ptr<Curve> curve;
    double start = 0.0;
    double end = 0.0;
};

std::vector<WalkEdge> walkOf(const RegionLoop& loop)
{
    std::vector<WalkEdge> walk;
    walk.reserve(loop.size());
    for (const RegionEdge& edge : loop) {
        WalkEdge w;
        w.edge = &edge;
        w.curve = curveOf(Entity{.id = {}, .shape = edgeShape(edge)});
        const Interval d = w.curve->domain();
        w.start = edge.reversed ? d.t1 : d.t0;
        w.end = edge.reversed ? d.t0 : d.t1;
        walk.push_back(std::move(w));
    }
    return walk;
}

// The tangent of the walk at the parameter t (zero when the curve stops).
Vec3 walkTangent(const WalkEdge& w, double t)
{
    const Vec3 first = w.curve->derivatives(t).first;
    return w.edge->reversed ? Vec3(-first) : first;
}

// The fraction 0..1 of the walk along the edge at the parameter t.
double walkFraction(const WalkEdge& w, double t)
{
    const double span = w.end - w.start;
    if (span == 0.0) {
        return 0.0;
    }
    return std::clamp((t - w.start) / span, 0.0, 1.0);
}

// The signed turn at the vertex where `in` ends and `out` starts, about
// `normal`: in (-pi, pi], positive to the left (a convex corner of a loop
// counterclockwise about `normal`).
double turnAt(const WalkEdge& in, const WalkEdge& out, const Vec3& normal)
{
    const Vec3 a = walkTangent(in, in.end);
    const Vec3 b = walkTangent(out, out.start);
    if (a.squaredNorm() == 0.0 || b.squaredNorm() == 0.0) {
        return 0.0;
    }
    const Vec3 cross = a.cross(b);
    const double angle = std::atan2(cross.norm(), a.dot(b));
    return cross.dot(normal) < 0.0 ? -angle : angle;
}

// REQ-021-02: the vertices turning by kCornerAngle or more, from the start
// of edge 0, with their signed turns.
std::vector<std::pair<LoopPlace, double>> automaticCorners(const std::vector<WalkEdge>& walk,
                                                           const Vec3& normal)
{
    std::vector<std::pair<LoopPlace, double>> out;
    const std::size_t n = walk.size();
    for (std::size_t k = 0; k < n; ++k) {
        const WalkEdge& in = walk[(k + n - 1) % n];
        const WalkEdge& outEdge = walk[k];
        const double turn = turnAt(in, outEdge, normal);
        if (std::abs(turn) >= kCornerAngle - 1e-9) {
            out.emplace_back(LoopPlace{.edge = k,
                                       .t = outEdge.start,
                                       .point = outEdge.curve->point(outEdge.start)},
                             turn);
        }
    }
    return out;
}

// REQ-021-03 (design §5.1): the picked points projected on the walk and
// ordered from the first picked; nullopt when one is off the loop (more
// than `reach` from it), when there are not 3 or 4, or when two coincide.
std::optional<std::vector<LoopPlace>> pickedCorners(const std::vector<WalkEdge>& walk,
                                                    const std::vector<Vec3>& picked, double tol)
{
    if (picked.size() != 3 && picked.size() != 4) {
        return std::nullopt;
    }
    const double reach = 10.0 * tol;
    const auto n = static_cast<double>(walk.size());
    std::vector<std::pair<double, LoopPlace>> places; // (position along the walk, place)
    for (const Vec3& p : picked) {
        std::optional<std::pair<double, LoopPlace>> best;
        double bestDistance = std::numeric_limits<double>::infinity();
        for (std::size_t k = 0; k < walk.size(); ++k) {
            const CurveProjection near = closestPoint(*walk[k].curve, p, tol);
            if (near.distance < bestDistance) {
                bestDistance = near.distance;
                double fraction = walkFraction(walk[k], near.t);
                std::size_t edge = k;
                double t = near.t;
                // The end of an edge is the start of the next.
                if (fraction >= 1.0 - 1e-12) {
                    edge = (k + 1) % walk.size();
                    fraction = 0.0;
                    t = walk[edge].start;
                }
                best = std::pair{static_cast<double>(edge) + fraction,
                                 LoopPlace{.edge = edge, .t = t, .point = near.point}};
            }
        }
        if (!best || bestDistance > reach) {
            return std::nullopt;
        }
        places.push_back(*best);
    }
    const double first = places.front().first;
    const auto ahead = [&](double position) {
        const double d = position - first;
        return d < 0.0 ? d + n : d;
    };
    std::ranges::sort(
        places, [&](const auto& a, const auto& b) { return ahead(a.first) < ahead(b.first); });
    for (std::size_t i = 0; i < places.size(); ++i) {
        const LoopPlace& a = places[i].second;
        const LoopPlace& b = places[(i + 1) % places.size()].second;
        if ((a.point - b.point).norm() <= reach) {
            return std::nullopt;
        }
    }
    std::vector<LoopPlace> out;
    out.reserve(places.size());
    for (auto& place : places) {
        out.push_back(place.second);
    }
    return out;
}

} // namespace

RegionCorners regionCorners(const RegionEntity& region, double tol)
{
    RegionCorners result;
    if (region.loops.size() != 1) {
        result.problem =
            region.loops.empty() ? RegionCorners::Problem::TooFew : RegionCorners::Problem::Holes;
        return result;
    }
    const std::vector<WalkEdge> walk = walkOf(region.loops.front());
    if (walk.empty()) {
        result.problem = RegionCorners::Problem::TooFew;
        return result;
    }
    const auto automatic = automaticCorners(walk, region.normal);
    result.automaticCount = automatic.size();

    if (!region.mesh.corners.empty()) {
        if (auto picked = pickedCorners(walk, region.mesh.corners, tol)) {
            result.source = RegionCorners::Source::Picked;
            result.corners = std::move(*picked);
            return result;
        }
        result.pickedOffLoop = true; // REQ-021-23: the automatic ones instead
    }

    if (automatic.size() < 3) {
        result.problem = RegionCorners::Problem::TooFew;
        return result;
    }
    if (automatic.size() > 4) {
        result.problem = RegionCorners::Problem::TooMany;
        return result;
    }
    std::size_t apex = 0;
    if (automatic.size() == 3) {
        // Design §5.1: the apex is the sharpest corner (the largest turn);
        // the first of equal ones.
        for (std::size_t i = 1; i < automatic.size(); ++i) {
            if (automatic[i].second > automatic[apex].second + 1e-12) {
                apex = i;
            }
        }
    }
    for (std::size_t i = 0; i < automatic.size(); ++i) {
        result.corners.push_back(automatic[(apex + i) % automatic.size()].first);
    }
    return result;
}

std::vector<RegionSide> regionSides(const RegionEntity& region, const RegionCorners& corners)
{
    std::vector<RegionSide> sides;
    if (corners.problem != RegionCorners::Problem::None || region.loops.size() != 1 ||
        (corners.corners.size() != 3 && corners.corners.size() != 4)) {
        return sides;
    }
    const std::vector<WalkEdge> walk = walkOf(region.loops.front());
    const std::size_t n = walk.size();
    const std::size_t count = corners.corners.size();
    for (std::size_t k = 0; k < count; ++k) {
        const LoopPlace& a = corners.corners[k];
        const LoopPlace& b = corners.corners[(k + 1) % count];
        RegionSide side;
        side.start = a.point;
        side.end = b.point;
        const auto add = [&](std::size_t edge, double from, double to) {
            if (from == to) {
                return;
            }
            const WalkEdge& w = walk[edge];
            side.pieces.push_back(
                RegionSide::Piece{.shape = w.edge->shape, .from = from, .to = to});
            side.length += length(*w.curve, from, to);
        };
        const bool sameEdgeAhead =
            a.edge == b.edge && walkFraction(walk[a.edge], b.t) > walkFraction(walk[a.edge], a.t);
        if (sameEdgeAhead) {
            add(a.edge, a.t, b.t);
        } else {
            add(a.edge, a.t, walk[a.edge].end);
            for (std::size_t e = (a.edge + 1) % n; e != b.edge; e = (e + 1) % n) {
                add(e, walk[e].start, walk[e].end);
            }
            add(b.edge, walk[b.edge].start, b.t);
        }
        sides.push_back(std::move(side));
    }
    return sides;
}

Vec3 sidePoint(const RegionSide& side, double s)
{
    if (side.pieces.empty()) {
        return side.start;
    }
    double left = std::clamp(s, 0.0, side.length);
    for (std::size_t i = 0; i < side.pieces.size(); ++i) {
        const RegionSide::Piece& piece = side.pieces[i];
        const std::unique_ptr<Curve> curve =
            curveOf(Entity{.id = {}, .shape = edgeShape(RegionEdge{.shape = piece.shape})});
        const double pieceLength = length(*curve, piece.from, piece.to);
        if (left <= pieceLength || i + 1 == side.pieces.size()) {
            left = std::min(left, pieceLength);
            if (piece.from <= piece.to) {
                return curve->point(parameterAtLength(*curve, piece.from, left));
            }
            // Walked backwards: from `to` forward by the rest.
            return curve->point(parameterAtLength(*curve, piece.to, pieceLength - left));
        }
        left -= pieceLength;
    }
    return side.end;
}

} // namespace fem::geom
