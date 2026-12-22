#include <fem/geom/construction.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/plane_frame.hpp>

#include <tl/expected.hpp>

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

// Feature 017 (design §5.3; REQ-017-10 to 13): the offset.

namespace fem::geom {

namespace {

using OffsetResult = tl::expected<std::vector<EntityShape>, OffsetError>;

// The part of `side - start` across the line, or std::nullopt when the
// line has no length.
std::optional<Vec3> acrossLine(const LineEntity& line, const Vec3& side, double tol)
{
    const Vec3 along = line.end - line.start;
    if (along.norm() <= tol) {
        return std::nullopt;
    }
    const Vec3 u = along.normalized();
    const Vec3 r = side - line.start;
    return Vec3(r - r.dot(u) * u);
}

OffsetResult offsetLine(const LineEntity& line, double distance, const Vec3& side, double tol)
{
    const std::optional<Vec3> across = acrossLine(line, side, tol);
    if (!across) {
        return tl::unexpected(OffsetError::Vanishes);
    }
    if (across->norm() <= tol) {
        return tl::unexpected(OffsetError::OnTheCurve);
    }
    const Vec3 shift = distance * across->normalized();
    return std::vector<EntityShape>{
        LineEntity{.start = line.start + shift, .end = line.end + shift}};
}

// How far `side`, projected on the plane of the circle, lies from its
// center.
double radialDistance(const Vec3& center, const Vec3& normal, const Vec3& side)
{
    const Vec3 n = normal.normalized();
    const Vec3 r = side - center;
    return (r - r.dot(n) * n).norm();
}

// The radius of the concentric circle toward `side`.
tl::expected<double, OffsetError> offsetRadius(const Vec3& center, double radius,
                                               const Vec3& normal, double distance,
                                               const Vec3& side, double tol)
{
    const double rho = radialDistance(center, normal, side);
    if (std::abs(rho - radius) <= tol) {
        return tl::unexpected(OffsetError::OnTheCurve);
    }
    const double out = rho > radius ? radius + distance : radius - distance;
    if (out <= tol) {
        return tl::unexpected(OffsetError::Vanishes);
    }
    return out;
}

constexpr double kTwoPi = 2.0 * std::numbers::pi;

// The best plane of `v` (design §5.3), its normal turned like `hint`: the
// least eigenvector of their scatter or, when they are in line, the plane
// that holds them and `side` (OnTheCurve when `side` is on that line).
tl::expected<Vec3, OffsetError> bestPlane(std::span<const Vec3> v, const Vec3& hint,
                                          const Vec3& side, double tol)
{
    const Vec3 origin = v.front();
    Vec3 centroid = Vec3::Zero();
    for (const Vec3& p : v) {
        centroid += p - origin;
    }
    centroid /= static_cast<double>(v.size());
    Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
    for (const Vec3& p : v) {
        const Vec3 r = p - origin - centroid;
        scatter += r * r.transpose();
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(scatter);
    const Vec3 along = solver.eigenvectors().col(2);
    const bool collinear = std::ranges::all_of(v, [&](const Vec3& p) {
        const Vec3 r = p - origin - centroid;
        return (r - r.dot(along) * along).norm() <= tol;
    });
    Vec3 normal = solver.eigenvectors().col(0).normalized();
    if (collinear) {
        const Vec3 r = side - origin - centroid;
        const Vec3 across = r - r.dot(along) * along;
        if (across.norm() <= tol) {
            return tl::unexpected(OffsetError::OnTheCurve);
        }
        normal = along.cross(across).normalized();
    }
    if (normal.dot(hint) < 0.0) {
        normal = -normal;
    }
    return normal;
}

// NotPlanar when a point of `v` is more than tol off the plane of `normal`
// through the first.
tl::expected<Vec3, OffsetError> planarIn(std::span<const Vec3> v, const Vec3& normal, double tol)
{
    const bool planar = std::ranges::all_of(
        v, [&](const Vec3& p) { return std::abs((p - v.front()).dot(normal)) <= tol; });
    if (!planar) {
        return tl::unexpected(OffsetError::NotPlanar);
    }
    return normal;
}

// The plane of a polyline for its offset (design §5.3): the plane of its
// normal when it has arcs; else the best plane of the vertices.
tl::expected<Vec3, OffsetError> polylinePlane(const PolylineEntity& polyline, const Vec3& side,
                                              double tol)
{
    const std::vector<Vec3>& v = polyline.vertices;
    const bool arcs = std::ranges::any_of(polyline.bulges, [](double b) { return b != 0.0; });
    if (arcs) {
        return planarIn(v, polyline.normal.normalized(), tol);
    }
    return bestPlane(v, polyline.normal, side, tol).and_then([&](const Vec3& normal) {
        return planarIn(v, normal, tol);
    });
}

using Vec2 = Eigen::Vector2d;

double cross2(const Vec2& a, const Vec2& b)
{
    return a.x() * b.y() - a.y() * b.x();
}

Vec2 leftOf(const Vec2& u)
{
    return {-u.y(), u.x()};
}

Vec2 unitAt(double angle)
{
    return {std::cos(angle), std::sin(angle)};
}

// An angle in (-pi, pi].
double wrapped(double angle)
{
    const double r = std::remainder(angle, kTwoPi);
    return r <= -std::numbers::pi ? r + kTwoPi : r;
}

// A sweep less than a turn: a bulge can say no more.
double withinTurn(double sweep)
{
    return std::abs(sweep) < kTwoPi ? sweep : sweep - std::copysign(kTwoPi, sweep);
}

// A piece of a polyline in the coordinates of its plane: a segment from a
// to b, or the arc of the circle (center, radius) from the angle start by
// sweep (counterclockwise when positive).
struct Piece
{
    bool arc = false;
    Vec2 a = Vec2::Zero();
    Vec2 b = Vec2::Zero();
    Vec2 center = Vec2::Zero();
    double radius = 0.0;
    double start = 0.0;
    double sweep = 0.0;
    std::size_t source = 0; // the index of the piece of the original it comes from

    [[nodiscard]] Vec2 startPoint() const
    {
        return arc ? Vec2(center + radius * unitAt(start)) : a;
    }
    [[nodiscard]] Vec2 endPoint() const
    {
        return arc ? Vec2(center + radius * unitAt(start + sweep)) : b;
    }
    [[nodiscard]] double bulge() const { return arc ? std::tan(sweep / 4.0) : 0.0; }
    void setStart(const Vec2& p)
    {
        if (arc) {
            const double delta =
                wrapped(std::atan2(p.y() - center.y(), p.x() - center.x()) - start);
            start += delta;
            sweep = withinTurn(sweep - delta);
        } else {
            a = p;
        }
    }
    void setEnd(const Vec2& p)
    {
        if (arc) {
            sweep = withinTurn(sweep + wrapped(std::atan2(p.y() - center.y(), p.x() - center.x()) -
                                               start - sweep));
        } else {
            b = p;
        }
    }
};

Piece arcPiece(const Vec2& center, double radius, double start, double sweep, std::size_t source)
{
    return Piece{.arc = true,
                 .center = center,
                 .radius = radius,
                 .start = start,
                 .sweep = sweep,
                 .source = source};
}

// The pieces of the polyline in the plane (x, y) through `origin`, without
// those of no length.
std::vector<Piece> planePieces(const PolylineEntity& polyline, bool closed, const Vec3& origin,
                               const PlaneFrame& frame, double tol)
{
    const std::vector<Vec3>& v = polyline.vertices;
    const auto flat = [&](const Vec3& p) {
        return Vec2((p - origin).dot(frame.x), (p - origin).dot(frame.y));
    };
    const std::size_t count = closed ? v.size() : v.size() - 1;
    std::vector<Piece> pieces;
    for (std::size_t k = 0; k < count; ++k) {
        const Vec2 a = flat(v[k]);
        const Vec2 b = flat(v[(k + 1) % v.size()]);
        const Vec2 chord = b - a;
        const double length = chord.norm();
        if (length <= tol) {
            continue;
        }
        const double bulge = k < polyline.bulges.size() ? polyline.bulges[k] : 0.0;
        if (bulge == 0.0) {
            pieces.push_back(Piece{.a = a, .b = b, .source = pieces.size()});
            continue;
        }
        const double sweep = 4.0 * std::atan(bulge);
        const Vec2 center =
            (a + b) / 2.0 + length / (2.0 * std::tan(sweep / 2.0)) * leftOf(chord / length);
        const double radius = (a - center).norm();
        pieces.push_back(arcPiece(center, radius,
                                  std::atan2(a.y() - center.y(), a.x() - center.x()), sweep,
                                  pieces.size()));
    }
    return pieces;
}

// +1 when `side` is to the left of the piece nearest to it, -1 to the
// right; 0 on the polyline.
int sideOf(const std::vector<Piece>& pieces, const Vec2& side, double tol)
{
    double best = std::numeric_limits<double>::infinity();
    int sign = 0;
    for (const Piece& piece : pieces) {
        Vec2 nearest;
        Vec2 tangent;
        if (piece.arc) {
            const Vec2 r = side - piece.center;
            const double into = wrapped(std::atan2(r.y(), r.x()) - piece.start);
            // How far along the sweep the angle of `side` falls.
            double along = piece.sweep > 0.0 ? into : -into;
            if (along < 0.0) {
                along += kTwoPi;
            }
            const double sweep = std::abs(piece.sweep);
            double turn = along;
            if (along > sweep) {
                // Outside the arc: the nearer end.
                turn = along - sweep < kTwoPi - along ? sweep : 0.0;
            }
            const double angle = piece.start + std::copysign(turn, piece.sweep);
            nearest = piece.center + piece.radius * unitAt(angle);
            tangent = std::copysign(1.0, piece.sweep) * leftOf(unitAt(angle));
        } else {
            const Vec2 u = (piece.b - piece.a).normalized();
            const double s = std::clamp((side - piece.a).dot(u), 0.0, (piece.b - piece.a).norm());
            nearest = piece.a + s * u;
            tangent = u;
        }
        const double distance = (side - nearest).norm();
        if (distance < best) {
            best = distance;
            sign = cross2(tangent, side - nearest) > 0.0 ? 1 : -1;
        }
    }
    return best <= tol ? 0 : sign;
}

// Where the carriers (the infinite line, the full circle) of two pieces
// meet.
std::vector<Vec2> carrierCrossings(const Piece& p, const Piece& q)
{
    std::vector<Vec2> out;
    if (!p.arc && !q.arc) {
        const Vec2 u = p.b - p.a;
        const Vec2 v = q.b - q.a;
        const double den = cross2(u, v);
        if (std::abs(den) > 1e-12 * u.norm() * v.norm()) {
            out.emplace_back(p.a + cross2(q.a - p.a, v) / den * u);
        }
    } else if (p.arc != q.arc) {
        const Piece& line = p.arc ? q : p;
        const Piece& arc = p.arc ? p : q;
        const Vec2 u = (line.b - line.a).normalized();
        const double s = (arc.center - line.a).dot(u);
        const Vec2 foot = line.a + s * u;
        const double h2 = arc.radius * arc.radius - (arc.center - foot).squaredNorm();
        if (h2 >= 0.0) {
            const double h = std::sqrt(h2);
            out.emplace_back(foot - h * u);
            if (h > 0.0) {
                out.emplace_back(foot + h * u);
            }
        }
    } else {
        const Vec2 r = q.center - p.center;
        const double dist = r.norm();
        if (dist > 0.0) {
            const double x =
                (dist * dist + p.radius * p.radius - q.radius * q.radius) / (2.0 * dist);
            const double h2 = p.radius * p.radius - x * x;
            if (h2 >= 0.0) {
                const Vec2 u = r / dist;
                const double h = std::sqrt(h2);
                out.emplace_back(p.center + x * u + h * leftOf(u));
                if (h > 0.0) {
                    out.emplace_back(p.center + x * u - h * leftOf(u));
                }
            }
        }
    }
    return out;
}

// Steps 1 and 2 of design §5.3: the pieces moved to the side `sign` by
// `distance` and joined at the corners.
std::vector<Piece> rawOffset(const std::vector<Piece>& source, bool closed, int sign,
                             double distance, double tol)
{
    std::vector<Piece> moved;
    for (const Piece& piece : source) {
        Piece out = piece;
        if (piece.arc) {
            out.radius = piece.radius - sign * distance * std::copysign(1.0, piece.sweep);
            if (out.radius <= tol) {
                continue; // the arc vanishes
            }
        } else {
            const Vec2 shift = sign * distance * leftOf((piece.b - piece.a).normalized());
            out.a += shift;
            out.b += shift;
        }
        moved.push_back(out);
    }
    if (moved.size() < 2) {
        return moved;
    }
    const std::size_t joins = closed ? moved.size() : moved.size() - 1;
    // The arc of radius `distance` about `center` from `from` to `to`, the
    // short way round.
    const auto roundAbout = [&](const Vec2& center, const Vec2& from, const Vec2& to,
                                std::size_t of) {
        const Vec2 u = from - center;
        const Vec2 v = to - center;
        double sweep = std::atan2(cross2(u, v), u.dot(v));
        if (std::abs(std::abs(sweep) - std::numbers::pi) <= 1e-9) {
            sweep = -sign * std::numbers::pi; // a turn back goes round the outside
        }
        return arcPiece(center, distance, std::atan2(u.y(), u.x()), sweep, of);
    };
    std::vector<std::vector<Piece>> between(moved.size());
    for (std::size_t i = 0; i < joins; ++i) {
        Piece& p = moved[i];
        Piece& q = moved[(i + 1) % moved.size()];
        const Vec2 end = p.endPoint();
        const Vec2 start = q.startPoint();
        if ((end - start).norm() <= tol) {
            continue; // tangent neighbours
        }
        const bool adjacent =
            q.source == p.source + 1 || (closed && p.source + 1 == source.size() && q.source == 0);
        // The original vertex, or the middle of the pieces that vanished.
        const Vec2 corner =
            adjacent ? source[p.source].endPoint()
                     : Vec2((source[p.source].endPoint() + source[q.source].startPoint()) / 2.0);
        const std::vector<Vec2> crossings = carrierCrossings(p, q);
        if (!crossings.empty()) {
            const Vec2 x = *std::ranges::min_element(
                crossings, {}, [&](const Vec2& c) { return (c - corner).squaredNorm(); });
            p.setEnd(x);
            q.setStart(x);
            continue;
        }
        // Round the vertices from the end of p to the start of q: the
        // circles of radius `distance` about them, each to where it meets
        // the next one away from the arc that vanished between them.
        Vec2 from = end;
        std::size_t k = p.source;
        while (true) {
            const Vec2 vertex = source[k].endPoint();
            const std::size_t next = (k + 1) % source.size();
            if (next == q.source) {
                between[i].push_back(roundAbout(vertex, from, start, p.source));
                break;
            }
            const Piece& gone = source[next];
            const Vec2 middle = gone.center + gone.radius * unitAt(gone.start + gone.sweep / 2.0);
            Piece a = gone;
            a.arc = true;
            a.center = vertex;
            a.radius = distance;
            Piece b = a;
            b.center = gone.endPoint();
            const std::vector<Vec2> meet = carrierCrossings(a, b);
            const Vec2 to = meet.empty() ? Vec2((vertex + b.center) / 2.0)
                                         : *std::ranges::max_element(meet, {}, [&](const Vec2& c) {
                                               return (c - middle).squaredNorm();
                                           });
            between[i].push_back(roundAbout(vertex, from, to, p.source));
            from = to;
            k = next;
        }
    }
    std::vector<Piece> out;
    for (std::size_t i = 0; i < moved.size(); ++i) {
        out.push_back(moved[i]);
        out.insert(out.end(), between[i].begin(), between[i].end());
    }
    return out;
}

// The pieces as a polyline in 3D, without those of no length.
PolylineEntity toPolyline(const std::vector<Piece>& pieces, bool closed, const Vec3& origin,
                          const PlaneFrame& frame, double tol)
{
    const auto lift = [&](const Vec2& p) -> Vec3 {
        return origin + p.x() * frame.x + p.y() * frame.y;
    };
    std::vector<Vec2> points;
    std::vector<double> bulges;
    for (const Piece& piece : pieces) {
        const Vec2 from = piece.startPoint();
        if (!points.empty() && (from - points.back()).norm() <= tol) {
            bulges.back() = piece.bulge(); // the piece before had no length
            continue;
        }
        points.push_back(from);
        bulges.push_back(piece.bulge());
    }
    if (closed) {
        while (points.size() > 1 && (points.back() - points.front()).norm() <= tol) {
            points.pop_back();
            bulges.pop_back();
        }
    } else {
        points.push_back(pieces.back().endPoint());
        if ((points.back() - points[points.size() - 2]).norm() <= tol) {
            points.pop_back();
            bulges.pop_back();
        }
    }
    PolylineEntity out{.vertices = {}, .closed = closed, .bulges = bulges, .normal = frame.z};
    for (const Vec2& p : points) {
        out.vertices.push_back(lift(p));
    }
    return out;
}

// Halves each piece, for a closed offset of fewer than three pieces.
std::vector<Piece> halved(const std::vector<Piece>& pieces)
{
    std::vector<Piece> out;
    for (const Piece& piece : pieces) {
        Piece first = piece;
        Piece second = piece;
        if (piece.arc) {
            first.sweep = piece.sweep / 2.0;
            second.start = piece.start + first.sweep;
            second.sweep = first.sweep;
        } else {
            first.b = (piece.a + piece.b) / 2.0;
            second.a = first.b;
        }
        out.push_back(first);
        out.push_back(second);
    }
    return out;
}

// The polyline without the pieces shorter than tol, and without bulges
// when it is straight.
PolylineEntity tidied(PolylineEntity polyline, double tol)
{
    std::vector<Vec3> vertices;
    std::vector<double> bulges;
    const std::size_t pieces =
        polyline.closed ? polyline.vertices.size() : polyline.vertices.size() - 1;
    for (std::size_t k = 0; k < polyline.vertices.size(); ++k) {
        const Vec3& p = polyline.vertices[k];
        const double bulge = k < pieces && k < polyline.bulges.size() ? polyline.bulges[k] : 0.0;
        if (!vertices.empty() && (p - vertices.back()).norm() <= tol) {
            if (k < pieces) {
                bulges.back() = bulge;
            }
            continue;
        }
        vertices.push_back(p);
        if (k < pieces) {
            bulges.push_back(bulge);
        }
    }
    if (polyline.closed) {
        while (vertices.size() > 1 && (vertices.back() - vertices.front()).norm() <= tol) {
            vertices.pop_back();
            bulges.pop_back();
        }
        if (vertices.size() < 3) {
            vertices.push_back(vertices.front());
            polyline.closed = false;
        }
    } else if (bulges.size() == vertices.size()) {
        // The last vertex fell on the one before.
        bulges.pop_back();
    }
    // A vertex between two straight pieces in line, or two arcs of one
    // circle the same way round, goes.
    const Vec3 normal = polyline.normal.normalized();
    const auto centerOf = [&](const Vec3& a, const Vec3& b, double bulge) -> Vec3 {
        const Vec3 chord = b - a;
        return (a + b) / 2.0 + normal.cross(chord) / (2.0 * std::tan(2.0 * std::atan(bulge)));
    };
    for (std::size_t k = 0; k < vertices.size() && vertices.size() > 2;) {
        const std::size_t count = vertices.size();
        const bool inner = polyline.closed ? count > 3 : k > 0 && k + 1 < count;
        const std::size_t before = (k + count - 1) % count;
        const std::size_t after = (k + 1) % count;
        const Vec3& a = vertices[before];
        const Vec3& m = vertices[k];
        const Vec3& b = vertices[after];
        std::optional<double> merged;
        if (inner && bulges[before] == 0.0 && bulges[k] == 0.0) {
            const Vec3 u = b - a;
            const Vec3 r = m - a;
            const double s = r.dot(u) / u.squaredNorm();
            if (s > 0.0 && s < 1.0 && (r - s * u).norm() <= tol) {
                merged = 0.0;
            }
        } else if (inner && bulges[before] != 0.0 && bulges[k] != 0.0 &&
                   (bulges[before] > 0.0) == (bulges[k] > 0.0)) {
            const double sweep = 4.0 * (std::atan(bulges[before]) + std::atan(bulges[k]));
            const Vec3 c1 = centerOf(a, m, bulges[before]);
            const Vec3 c2 = centerOf(m, b, bulges[k]);
            if (std::abs(sweep) < kTwoPi - 1e-9 && (c1 - c2).norm() <= tol) {
                merged = std::tan(sweep / 4.0);
            }
        }
        if (merged) {
            bulges[before] = *merged;
            vertices.erase(vertices.begin() + static_cast<std::ptrdiff_t>(k));
            bulges.erase(bulges.begin() + static_cast<std::ptrdiff_t>(k));
            continue;
        }
        ++k;
    }
    if (std::ranges::all_of(bulges, [](double b) { return b == 0.0; })) {
        bulges.clear();
    }
    polyline.vertices = std::move(vertices);
    polyline.bulges = std::move(bulges);
    return polyline;
}

// The bounds of the points within `distance` of the pieces: their
// parallels on both sides and the circles of radius `distance` about their
// ends. A stretch of the raw offset that does not cross them is all nearer
// than `distance` to the original or all not, whatever the corners did.
std::vector<Entity> boundary(const std::vector<Piece>& pieces, const Vec3& origin,
                             const PlaneFrame& frame, double distance, double tol)
{
    const auto lift = [&](const Vec2& p) -> Vec3 {
        return origin + p.x() * frame.x + p.y() * frame.y;
    };
    std::vector<Entity> out;
    for (const Piece& piece : pieces) {
        for (const double sign : {-1.0, 1.0}) {
            if (piece.arc) {
                const double radius = piece.radius + sign * distance;
                if (radius > tol) {
                    const double from = piece.sweep > 0.0 ? piece.start : piece.start + piece.sweep;
                    out.push_back(
                        Entity{.shape = ArcEntity{.center = lift(piece.center),
                                                  .radius = radius,
                                                  .normal = frame.z,
                                                  .startAngle = from,
                                                  .endAngle = from + std::abs(piece.sweep)}});
                }
            } else {
                const Vec2 shift = sign * distance * leftOf((piece.b - piece.a).normalized());
                out.push_back(Entity{.shape = LineEntity{.start = lift(piece.a + shift),
                                                         .end = lift(piece.b + shift)}});
            }
        }
        out.push_back(Entity{.shape = CircleEntity{.center = lift(piece.startPoint()),
                                                   .radius = distance,
                                                   .normal = frame.z}});
        out.push_back(Entity{.shape = CircleEntity{.center = lift(piece.endPoint()),
                                                   .radius = distance,
                                                   .normal = frame.z}});
    }
    return out;
}

// Steps 3 and 4 of design §5.3: `raw` cut where it crosses itself, the
// original or a cutter; the parts nearer the original than `distance` left
// out; the others chained by their ends.
OffsetResult cleaned(const Entity& original, const Entity& raw, const std::vector<Entity>& cutters,
                     double distance, double tol)
{
    const std::unique_ptr<Curve> curve = curveOf(raw);
    const std::unique_ptr<Curve> source = curveOf(original);
    const Interval domain = curve->domain();
    const double period = domain.t1 - domain.t0;
    const bool closed = curve->closed();

    std::vector<double> cuts;
    const auto addOverlaps = [&](const std::vector<CurveOverlap>& overlaps, bool second) {
        for (const CurveOverlap& o : overlaps) {
            cuts.insert(cuts.end(), {o.first.t0, o.first.t1});
            if (second) {
                cuts.insert(cuts.end(), {o.second.t0, o.second.t1});
            }
        }
    };
    const CurveIntersection self = selfIntersections(*curve, tol);
    for (const CurveCrossing& c : self.crossings) {
        cuts.insert(cuts.end(), {c.first, c.second});
    }
    addOverlaps(self.overlaps, true);
    const CurveIntersection across = intersect(*curve, *source, tol);
    for (const CurveCrossing& c : across.crossings) {
        cuts.push_back(c.first);
    }
    addOverlaps(across.overlaps, false);
    for (const Entity& cutter : cutters) {
        // Where the offset runs along a cutter, the ends of that stretch.
        const CurveIntersection x = intersect(*curve, *curveOf(cutter), tol);
        for (const CurveCrossing& c : x.crossings) {
            cuts.push_back(c.first);
        }
        addOverlaps(x.overlaps, false);
    }
    constexpr double kSame = 1e-9;
    std::erase_if(cuts, [&](double t) {
        return !closed && (t <= domain.t0 + kSame || t >= domain.t1 - kSame);
    });
    for (double& t : cuts) {
        if (closed && t >= domain.t1 - kSame) {
            t = domain.t0;
        }
    }
    std::ranges::sort(cuts);
    const auto [first, last] =
        std::ranges::unique(cuts, [](double a, double b) { return b - a <= kSame; });
    cuts.erase(first, last);

    // The parts, from a to b (across the seam when b <= a).
    std::vector<std::pair<double, double>> parts;
    if (closed) {
        for (std::size_t i = 0; i < cuts.size() && cuts.size() > 1; ++i) {
            parts.emplace_back(cuts[i], cuts[(i + 1) % cuts.size()]);
        }
    } else {
        std::vector<double> bounds{domain.t0};
        bounds.insert(bounds.end(), cuts.begin(), cuts.end());
        bounds.push_back(domain.t1);
        for (std::size_t i = 0; i + 1 < bounds.size(); ++i) {
            parts.emplace_back(bounds[i], bounds[i + 1]);
        }
    }
    const bool whole = parts.empty();
    if (whole) {
        parts.emplace_back(domain.t0, domain.t1);
    }
    const auto valid = [&](const std::pair<double, double>& part) {
        const double span =
            part.second > part.first ? part.second - part.first : part.second + period - part.first;
        return std::ranges::all_of(std::array{0.25, 0.5, 0.75}, [&](double f) {
            double t = part.first + f * span;
            if (t > domain.t1) {
                t -= period;
            }
            return closestPoint(*source, curve->point(t), tol).distance >= distance - tol;
        });
    };
    const double near = 10.0 * tol;
    // A part that runs over another one (where the offset doubles back on
    // itself) is the same stretch twice: it is kept once.
    const auto middle = [&](const std::pair<double, double>& part) {
        const double span =
            part.second > part.first ? part.second - part.first : part.second + period - part.first;
        const double t = part.first + span / 2.0;
        return curve->point(t > domain.t1 ? t - period : t);
    };
    std::vector<PolylineEntity> kept;
    std::vector<Vec3> middles;
    for (const auto& part : parts) {
        if (!valid(part)) {
            continue;
        }
        PolylineEntity piece =
            whole ? std::get<PolylineEntity>(raw.shape)
                  : std::get<PolylineEntity>(pieceOf(raw, part.first, part.second));
        const Vec3 mid = middle(part);
        const auto same = [&](std::size_t k) {
            const Vec3& a = kept[k].vertices.front();
            const Vec3& b = kept[k].vertices.back();
            const Vec3& c = piece.vertices.front();
            const Vec3& d = piece.vertices.back();
            const bool ends = ((a - c).norm() <= near && (b - d).norm() <= near) ||
                              ((a - d).norm() <= near && (b - c).norm() <= near);
            return ends && (middles[k] - mid).norm() <= near;
        };
        bool twice = false;
        for (std::size_t k = 0; k < kept.size() && !twice; ++k) {
            twice = same(k);
        }
        if (!twice) {
            kept.push_back(std::move(piece));
            middles.push_back(mid);
        }
    }
    if (kept.empty()) {
        return tl::unexpected(OffsetError::Vanishes);
    }
    if (whole) {
        return std::vector<EntityShape>{tidied(kept.front(), tol)};
    }

    // The spurs: where the parallels past a sharp corner run on beyond
    // where the offset turns, a part ends (or starts) where nothing goes on
    // although another part leaves (or reaches) its other end. Only the ends
    // of an open offset may be left free that way.
    const auto at = [&](const Vec3& a, const Vec3& b) { return (a - b).norm() <= near; };
    const Vec3 rawStart = curve->point(domain.t0);
    const Vec3 rawEnd = curve->point(domain.t1);
    for (bool pruned = true; pruned;) {
        pruned = false;
        for (std::size_t i = 0; i < kept.size() && !pruned; ++i) {
            const Vec3& from = kept[i].vertices.front();
            const Vec3& to = kept[i].vertices.back();
            bool goesOn = !closed && at(to, rawEnd);
            bool comesIn = !closed && at(from, rawStart);
            bool otherOut = false;
            bool otherIn = false;
            for (std::size_t j = 0; j < kept.size(); ++j) {
                if (j == i) {
                    continue;
                }
                goesOn = goesOn || at(kept[j].vertices.front(), to);
                comesIn = comesIn || at(kept[j].vertices.back(), from);
                otherOut = otherOut || at(kept[j].vertices.front(), from);
                otherIn = otherIn || at(kept[j].vertices.back(), to);
            }
            if ((!goesOn && otherOut) || (!comesIn && otherIn)) {
                kept.erase(kept.begin() + static_cast<std::ptrdiff_t>(i));
                pruned = true;
            }
        }
    }

    // Step 4: the chains, the next part in order first.
    std::vector<bool> used(kept.size(), false);
    std::vector<EntityShape> out;
    for (std::size_t i = 0; i < kept.size(); ++i) {
        if (used[i]) {
            continue;
        }
        used[i] = true;
        PolylineEntity chain = kept[i];
        std::size_t tail = i;
        while ((chain.vertices.back() - chain.vertices.front()).norm() > near) {
            std::optional<std::size_t> next;
            for (std::size_t step = 1; step < kept.size() && !next; ++step) {
                const std::size_t j = (tail + step) % kept.size();
                if (!used[j] && (kept[j].vertices.front() - chain.vertices.back()).norm() <= near) {
                    next = j;
                }
            }
            if (!next) {
                break;
            }
            used[*next] = true;
            tail = *next;
            const PolylineEntity& part = kept[*next];
            chain.vertices.insert(chain.vertices.end(), part.vertices.begin() + 1,
                                  part.vertices.end());
            chain.bulges.insert(chain.bulges.end(), part.bulges.begin(), part.bulges.end());
        }
        if (chain.vertices.size() > 2 &&
            (chain.vertices.back() - chain.vertices.front()).norm() <= near) {
            chain.vertices.pop_back();
            chain.closed = true;
        }
        PolylineEntity tidy = tidied(std::move(chain), tol);
        if (tidy.vertices.size() >= 2 && (tidy.vertices.back() - tidy.vertices.front()).norm() +
                                                 (tidy.vertices[1] - tidy.vertices.front()).norm() >
                                             tol) {
            out.emplace_back(std::move(tidy));
        }
    }
    if (out.empty()) {
        return tl::unexpected(OffsetError::Vanishes);
    }
    return out;
}

OffsetResult offsetPolyline(const PolylineEntity& polyline, double distance, const Vec3& side,
                            double tol)
{
    if (polyline.vertices.size() < 2) {
        return tl::unexpected(OffsetError::Vanishes);
    }
    const tl::expected<Vec3, OffsetError> normal = polylinePlane(polyline, side, tol);
    if (!normal) {
        return tl::unexpected(normal.error());
    }
    const PlaneFrame frame = planeFrame(*normal);
    const Vec3 origin = polyline.vertices.front();
    const bool closed = polyline.closed && polyline.vertices.size() >= 3;
    const std::vector<Piece> source = planePieces(polyline, closed, origin, frame, tol);
    if (source.empty()) {
        return tl::unexpected(OffsetError::Vanishes);
    }
    const Vec2 flatSide((side - origin).dot(frame.x), (side - origin).dot(frame.y));
    const int sign = sideOf(source, flatSide, tol);
    if (sign == 0) {
        return tl::unexpected(OffsetError::OnTheCurve);
    }
    std::vector<Piece> raw = rawOffset(source, closed, sign, distance, tol);
    if (raw.empty()) {
        return tl::unexpected(OffsetError::Vanishes);
    }
    const bool rawClosed = closed && raw.size() > 1;
    while (rawClosed && raw.size() < 3) {
        raw = halved(raw);
    }
    const Entity rawEntity{.shape = tidied(toPolyline(raw, rawClosed, origin, frame, tol), tol)};
    if (std::get<PolylineEntity>(rawEntity.shape).vertices.size() < 2) {
        return tl::unexpected(OffsetError::Vanishes);
    }
    return cleaned(Entity{.shape = polyline}, rawEntity,
                   boundary(source, origin, frame, distance, tol), distance, tol);
}

// The approximate offset of an ellipse or a spline (design §5.3): 16
// samples for each quarter of the domain to start, at most 2^14, and the
// spline within half the accuracy of NFR-017-02 (1e-6 of the diagonal).
constexpr std::size_t kFirstSamples = 64;
constexpr std::size_t kMostSamples = std::size_t{1} << 14U;
constexpr double kOffsetAccuracy = 0.5e-6;
// The samples of the curvature in each step between breaks.
constexpr int kCurvatureSamples = 256;

// The unit vector in the plane of `normal` to the left of `tangent`.
Vec3 leftIn(const Vec3& normal, const Vec3& tangent)
{
    return normal.cross(tangent).normalized();
}

// The curvature of `curve` at t, positive when it turns toward the side
// `sign` (+1: left of the tangent about `normal`); 0 where it has no
// tangent.
double curvatureToward(const Curve& curve, const Vec3& normal, int sign, double t)
{
    const CurveDerivatives d = curve.derivatives(t);
    const double speed = d.first.norm();
    if (!(speed > 0.0)) {
        return 0.0;
    }
    return sign * normal.dot(d.first.cross(d.second)) / (speed * speed * speed);
}

// The greatest curvature of `curve` toward `sign`: sampled between its
// breaks, refined by golden section about the greatest sample.
double greatestCurvature(const Curve& curve, const Vec3& normal, int sign)
{
    const std::vector<double> breaks = curve.breaks();
    double best = -std::numeric_limits<double>::infinity();
    for (std::size_t b = 0; b + 1 < breaks.size(); ++b) {
        const double a = breaks[b];
        const double step = (breaks[b + 1] - a) / kCurvatureSamples;
        int at = 0;
        double most = -std::numeric_limits<double>::infinity();
        for (int i = 0; i <= kCurvatureSamples; ++i) {
            const double k = curvatureToward(curve, normal, sign, a + i * step);
            if (k > most) {
                most = k;
                at = i;
            }
        }
        double lo = a + std::max(at - 1, 0) * step;
        double hi = a + std::min(at + 1, kCurvatureSamples) * step;
        const double golden = (std::sqrt(5.0) - 1.0) / 2.0;
        for (int i = 0; i < 60 && hi - lo > 0.0; ++i) {
            const double x1 = hi - golden * (hi - lo);
            const double x2 = lo + golden * (hi - lo);
            if (curvatureToward(curve, normal, sign, x1) >=
                curvatureToward(curve, normal, sign, x2)) {
                hi = x2;
            } else {
                lo = x1;
            }
        }
        best = std::max({best, most, curvatureToward(curve, normal, sign, (lo + hi) / 2.0)});
    }
    return best;
}

// The distance from `s` to the exact parallel of `curve` (at `offset`
// toward `sign`), near the parameter `t` in [a, b]: Newton on the foot of
// `s` on the curve, then the point of the parallel there.
double offParallel(const Curve& curve, const Vec3& normal, int sign, double offset, const Vec3& s,
                   double t, double a, double b)
{
    const Interval domain = curve.domain();
    const double lo = std::max(domain.t0, a - (b - a));
    const double hi = std::min(domain.t1, b + (b - a));
    for (int i = 0; i < 12; ++i) {
        const CurveDerivatives d = curve.derivatives(t);
        const Vec3 r = s - d.point;
        const double f = r.dot(d.first);
        const double slope = r.dot(d.second) - d.first.squaredNorm();
        if (!(std::abs(slope) > 0.0)) {
            break;
        }
        t = std::clamp(t - f / slope, lo, hi);
    }
    const CurveDerivatives d = curve.derivatives(t);
    return (s - d.point - sign * offset * leftIn(normal, d.first)).norm();
}

OffsetResult offsetSmooth(const Entity& entity, const Vec3& normal, double distance,
                          const Vec3& side, double tol)
{
    const std::unique_ptr<Curve> curve = curveOf(entity);
    const Interval domain = curve->domain();
    const bool closed = curve->closed();

    const CurveProjection nearest = closestPoint(*curve, side, tol);
    const Vec3 toSide = side - nearest.point;
    const double across = toSide.dot(leftIn(normal, curve->derivatives(nearest.t).first));
    if (!(std::abs(across) > tol)) {
        return tl::unexpected(OffsetError::OnTheCurve);
    }
    const int sign = across > 0.0 ? 1 : -1;
    // The parallel crosses itself where the distance reaches the radius of
    // curvature on its side.
    if (distance * greatestCurvature(*curve, normal, sign) >= 1.0) {
        return tl::unexpected(OffsetError::Vanishes);
    }

    const auto parallel = [&](double t) {
        const CurveDerivatives d = curve->derivatives(t);
        return Vec3(d.point + sign * distance * leftIn(normal, d.first));
    };
    const PlaneFrame frame = planeFrame(normal);
    const Vec3 origin = curve->point(domain.t0);
    const auto flat = [&](const Vec3& p) {
        return Vec3((p - origin).dot(frame.x), (p - origin).dot(frame.y), 0.0);
    };
    const auto lifted = [&](const Vec3& p) {
        return Vec3(origin + p.x() * frame.x + p.y() * frame.y);
    };

    std::vector<double> ts;
    const std::size_t first = closed ? kFirstSamples : kFirstSamples + 1;
    ts.reserve(first);
    for (std::size_t i = 0; i < first; ++i) {
        ts.push_back(domain.t0 + (domain.t1 - domain.t0) * static_cast<double>(i) /
                                     static_cast<double>(kFirstSamples));
    }
    Eigen::AlignedBox3d box;
    for (const double t : ts) {
        box.extend(parallel(t));
    }
    const double limit = kOffsetAccuracy * box.diagonal().norm();
    const double shortest = (domain.t1 - domain.t0) / static_cast<double>(kMostSamples);

    while (true) {
        std::vector<Vec3> fit;
        fit.reserve(ts.size());
        for (const double t : ts) {
            fit.push_back(flat(parallel(t)));
        }
        const Constructed<SplineEntity> spline = splineThroughPoints(fit, closed, tol);
        if (!spline) {
            return tl::unexpected(OffsetError::Vanishes);
        }
        const std::unique_ptr<Curve> approx = curveOf(Entity{.shape = *spline});
        // The parameters of the fit points on the spline: by chord length,
        // as splineThroughPoints sets them.
        const std::size_t n = fit.size();
        const std::size_t steps = closed ? n : n - 1;
        std::vector<double> u(steps + 1, 0.0);
        for (std::size_t k = 0; k < steps; ++k) {
            u[k + 1] = u[k] + (fit[(k + 1) % n] - fit[k]).norm();
        }
        const Interval span = approx->domain();
        for (double& x : u) {
            x = span.t0 + (span.t1 - span.t0) * x / u.back();
        }
        std::vector<bool> refine(steps, false);
        std::size_t added = 0;
        for (std::size_t k = 0; k < steps; ++k) {
            const double a = ts[k];
            const double b = k + 1 < n ? ts[k + 1] : domain.t1;
            for (const double f : {0.25, 0.5, 0.75}) {
                const Vec3 s = lifted(approx->point(u[k] + f * (u[k + 1] - u[k])));
                if (offParallel(*curve, normal, sign, distance, s, a + f * (b - a), a, b) > limit) {
                    refine[k] = true;
                }
            }
            if (refine[k]) {
                if (b - a < 2.0 * shortest) {
                    return tl::unexpected(OffsetError::Vanishes);
                }
                ++added;
            }
        }
        if (added == 0) {
            SplineEntity out = *spline;
            for (Vec3& p : out.controlPoints) {
                p = lifted(p);
            }
            for (Vec3& p : out.fitPoints) {
                p = lifted(p);
            }
            return std::vector<EntityShape>{std::move(out)};
        }
        if (n + added > kMostSamples) {
            return tl::unexpected(OffsetError::Vanishes);
        }
        std::vector<double> finer;
        finer.reserve(n + added);
        for (std::size_t k = 0; k < n; ++k) {
            finer.push_back(ts[k]);
            if (k < steps && refine[k]) {
                const double b = k + 1 < n ? ts[k + 1] : domain.t1;
                finer.push_back((ts[k] + b) / 2.0);
            }
        }
        ts = std::move(finer);
    }
}

// The plane of a spline: the best plane of its control points.
tl::expected<Vec3, OffsetError> splinePlane(const SplineEntity& spline, const Vec3& side,
                                            double tol)
{
    const std::vector<Vec3>& v = spline.controlPoints;
    return bestPlane(v, Vec3::UnitZ(), side, tol).and_then([&](const Vec3& normal) {
        return planarIn(v, normal, tol);
    });
}

} // namespace

tl::expected<std::vector<EntityShape>, OffsetError> offsetOf(const Entity& entity, double distance,
                                                             const Vec3& side, double tol)
{
    if (!std::isfinite(distance) || distance <= tol) {
        return tl::unexpected(OffsetError::ZeroDistance);
    }
    return std::visit(
        [&](const auto& shape) -> OffsetResult {
            using Shape = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<Shape, LineEntity>) {
                return offsetLine(shape, distance, side, tol);
            } else if constexpr (std::is_same_v<Shape, CircleEntity> ||
                                 std::is_same_v<Shape, ArcEntity>) {
                return offsetRadius(shape.center, shape.radius, shape.normal, distance, side, tol)
                    .map([&](double radius) {
                        Shape out = shape;
                        out.radius = radius;
                        return std::vector<EntityShape>{out};
                    });
            } else if constexpr (std::is_same_v<Shape, PolylineEntity>) {
                return offsetPolyline(shape, distance, side, tol);
            } else if constexpr (std::is_same_v<Shape, EllipseEntity>) {
                return offsetSmooth(entity, shape.normal.normalized(), distance, side, tol);
            } else if constexpr (std::is_same_v<Shape, SplineEntity>) {
                return splinePlane(shape, side, tol).and_then([&](const Vec3& normal) {
                    return offsetSmooth(entity, normal, distance, side, tol);
                });
            } else {
                return tl::unexpected(OffsetError::Vanishes);
            }
        },
        entity.shape);
}

tl::expected<std::vector<EntityShape>, OffsetError> offsetThrough(const Entity& entity,
                                                                  const Vec3& through, double tol)
{
    const auto offsetBy = [&](double distance) -> OffsetResult {
        if (!(distance > tol)) {
            return tl::unexpected(OffsetError::OnTheCurve);
        }
        return offsetOf(entity, distance, through, tol);
    };
    return std::visit(
        [&](const auto& shape) -> OffsetResult {
            using Shape = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<Shape, LineEntity>) {
                const std::optional<Vec3> across = acrossLine(shape, through, tol);
                if (!across) {
                    return tl::unexpected(OffsetError::Vanishes);
                }
                return offsetBy(across->norm());
            } else if constexpr (std::is_same_v<Shape, CircleEntity> ||
                                 std::is_same_v<Shape, ArcEntity>) {
                return offsetBy(
                    std::abs(radialDistance(shape.center, shape.normal, through) - shape.radius));
            } else if constexpr (std::is_same_v<Shape, PointEntity> ||
                                 std::is_same_v<Shape, DimensionEntity> ||
                                 std::is_same_v<Shape, RegionEntity> ||
                                 std::is_same_v<Shape, SolidEntity> ||
                                 std::is_same_v<Shape, SurfaceEntity>) {
                return tl::unexpected(OffsetError::Vanishes);
            } else {
                const std::unique_ptr<Curve> curve = curveOf(entity);
                return offsetBy(closestPoint(*curve, through, tol).distance);
            }
        },
        entity.shape);
}

} // namespace fem::geom
