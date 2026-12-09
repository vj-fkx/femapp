#include <fem/geom/curve.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/plane_frame.hpp>

#include <tl/expected.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

// Feature 017 (design §5.5): the fillet and the chamfer between two
// entities.

namespace fem::geom {

namespace {

using Vec2 = Eigen::Vector2d;
using CornerResult = tl::expected<Corner, CornerError>;

constexpr double kTwoPi = 2.0 * std::numbers::pi;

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

double angleOf(const Vec2& v)
{
    return std::atan2(v.y(), v.x());
}

// The angle in [0, 2 pi).
double wrapped(double angle)
{
    const double out = std::fmod(angle, kTwoPi);
    return out < 0.0 ? out + kTwoPi : out;
}

// One piece of an entity in 3D, in its own direction: a straight one from
// `from` to `to`, or an arc about `center` from `from` by `sweep` (signed,
// counterclockwise about `normal`). `startFree` and `endFree` say which of
// its ends may move.
struct Piece3
{
    bool straight = true;
    Vec3 from = Vec3::Zero();
    Vec3 to = Vec3::Zero();
    Vec3 center = Vec3::Zero();
    Vec3 normal = Vec3::UnitZ();
    double radius = 0.0;
    double sweep = 0.0;
    bool startFree = true;
    bool endFree = true;
};

// The same piece in the 2D axes of the plane: a line from `a` to `b`, or
// the arc about `c` of radius `r` from the angle `start` by `sweep`
// (signed). s = 0 at its start and 1 at its end.
struct Carrier
{
    bool straight = true;
    Vec2 a = Vec2::Zero();
    Vec2 b = Vec2::Zero();
    Vec2 c = Vec2::Zero();
    double r = 0.0;
    double start = 0.0;
    double sweep = 0.0;

    [[nodiscard]] Vec2 at(double s) const
    {
        return straight ? Vec2(a + s * (b - a)) : Vec2(c + r * unitAt(start + s * sweep));
    }
    // The direction in which s grows.
    [[nodiscard]] Vec2 tangent(double s) const
    {
        if (straight) {
            return b - a;
        }
        return (sweep > 0.0 ? 1.0 : -1.0) * leftOf(unitAt(start + s * sweep));
    }
    [[nodiscard]] double length() const { return straight ? (b - a).norm() : r * std::abs(sweep); }
    // The parameter of a point on the carrier; on an arc, past whichever
    // end is nearer.
    [[nodiscard]] double paramOf(const Vec2& p) const
    {
        if (straight) {
            return (p - a).dot(b - a) / (b - a).squaredNorm();
        }
        const double turn = std::abs(sweep);
        const double along = wrapped((sweep > 0.0 ? 1.0 : -1.0) * (angleOf(p - c) - start));
        const double forward = along / turn;
        if (forward <= 1.0) {
            return forward;
        }
        const double backward = (along - kTwoPi) / turn;
        return forward - 1.0 <= -backward ? forward : backward;
    }
};

// The piece k of a polyline (both ends free).
Piece3 polylinePiece(const PolylineEntity& shape, std::size_t k)
{
    const std::vector<Vec3>& v = shape.vertices;
    const std::size_t next = (k + 1) % v.size();
    Piece3 out{.from = v[k], .to = v[next]};
    const double bulge = k < shape.bulges.size() ? shape.bulges[k] : 0.0;
    if (bulge != 0.0) {
        const Vec3 normal = shape.normal.normalized();
        const Vec3 chord = v[next] - v[k];
        const double length = chord.norm();
        const double sweep = 4.0 * std::atan(bulge);
        out.straight = false;
        out.normal = normal;
        out.sweep = sweep;
        out.radius = length / (2.0 * std::abs(std::sin(sweep / 2.0)));
        out.center = (v[k] + v[next]) / 2.0 +
                     normal.cross(chord / length) * (length / 2.0) / std::tan(sweep / 2.0);
    }
    return out;
}

// The picked piece of an entity, or why it cannot take part.
tl::expected<Piece3, CornerError> pieceOf(const Entity& entity, double pick)
{
    return std::visit(
        [&](const auto& shape) -> tl::expected<Piece3, CornerError> {
            using Shape = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<Shape, LineEntity>) {
                return Piece3{.from = shape.start, .to = shape.end};
            } else if constexpr (std::is_same_v<Shape, ArcEntity>) {
                const Vec3 normal = shape.normal.normalized();
                const PlaneFrame frame = planeFrame(normal);
                const auto pointAt = [&](double angle) {
                    return Vec3(shape.center + shape.radius * (std::cos(angle) * frame.x +
                                                               std::sin(angle) * frame.y));
                };
                double sweep = wrapped(shape.endAngle - shape.startAngle);
                if (sweep == 0.0) {
                    sweep = kTwoPi;
                }
                return Piece3{.straight = false,
                              .from = pointAt(shape.startAngle),
                              .to = pointAt(shape.endAngle),
                              .center = shape.center,
                              .normal = normal,
                              .radius = shape.radius,
                              .sweep = sweep};
            } else if constexpr (std::is_same_v<Shape, PolylineEntity>) {
                const std::vector<Vec3>& v = shape.vertices;
                if ((shape.closed && v.size() >= 3) || v.size() < 2) {
                    return tl::unexpected(CornerError::NotAdjacent);
                }
                const std::size_t pieces = v.size() - 1;
                const auto k = static_cast<std::size_t>(
                    std::clamp(std::floor(pick), 0.0, static_cast<double>(pieces - 1)));
                if (k != 0 && k + 1 != pieces) {
                    return tl::unexpected(CornerError::NotAdjacent);
                }
                Piece3 out = polylinePiece(shape, k);
                out.startFree = k == 0;
                out.endFree = k + 1 == pieces;
                return out;
            } else {
                return tl::unexpected(CornerError::NotSupported);
            }
        },
        entity.shape);
}

// The plane of the two pieces: its normal and a point of it.
struct Plane
{
    Vec3 normal = Vec3::UnitZ();
    Vec3 origin = Vec3::Zero();
};

// Whether a piece lies in the plane, within tol.
bool inPlane(const Plane& plane, const Piece3& x, double tol)
{
    const auto off = [&](const Vec3& y) { return std::abs((y - plane.origin).dot(plane.normal)); };
    if (x.straight) {
        return off(x.from) <= tol && off(x.to) <= tol;
    }
    return off(x.center) <= tol && x.normal.cross(plane.normal).norm() * x.radius <= tol;
}

tl::expected<Plane, CornerError> planeOf(const Piece3& p, const Piece3& q, double tol)
{
    if (!p.straight || !q.straight) {
        const Piece3& arc = p.straight ? q : p;
        const Plane plane{.normal = arc.normal, .origin = arc.center};
        if (!inPlane(plane, p, tol) || !inPlane(plane, q, tol)) {
            return tl::unexpected(CornerError::NotCoplanar);
        }
        return plane;
    }
    const Vec3 u = p.to - p.from;
    const Vec3 w = q.to - q.from;
    if (!(u.norm() > tol) || !(w.norm() > tol)) {
        return tl::unexpected(CornerError::TooLarge);
    }
    const Vec3 across = u.cross(w);
    if (across.norm() <= tol / std::max(u.norm(), w.norm()) * u.norm() * w.norm()) {
        return tl::unexpected(CornerError::Parallel);
    }
    Vec3 normal = across.normalized();
    if (normal.dot(Vec3::UnitZ()) < 0.0) {
        normal = -normal;
    }
    const Plane plane{.normal = normal, .origin = p.from};
    if (!inPlane(plane, q, tol)) {
        return tl::unexpected(CornerError::NotCoplanar);
    }
    return plane;
}

// The axes of the plane, and the way between them and 3D.
struct Flat
{
    Plane plane;
    PlaneFrame frame;

    [[nodiscard]] Vec2 in(const Vec3& p) const
    {
        const Vec3 r = p - plane.origin;
        return {r.dot(frame.x), r.dot(frame.y)};
    }
    [[nodiscard]] Vec3 out(const Vec2& p) const
    {
        return plane.origin + p.x() * frame.x + p.y() * frame.y;
    }
    [[nodiscard]] Carrier carrier(const Piece3& x) const
    {
        if (x.straight) {
            return Carrier{.a = in(x.from), .b = in(x.to)};
        }
        const Vec2 c = in(x.center);
        const double turn = x.normal.dot(plane.normal) > 0.0 ? 1.0 : -1.0;
        return Carrier{.straight = false,
                       .c = c,
                       .r = x.radius,
                       .start = angleOf(in(x.from) - c),
                       .sweep = turn * x.sweep};
    }
};

// The points where the circle (c, r) meets the line through a and b.
std::vector<Vec2> lineCircle(const Vec2& a, const Vec2& b, const Vec2& c, double r)
{
    const Vec2 u = (b - a).normalized();
    const Vec2 foot = a + (c - a).dot(u) * u;
    const double h2 = r * r - (c - foot).squaredNorm();
    if (h2 < 0.0) {
        return {};
    }
    const double h = std::sqrt(h2);
    if (h == 0.0) {
        return {foot};
    }
    return {foot - h * u, foot + h * u};
}

std::vector<Vec2> circleCircle(const Vec2& c1, double r1, const Vec2& c2, double r2)
{
    const Vec2 d = c2 - c1;
    const double dist = d.norm();
    if (!(dist > 0.0) || dist > r1 + r2 || dist < std::abs(r1 - r2)) {
        return {};
    }
    const double along = (dist * dist + r1 * r1 - r2 * r2) / (2.0 * dist);
    const double h = std::sqrt(std::max(0.0, r1 * r1 - along * along));
    const Vec2 u = d / dist;
    const Vec2 m = c1 + along * u;
    if (h == 0.0) {
        return {m};
    }
    return {m - h * leftOf(u), m + h * leftOf(u)};
}

std::vector<Vec2> lineLine(const Vec2& a1, const Vec2& b1, const Vec2& a2, const Vec2& b2)
{
    const Vec2 u = b1 - a1;
    const Vec2 w = b2 - a2;
    const double den = cross2(u, w);
    if (den == 0.0) {
        return {};
    }
    return {a1 + cross2(a2 - a1, w) / den * u};
}

// Where two carriers (taken whole: lines and circles) meet.
std::vector<Vec2> crossings(const Carrier& p, const Carrier& q)
{
    if (p.straight && q.straight) {
        return lineLine(p.a, p.b, q.a, q.b);
    }
    if (p.straight) {
        return lineCircle(p.a, p.b, q.c, q.r);
    }
    if (q.straight) {
        return lineCircle(q.a, q.b, p.c, p.r);
    }
    return circleCircle(p.c, p.r, q.c, q.r);
}

// The parallels of a carrier at `offset` (lines shifted either way,
// circles R + offset and R - offset when that is more than tol).
std::vector<Carrier> parallels(const Carrier& x, double offset, double tol)
{
    std::vector<Carrier> out;
    if (x.straight) {
        const Vec2 shift = offset * leftOf((x.b - x.a).normalized());
        for (const double sign : {1.0, -1.0}) {
            out.push_back(Carrier{.a = x.a + sign * shift, .b = x.b + sign * shift});
        }
        return out;
    }
    for (const double radius : {x.r + offset, x.r - offset}) {
        if (radius > tol) {
            Carrier circle = x;
            circle.r = radius;
            out.push_back(circle);
        }
    }
    return out;
}

// The point of a carrier (taken whole) nearest to p.
std::optional<Vec2> footOn(const Carrier& x, const Vec2& p)
{
    if (x.straight) {
        const Vec2 u = (x.b - x.a).normalized();
        return Vec2(x.a + (p - x.a).dot(u) * u);
    }
    const Vec2 r = p - x.c;
    if (!(r.norm() > 0.0)) {
        return std::nullopt;
    }
    return Vec2(x.c + x.r * r.normalized());
}

// The piece cut or extended to the parameter s, keeping the side toward
// which `keep` points (along s): the new end, or why it cannot be.
struct Cut
{
    bool movesStart = true;
    double s = 0.0;
};
tl::expected<Cut, CornerError> cutAt(const Piece3& piece, const Carrier& x, double s, double keep,
                                     double tol)
{
    if (keep == 0.0) {
        return tl::unexpected(CornerError::TooLarge);
    }
    const bool movesStart = keep > 0.0;
    if (movesStart ? !piece.startFree : !piece.endFree) {
        return tl::unexpected(CornerError::NotAdjacent);
    }
    const double left = movesStart ? 1.0 - s : s;
    if (!(left * x.length() > tol)) {
        return tl::unexpected(CornerError::TooLarge);
    }
    if (!x.straight && left * std::abs(x.sweep) >= kTwoPi) {
        return tl::unexpected(CornerError::TooLarge);
    }
    return Cut{.movesStart = movesStart, .s = s};
}

// The angle of p about `center` in the axes of planeFrame(normal).
double angleAbout(const Vec3& center, const Vec3& normal, const Vec3& p)
{
    const PlaneFrame frame = planeFrame(normal);
    const Vec3 r = p - center;
    return std::atan2(r.dot(frame.y), r.dot(frame.x));
}

// The entity with its picked piece cut at `cut`.
EntityShape applied(const Entity& entity, const Piece3& piece, const Carrier& x, const Cut& cut,
                    const Flat& flat)
{
    const Vec3 end = flat.out(x.at(cut.s));
    return std::visit(
        [&](const auto& shape) -> EntityShape {
            using Shape = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<Shape, LineEntity>) {
                LineEntity out = shape;
                (cut.movesStart ? out.start : out.end) = end;
                return out;
            } else if constexpr (std::is_same_v<Shape, ArcEntity>) {
                ArcEntity out = shape;
                const double angle = angleAbout(shape.center, piece.normal, end);
                (cut.movesStart ? out.startAngle : out.endAngle) = angle;
                return out;
            } else if constexpr (std::is_same_v<Shape, PolylineEntity>) {
                PolylineEntity out = shape;
                const std::size_t k = cut.movesStart ? 0 : out.vertices.size() - 2;
                out.vertices[cut.movesStart ? 0 : out.vertices.size() - 1] = end;
                if (!piece.straight) {
                    const double kept = cut.movesStart ? 1.0 - cut.s : cut.s;
                    out.bulges[k] = std::tan(kept * piece.sweep / 4.0);
                }
                return out;
            } else {
                throw std::logic_error("fillet: a piece of an entity that has none");
            }
        },
        entity.shape);
}

// The parameter of the click on its carrier.
double clickOn(const Entity& entity, double pick, const Carrier& x, const Flat& flat)
{
    return x.paramOf(flat.in(curveOf(entity)->point(pick)));
}

// The two pieces in their plane.
struct Setting
{
    Piece3 p;
    Piece3 q;
    Flat flat;
    // NOLINTBEGIN(readability-redundant-member-init): see PolylineEntity::bulges.
    Carrier cp{};
    Carrier cq{};
    // NOLINTEND(readability-redundant-member-init)
    double sp = 0.0; // the clicks
    double sq = 0.0;
};

tl::expected<Setting, CornerError> settingOf(const Entity& a, double pickA, const Entity& b,
                                             double pickB, double tol)
{
    const tl::expected<Piece3, CornerError> p = pieceOf(a, pickA);
    if (!p) {
        return tl::unexpected(p.error());
    }
    const tl::expected<Piece3, CornerError> q = pieceOf(b, pickB);
    if (!q) {
        return tl::unexpected(q.error());
    }
    const tl::expected<Plane, CornerError> plane = planeOf(*p, *q, tol);
    if (!plane) {
        return tl::unexpected(plane.error());
    }
    Setting out{
        .p = *p, .q = *q, .flat = Flat{.plane = *plane, .frame = planeFrame(plane->normal)}};
    out.cp = out.flat.carrier(out.p);
    out.cq = out.flat.carrier(out.q);
    out.sp = clickOn(a, pickA, out.cp, out.flat);
    out.sq = clickOn(b, pickB, out.cq, out.flat);
    return out;
}

// The side of the click from the parameter s: +1 when it is past s.
double clickSide(double click, double s)
{
    if (click != s) {
        return click > s ? 1.0 : -1.0;
    }
    return s < 0.5 ? 1.0 : -1.0;
}

// Both entities cut at the corner (their meeting nearest the clicks),
// each keeping the side of its click.
struct AtCorner
{
    Vec2 corner;
    double sp = 0.0;
    double sq = 0.0;
};
tl::expected<AtCorner, CornerError> cornerOf(const Setting& set)
{
    const std::vector<Vec2> meets = crossings(set.cp, set.cq);
    if (meets.empty()) {
        return tl::unexpected(set.p.straight && set.q.straight ? CornerError::Parallel
                                                               : CornerError::TooLarge);
    }
    const Vec2 clickP = set.cp.at(set.sp);
    const Vec2 clickQ = set.cq.at(set.sq);
    const Vec2 corner = *std::ranges::min_element(
        meets, {}, [&](const Vec2& m) { return (m - clickP).norm() + (m - clickQ).norm(); });
    return AtCorner{.corner = corner, .sp = set.cp.paramOf(corner), .sq = set.cq.paramOf(corner)};
}

CornerResult finished(const Entity& a, const Entity& b, const Setting& set, double sp, double keepP,
                      double sq, double keepQ, std::optional<EntityShape> bridge, double tol)
{
    const tl::expected<Cut, CornerError> cp = cutAt(set.p, set.cp, sp, keepP, tol);
    if (!cp) {
        return tl::unexpected(cp.error());
    }
    const tl::expected<Cut, CornerError> cq = cutAt(set.q, set.cq, sq, keepQ, tol);
    if (!cq) {
        return tl::unexpected(cq.error());
    }
    return Corner{.a = applied(a, set.p, set.cp, *cp, set.flat),
                  .b = applied(b, set.q, set.cq, *cq, set.flat),
                  .bridge = std::move(bridge)};
}

CornerResult sharpCorner(const Entity& a, const Entity& b, const Setting& set, double tol)
{
    const tl::expected<AtCorner, CornerError> at = cornerOf(set);
    if (!at) {
        return tl::unexpected(at.error());
    }
    return finished(a, b, set, at->sp, clickSide(set.sp, at->sp), at->sq, clickSide(set.sq, at->sq),
                    std::nullopt, tol);
}

// A fillet circle of the given radius tangent to both carriers: its
// center and its points of contact.
struct Tangent
{
    Vec2 center;
    Vec2 tp;
    Vec2 tq;
};
std::vector<Tangent> filletCircles(const Carrier& cp, const Carrier& cq, double radius, double tol)
{
    std::vector<Tangent> out;
    for (const Carrier& op : parallels(cp, radius, tol)) {
        for (const Carrier& oq : parallels(cq, radius, tol)) {
            for (const Vec2& center : crossings(op, oq)) {
                const std::optional<Vec2> tp = footOn(cp, center);
                const std::optional<Vec2> tq = footOn(cq, center);
                if (tp && tq) {
                    out.push_back(Tangent{.center = center, .tp = *tp, .tq = *tq});
                }
            }
        }
    }
    return out;
}

// The short arc of a fillet circle between its points of contact: its
// turn (+1 counterclockwise from tp to tq) and the way along each carrier
// in which it goes on from the arc (> 0: the way s grows).
struct ShortArc
{
    double rot = 1.0;
    double sweep = 0.0; // its size, in (0, pi]
    double sp = 0.0;    // the parameters of the points of contact
    double sq = 0.0;
    double keepP = 0.0;
    double keepQ = 0.0;
};
ShortArc shortArc(const Tangent& t, const Carrier& cp, const Carrier& cq)
{
    const Vec2 up = (t.tp - t.center).normalized();
    const Vec2 uq = (t.tq - t.center).normalized();
    const double turn = wrapped(angleOf(uq) - angleOf(up));
    ShortArc out;
    out.rot = turn <= std::numbers::pi ? 1.0 : -1.0;
    out.sweep = out.rot > 0.0 ? turn : kTwoPi - turn;
    out.sp = cp.paramOf(t.tp);
    out.sq = cq.paramOf(t.tq);
    out.keepP = (-out.rot * leftOf(up)).dot(cp.tangent(out.sp));
    out.keepQ = (out.rot * leftOf(uq)).dot(cq.tangent(out.sq));
    return out;
}

void requireSize(double value, const char* what)
{
    if (!std::isfinite(value) || value < 0.0) {
        throw std::invalid_argument(what);
    }
}

// The two pieces of a polyline that meet at a vertex: `before` ends there
// and `after` starts there; `firstBefore` when the first one chosen is
// `before`.
struct Meeting
{
    std::size_t before = 0;
    std::size_t after = 0;
    std::size_t vertex = 0;
    bool firstBefore = true;
};

bool isClosed(const PolylineEntity& p)
{
    return p.closed && p.vertices.size() >= 3;
}

std::size_t pieceCount(const PolylineEntity& p)
{
    return isClosed(p) ? p.vertices.size() : p.vertices.size() - 1;
}

tl::expected<Meeting, CornerError> meetingOf(const PolylineEntity& p, std::size_t a, std::size_t b)
{
    if (p.vertices.size() < 2) {
        return tl::unexpected(CornerError::NotAdjacent);
    }
    const std::size_t pieces = pieceCount(p);
    if (a >= pieces || b >= pieces || a == b) {
        return tl::unexpected(CornerError::NotAdjacent);
    }
    const std::size_t last = pieces - 1;
    if (a + 1 == b || (isClosed(p) && a == last && b == 0)) {
        return Meeting{.before = a, .after = b, .vertex = b, .firstBefore = true};
    }
    if (b + 1 == a || (isClosed(p) && b == last && a == 0)) {
        return Meeting{.before = b, .after = a, .vertex = a, .firstBefore = false};
    }
    return tl::unexpected(CornerError::NotAdjacent);
}

// The bulges of a polyline, one for each piece.
std::vector<double> allBulges(const PolylineEntity& p)
{
    std::vector<double> out = p.bulges;
    out.resize(pieceCount(p), 0.0);
    return out;
}

// The polyline without its pieces of no length (within tol), and without
// bulges when all of them are zero.
PolylineEntity withoutEmpty(PolylineEntity p, double tol)
{
    std::vector<double> bulges = allBulges(p);
    std::size_t k = 0;
    while (p.vertices.size() > 2 && k < bulges.size()) {
        const std::size_t next = (k + 1) % p.vertices.size();
        if ((p.vertices[next] - p.vertices[k]).norm() <= tol) {
            // The piece before now ends at the next vertex, in the same place.
            p.vertices.erase(p.vertices.begin() + static_cast<std::ptrdiff_t>(k));
            bulges.erase(bulges.begin() + static_cast<std::ptrdiff_t>(k));
        } else {
            ++k;
        }
    }
    p.bulges = std::ranges::all_of(bulges, [](double b) { return b == 0.0; })
                   ? std::vector<double>{}
                   : bulges;
    return p;
}

// The polyline with the vertex of `m` replaced by `a` (on the piece
// before, whose bulge becomes `before`), then `b` (on the piece after,
// `after`), and the piece from a to b of bulge `bridge`.
PolylineEntity withCorner(const PolylineEntity& p, const Meeting& m, const Vec3& a, const Vec3& b,
                          double before, double bridge, double after, double tol)
{
    PolylineEntity out = p;
    std::vector<double> bulges = allBulges(p);
    bulges[m.before] = before;
    bulges[m.after] = after;
    if (m.vertex == 0) {
        // The corner of a closed polyline at its first vertex.
        out.vertices.front() = b;
        out.vertices.push_back(a);
        bulges.push_back(bridge);
    } else {
        out.vertices[m.vertex] = a;
        out.vertices.insert(out.vertices.begin() + static_cast<std::ptrdiff_t>(m.vertex) + 1, b);
        bulges.insert(bulges.begin() + static_cast<std::ptrdiff_t>(m.vertex), bridge);
    }
    out.bulges = std::move(bulges);
    return withoutEmpty(std::move(out), tol);
}

// A straight corner of a polyline at its vertex k: the unit directions
// from the vertex to its neighbours, the lengths of the two pieces and
// the angle between them; std::nullopt when a piece is an arc, has no
// length, or leaves the plane of the normal (more than tol), or the
// pieces are in line.
struct StraightCorner
{
    Vec3 vertex = Vec3::Zero();
    Vec3 back = Vec3::Zero();
    Vec3 ahead = Vec3::Zero();
    double backLength = 0.0;
    double aheadLength = 0.0;
    double theta = 0.0;
    double turn = 1.0; // +1 when it turns counterclockwise about the normal
};
std::optional<StraightCorner> straightCorner(const PolylineEntity& p, std::size_t k,
                                             const std::vector<double>& bulges, double tol)
{
    const std::size_t n = p.vertices.size();
    const std::size_t prev = (k + n - 1) % n;
    const std::size_t next = (k + 1) % n;
    if (bulges[prev] != 0.0 || bulges[k] != 0.0) {
        return std::nullopt;
    }
    const Vec3 normal = p.normal.normalized();
    const Vec3& v = p.vertices[k];
    const Vec3 back = p.vertices[prev] - v;
    const Vec3 ahead = p.vertices[next] - v;
    StraightCorner out{.vertex = v, .backLength = back.norm(), .aheadLength = ahead.norm()};
    if (!(out.backLength > tol) || !(out.aheadLength > tol) || std::abs(back.dot(normal)) > tol ||
        std::abs(ahead.dot(normal)) > tol) {
        return std::nullopt;
    }
    out.back = back / out.backLength;
    out.ahead = ahead / out.aheadLength;
    const double sine = out.back.cross(out.ahead).norm();
    if (sine * std::min(out.backLength, out.aheadLength) <= tol && out.back.dot(out.ahead) < 0.0) {
        return std::nullopt;
    }
    out.theta = std::acos(std::clamp(out.back.dot(out.ahead), -1.0, 1.0));
    out.turn = (-back).cross(ahead).dot(normal) >= 0.0 ? 1.0 : -1.0;
    return out;
}

// The second distance of a chamfer (from the corner along the second
// side) at a corner of angle theta. By an angle alpha at the first point:
// in the triangle corner, A, B, |corner B| = first sin(alpha) /
// sin(theta + alpha); std::nullopt when they make no triangle.
std::optional<double> secondSide(const ChamferSize& size, double theta)
{
    if (!size.angle) {
        return size.second.value_or(size.first);
    }
    const double alpha = *size.angle;
    if (!(alpha > 0.0) || !(theta + alpha < std::numbers::pi)) {
        return std::nullopt;
    }
    return size.first * std::sin(alpha) / std::sin(theta + alpha);
}

void requireChamfer(const ChamferSize& size)
{
    requireSize(size.first, "chamfer: the distances must be finite and not negative");
    if (size.second) {
        requireSize(*size.second, "chamfer: the distances must be finite and not negative");
    }
    if (size.angle) {
        requireSize(*size.angle, "chamfer: the angle must be finite and not negative");
    }
}

// The corners of a polyline done by the trims along the piece before and
// after each corner (`trims` gives them, infinite for a corner that cannot
// be done at all); two corners whose trims overlap on a piece are both too
// short. The corners that straightCorner leaves out stay as they are.
template <typename Trims, typename Bridge>
CornersDone everyCorner(const PolylineEntity& p, double tol, Trims trims, Bridge bridge)
{
    CornersDone out{.polyline = p};
    if (p.vertices.size() < 3) {
        return out;
    }
    const std::size_t n = p.vertices.size();
    const bool closed = isClosed(p);
    const std::vector<double> bulges = allBulges(p);
    struct Plan
    {
        bool trimmed = false; // a straight corner with trims
        bool fits = false;
        StraightCorner corner;
        double back = 0.0;
        double ahead = 0.0;
    };
    std::vector<Plan> plans(n);
    for (std::size_t k = closed ? 0 : 1; k < (closed ? n : n - 1); ++k) {
        const std::optional<StraightCorner> corner = straightCorner(p, k, bulges, tol);
        if (!corner) {
            continue;
        }
        const auto [back, ahead] = trims(*corner);
        plans[k] = Plan{
            .trimmed = back > tol || ahead > tol, .corner = *corner, .back = back, .ahead = ahead};
    }
    for (std::size_t k = 0; k < n; ++k) {
        Plan& plan = plans[k];
        if (!plan.trimmed) {
            continue;
        }
        const Plan& prev = plans[(k + n - 1) % n];
        const Plan& next = plans[(k + 1) % n];
        const double backUsed = plan.back + (prev.trimmed ? prev.ahead : 0.0);
        const double aheadUsed = plan.ahead + (next.trimmed ? next.back : 0.0);
        plan.fits =
            backUsed <= plan.corner.backLength + tol && aheadUsed <= plan.corner.aheadLength + tol;
        ++(plan.fits ? out.done : out.tooShort);
    }
    if (out.done == 0) {
        return out;
    }
    PolylineEntity made = p;
    made.vertices.clear();
    std::vector<double> madeBulges;
    for (std::size_t k = 0; k < n; ++k) {
        const double own = k < bulges.size() ? bulges[k] : 0.0;
        const Plan& plan = plans[k];
        if (plan.fits) {
            const StraightCorner& c = plan.corner;
            made.vertices.emplace_back(c.vertex + plan.back * c.back);
            madeBulges.push_back(bridge(c));
            made.vertices.emplace_back(c.vertex + plan.ahead * c.ahead);
        } else {
            made.vertices.push_back(p.vertices[k]);
        }
        madeBulges.push_back(own);
    }
    if (!closed) {
        madeBulges.pop_back();
    }
    made.bulges = std::move(madeBulges);
    out.polyline = withoutEmpty(std::move(made), tol);
    return out;
}

} // namespace

tl::expected<Corner, CornerError> fillet(const Entity& a, double pickA, const Entity& b,
                                         double pickB, double radius, double tol)
{
    requireSize(radius, "fillet: the radius must be finite and not negative");
    const tl::expected<Setting, CornerError> set = settingOf(a, pickA, b, pickB, tol);
    if (!set) {
        return tl::unexpected(set.error());
    }
    if (radius <= tol) {
        return sharpCorner(a, b, *set, tol);
    }
    // The centers: where the parallels at the radius meet; the one with
    // the points of contact nearest the clicks.
    const Vec2 clickP = set->cp.at(set->sp);
    const Vec2 clickQ = set->cq.at(set->sq);
    const std::vector<Tangent> circles = filletCircles(set->cp, set->cq, radius, tol);
    if (circles.empty()) {
        return tl::unexpected(set->p.straight && set->q.straight ? CornerError::Parallel
                                                                 : CornerError::TooLarge);
    }
    const Tangent best = *std::ranges::min_element(circles, {}, [&](const Tangent& t) {
        return (t.tp - clickP).norm() + (t.tq - clickQ).norm();
    });
    // Each entity goes on from the short arc the way the arc leaves it.
    const ShortArc arcOf = shortArc(best, set->cp, set->cq);
    const double rot = arcOf.rot;
    const Flat& flat = set->flat;
    const Vec3 center = flat.out(best.center);
    const Vec3 from = flat.out(rot > 0.0 ? best.tp : best.tq);
    const Vec3 to = flat.out(rot > 0.0 ? best.tq : best.tp);
    const ArcEntity arc{.center = center,
                        .radius = radius,
                        .normal = flat.plane.normal,
                        .startAngle = angleAbout(center, flat.plane.normal, from),
                        .endAngle = angleAbout(center, flat.plane.normal, to)};
    return finished(a, b, *set, arcOf.sp, arcOf.keepP, arcOf.sq, arcOf.keepQ, EntityShape{arc},
                    tol);
}

tl::expected<Corner, CornerError> chamfer(const Entity& a, double pickA, const Entity& b,
                                          double pickB, const ChamferSize& size, double tol)
{
    requireChamfer(size);
    const tl::expected<Setting, CornerError> set = settingOf(a, pickA, b, pickB, tol);
    if (!set) {
        return tl::unexpected(set.error());
    }
    if (!set->p.straight || !set->q.straight) {
        return tl::unexpected(CornerError::NotSupported);
    }
    const tl::expected<AtCorner, CornerError> at = cornerOf(*set);
    if (!at) {
        return tl::unexpected(at.error());
    }
    const double keepP = clickSide(set->sp, at->sp);
    const double keepQ = clickSide(set->sq, at->sq);
    // The unit directions from the corner along the sides kept.
    const Vec2 up = keepP * (set->cp.b - set->cp.a).normalized();
    const Vec2 uq = keepQ * (set->cq.b - set->cq.a).normalized();
    const double first = size.first;
    const std::optional<double> second =
        secondSide(size, std::acos(std::clamp(up.dot(uq), -1.0, 1.0)));
    if (!second) {
        return tl::unexpected(CornerError::TooLarge);
    }
    const Vec2 pa = at->corner + first * up;
    const Vec2 pb = at->corner + *second * uq;
    std::optional<EntityShape> bridge;
    if ((pa - pb).norm() > tol) {
        bridge = LineEntity{.start = set->flat.out(pa), .end = set->flat.out(pb)};
    }
    return finished(a, b, *set, set->cp.paramOf(pa), keepP, set->cq.paramOf(pb), keepQ,
                    std::move(bridge), tol);
}

tl::expected<PolylineEntity, CornerError> filletInside(const PolylineEntity& p, std::size_t pieceA,
                                                       std::size_t pieceB, double radius,
                                                       double tol)
{
    requireSize(radius, "fillet: the radius must be finite and not negative");
    const tl::expected<Meeting, CornerError> m = meetingOf(p, pieceA, pieceB);
    if (!m) {
        return tl::unexpected(m.error());
    }
    const Piece3 before = polylinePiece(p, m->before);
    const Piece3 after = polylinePiece(p, m->after);
    const Vec3 normal = p.normal.normalized();
    const Plane plane{.normal = normal, .origin = p.vertices[m->vertex]};
    if (!inPlane(plane, before, tol) || !inPlane(plane, after, tol)) {
        return tl::unexpected(CornerError::NotCoplanar);
    }
    if (before.straight && after.straight) {
        const Vec3 u = (before.to - before.from).normalized();
        const Vec3 w = (after.to - after.from).normalized();
        if (u.cross(w).norm() *
                std::min((before.to - before.from).norm(), (after.to - after.from).norm()) <=
            tol) {
            return tl::unexpected(CornerError::Parallel);
        }
    }
    if (radius <= tol) {
        return p;
    }
    const Flat flat{.plane = plane, .frame = planeFrame(normal)};
    const Carrier cb = flat.carrier(before);
    const Carrier ca = flat.carrier(after);
    // The circles that keep the far ends of both pieces, the points of
    // contact on them; the one nearest the vertex.
    const Vec2 vertex = flat.in(p.vertices[m->vertex]);
    const double slackB = tol / cb.length();
    const double slackA = tol / ca.length();
    std::optional<std::pair<Tangent, ShortArc>> best;
    double nearest = std::numeric_limits<double>::infinity();
    for (const Tangent& t : filletCircles(cb, ca, radius, tol)) {
        const ShortArc arc = shortArc(t, cb, ca);
        if (!(arc.keepP < 0.0) || !(arc.keepQ > 0.0) || arc.sp < -slackB || arc.sp > 1.0 + slackB ||
            arc.sq < -slackA || arc.sq > 1.0 + slackA) {
            continue;
        }
        const double d = (t.tp - vertex).norm() + (t.tq - vertex).norm();
        if (d < nearest) {
            nearest = d;
            best = std::pair{t, arc};
        }
    }
    if (!best) {
        return tl::unexpected(CornerError::TooLarge);
    }
    const auto& [t, arc] = *best;
    const double sp = std::clamp(arc.sp, 0.0, 1.0);
    const double sq = std::clamp(arc.sq, 0.0, 1.0);
    const double bulgeBefore = before.straight ? 0.0 : std::tan(sp * before.sweep / 4.0);
    const double bulgeAfter = after.straight ? 0.0 : std::tan((1.0 - sq) * after.sweep / 4.0);
    return withCorner(p, *m, flat.out(t.tp), flat.out(t.tq), bulgeBefore,
                      std::tan(arc.rot * arc.sweep / 4.0), bulgeAfter, tol);
}

tl::expected<PolylineEntity, CornerError> chamferInside(const PolylineEntity& p, std::size_t pieceA,
                                                        std::size_t pieceB, const ChamferSize& size,
                                                        double tol)
{
    requireChamfer(size);
    const tl::expected<Meeting, CornerError> m = meetingOf(p, pieceA, pieceB);
    if (!m) {
        return tl::unexpected(m.error());
    }
    const Piece3 before = polylinePiece(p, m->before);
    const Piece3 after = polylinePiece(p, m->after);
    if (!before.straight || !after.straight) {
        return tl::unexpected(CornerError::NotSupported);
    }
    const Vec3& v = p.vertices[m->vertex];
    // The first side is the piece chosen first.
    const Vec3 first = m->firstBefore ? before.from - v : after.to - v;
    const Vec3 second = m->firstBefore ? after.to - v : before.from - v;
    const double firstLength = first.norm();
    const double secondLength = second.norm();
    if (!(firstLength > tol) || !(secondLength > tol)) {
        return tl::unexpected(CornerError::TooLarge);
    }
    const Vec3 u = first / firstLength;
    const Vec3 w = second / secondLength;
    if (u.cross(w).norm() * std::min(firstLength, secondLength) <= tol) {
        return tl::unexpected(CornerError::Parallel);
    }
    const double theta = std::acos(std::clamp(u.dot(w), -1.0, 1.0));
    const std::optional<double> along = secondSide(size, theta);
    if (!along || size.first > firstLength + tol || *along > secondLength + tol) {
        return tl::unexpected(CornerError::TooLarge);
    }
    if (size.first <= tol && *along <= tol) {
        return p;
    }
    const Vec3 a = v + std::min(size.first, firstLength) * u;
    const Vec3 b = v + std::min(*along, secondLength) * w;
    return withCorner(p, *m, m->firstBefore ? a : b, m->firstBefore ? b : a, 0.0, 0.0, 0.0, tol);
}

CornersDone filletAll(const PolylineEntity& p, double radius, double tol)
{
    requireSize(radius, "fillet: the radius must be finite and not negative");
    if (radius <= tol) {
        return CornersDone{.polyline = p};
    }
    return everyCorner(
        p, tol,
        [&](const StraightCorner& c) {
            const double trim = c.theta > 0.0 ? radius / std::tan(c.theta / 2.0)
                                              : std::numeric_limits<double>::infinity();
            return std::pair{trim, trim};
        },
        [](const StraightCorner& c) {
            return std::tan(c.turn * (std::numbers::pi - c.theta) / 4.0);
        });
}

CornersDone chamferAll(const PolylineEntity& p, const ChamferSize& size, double tol)
{
    requireChamfer(size);
    return everyCorner(
        p, tol,
        [&](const StraightCorner& c) {
            const std::optional<double> second = secondSide(size, c.theta);
            if (!second) {
                return std::pair{std::numeric_limits<double>::infinity(),
                                 std::numeric_limits<double>::infinity()};
            }
            return std::pair{size.first, *second};
        },
        [](const StraightCorner&) { return 0.0; });
}

} // namespace fem::geom
