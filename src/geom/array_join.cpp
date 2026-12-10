#include <fem/geom/drawing.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/plane_frame.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

// Feature 017 (design §5.6): the placements of the arrays, EXPLODE and
// JOIN.

namespace fem::geom {

namespace {

constexpr double kTwoPi = 2.0 * std::numbers::pi;

// The angle in [0, 2 pi).
double wrapped(double angle)
{
    const double out = std::fmod(angle, kTwoPi);
    return out < 0.0 ? out + kTwoPi : out;
}

// The center of the arc piece from a to b of bulge `bulge` about `normal`
// (unit).
Vec3 bulgeCenter(const Vec3& a, const Vec3& b, double bulge, const Vec3& normal)
{
    const Vec3 chord = b - a;
    const double length = chord.norm();
    const double sweep = 4.0 * std::atan(bulge);
    return (a + b) / 2.0 + normal.cross(chord / length) * (length / 2.0) / std::tan(sweep / 2.0);
}

// The angle of p about `center` in the axes of planeFrame(normal).
double angleAbout(const Vec3& center, const Vec3& normal, const Vec3& p)
{
    const PlaneFrame frame = planeFrame(normal);
    const Vec3 r = p - center;
    return std::atan2(r.dot(frame.y), r.dot(frame.x));
}

// An entity that JOIN can take, as the points along it and the bulge of
// each piece about `normal`.
struct Link
{
    enum class Kind : std::uint8_t { Line, Arc, Polyline };
    Kind kind = Kind::Line;
    EntityId id{};
    std::vector<Vec3> points;
    std::vector<double> bulges;
    Vec3 normal = Vec3::UnitZ();
    bool arcs = false;
    double radius = 0.0; // an Arc
    Vec3 center = Vec3::Zero();

    [[nodiscard]] const Vec3& start() const { return points.front(); }
    [[nodiscard]] const Vec3& end() const { return points.back(); }
    [[nodiscard]] Link reversed() const
    {
        Link out = *this;
        std::ranges::reverse(out.points);
        std::ranges::reverse(out.bulges);
        for (double& b : out.bulges) {
            b = -b;
        }
        return out;
    }
};

std::optional<Link> linkOf(const Entity& entity, double tol)
{
    return std::visit(
        [&](const auto& shape) -> std::optional<Link> {
            using Shape = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<Shape, LineEntity>) {
                if (!((shape.end - shape.start).norm() > tol)) {
                    return std::nullopt;
                }
                return Link{.kind = Link::Kind::Line,
                            .id = entity.id,
                            .points = {shape.start, shape.end},
                            .bulges = {0.0}};
            } else if constexpr (std::is_same_v<Shape, ArcEntity>) {
                const Vec3 normal = shape.normal.normalized();
                const PlaneFrame frame = planeFrame(normal);
                const auto at = [&](double angle) {
                    return Vec3(shape.center + shape.radius * (std::cos(angle) * frame.x +
                                                               std::sin(angle) * frame.y));
                };
                const double sweep = wrapped(shape.endAngle - shape.startAngle);
                if (!(sweep * shape.radius > tol)) {
                    return std::nullopt;
                }
                return Link{.kind = Link::Kind::Arc,
                            .id = entity.id,
                            .points = {at(shape.startAngle), at(shape.endAngle)},
                            .bulges = {std::tan(sweep / 4.0)},
                            .normal = normal,
                            .arcs = true,
                            .radius = shape.radius,
                            .center = shape.center};
            } else if constexpr (std::is_same_v<Shape, PolylineEntity>) {
                if (shape.vertices.size() < 2 || (shape.closed && shape.vertices.size() >= 3)) {
                    return std::nullopt;
                }
                Link out{.kind = Link::Kind::Polyline,
                         .id = entity.id,
                         .points = shape.vertices,
                         .bulges = shape.bulges,
                         .normal = shape.normal.normalized()};
                out.bulges.resize(shape.vertices.size() - 1, 0.0);
                out.arcs = std::ranges::any_of(out.bulges, [](double b) { return b != 0.0; });
                return out;
            } else {
                return std::nullopt;
            }
        },
        entity.shape);
}

// The plane of a chain with arcs.
struct Plane
{
    Vec3 normal = Vec3::UnitZ();
    Vec3 origin = Vec3::Zero();

    [[nodiscard]] bool holds(const Vec3& p, double tol) const
    {
        return std::abs((p - origin).dot(normal)) <= tol;
    }
    // The points of the link in it and, with arcs, its normal along this
    // one (tilted by no more than tol over the size of the link).
    [[nodiscard]] bool holds(const Link& link, double tol) const
    {
        if (!std::ranges::all_of(link.points, [&](const Vec3& p) { return holds(p, tol); })) {
            return false;
        }
        if (!link.arcs) {
            return true;
        }
        double size = link.radius;
        for (const Vec3& p : link.points) {
            size = std::max(size, (p - link.points.front()).norm());
        }
        return link.normal.cross(normal).norm() * size <= tol;
    }
};

// The shape of a chain of links (each in the way of the chain).
EntityShape shapeOf(const std::deque<Link>& chain, bool closed, const std::optional<Plane>& plane,
                    const Vec3& polylineNormal, double tol)
{
    const Vec3 normal = plane ? plane->normal : polylineNormal;
    std::vector<Vec3> vertices{chain.front().start()};
    std::vector<double> bulges;
    for (const Link& link : chain) {
        const double turn = link.normal.dot(normal) < 0.0 ? -1.0 : 1.0;
        for (std::size_t k = 1; k < link.points.size(); ++k) {
            vertices.push_back(link.points[k]);
            bulges.push_back(turn * link.bulges[k - 1]);
        }
    }

    // Collinear lines going one way.
    const bool lines =
        std::ranges::all_of(chain, [](const Link& l) { return l.kind == Link::Kind::Line; });
    if (lines && !closed) {
        const Vec3 a = vertices.front();
        const Vec3 u = (vertices.back() - a).normalized();
        bool straight = (vertices.back() - a).norm() > tol;
        for (std::size_t k = 0; straight && k + 1 < vertices.size(); ++k) {
            const Vec3 r = vertices[k + 1] - a;
            straight =
                (r - r.dot(u) * u).norm() <= tol && (vertices[k + 1] - vertices[k]).dot(u) > 0.0;
        }
        if (straight) {
            return LineEntity{.start = vertices.front(), .end = vertices.back()};
        }
    }
    // Arcs of one circle going one way.
    const Link& first = chain.front();
    const bool arcs = std::ranges::all_of(chain, [&](const Link& l) {
        return l.kind == Link::Kind::Arc && (l.center - first.center).norm() <= tol &&
               std::abs(l.radius - first.radius) <= tol &&
               l.normal.cross(first.normal).norm() * first.radius <= tol;
    });
    const bool oneWay = std::ranges::all_of(bulges, [](double b) { return b > 0.0; }) ||
                        std::ranges::all_of(bulges, [](double b) { return b < 0.0; });
    if (arcs && oneWay) {
        if (closed) {
            return CircleEntity{.center = first.center, .radius = first.radius, .normal = normal};
        }
        const bool ccw = bulges.front() > 0.0;
        return ArcEntity{
            .center = first.center,
            .radius = first.radius,
            .normal = normal,
            .startAngle =
                angleAbout(first.center, normal, ccw ? vertices.front() : vertices.back()),
            .endAngle = angleAbout(first.center, normal, ccw ? vertices.back() : vertices.front())};
    }
    if (closed) {
        vertices.pop_back();
    }
    PolylineEntity out{.vertices = std::move(vertices), .closed = closed, .normal = normal};
    if (std::ranges::any_of(bulges, [](double b) { return b != 0.0; })) {
        out.bulges = std::move(bulges);
    }
    return out;
}

} // namespace

std::vector<Similarity> placements(const RectArray& a)
{
    if (a.columns < 1 || a.rows < 1 || a.levels < 1) {
        throw std::invalid_argument("placements: an array needs at least one of each");
    }
    std::vector<Similarity> out;
    out.reserve(static_cast<std::size_t>(a.columns) * static_cast<std::size_t>(a.rows) *
                static_cast<std::size_t>(a.levels));
    for (int k = 0; k < a.levels; ++k) {
        for (int j = 0; j < a.rows; ++j) {
            for (int i = 0; i < a.columns; ++i) {
                Similarity s;
                s.shift = Vec3(i * a.dx, j * a.dy, k * a.dz);
                out.push_back(s);
            }
        }
    }
    return out;
}

std::vector<Similarity> placements(const PolarArray& a, const Vec3& reference)
{
    if (a.items < 1 || !std::isfinite(a.fillRadians)) {
        throw std::invalid_argument("placements: a polar array needs an item and a finite angle");
    }
    constexpr double kTwoPi = 2.0 * std::numbers::pi;
    const bool whole = std::abs(std::abs(a.fillRadians) - kTwoPi) <= 1e-12;
    const double delta = whole         ? a.fillRadians / a.items
                         : a.items > 1 ? a.fillRadians / (a.items - 1)
                                       : 0.0;
    std::vector<Similarity> out;
    out.reserve(static_cast<std::size_t>(a.items));
    out.emplace_back();
    for (int k = 1; k < a.items; ++k) {
        // Each angle from k, not by adding up delta.
        const Similarity turn = Similarity::rotationZ(a.center, k * delta);
        if (a.rotate) {
            out.push_back(turn);
        } else {
            Similarity move;
            move.shift = turn.apply(reference) - reference;
            out.push_back(move);
        }
    }
    return out;
}

std::vector<EntityShape> exploded(const PolylineEntity& p)
{
    std::vector<EntityShape> out;
    const std::vector<Vec3>& v = p.vertices;
    if (v.size() < 2) {
        return out;
    }
    const Vec3 normal = p.normal.normalized();
    const std::size_t pieces = p.closed && v.size() >= 3 ? v.size() : v.size() - 1;
    for (std::size_t k = 0; k < pieces; ++k) {
        const Vec3& a = v[k];
        const Vec3& b = v[(k + 1) % v.size()];
        if (!((b - a).norm() > 0.0)) {
            continue;
        }
        const double bulge = k < p.bulges.size() ? p.bulges[k] : 0.0;
        if (bulge == 0.0) {
            out.emplace_back(LineEntity{.start = a, .end = b});
            continue;
        }
        const Vec3 center = bulgeCenter(a, b, bulge, normal);
        const Vec3& from = bulge > 0.0 ? a : b;
        const Vec3& to = bulge > 0.0 ? b : a;
        out.emplace_back(ArcEntity{.center = center,
                                   .radius = (a - center).norm(),
                                   .normal = normal,
                                   .startAngle = angleAbout(center, normal, from),
                                   .endAngle = angleAbout(center, normal, to)});
    }
    return out;
}

std::optional<Joined> joined(const Drawing& drawing, std::span<const EntityId> ids)
{
    const double tol = drawing.tolerance();
    std::vector<Link> links;
    std::vector<EntityId> leftOut;
    for (const EntityId id : ids) {
        const Entity* entity = drawing.find(id);
        std::optional<Link> link = entity ? linkOf(*entity, tol) : std::nullopt;
        if (link) {
            links.push_back(std::move(*link));
        } else {
            leftOut.push_back(id);
        }
    }
    if (links.size() < 2) {
        return std::nullopt;
    }
    std::vector<bool> taken(links.size(), false);
    taken[0] = true;
    std::deque<Link> chain{links[0]};
    std::vector<EntityId> used{links[0].id};
    std::optional<Plane> plane;
    if (links[0].arcs) {
        plane = Plane{.normal = links[0].normal, .origin = links[0].start()};
    }
    const auto closes = [&] {
        return chain.size() > 1 && (chain.back().end() - chain.front().start()).norm() <= tol;
    };
    // Whether the link may join (in the plane of the chain, or, the first
    // with arcs, its plane holding the chain), and the plane after it.
    struct Fit
    {
        bool ok = false;
        std::optional<Plane> plane;
    };
    const auto fits = [&](const Link& link) {
        if (plane) {
            return Fit{.ok = plane->holds(link, tol), .plane = plane};
        }
        if (!link.arcs) {
            return Fit{.ok = true, .plane = std::nullopt};
        }
        const Plane its{.normal = link.normal, .origin = link.start()};
        return Fit{.ok =
                       std::ranges::all_of(chain, [&](const Link& l) { return its.holds(l, tol); }),
                   .plane = its};
    };
    // Grows the chain at its end (`atEnd`) or start by the first link that
    // fits there; false when none does.
    const auto grow = [&](bool atEnd) {
        const Vec3 tip = atEnd ? chain.back().end() : chain.front().start();
        for (std::size_t i = 0; i < links.size(); ++i) {
            if (taken[i]) {
                continue;
            }
            const Link& link = links[i];
            const bool startThere = (link.start() - tip).norm() <= tol;
            const bool endThere = (link.end() - tip).norm() <= tol;
            if (!startThere && !endThere) {
                continue;
            }
            const Fit fit = fits(link);
            if (!fit.ok) {
                continue;
            }
            plane = fit.plane;
            // At the end the link must start at the tip; at the start, end there.
            const bool forward = atEnd ? startThere : endThere;
            if (atEnd) {
                chain.push_back(forward ? link : link.reversed());
            } else {
                chain.push_front(forward ? link : link.reversed());
            }
            taken[i] = true;
            used.push_back(link.id);
            return true;
        }
        return false;
    };
    while (!closes() && grow(true)) {
    }
    while (!closes() && grow(false)) {
    }
    if (chain.size() < 2) {
        return std::nullopt;
    }
    for (std::size_t i = 0; i < links.size(); ++i) {
        if (!taken[i]) {
            leftOut.push_back(links[i].id);
        }
    }
    Vec3 polylineNormal = Vec3::UnitZ();
    for (const EntityId id : used) {
        const auto it = std::ranges::find(links, id, &Link::id);
        if (it != links.end() && it->kind == Link::Kind::Polyline) {
            polylineNormal = it->normal;
            break;
        }
    }
    return Joined{.shape = shapeOf(chain, closes(), plane, polylineNormal, tol),
                  .used = std::move(used),
                  .leftOut = std::move(leftOut)};
}

} // namespace fem::geom
