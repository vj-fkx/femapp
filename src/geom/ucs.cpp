#include <fem/geom/curve.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/ucs.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <variant>

// Feature 019, T01 to T03 (design §4.1, §5.1 to §5.3): the UCS, their
// constructions, the work plane and the changes of the named UCS.

namespace fem::geom {

namespace {

// The axes of a UCS are unit vectors: they are the World's within this.
constexpr double kAxisTolerance = 1e-9;

bool blank(char c) noexcept
{
    return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\f' || c == '\v';
}

std::string_view trimmed(std::string_view name) noexcept
{
    while (!name.empty() && blank(name.front())) {
        name.remove_prefix(1);
    }
    while (!name.empty() && blank(name.back())) {
        name.remove_suffix(1);
    }
    return name;
}

char lower(char c) noexcept
{
    return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
}

bool sameName(std::string_view a, std::string_view b) noexcept
{
    return std::ranges::equal(a, b, {}, lower, lower);
}

bool forbidden(char c) noexcept
{
    constexpr std::string_view kForbidden = "<>/\\\":;?*|,=`";
    const auto code = static_cast<unsigned char>(c);
    return code < 0x20 || code == 0x7f || kForbidden.find(c) != std::string_view::npos;
}

// The refusal of `name` (already trimmed) for the named UCS `self`
// (nullopt: a new one), if any; `replacing`: Save, where a taken name is
// the one to replace.
std::optional<UcsRefusal> nameProblem(const Drawing& drawing, std::string_view name,
                                      std::optional<UcsId> self, bool replacing)
{
    if (name.empty()) {
        return UcsRefusal::EmptyName;
    }
    if (std::ranges::any_of(name, forbidden)) {
        return UcsRefusal::BadName;
    }
    if (sameName(name, "World")) {
        return UcsRefusal::Reserved;
    }
    const NamedUcs* other = drawing.findUcs(name);
    if (!replacing && other != nullptr && (!self || other->id != *self)) {
        return UcsRefusal::NameTaken;
    }
    return std::nullopt;
}

// The UCS of origin `origin`, Z along `normal` and X along `toward` made
// square to it; std::nullopt when `toward` is along `normal`.
std::optional<Ucs> ucsOf(const Vec3& origin, const Vec3& normal, const Vec3& toward, double tol)
{
    const Vec3 z = normal.normalized();
    const Vec3 along = toward - toward.dot(z) * z;
    if (!(along.norm() > tol)) {
        return std::nullopt;
    }
    const Vec3 x = along.normalized();
    return Ucs{.origin = origin, .x = x, .y = z.cross(x)};
}

// A line from `start` along `direction`: Z that of `current`, square to it.
std::optional<Ucs> lineUcs(const Ucs& current, const Vec3& start, const Vec3& direction, double tol)
{
    if (!(direction.norm() > tol)) {
        return std::nullopt;
    }
    const Vec3 x = direction.normalized();
    const Vec3 z = current.z() - current.z().dot(x) * x;
    if (!(z.norm() > kAxisTolerance)) {
        return std::nullopt; // along the Z of the UCS
    }
    return Ucs{.origin = start, .x = x, .y = z.normalized().cross(x)};
}

// The normal of the points by the method of Newell, on the side of `side`;
// zero when they are on a line.
Vec3 newellNormal(std::span<const Vec3> points, const Vec3& side)
{
    Vec3 n = Vec3::Zero();
    for (std::size_t i = 0; i < points.size(); ++i) {
        const Vec3& a = points[i];
        const Vec3& b = points[(i + 1) % points.size()];
        n += Vec3((a.y() - b.y()) * (a.z() + b.z()), (a.z() - b.z()) * (a.x() + b.x()),
                  (a.x() - b.x()) * (a.y() + b.y()));
    }
    return n.dot(side) < 0.0 ? Vec3(-n) : n;
}

bool inPlane(std::span<const Vec3> points, const Vec3& normal, double tol)
{
    const Vec3 n = normal.normalized();
    return std::ranges::all_of(
        points, [&](const Vec3& p) { return std::abs((p - points.front()).dot(n)) <= tol; });
}

// The points of a polyline or the control points of a spline: their plane,
// or along their first two as a line when they are on one.
std::optional<Ucs> pointsUcs(const Ucs& current, std::span<const Vec3> points,
                             const std::optional<Vec3>& normal, double tol)
{
    if (points.size() < 2) {
        return std::nullopt;
    }
    const Vec3 first = points.front();
    const Vec3 toward = points[1] - first;
    const Vec3 n = normal ? *normal : newellNormal(points, current.z());
    // The size of a normal of Newell is twice an area: compare it with the
    // square of the size of the points.
    double size = 0.0;
    for (const Vec3& p : points) {
        size = std::max(size, (p - first).norm());
    }
    if (!normal && !(n.norm() > kAxisTolerance * std::max(1.0, size * size))) {
        // On a line.
        if (!std::ranges::all_of(points, [&](const Vec3& p) {
                const Vec3 d = p - first;
                return (d - d.dot(toward.normalized()) * toward.normalized()).norm() <= tol;
            })) {
            return std::nullopt;
        }
        return lineUcs(current, first, toward, tol);
    }
    if (!inPlane(points, n, tol)) {
        return std::nullopt;
    }
    return ucsOf(first, n, toward, tol);
}

} // namespace

Vec3 Ucs::z() const
{
    return x.cross(y);
}

bool Ucs::isWorld(double tol) const
{
    return origin.norm() <= tol && (x - Vec3::UnitX()).norm() <= kAxisTolerance &&
           (y - Vec3::UnitY()).norm() <= kAxisTolerance;
}

Vec3 Ucs::toWorld(const Vec3& local) const
{
    return origin + directionToWorld(local);
}

Vec3 Ucs::toLocal(const Vec3& world) const
{
    // NFR-019-01: the origin goes first, so that far from it the error stays
    // relative to the local coordinates.
    const Vec3 d = world - origin;
    return {x.dot(d), y.dot(d), z().dot(d)};
}

Vec3 Ucs::directionToWorld(const Vec3& local) const
{
    return local.x() * x + local.y() * y + local.z() * z();
}

WorkPlane workPlaneOf(const Ucs& current, const ViewOrientation& view, double tol)
{
    if (!current.isWorld(tol)) {
        return {.origin = current.origin,
                .axes = PlaneFrame{.x = current.x, .y = current.y, .z = current.z()}};
    }
    if (view.standard) {
        const auto [normal, x] = dimensionPlane(view.standard);
        return {.origin = Vec3::Zero(),
                .axes = PlaneFrame{.x = x, .y = normal.cross(x), .z = normal}};
    }
    return {};
}

std::optional<Ucs> ucsFrom3Points(const Vec3& origin, const Vec3& onX, const Vec3& onXY, double tol)
{
    const Vec3 alongX = onX - origin;
    if (alongX.norm() <= tol) {
        return std::nullopt;
    }
    const Vec3 x = alongX.normalized();
    const Vec3 toward = onXY - origin;
    const Vec3 alongY = toward - toward.dot(x) * x; // Gram-Schmidt
    if (alongY.norm() <= tol) {
        return std::nullopt; // coincident with the origin, or on the X axis
    }
    return Ucs{.origin = origin, .x = x, .y = alongY.normalized()};
}

std::optional<Ucs> ucsFromZAxis(const Vec3& origin, const Vec3& onZ, double tol)
{
    const Vec3 z = onZ - origin;
    if (z.norm() <= tol) {
        return std::nullopt;
    }
    const PlaneFrame frame = planeFrame(z);
    return Ucs{.origin = origin, .x = frame.x, .y = frame.y};
}

std::optional<Ucs> ucsFromObject(const Ucs& current, const Entity& entity, double tol)
{
    if (const auto* line = std::get_if<LineEntity>(&entity.shape)) {
        return lineUcs(current, line->start, line->end - line->start, tol);
    }
    if (const auto* circle = std::get_if<CircleEntity>(&entity.shape)) {
        return ucsOf(circle->center, circle->normal, planeFrame(circle->normal).x, tol);
    }
    if (const auto* arc = std::get_if<ArcEntity>(&entity.shape)) {
        const PlaneFrame frame = planeFrame(arc->normal);
        const Vec3 start =
            std::cos(arc->startAngle) * frame.x + std::sin(arc->startAngle) * frame.y;
        return ucsOf(arc->center, arc->normal, start, tol);
    }
    if (const auto* ellipse = std::get_if<EllipseEntity>(&entity.shape)) {
        return ucsOf(ellipse->center, ellipse->normal, ellipse->majorAxis, tol);
    }
    if (const auto* polyline = std::get_if<PolylineEntity>(&entity.shape)) {
        const bool arcs = std::ranges::any_of(polyline->bulges, [](double b) { return b != 0.0; });
        return pointsUcs(current, polyline->vertices,
                         arcs ? std::optional(polyline->normal) : std::nullopt, tol);
    }
    if (const auto* spline = std::get_if<SplineEntity>(&entity.shape)) {
        return pointsUcs(current, spline->controlPoints, std::nullopt, tol);
    }
    if (const auto* dimension = std::get_if<DimensionEntity>(&entity.shape)) {
        if (dimension->origins.empty()) {
            return std::nullopt;
        }
        return ucsOf(dimension->origins.front(), dimension->normal, dimension->xAxis, tol);
    }
    if (const auto* region = std::get_if<RegionEntity>(&entity.shape)) {
        // REQ-019-02: the normal; the origin at the start of the first edge,
        // X along it.
        if (region->loops.empty() || region->loops.front().empty()) {
            return std::nullopt;
        }
        const RegionEdge& first = region->loops.front().front();
        const std::unique_ptr<Curve> curve = curveOf(Entity{.id = {}, .shape = edgeShape(first)});
        const Interval d = curve->domain();
        const double t = first.reversed ? d.t1 : d.t0;
        const Vec3 along = curve->derivatives(t).first;
        return ucsOf(curve->point(t), region->normal, first.reversed ? Vec3(-along) : along, tol);
    }
    return std::nullopt; // a point
}

Ucs ucsFromView(const Ucs& current, const ViewOrientation& view)
{
    const Vec3 x = view.right.normalized();
    const Vec3 y = (view.up - view.up.dot(x) * x).normalized();
    return Ucs{.origin = current.origin, .x = x, .y = y};
}

Ucs ucsRotated(const Ucs& current, int axis, double degrees)
{
    const Vec3 about = axis == 0 ? current.x : (axis == 1 ? current.y : current.z());
    const Eigen::AngleAxisd turn(degrees * std::numbers::pi / 180.0, about.normalized());
    const Vec3 x = (turn * current.x).normalized();
    const Vec3 y = turn * current.y;
    return Ucs{.origin = current.origin, .x = x, .y = (y - y.dot(x) * x).normalized()};
}

tl::expected<DrawingEdit, UcsRefusal> saveUcs(Drawing& drawing, std::string_view name,
                                              const Ucs& ucs)
{
    name = trimmed(name);
    if (const auto problem = nameProblem(drawing, name, std::nullopt, true)) {
        return tl::unexpected(*problem);
    }
    DrawingEdit edit;
    if (const NamedUcs* existing = drawing.findUcs(name)) {
        edit.ucsRemoved.push_back(*existing);
        edit.ucsAdded.push_back(
            NamedUcs{.id = existing->id, .name = std::string(name), .ucs = ucs});
    } else {
        edit.ucsAdded.push_back(
            NamedUcs{.id = drawing.nextUcsId(), .name = std::string(name), .ucs = ucs});
    }
    return edit;
}

tl::expected<DrawingEdit, UcsRefusal> renameUcs(const Drawing& drawing, UcsId id,
                                                std::string_view name)
{
    const NamedUcs* named = drawing.findUcs(id);
    if (named == nullptr) {
        return tl::unexpected(UcsRefusal::UnknownUcs);
    }
    name = trimmed(name);
    if (const auto problem = nameProblem(drawing, name, id, false)) {
        return tl::unexpected(*problem);
    }
    DrawingEdit edit;
    if (named->name != name) {
        NamedUcs changed = *named;
        changed.name = std::string(name);
        edit.ucsRemoved.push_back(*named);
        edit.ucsAdded.push_back(std::move(changed));
    }
    return edit;
}

tl::expected<DrawingEdit, UcsRefusal> deleteUcs(const Drawing& drawing, UcsId id)
{
    const NamedUcs* named = drawing.findUcs(id);
    if (named == nullptr) {
        return tl::unexpected(UcsRefusal::UnknownUcs);
    }
    DrawingEdit edit;
    edit.ucsRemoved.push_back(*named);
    return edit;
}

} // namespace fem::geom
