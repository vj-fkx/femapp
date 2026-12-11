#include <fem/geom/dimension.hpp>
#include <fem/geom/stroke_font.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

namespace fem::geom {

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kTwoPi = 2.0 * kPi;
// Design §5.4: the sag of the dimension arc, as a part of the text height.
constexpr double kArcSag = 1e-3;
constexpr std::size_t kMaxArcPieces = 4096;

double wrap(double angle)
{
    double a = std::fmod(angle, kTwoPi);
    if (a < 0.0) {
        a += kTwoPi;
    }
    return a >= kTwoPi ? 0.0 : a;
}

double angleOf(const Vec2& v)
{
    return wrap(std::atan2(v.y(), v.x()));
}

Vec2 unit(double angle)
{
    return {std::cos(angle), std::sin(angle)};
}

Vec2 perpendicular(const Vec2& v)
{
    return {-v.y(), v.x()};
}

Vec2 unitOr(const Vec2& v, const Vec2& fallback)
{
    const double n = v.norm();
    return n > 0.0 ? Vec2(v / n) : fallback;
}

// REQ-018-13: a text never reads from right to left nor upside down.
Vec2 readable(Vec2 r)
{
    constexpr double kEps = 1e-12;
    if (r.x() < -kEps || (std::abs(r.x()) <= kEps && r.y() < 0.0)) {
        r = -r;
    }
    return r;
}

// The plane of a dimension: the first origin, x along xAxis, y = normal x
// xAxis.
struct Plane
{
    Vec3 origin = Vec3::Zero();
    Vec3 x = Vec3::UnitX();
    Vec3 y = Vec3::UnitY();

    [[nodiscard]] Vec2 to(const Vec3& p) const
    {
        const Vec3 d = p - origin;
        return {d.dot(x), d.dot(y)};
    }
    [[nodiscard]] Vec3 at(const Vec2& q) const { return origin + q.x() * x + q.y() * y; }
};

Plane planeOf(const DimensionEntity& d)
{
    Plane plane;
    plane.origin = d.origins.empty() ? Vec3::Zero() : d.origins.front();
    plane.x = d.xAxis.normalized();
    plane.y = d.normal.normalized().cross(plane.x);
    return plane;
}

// The arc of an angular dimension that holds its line point: where it
// starts and its sweep, counterclockwise in the plane.
struct ArcSpan
{
    double start = 0.0;
    double sweep = 0.0;
};

ArcSpan angularSpan(const Vec2& vertex, const Vec2& a, const Vec2& b, const Vec2& line)
{
    const double pa = angleOf(a - vertex);
    const double pb = angleOf(b - vertex);
    const double s = wrap(pb - pa);
    if (wrap(angleOf(line - vertex) - pa) <= s) {
        return {.start = pa, .sweep = s};
    }
    return {.start = pb, .sweep = kTwoPi - s};
}

class Builder
{
public:
    explicit Builder(Plane plane)
        : m_plane(std::move(plane))
    {}

    void line(const Vec2& a, const Vec2& b)
    {
        if ((b - a).norm() > 0.0) {
            m_graphics.lines.emplace_back(m_plane.at(a), m_plane.at(b));
        }
    }

    // A filled arrow with its tip at `tip`, pointing along `direction`.
    void arrow(const Vec2& tip, const Vec2& direction, double size)
    {
        const Vec2 d = unitOr(direction, Vec2::UnitX());
        const Vec2 base = tip - size * d;
        const Vec2 w = perpendicular(d) * (size / 6.0);
        m_graphics.triangles.push_back(
            {m_plane.at(tip), m_plane.at(base + w), m_plane.at(base - w)});
    }

    // The arc about `center` of radius `radius` from `from` to `to`
    // (counterclockwise, radians), in chords within `sag`.
    void arc(const Vec2& center, double radius, double from, double to, double sag)
    {
        const double sweep = to - from;
        if (!(sweep > 0.0) || !(radius > 0.0)) {
            return;
        }
        const double step = sag < radius ? 2.0 * std::acos(1.0 - sag / radius) : kPi / 2.0;
        const auto pieces = std::clamp<std::size_t>(
            static_cast<std::size_t>(std::ceil(sweep / step)), 1, kMaxArcPieces);
        Vec2 previous = center + radius * unit(from);
        for (std::size_t i = 1; i <= pieces; ++i) {
            const double t = from + sweep * static_cast<double>(i) / static_cast<double>(pieces);
            const Vec2 next = center + radius * unit(t);
            line(previous, next);
            previous = next;
        }
    }

    // The text with its base line from `start` along `r`.
    void text(const StrokeText& stroked, double height, const Vec2& start, const Vec2& r)
    {
        const Vec2 up = perpendicular(r);
        for (const auto& [a, b] : stroked.segments) {
            line(start + a.x() * r + a.y() * up, start + b.x() * r + b.y() * up);
        }
        const double low = height * kStrokeDescent / kStrokeCapHeight;
        const Vec2 bottom = start + low * up;
        const Vec2 top = start + height * up;
        m_graphics.textBox = {m_plane.at(bottom), m_plane.at(bottom + stroked.width * r),
                              m_plane.at(top + stroked.width * r), m_plane.at(top)};
    }

    [[nodiscard]] DimensionGraphics take() { return std::move(m_graphics); }

private:
    Plane m_plane;
    DimensionGraphics m_graphics;
};

// Where the text starts so that its middle is at `center`: over the
// reference line by the gap (`above`), or across it.
Vec2 textStart(const Vec2& center, const Vec2& r, double width, double height, double gap,
               bool above)
{
    const Vec2 up = perpendicular(r);
    return center - (width / 2.0) * r + (above ? gap : -height / 2.0) * up;
}

std::optional<Vec2> textDirection(const DimensionEntity& d)
{
    if (d.textAngle) {
        return unit(*d.textAngle);
    }
    return std::nullopt;
}

void linearGraphics(const DimensionEntity& d, const DimStyle& s, const Plane& plane, Builder& out)
{
    const Vec2 p1 = plane.to(d.origins[0]);
    const Vec2 p2 = plane.to(d.origins[1]);
    const Vec2 l = plane.to(d.line);
    const Vec2 u =
        d.kind == DimensionKind::Linear ? unit(d.rotation) : unitOr(p2 - p1, Vec2::UnitX());
    const Vec2 w = perpendicular(u);
    const Vec2 f1 = p1 + (l - p1).dot(w) * w;
    const Vec2 f2 = p2 + (l - p2).dot(w) * w;
    // The extension lines, from past the origins to past the dimension line.
    for (const auto& [p, f] : {std::pair{p1, f1}, std::pair{p2, f2}}) {
        const Vec2 e = f - p;
        const double distance = e.norm();
        if (distance > 0.0) {
            const Vec2 along = e / distance;
            out.line(p + std::min(s.extensionOffset, distance) * along,
                     f + s.extensionBeyond * along);
        }
    }
    const double length = (f2 - f1).norm();
    const Vec2 t = length > 0.0 ? Vec2((f2 - f1) / length) : u;
    const double h = s.textHeight;
    const double a = s.arrowSize;
    const StrokeText stroked = strokeText(textOf(d, s), h);
    const double width = stroked.width;
    const bool fits = length >= 2.0 * a + width + 2.0 * s.textGap;
    const Vec2 middle = (f1 + f2) / 2.0;
    const auto direction = textDirection(d);
    const bool onLine = fits && !d.textAt && !direction;
    if (fits) {
        out.arrow(f1, -t, a);
        out.arrow(f2, t, a);
    } else {
        // REQ-018-14: the arrows outside, with the line carried past them.
        out.arrow(f1, t, a);
        out.arrow(f2, -t, a);
        out.line(f1 - 2.0 * a * t, f1);
        out.line(f2, f2 + 2.0 * a * t);
    }
    if (onLine && !s.textAbove) {
        const double half = width / 2.0 + s.textGap;
        out.line(f1, middle - half * t);
        out.line(middle + half * t, f2);
    } else {
        out.line(f1, f2);
    }
    const Vec2 r = readable(direction.value_or(t));
    Vec2 center = middle;
    if (d.textAt) {
        center = plane.to(*d.textAt);
    } else if (!fits) {
        center = f2 + (2.0 * a + s.textGap + width / 2.0) * t;
    }
    const bool above = s.textAbove || !onLine;
    out.text(stroked, h, textStart(center, r, width, h, s.textGap, above), r);
}

void angularGraphics(const DimensionEntity& d, const DimStyle& s, const Plane& plane, Builder& out)
{
    const Vec2 v = plane.to(d.origins[0]);
    const Vec2 pa = plane.to(d.origins[1]);
    const Vec2 pb = plane.to(d.origins[2]);
    const Vec2 l = plane.to(d.line);
    const double radius = (l - v).norm();
    const ArcSpan span = angularSpan(v, pa, pb, l);
    const double end = span.start + span.sweep;
    const double h = s.textHeight;
    const double a = s.arrowSize;
    // The extension lines along the arms that the arc does not reach.
    for (const Vec2& p : {pa, pb}) {
        const double reach = (p - v).norm();
        if (reach > 0.0 && radius > reach + s.extensionOffset) {
            const Vec2 along = (p - v) / reach;
            out.line(p + s.extensionOffset * along, v + (radius + s.extensionBeyond) * along);
        }
    }
    const StrokeText stroked = strokeText(textOf(d, s), h);
    const double width = stroked.width;
    const bool fits = radius * span.sweep >= 2.0 * a + width + 2.0 * s.textGap;
    const auto direction = textDirection(d);
    const bool onArc = fits && !d.textAt && !direction;
    const double sag = kArcSag * h;
    const double middle = span.start + span.sweep / 2.0;
    if (onArc && !s.textAbove && radius > 0.0) {
        const double half = (width / 2.0 + s.textGap) / radius;
        out.arc(v, radius, span.start, middle - half, sag);
        out.arc(v, radius, middle + half, end, sag);
    } else {
        out.arc(v, radius, span.start, end, sag);
    }
    const Vec2 p0 = v + radius * unit(span.start);
    const Vec2 p1 = v + radius * unit(end);
    const Vec2 t0 = perpendicular(unit(span.start));
    const Vec2 t1 = perpendicular(unit(end));
    if (fits) {
        out.arrow(p0, -t0, a);
        out.arrow(p1, t1, a);
    } else {
        out.arrow(p0, t0, a);
        out.arrow(p1, -t1, a);
    }
    Vec2 center = v + radius * unit(middle);
    Vec2 r = perpendicular(unit(middle));
    if (d.textAt) {
        center = plane.to(*d.textAt);
    } else if (!fits) {
        center = p1 + (2.0 * a + s.textGap + width / 2.0) * t1;
        r = t1;
    }
    r = readable(direction.value_or(r));
    const bool above = s.textAbove || !onArc;
    out.text(stroked, h, textStart(center, r, width, h, s.textGap, above), r);
}

void radialGraphics(const DimensionEntity& d, const DimStyle& s, const Plane& plane, Builder& out)
{
    const Vec2 c = plane.to(d.origins[0]);
    const Vec2 q = plane.to(d.origins[1]);
    const Vec2 l = plane.to(d.line);
    const double radius = (q - c).norm();
    const Vec2 dir = unitOr(q - c, Vec2::UnitX());
    const double h = s.textHeight;
    const double a = s.arrowSize;
    const bool outside = (l - c).norm() > radius;
    const bool diameter = d.kind == DimensionKind::Diameter;
    const Vec2 opposite = c - radius * dir;
    if (outside) {
        // The leader from the curve to the text, the arrows pointing in.
        out.line(q, l);
        out.arrow(q, -dir, a);
        if (diameter) {
            out.line(opposite, q);
            out.arrow(opposite, dir, a);
        }
    } else {
        out.line(diameter ? opposite : c, q);
        out.arrow(q, dir, a);
        if (diameter) {
            out.arrow(opposite, -dir, a);
        }
    }
    const StrokeText stroked = strokeText(textOf(d, s), h);
    const double width = stroked.width;
    const Vec2 r = readable(textDirection(d).value_or(Vec2::UnitX()));
    const Vec2 up = perpendicular(r);
    Vec2 start;
    if (d.textAt) {
        start = textStart(plane.to(*d.textAt), r, width, h, s.textGap, false);
    } else if (outside) {
        // Beside the end of the leader, on the side it points to.
        const double side = (l - c).dot(r) >= 0.0 ? s.textGap : -(s.textGap + width);
        start = l + side * r - (h / 2.0) * up;
    } else {
        start = textStart(l, r, width, h, s.textGap, true);
    }
    out.text(stroked, h, start, r);
}

} // namespace

std::pair<Vec3, Vec3> dimensionPlane(std::optional<StandardPlane> view)
{
    switch (view.value_or(StandardPlane::Top)) {
    case StandardPlane::Top:
        return {Vec3::UnitZ(), Vec3::UnitX()};
    case StandardPlane::Bottom:
        return {-Vec3::UnitZ(), Vec3::UnitX()};
    case StandardPlane::Front:
        return {-Vec3::UnitY(), Vec3::UnitX()};
    case StandardPlane::Back:
        return {Vec3::UnitY(), -Vec3::UnitX()};
    case StandardPlane::Left:
        return {-Vec3::UnitX(), -Vec3::UnitY()};
    case StandardPlane::Right:
        return {Vec3::UnitX(), Vec3::UnitY()};
    }
    return {Vec3::UnitZ(), Vec3::UnitX()};
}

double measureOf(const DimensionEntity& d, const DimStyle& style)
{
    const Plane plane = planeOf(d);
    switch (d.kind) {
    case DimensionKind::Linear:
    case DimensionKind::Aligned: {
        if (d.origins.size() < 2) {
            return 0.0;
        }
        const Vec2 delta = plane.to(d.origins[1]) - plane.to(d.origins[0]);
        const double length =
            d.kind == DimensionKind::Linear ? std::abs(delta.dot(unit(d.rotation))) : delta.norm();
        return length * style.scale;
    }
    case DimensionKind::Angular:
        if (d.origins.size() < 3) {
            return 0.0;
        }
        return angularSpan(plane.to(d.origins[0]), plane.to(d.origins[1]), plane.to(d.origins[2]),
                           plane.to(d.line))
            .sweep;
    case DimensionKind::Radius:
    case DimensionKind::Diameter: {
        if (d.origins.size() < 2) {
            return 0.0;
        }
        const double radius = (d.origins[1] - d.origins[0]).norm();
        return (d.kind == DimensionKind::Diameter ? 2.0 : 1.0) * radius * style.scale;
    }
    }
    return 0.0;
}

std::string formatMeasure(double value, int decimals)
{
    std::array<char, 64> buffer{};
    const int places = std::clamp(decimals, 0, 8);
    const auto [end, error] = std::to_chars(buffer.data(), buffer.data() + buffer.size(), value,
                                            std::chars_format::fixed, places);
    if (error != std::errc{}) {
        return "?";
    }
    std::string text(buffer.data(), end);
    // "-0" and "-0.00" are "0" and "0.00".
    if (text.starts_with('-') && text.find_first_not_of("0.", 1) == std::string::npos) {
        text.erase(0, 1);
    }
    return text;
}

std::string textOf(const DimensionEntity& d, const DimStyle& style)
{
    const double measure = measureOf(d, style);
    std::string value;
    switch (d.kind) {
    case DimensionKind::Angular:
        value = formatMeasure(measure * 180.0 / kPi, style.angleDecimals) + "°";
        break;
    case DimensionKind::Radius:
        value = "R" + formatMeasure(measure, style.decimals);
        break;
    case DimensionKind::Diameter:
        value = "Ø" + formatMeasure(measure, style.decimals);
        break;
    default:
        value = formatMeasure(measure, style.decimals);
        break;
    }
    std::string measured = style.prefix + value + style.suffix;
    if (d.text.empty()) {
        return measured;
    }
    std::string text = d.text;
    constexpr std::string_view kMeasure = "<>";
    for (std::size_t at = text.find(kMeasure); at != std::string::npos;
         at = text.find(kMeasure, at + measured.size())) {
        text.replace(at, kMeasure.size(), measured);
    }
    return text;
}

DimensionGraphics dimensionGraphics(const DimensionEntity& d, const DimStyle& style)
{
    const Plane plane = planeOf(d);
    Builder out(plane);
    switch (d.kind) {
    case DimensionKind::Linear:
    case DimensionKind::Aligned:
        if (d.origins.size() >= 2) {
            linearGraphics(d, style, plane, out);
        }
        break;
    case DimensionKind::Angular:
        if (d.origins.size() >= 3) {
            angularGraphics(d, style, plane, out);
        }
        break;
    case DimensionKind::Radius:
    case DimensionKind::Diameter:
        if (d.origins.size() >= 2) {
            radialGraphics(d, style, plane, out);
        }
        break;
    }
    return out.take();
}

void refreshGraphics(DimensionEntity& dimension, const DimStyle& style)
{
    dimension.graphics = dimensionGraphics(dimension, style);
}

} // namespace fem::geom
