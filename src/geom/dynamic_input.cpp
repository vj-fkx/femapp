#include <fem/geom/dynamic_input.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <numbers>
#include <string_view>
#include <variant>

namespace fem::geom {

namespace {

constexpr double kDegree = std::numbers::pi / 180.0;

std::size_t boxCount(InputKind kind) noexcept
{
    return kind == InputKind::Point || kind == InputKind::PointFromPrevious ? 2 : 1;
}

// The shortest text that reads back as the same double, in any locale.
std::string text(double value)
{
    std::array<char, 32> buffer{};
    const auto result = std::to_chars(buffer.data(), buffer.data() + buffer.size(), value);
    return {buffer.data(), result.ptr};
}

// The number of a box, as the command line reads it.
std::optional<double> numberOf(std::string_view box)
{
    const auto input = parseInput(box);
    if (!input) {
        return std::nullopt;
    }
    if (const auto* distance = std::get_if<Distance>(&*input)) {
        return distance->value;
    }
    return std::nullopt;
}

// A box holding a whole point rather than one value.
bool holdsPoint(std::string_view box)
{
    return !box.empty() && (box.front() == '#' || box.front() == '@' || box.front() == '*' ||
                            box.find_first_of(",<") != std::string_view::npos);
}

// REQ-016-21: a whole point, relative to `last` when there is one; "#"
// makes it absolute, "@" relative. REQ-019-06: "*" makes it absolute in the
// WCS, and is kept.
std::optional<std::string> pointLine(std::string_view box, const std::optional<Vec3>& last)
{
    std::string line;
    if (box.front() == '#') {
        line = box.substr(1);
    } else if (box.front() == '@' || box.front() == '*' || !last) {
        line = box;
    } else {
        line = "@" + std::string(box);
    }
    const auto input = parseInput(line);
    const bool point = input && (std::holds_alternative<AbsolutePoint>(*input) ||
                                 std::holds_alternative<RelativePoint>(*input) ||
                                 std::holds_alternative<PolarPoint>(*input));
    return point ? std::optional(line) : std::nullopt;
}

// The distance and the angle (radians) of `p` from `from` in the XY plane.
struct Polar
{
    double distance = 0.0;
    double angle = 0.0;
};

Polar polarOf(const Vec3& p, const Vec3& from)
{
    const double dx = p.x() - from.x();
    const double dy = p.y() - from.y();
    return {.distance = std::hypot(dx, dy), .angle = std::atan2(dy, dx)};
}

Vec3 fromPolar(const Vec3& from, const Polar& polar, double z)
{
    return {from.x() + polar.distance * std::cos(polar.angle),
            from.y() + polar.distance * std::sin(polar.angle), z};
}

} // namespace

DynamicInput::DynamicInput()
{
    reset(InputKind::Text);
}

void DynamicInput::reset(InputKind kind)
{
    // A pick or a fence point has no boxes: what is typed there is an option.
    m_kind = kind == InputKind::Pick || kind == InputKind::Ray ? InputKind::Text : kind;
    m_text = false;
    m_boxes.assign(boxCount(kind), std::string{});
    m_locked.assign(m_boxes.size(), false);
    m_active = 0;
}

void DynamicInput::type(char32_t c)
{
    if (c < U'!' || c > U'~') {
        return;
    }
    const char ch = static_cast<char>(c);
    const bool letter = (ch >= 'A' && ch <= 'Z') || (ch >= 'a' && ch <= 'z');
    if (letter && !m_text && m_kind != InputKind::Text && empty()) {
        m_text = true;
        m_boxes.assign(1, std::string{});
        m_locked.assign(1, false);
        m_active = 0;
    }
    std::string& box = m_boxes[m_active];
    if (m_locked[m_active]) {
        box.clear();
        m_locked[m_active] = false;
    }
    box.push_back(ch);
}

void DynamicInput::backspace()
{
    std::string& box = m_boxes[m_active];
    if (!box.empty()) {
        box.pop_back();
        m_locked[m_active] = false;
    }
    if (m_text && box.empty()) {
        reset(m_kind);
    }
}

void DynamicInput::tab()
{
    if (kind() == InputKind::Text) {
        return;
    }
    m_locked[m_active] = !m_boxes[m_active].empty();
    m_active = (m_active + 1) % m_boxes.size();
}

InputKind DynamicInput::kind() const noexcept
{
    return m_text ? InputKind::Text : m_kind;
}

bool DynamicInput::locked(std::size_t box) const noexcept
{
    return box < m_locked.size() && m_locked[box];
}

bool DynamicInput::empty() const noexcept
{
    return std::ranges::all_of(m_boxes, [](const std::string& box) { return box.empty(); });
}

Vec3 DynamicInput::constrain(const Vec3& cursor, const std::optional<Vec3>& last,
                             const Ucs& ucs) const
{
    const std::optional<Vec3> from = last ? std::optional(ucs.toLocal(*last)) : std::nullopt;
    return ucs.toWorld(constrainLocal(ucs.toLocal(cursor), from));
}

std::optional<std::string> DynamicInput::accept(const Vec3& cursor, const std::optional<Vec3>& last,
                                                const Ucs& ucs) const
{
    const std::optional<Vec3> from = last ? std::optional(ucs.toLocal(*last)) : std::nullopt;
    return acceptLocal(ucs.toLocal(cursor), from);
}

Vec3 DynamicInput::constrainLocal(const Vec3& cursor, const std::optional<Vec3>& last) const
{
    // The number of a locked box, if any.
    const auto lockedValue = [&](std::size_t k) -> std::optional<double> {
        return locked(k) ? numberOf(m_boxes[k]) : std::nullopt;
    };
    switch (kind()) {
    case InputKind::Point: {
        Vec3 p = cursor;
        p.x() = lockedValue(0).value_or(p.x());
        p.y() = lockedValue(1).value_or(p.y());
        return p;
    }
    case InputKind::PointFromPrevious:
    case InputKind::Number:
    case InputKind::Angle: {
        if (!last) {
            return cursor;
        }
        Polar polar = polarOf(cursor, *last);
        const bool fromPrevious = kind() == InputKind::PointFromPrevious;
        const auto distance = kind() == InputKind::Angle ? std::nullopt : lockedValue(0);
        const auto angle = fromPrevious                 ? lockedValue(1)
                           : kind() == InputKind::Angle ? lockedValue(0)
                                                        : std::nullopt;
        if (!distance && !angle) {
            return cursor;
        }
        polar.distance = distance.value_or(polar.distance);
        polar.angle = angle ? *angle * kDegree : polar.angle;
        return fromPolar(*last, polar, cursor.z());
    }
    case InputKind::Text:
    case InputKind::Pick:
    case InputKind::Ray:
        break;
    }
    return cursor;
}

std::optional<std::string> DynamicInput::acceptLocal(const Vec3& cursor,
                                                     const std::optional<Vec3>& last) const
{
    if (kind() == InputKind::Text) {
        return m_boxes.front();
    }
    const std::string& first = m_boxes.front();
    const bool alone = std::all_of(m_boxes.begin() + 1, m_boxes.end(),
                                   [](const std::string& box) { return box.empty(); });
    // An option that starts with a digit (3P, 2P), alone in the first box.
    if (const auto input = parseInput(first);
        alone && input && std::holds_alternative<Keyword>(*input)) {
        return first;
    }
    if (holdsPoint(first)) {
        // A whole point in the first box; the other boxes stay empty.
        if (!alone) {
            return std::nullopt;
        }
        return pointLine(first, kind() == InputKind::Point ? std::nullopt : last);
    }
    // The value of box k: typed, or else `fallback`.
    const auto value = [&](std::size_t k, double fallback) -> std::optional<double> {
        return m_boxes[k].empty() ? std::optional(fallback) : numberOf(m_boxes[k]);
    };
    switch (kind()) {
    case InputKind::Point: {
        const auto x = value(0, cursor.x());
        const auto y = value(1, cursor.y());
        if (!x || !y) {
            return std::nullopt;
        }
        return text(*x) + "," + text(*y);
    }
    case InputKind::PointFromPrevious: {
        if (!last) {
            return std::nullopt;
        }
        const Polar polar = polarOf(cursor, *last);
        const auto distance = value(0, polar.distance);
        const auto angle = value(1, polar.angle / kDegree);
        if (!distance || !angle) {
            return std::nullopt;
        }
        return "@" + text(*distance) + "<" + text(*angle);
    }
    case InputKind::Number:
    case InputKind::Angle: {
        if (first.empty()) {
            // The cursor point, as a click there.
            return text(cursor.x()) + "," + text(cursor.y()) + "," + text(cursor.z());
        }
        const auto number = numberOf(first);
        return number ? std::optional(text(*number)) : std::nullopt;
    }
    case InputKind::Text:
    case InputKind::Pick:
    case InputKind::Ray:
        break;
    }
    return std::nullopt;
}

} // namespace fem::geom
