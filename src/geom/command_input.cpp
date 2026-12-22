#include <fem/geom/command_input.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <locale>
#include <numbers>
#include <sstream>
#include <vector>

namespace fem::geom {

namespace {

struct CommandEntry
{
    CommandName name;
    std::string_view text;
    std::array<std::string_view, 2> aliases;
};

// REQ-005-05, REQ-016-07 to 12, 24, REQ-017-06 to 08, 10, 14, 15, 19, 20, 24 to 27 and
// REQ-018-01 to 03, 07 to 10, 24, 26 and REQ-019-02, 10, 13, 16, 20 and REQ-019b-03 to 08, 13 to
// 15 and REQ-021-20 and REQ-027-04 to 06, 12, in completion order: those of 005 first, so that Tab
// still completes "RE" to REDO and "E" to ERASE.
constexpr std::array<CommandEntry, 65> kCommands = {{
    {.name = CommandName::Point, .text = "POINT", .aliases = {"PO", ""}},
    {.name = CommandName::Line, .text = "LINE", .aliases = {"L", ""}},
    {.name = CommandName::Pline, .text = "PLINE", .aliases = {"PL", ""}},
    {.name = CommandName::Move, .text = "MOVE", .aliases = {"M", ""}},
    {.name = CommandName::Copy, .text = "COPY", .aliases = {"CO", "CP"}},
    {.name = CommandName::Erase, .text = "ERASE", .aliases = {"E", ""}},
    {.name = CommandName::Undo, .text = "UNDO", .aliases = {"U", ""}},
    {.name = CommandName::Redo, .text = "REDO", .aliases = {"", ""}},
    {.name = CommandName::Circle, .text = "CIRCLE", .aliases = {"C", ""}},
    {.name = CommandName::Arc, .text = "ARC", .aliases = {"A", ""}},
    {.name = CommandName::Ellipse, .text = "ELLIPSE", .aliases = {"EL", ""}},
    {.name = CommandName::Spline, .text = "SPLINE", .aliases = {"SPL", ""}},
    {.name = CommandName::Rectang, .text = "RECTANG", .aliases = {"REC", ""}},
    {.name = CommandName::Polygon, .text = "POLYGON", .aliases = {"POL", ""}},
    {.name = CommandName::Layer, .text = "LAYER", .aliases = {"LA", ""}},
    {.name = CommandName::Rotate, .text = "ROTATE", .aliases = {"RO", ""}},
    {.name = CommandName::Mirror, .text = "MIRROR", .aliases = {"MI", ""}},
    {.name = CommandName::Scale, .text = "SCALE", .aliases = {"SC", ""}},
    {.name = CommandName::Offset, .text = "OFFSET", .aliases = {"O", ""}},
    {.name = CommandName::Trim, .text = "TRIM", .aliases = {"TR", ""}},
    {.name = CommandName::Extend, .text = "EXTEND", .aliases = {"EX", ""}},
    {.name = CommandName::Fillet, .text = "FILLET", .aliases = {"F", ""}},
    {.name = CommandName::Chamfer, .text = "CHAMFER", .aliases = {"CHA", ""}},
    {.name = CommandName::ArrayRect, .text = "ARRAYRECT", .aliases = {"AR", ""}},
    {.name = CommandName::ArrayPolar, .text = "ARRAYPOLAR", .aliases = {"AP", ""}},
    {.name = CommandName::Explode, .text = "EXPLODE", .aliases = {"X", ""}},
    {.name = CommandName::Join, .text = "JOIN", .aliases = {"J", ""}},
    {.name = CommandName::Dist, .text = "DIST", .aliases = {"DI", ""}},
    {.name = CommandName::MeasureGeom, .text = "MEASUREGEOM", .aliases = {"MEA", ""}},
    {.name = CommandName::Area, .text = "AREA", .aliases = {"AA", ""}},
    {.name = CommandName::DimLinear, .text = "DIMLINEAR", .aliases = {"DLI", ""}},
    {.name = CommandName::DimAligned, .text = "DIMALIGNED", .aliases = {"DAL", ""}},
    {.name = CommandName::DimAngular, .text = "DIMANGULAR", .aliases = {"DAN", ""}},
    {.name = CommandName::DimRadius, .text = "DIMRADIUS", .aliases = {"DRA", ""}},
    {.name = CommandName::DimDiameter, .text = "DIMDIAMETER", .aliases = {"DDI", ""}},
    {.name = CommandName::DimReassociate, .text = "DIMREASSOCIATE", .aliases = {"DRE", ""}},
    {.name = CommandName::DimDisassociate, .text = "DIMDISASSOCIATE", .aliases = {"DDA", ""}},
    {.name = CommandName::DimStyle, .text = "DIMSTYLE", .aliases = {"D", "DST"}},
    {.name = CommandName::Ucs, .text = "UCS", .aliases = {"", ""}},
    {.name = CommandName::Plan, .text = "PLAN", .aliases = {"", ""}},
    {.name = CommandName::Region, .text = "REGION", .aliases = {"REG", ""}},
    {.name = CommandName::Union, .text = "UNION", .aliases = {"UNI", ""}},
    {.name = CommandName::Subtract, .text = "SUBTRACT", .aliases = {"SU", ""}},
    {.name = CommandName::Intersect, .text = "INTERSECT", .aliases = {"IN", ""}},
    {.name = CommandName::MassProp, .text = "MASSPROP", .aliases = {"", ""}},
    {.name = CommandName::Box, .text = "BOX", .aliases = {"", ""}},
    {.name = CommandName::Wedge, .text = "WEDGE", .aliases = {"WE", ""}},
    {.name = CommandName::Cylinder, .text = "CYLINDER", .aliases = {"CYL", ""}},
    {.name = CommandName::Cone, .text = "CONE", .aliases = {"", ""}},
    {.name = CommandName::Sphere, .text = "SPHERE", .aliases = {"", ""}},
    {.name = CommandName::Torus, .text = "TORUS", .aliases = {"TOR", ""}},
    {.name = CommandName::Extrude, .text = "EXTRUDE", .aliases = {"EXT", ""}},
    {.name = CommandName::Revolve, .text = "REVOLVE", .aliases = {"REV", ""}},
    {.name = CommandName::Slice, .text = "SLICE", .aliases = {"SL", ""}},
    {.name = CommandName::FilletEdge, .text = "FILLETEDGE", .aliases = {"", ""}},
    {.name = CommandName::ChamferEdge, .text = "CHAMFEREDGE", .aliases = {"", ""}},
    {.name = CommandName::Isolines, .text = "ISOLINES", .aliases = {"", ""}},
    {.name = CommandName::MeshRegion, .text = "MESHREGION", .aliases = {"MR", ""}},
    {.name = CommandName::MeshSolid, .text = "MESHSOLID", .aliases = {"MSO", ""}},
    {.name = CommandName::MeshSweep, .text = "MESHSWEEP", .aliases = {"MSW", ""}},
    {.name = CommandName::EdgeSurf, .text = "EDGESURF", .aliases = {"", ""}},
    {.name = CommandName::PlaneSurf, .text = "PLANESURF", .aliases = {"", ""}},
    {.name = CommandName::ExtractFaces, .text = "EXTRACTFACES", .aliases = {"", ""}},
    {.name = CommandName::MeshSurface, .text = "MESHSURFACE", .aliases = {"MSU", ""}},
    {.name = CommandName::MeshOrder, .text = "MESHORDER", .aliases = {"", ""}},
}};

std::string_view trim(std::string_view text)
{
    const auto space = [](char c) { return std::isspace(static_cast<unsigned char>(c)) != 0; };
    while (!text.empty() && space(text.front())) {
        text.remove_prefix(1);
    }
    while (!text.empty() && space(text.back())) {
        text.remove_suffix(1);
    }
    return text;
}

std::string upper(std::string_view text)
{
    std::string result(text);
    std::ranges::transform(result, result.begin(), [](char c) {
        return static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    });
    return result;
}

// A whole number, with the point as decimal separator in any locale.
std::optional<double> parseNumber(std::string_view text)
{
    text = trim(text);
    if (text.empty()) {
        return std::nullopt;
    }
    std::istringstream stream{std::string(text)};
    stream.imbue(std::locale::classic());
    double value = 0.0;
    stream >> value;
    if (stream.fail() || !std::isfinite(value)) {
        return std::nullopt;
    }
    stream >> std::ws;
    if (!stream.eof()) {
        return std::nullopt;
    }
    return value;
}

std::vector<std::string_view> split(std::string_view text, char separator)
{
    std::vector<std::string_view> parts;
    std::size_t start = 0;
    while (true) {
        const std::size_t at = text.find(separator, start);
        if (at == std::string_view::npos) {
            parts.push_back(text.substr(start));
            return parts;
        }
        parts.push_back(text.substr(start, at - start));
        start = at + 1;
    }
}

} // namespace

std::optional<ParsedInput> parseInput(std::string_view text)
{
    text = trim(text);
    if (text.empty()) {
        return Empty{};
    }

    // REQ-016-21: "#" makes a point absolute, as it is without a prefix.
    // REQ-019-06: "*" makes it absolute in the WCS.
    const bool world = text.front() == '*';
    const bool absolute = text.front() == '#' || world;
    const bool relative = text.front() == '@';
    const std::string_view body = absolute || relative ? trim(text.substr(1)) : text;

    // Polar: [@]d<a
    if (const std::size_t angle = body.find('<'); angle != std::string_view::npos) {
        const auto distance = parseNumber(body.substr(0, angle));
        const auto degrees = parseNumber(body.substr(angle + 1));
        if (!distance || !degrees) {
            return std::nullopt;
        }
        return PolarPoint{
            .distance = *distance, .angleDeg = *degrees, .relative = relative, .world = world};
    }

    // Cartesian: [@]x,y[,z]
    if (body.find(',') != std::string_view::npos) {
        const auto parts = split(body, ',');
        if (parts.size() < 2 || parts.size() > 3) {
            return std::nullopt;
        }
        Vec3 point = Vec3::Zero();
        for (std::size_t i = 0; i < parts.size(); ++i) {
            const auto value = parseNumber(parts[i]);
            if (!value) {
                return std::nullopt;
            }
            point(static_cast<Eigen::Index>(i)) = *value;
        }
        if (relative) {
            return RelativePoint{.delta = point};
        }
        return AbsolutePoint{.point = point, .world = world};
    }

    if (relative || absolute) {
        return std::nullopt; // only points take a prefix
    }
    if (const auto value = parseNumber(body)) {
        return Distance{.value = *value};
    }
    // Letters, after digits if any (the options 3P and 2P of CIRCLE).
    const std::size_t digits = body.find_first_not_of("0123456789");
    const std::string_view word = body.substr(std::min(digits, body.size()));
    const bool letters = !word.empty() && std::ranges::all_of(word, [](char c) {
        return std::isalpha(static_cast<unsigned char>(c)) != 0;
    });
    if (letters) {
        return Keyword{.text = upper(body)};
    }
    return std::nullopt;
}

std::optional<CommandName> findCommand(std::string_view text)
{
    const std::string name = upper(trim(text));
    if (name.empty()) {
        return std::nullopt;
    }
    for (const CommandEntry& entry : kCommands) {
        if (name == entry.text || name == entry.aliases[0] || name == entry.aliases[1]) {
            return entry.name;
        }
    }
    return std::nullopt;
}

std::string_view commandText(CommandName name) noexcept
{
    for (const CommandEntry& entry : kCommands) {
        if (entry.name == name) {
            return entry.text;
        }
    }
    return {};
}

std::optional<std::string_view> completeCommand(std::string_view prefix)
{
    const std::string start = upper(trim(prefix));
    if (start.empty()) {
        return std::nullopt;
    }
    for (const CommandEntry& entry : kCommands) {
        if (entry.text.starts_with(start)) {
            return entry.text;
        }
    }
    return std::nullopt;
}

std::optional<Vec3> resolvePoint(const ParsedInput& input, const std::optional<Vec3>& last,
                                 const Vec3& direction, const Ucs& ucs)
{
    if (const auto* absolute = std::get_if<AbsolutePoint>(&input)) {
        return absolute->world ? absolute->point : ucs.toWorld(absolute->point);
    }
    if (const auto* relative = std::get_if<RelativePoint>(&input)) {
        if (!last) {
            return std::nullopt;
        }
        return Vec3(*last + ucs.directionToWorld(relative->delta));
    }
    if (const auto* polar = std::get_if<PolarPoint>(&input)) {
        if (polar->relative && !last) {
            return std::nullopt;
        }
        const double radians = polar->angleDeg * std::numbers::pi / 180.0;
        const Vec3 along = polar->distance * Vec3(std::cos(radians), std::sin(radians), 0.0);
        if (polar->world) {
            return along;
        }
        if (polar->relative) {
            return Vec3(*last + ucs.directionToWorld(along));
        }
        return ucs.toWorld(along);
    }
    if (const auto* distance = std::get_if<Distance>(&input)) {
        const double length = direction.norm();
        if (!last || !(length > 0.0)) {
            return std::nullopt;
        }
        return Vec3(*last + distance->value * direction / length);
    }
    return std::nullopt;
}

} // namespace fem::geom
