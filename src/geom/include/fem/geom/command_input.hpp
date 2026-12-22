#pragma once

#include <fem/geom/drawing.hpp>

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <variant>

namespace fem::geom {

// REQ-005-05; REQ-016-07 to 12 (the names and aliases of 016 come with T22).
enum class CommandName : std::uint8_t {
    Point,
    Line,
    Pline,
    Move,
    Copy,
    Erase,
    Undo,
    Redo,
    Circle,
    Arc,
    Ellipse,
    Rectang,
    Polygon,
    Spline,
    Layer, // the layer panel (REQ-016-24): a request to the application
    // REQ-017-06 to 08
    Rotate,
    Mirror,
    Scale,
    Offset,     // REQ-017-10
    Trim,       // REQ-017-14
    Extend,     // REQ-017-15
    Fillet,     // REQ-017-19
    Chamfer,    // REQ-017-20
    ArrayRect,  // REQ-017-24
    ArrayPolar, // REQ-017-25
    Explode,    // REQ-017-26
    Join,       // REQ-017-27
    // REQ-018-01 to 03: the measurements
    Dist,
    MeasureGeom,
    Area,
    // REQ-018-07 to 10, 24: the dimensions
    DimLinear,
    DimAligned,
    DimAngular,
    DimRadius,
    DimDiameter,
    DimReassociate,
    DimDisassociate,
    DimStyle, // the dock of the styles (REQ-018-26): a request to the application
    // REQ-019-02 to 05, 10: the UCS and the view in plan
    Ucs,
    Plan,
    // REQ-019-13 to 20: the regions
    Region,
    Union,
    Subtract,
    Intersect,
    MassProp,
    // REQ-019b-03 to 05: the primitive solids
    Box,
    Wedge,
    Cylinder,
    Cone,
    Sphere,
    Torus,
    // REQ-019b-07, 08: the solids of profiles
    Extrude,
    Revolve,
    Slice,       // REQ-019b-13
    FilletEdge,  // REQ-019b-14
    ChamferEdge, // REQ-019b-15
    Isolines,    // REQ-019b-30
    MeshRegion,  // REQ-021-20
    MeshSolid,   // REQ-026-18
    MeshSweep,   // REQ-026-18
    // REQ-027-04 to 06, 12: the surfaces
    EdgeSurf,
    PlaneSurf,
    ExtractFaces,
    MeshSurface,
    MeshOrder, // REQ-028-13
};

struct AbsolutePoint // [#|*]x,y[,z]
{
    Vec3 point = Vec3::Zero();
    bool world = false; // REQ-019-06: "*", in the WCS rather than the UCS
};
struct RelativePoint // @dx,dy[,dz]
{
    Vec3 delta = Vec3::Zero();
};
struct PolarPoint // [@|#|*]d<a, angle in degrees in the XY plane from +X
{
    double distance = 0.0;
    double angleDeg = 0.0;
    bool relative = false;
    bool world = false; // REQ-019-06: "*", in the XY of the WCS
};
struct Distance // a single number: direct distance entry
{
    double value = 0.0;
};
struct Keyword // a command name or an option
{
    std::string text;
};
struct Empty // Enter or Space on an empty line
{
};

using ParsedInput =
    std::variant<Empty, AbsolutePoint, RelativePoint, PolarPoint, Distance, Keyword>;

// REQ-005-08, 10 to 13: text typed on the command line, or std::nullopt when
// it is malformed. The decimal separator is the point, whatever the locale.
// REQ-016-21: a point may start with "#", absolute ("#x,y", "#d<a"), which
// is the same as no prefix here; the dynamic input relies on it.
// REQ-019-06: "*" makes an absolute point one of the WCS ("*x,y", "*d<a").
[[nodiscard]] std::optional<ParsedInput> parseInput(std::string_view text);

// REQ-005-05, REQ-016-07 to 12, 24: a command name or alias, in any case.
[[nodiscard]] std::optional<CommandName> findCommand(std::string_view text);
// The full name of a command, upper case.
[[nodiscard]] std::string_view commandText(CommandName name) noexcept;
// Completion for Tab: the first command name starting with `prefix`.
[[nodiscard]] std::optional<std::string_view> completeCommand(std::string_view prefix);

// REQ-016-20 (design §5.6): what the prompt of a command asks for, which
// decides the boxes of the dynamic input: a point without a previous one
// (x, y), a point from the previous one (distance, angle), a number, an
// angle, or anything else (options, objects, a command).
// REQ-017-14, 15: an entity clicked (Pick) or the second point of a fence
// line (Ray); neither has boxes, so the dynamic input treats both as Text.
enum class InputKind : std::uint8_t { Point, PointFromPrevious, Number, Angle, Text, Pick, Ray };

// REQ-017-14 to 18 (design 017 §4.2): the ray of a click in the world, from
// the eye through the cursor; `direction` has unit length.
struct Ray
{
    Vec3 origin = Vec3::Zero();
    Vec3 direction = Vec3::UnitZ();
};

// Turns a parsed point, or a distance along `direction`, into a point of
// the WCS; std::nullopt when it needs a previous point that does not exist
// (or a direction of zero length). REQ-019-06: the absolute points are in
// `ucs` (in the WCS with "*"), the relative deltas and the polar angles in
// its axes; `last` and `direction` are in the WCS.
[[nodiscard]] std::optional<Vec3> resolvePoint(const ParsedInput& input,
                                               const std::optional<Vec3>& last,
                                               const Vec3& direction, const Ucs& ucs = Ucs{});

} // namespace fem::geom
