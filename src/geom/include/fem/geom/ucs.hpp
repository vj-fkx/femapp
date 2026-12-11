#pragma once

// Feature 019 (design §4.1, §5.1 to §5.3): the user coordinate systems, the
// work plane and the changes of the named UCS. `Ucs`, `UcsId` and `NamedUcs`
// live in drawing.hpp, since the drawing keeps them.

#include <fem/geom/dimension.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/plane_frame.hpp>

#include <cstdint>
#include <optional>
#include <string_view>

namespace fem::geom {

// REQ-019-07, 08 (design §5.2): where the cursor falls, and the plane of the
// new planar entities and of the dimensions.
struct WorkPlane
{
    Vec3 origin = Vec3::Zero();
    PlaneFrame axes; // x: the reference of the angles and of "horizontal"
};

// What the app knows of the view (design §5.2): the standard view, if any,
// and the axes of the screen in the WCS (right, up, toward the viewer).
struct ViewOrientation
{
    std::optional<StandardPlane> standard = std::nullopt;
    Vec3 right = Vec3::UnitX();
    Vec3 up = Vec3::UnitY();
    Vec3 toward = Vec3::UnitZ();
};

// REQ-019-07 (design §5.2): the XY of `current` when it is not the World
// (within `tol`); in the World, the plane of the standard view through the
// origin of the WCS, with the axes of dimensionPlane (018); else the XY of
// the WCS.
[[nodiscard]] WorkPlane workPlaneOf(const Ucs& current, const ViewOrientation& view, double tol);

// REQ-019-02, 03: the options of the UCS command. std::nullopt when the
// points are coincident or collinear within `tol`.
//
// 3point: the origin, a point on the +X axis and a point on the +Y side of
// the XY plane.
[[nodiscard]] std::optional<Ucs> ucsFrom3Points(const Vec3& origin, const Vec3& onX,
                                                const Vec3& onXY, double tol);
// ZAxis: the origin and a point on the +Z axis; X and Y by the arbitrary
// axis algorithm of DXF (planeFrame), as the entities of that normal.
[[nodiscard]] std::optional<Ucs> ucsFromZAxis(const Vec3& origin, const Vec3& onZ, double tol);
// Object (design §5.3): the plane of a planar entity. A circle, an arc or
// an ellipse: the origin at the center, Z its normal, X toward the start of
// the arc, along the major axis, or the X of planeFrame (circle). A planar
// polyline or spline: the origin at the first vertex (control point), X
// toward the second, Z its normal (that of its arcs, or of its points, on
// the side of the Z of `current`); straight along a line, as a line. A
// line: the origin at its start, X along it, Z that of `current` made
// square to it. A dimension: its plane, the origin at its first origin.
// std::nullopt for a point, an entity off its plane by more than `tol`, or a
// line along the Z of `current`.
[[nodiscard]] std::optional<Ucs> ucsFromObject(const Ucs& current, const Entity& entity,
                                               double tol);
// View: the XY parallel to the screen, through the origin of `current`.
[[nodiscard]] Ucs ucsFromView(const Ucs& current, const ViewOrientation& view);
// X, Y, Z: `current` turned by `degrees` about its own axis `axis` (0 X,
// 1 Y, 2 Z), by the right-hand rule.
[[nodiscard]] Ucs ucsRotated(const Ucs& current, int axis, double degrees);

// REQ-019-05: why a change of the named UCS was refused; nothing changes.
enum class UcsRefusal : std::uint8_t {
    EmptyName,  // the name is empty (or only blanks)
    BadName,    // it has one of < > / \ " : ; ? * | , = ` or a control character
    NameTaken,  // another named UCS has the name (capitals aside); rename only
    Reserved,   // "World"
    UnknownUcs, // no named UCS has the id
};

// REQ-019-05, 34: the changes of the named UCS, checked against the drawing,
// as edits to apply (one undo step each). The names lose their leading and
// trailing blanks.
//
// A new named UCS, or the one of that name (capitals aside) given `ucs`
// under its id; the caller asks before replacing.
[[nodiscard]] tl::expected<DrawingEdit, UcsRefusal> saveUcs(Drawing& drawing, std::string_view name,
                                                            const Ucs& ucs);
// An empty edit when the name does not change.
[[nodiscard]] tl::expected<DrawingEdit, UcsRefusal> renameUcs(const Drawing& drawing, UcsId id,
                                                              std::string_view name);
[[nodiscard]] tl::expected<DrawingEdit, UcsRefusal> deleteUcs(const Drawing& drawing, UcsId id);

} // namespace fem::geom
